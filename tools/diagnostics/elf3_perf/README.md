# ELF3 实机 A/B 性能采集（elf3_perf）

本目录提供面向 Linux 真机主控板的无侵入 A/B 性能采集与对比工具，用于同时记录硬件驱动、ROS 2 回调、控制周期、模型推理、内核调度延迟与整机资源指标。采集器不发布 ROS 消息、不切换策略，也不重启任何服务；依赖系统 Python 3、NumPy、binutils、已挂载的 `tracefs` 以及 `root` 内核跟踪权限。

---

## 现场采集步骤（主控板）

> **注意**
> 性能跟踪会引入额外系统开销，A/B 两轮必须采用完全相同的采样配置、动作顺序与时长。每轮采集必须使用独立的新目录；同一机器人严禁同时运行两套控制器。

### 1. 启用应用计时挂钩（终端 1，无需 sudo）

在真正启动 `bxi_example_py_elf3_demo` 的 Bash 环境中先加载 `arm.sh`，再按正常流程启动控制器（确保子进程继承 `ELF3_PERF_RUN` 与含 `$T/hook` 的 `PYTHONPATH`）：

```bash
# 运行位置：主控板（终端 1，无需 sudo）
T=/opt/bxi/tools/elf3_perf
R=/var/tmp/elf3-perf/B-rt-new-01
source "$T/arm.sh" "$R"
```

若现有控制器不可重启，可以跳过本步并在步骤 2 追加 `--external-only`（此时仅采集内核、硬件与系统资源，不含模型耗时）。

### 2. 开始记录（终端 2，需 sudo）

等待终端输出 `recording` 后开始动作；按 `Ctrl-C` 可提前正常收尾，到达 `--seconds` 后自动结束：

```bash
# 运行位置：主控板（终端 2，需 sudo）
T=/opt/bxi/tools/elf3_perf
R=/var/tmp/elf3-perf/B-rt-new-01
sudo /usr/bin/python3 "$T/perfmon.py" record "$R" --seconds 600
```

### 3. 核查状态并打动作阶段标记（终端 3，需 sudo）

1. 先检查 `status`，确认已记录 kernel trace 字节及 `cycle`、`feedback`、`imu` 事件。
2. 每次动作开始前调用 `mark` 打标签，结束立即切回 `idle`（同名阶段自动合并统计）。
3. 短动作建议编号（如 `front_flip_01`、`front_flip_02`），并在 A/B 两轮保持一致。

```bash
# 运行位置：主控板（终端 3，需 sudo）
T=/opt/bxi/tools/elf3_perf
R=/var/tmp/elf3-perf/B-rt-new-01

sudo python3 "$T/perfmon.py" status "$R"
sudo python3 "$T/perfmon.py" mark "$R" idle
sudo python3 "$T/perfmon.py" mark "$R" walk
sudo python3 "$T/perfmon.py" mark "$R" run
sudo python3 "$T/perfmon.py" mark "$R" front_flip_01
sudo python3 "$T/perfmon.py" mark "$R" idle
```

### 4. 输出 A/B 对比表（主控板或开发机）

在维护窗口切换对比版本完成另一轮采集后，运行 `compare`（`delta_p99` 为 `B − A`，按模型与推理后端分别对比）：

```bash
# 运行位置：主控板（需 sudo 读取 root 属主采集目录）
T=/opt/bxi/tools/elf3_perf
sudo python3 "$T/perfmon.py" compare \
  /var/tmp/elf3-perf/A-generic-old-01 \
  /var/tmp/elf3-perf/B-rt-new-01 > elf3-ab.csv
```

### 5. 异常中止清理（主控板，需 sudo）

若采集进程被 `SIGKILL` 强杀，确认进程退出后必须清理本轮独立内核探针，并重新采集：

```bash
# 运行位置：主控板（需 sudo）
sudo python3 "$T/perfmon.py" recover "$R"
```

---

## 采集指标分层

| 分层 | 指标与含义 |
| :--- | :--- |
| 硬件驱动 | `hw_cycle`、`motor_tx`、`motor_wait`、`cmd_rx` 的入口间隔与执行耗时；另记录 `motor.feedback_elapsed` 及异常返回计数 |
| ROS 输入 | 控制器 `feedback`、`imu` 回调间隔、耗时及 `header` 到回调入口差值（仅适用于同源墙钟真机环境） |
| 观测与控制 | `snapshot`、`cycle`、`cmd_pub` 耗时及 `joint_receipt_to_cmd`（从本周期快照关节接收时间到开始发布） |
| 模型推理 | 所选后端（ONNX / OpenVINO / RKNN / Composite）的 `run` 壁钟耗时，非周期调用单列为 `inference.off_cycle` |
| 内核调度 | 专用 `tracefs` 实例下目标 TID 的 `sched_wakeup → sched_switch` 唤醒调度延迟，以及 `scheduler.wake_late`、`finish_late`、截止期违约与跳帧计数 |
| 系统资源 | 每 `1 s` 采集整机与逐核 CPU、关键进程 CPU/RSS、内存/Swap、负载、IRQ/softirq、上下文切换、CPU 频率、温度、热节流与 PSI 停顿 |

---

## 输出文件说明

- `run.json`：运行元数据（启动 ID、内核版本、程序路径、PID/TID、调度策略与亲和性、起止时间）。
- `example-<pid>.jsonl`：应用逐次调用原始日志（控制线程写有界队列，后台线程落盘）。
- `kernel.trace.gz`：内核调度与驱动事件原始跟踪数据。
- `system.jsonl` 与 `markers.jsonl`：每秒系统资源采样与动作阶段时间线。
- `summary.csv`：样本数、均值、P50/P95/P99/P99.9、最大值与计数汇总。
- `quality.json`：数据质量报告（缺失指标、队列缺口、trace 丢帧与未配对事件；存在丢事件或缺关键指标的阶段不得作为尾延迟结论）。
