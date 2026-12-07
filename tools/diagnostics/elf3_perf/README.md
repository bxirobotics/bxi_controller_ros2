# ELF3 实机 A/B 性能采集

同一台机器分别记录 A（旧内核、旧 ROS2 包、旧 RL 包）和 B（RT 内核、新 ROS2 包、新 RL 包）。也可以先采 B。采集器不发布 ROS 消息、不切换策略、不重启服务或机器。主体适用于 ELF3 的 `bxi_example_py_elf3_demo` 控制器，运行在 Linux 真机上。需要系统 Python 3、NumPy、binutils、已挂载的 tracefs 和 root 的内核跟踪权限。

## 现场操作

1. 在**真正启动控制器的 Bash 环境**中启用应用计时。在工具部署于 `/opt/bxi/tools/elf3_perf` 的测试机上：

   ```bash
   T=/opt/bxi/tools/elf3_perf
   R=/var/tmp/elf3-perf/B-rt-new-01
   source "$T/arm.sh" "$R"
   ```

   用原来的入口和原来的机器人参数启动。先结束上一轮控制器再走正常启动流程；同一机器人只运行一套控制器。如果通过 sudo、systemd 或启动脚本启动，确认实际子进程继承了 `ELF3_PERF_RUN` 及含 `$T/hook` 的 `PYTHONPATH`。请使用可信的、采集人员专用的运行目录，每轮换新目录。应用 hook 在控制器启动时装载，采集器启动前不写逐帧数据。

2. 在第二个终端开始记录，等待屏幕出现 `recording`。按 Ctrl-C 可提前正常收尾，超时自动结束。

   ```bash
   T=/opt/bxi/tools/elf3_perf
   R=/var/tmp/elf3-perf/B-rt-new-01
   sudo /usr/bin/python3 "$T/perfmon.py" record "$R" --seconds 600
   ```

3. 在第三个终端检查数据，再由操作者按实机流程执行动作。每次动作**开始前**标记，在结束时立即切回 `idle`；同名阶段合并统计。短动作要区分每次试验时，可用 `front_flip_01`、`front_flip_02` 等标签，并在 A、B 两轮沿用同一套名称。标记命令在测试机本地计时。

   ```bash
   T=/opt/bxi/tools/elf3_perf
   R=/var/tmp/elf3-perf/B-rt-new-01
   sudo python3 "$T/perfmon.py" status "$R"
   sudo python3 "$T/perfmon.py" mark "$R" idle
   # 进入走路、跑步、前空翻前，在对应时刻分别调用
   sudo python3 "$T/perfmon.py" mark "$R" walk
   sudo python3 "$T/perfmon.py" mark "$R" run
   sudo python3 "$T/perfmon.py" mark "$R" front_flip_01
   sudo python3 "$T/perfmon.py" mark "$R" idle
   ```

   先在静止阶段检查控制器原有时序告警和 `status`。应有 kernel trace 字节以及 cycle、feedback、imu 等事件。策略进行推理时应出现模型标识；零力矩阶段可能没有任何推理。跟踪会给被测系统增加开销，两轮应使用相同的采集设置。如果现有控制器不能重启，可用 `record ... --external-only` 先看内核、硬件和资源数据；这一方式不具备模型耗时数据。

4. 在维护时段按原部署流程切换内核和两个业务包，重新启动对应版本的所有节点。A 轮路径可用 `/var/tmp/elf3-perf/A-generic-old-01`。采同样的动作、时长、传感器负载和模型。记录起止、电机上电和内核切换相互独立。

   ```bash
   T=/opt/bxi/tools/elf3_perf
   sudo python3 "$T/perfmon.py" compare /var/tmp/elf3-perf/A-generic-old-01 \
       /var/tmp/elf3-perf/B-rt-new-01 > elf3-ab.csv
   ```

   `delta_p99` 是 B 减 A，表中保留单侧缺项和两边样本数；模型名称和后端分开比较。两组同时更换内核与软件，结果反映组合收益。需要独立归因时再补“旧内核＋新包”。统计窗口很短的前空翻，请优先看实际帧数、最大值和每次重复的结果。

## 采集指标

| 层 | 指标与含义 |
|---|---|
| 硬件驱动 | `hw_cycle` 关节回调、`motor_tx` 电机命令下发、`motor_wait` 回包等待、`cmd_rx` 硬件接收 ROS 控制命令。记录函数入口间隔和执行耗时。另记录等待函数正返回值对应的驱动计时 `motor.feedback_elapsed`、非正返回次数及下发负返回次数。不能从这些数据直接还原总线上的每个 CAN 包或物理电机动作时刻。 |
| ROS 输入 | 实际 example 进程执行的 feedback、imu 回调，记录调用间隔与耗时。header 到回调入口使用系统实时时钟，与 ROS stamp 相减；仅适用于同一时钟域、真机未使用仿真时间的情况，负差值单列。 |
| 观测与控制 | snapshot、cycle、cmd_pub 分别记录观测快照、控制周期、命令组装与发布。`joint_receipt_to_cmd` 从本周期实际快照中的关节接收时间戳量到开始发布。异步环节没有统一帧号，不按最近时间戳硬配对。 |
| 模型 | 实际选中的推理后端 `run` 壁钟耗时，按模型路径末三段及后端区分。支持框架选中的 ONNX、OpenVINO、RKNN 或组合后端。包括该方法内的输入输出处理。非控制周期内的调用独立记为 `inference.off_cycle`。 |
| 内核及调度器 | 专用 tracefs 实例在同一单调时钟下关联每个目标 TID 的 `sched_wakeup` 与下一次 `sched_switch` 调度入 CPU。这个指标不含线程进入可运行状态之前的时间。框架调度器的 `scheduler.wake_late`、`finish_late`、计算预算超限、截止期违约和跳过周期单列，沿用当时的策略周期。 |
| 系统 | 每秒记录整机与逐核 CPU，硬件、example、可识别的 IMU 和采集进程各自的 CPU、RSS，整机已用/可用内存、swap、负载、IRQ/softirq/上下文切换速率。采集可读取的 CPU 频率、温度、CPU0 所在封装热节流计数、PSI CPU/内存/IO 停顿。内核未提供的项留空。进程 CPU 以一核为 100%，RSS 包含共享页，整机已用内存按 MemTotal 减 MemAvailable。 |

## 输出及质量

- `run.json` 保存启动 ID、内核、实际运行程序路径与包版本标识、PID/TID、线程调度策略/优先级/亲和性、测量起止时间和传感器来源。
- `example-<pid>.jsonl` 是应用逐次调用原始数据；控制线程只向有界队列追加，后台线程写盘。`kernel.trace.gz` 保存原始调度和驱动事件；`system.jsonl` 与 `markers.jsonl` 保存资源与动作时间线。
- `summary.csv` 给出样本数、均值、P50/P95/P99/P99.9、最大值及计数型指标的总次数。`quality.json` 给出缺失的关键指标、应用队列序号缺口、跟踪缓冲区丢失和未配对事件。采集窗口切在函数中途可能留下单个未配对事件；丢事件或缺关键指标的阶段不宜做尾延迟结论。线程列表每秒刷新，短命线程可能未被覆盖。
- 如采集进程遭到 SIGKILL，确认进程已退出后执行 `sudo python3 "$T/perfmon.py" recover "$R"`，清理这一轮的独立探针。没有正常收尾的记录应重采。

