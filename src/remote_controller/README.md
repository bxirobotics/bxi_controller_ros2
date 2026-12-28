# remote_controller

`remote_controller` 是多源遥控输入仲裁节点，负责读取手柄、CRSF（Crossfire 无线电协议）接收机与键盘输入，映射为统一运动与状态指令。节点常驻运行在主控板（`bxi-input-controller.service`）或仿真开发机上。系统经 ROS 2 默认 Domain 0 发布 `/motion_commands`，并通过 `/rl/runtime/set_active` 服务启停运控 Worker。

---

## 按键与轴定义

1. 手柄按键编号对照图：![手柄按键图](./ps4_key_map.png "keymap")
2. `AXIS` 为线性轴，箭头方向为正，取值 `-32767..32767`；除 L2/R2 扳机外默认初值为 `0`。
3. `BT` 为开关按键，按下为 `1`，松开为 `0`。
4. 方向键作为线性轴输出两极值，图示两端分别对应最小与最大值。
5. L2/R2 扳机初值为 `-32767`，按下后线性增至最大值。

默认配置位于 `config/xbox_default.yaml`：
- **系统启停**：手柄 `Start`（`js.button.14`）或 CRSF `Start` 调用 `/rl/runtime/set_active`（`data=true`，超时 `30000 ms`）；手柄 `Back`（`js.button.11`）或 CRSF `Back` 调用 `/rl/runtime/set_active`（`data=false`，超时 `25000 ms`）。
- **常用动作组合键**：`RB+B` 进 `pd_brake`，`RB+X` 进 `normal`，`RB+A` 进 `zero_torque`，`RB+Y` 进 `initial_pos`，`LB+A` 进 `recover`，`RT+Y` 进 `lie_down`。

---

## 多设备仲裁与切换规则

节点将 `config/xbox_default.yaml` 中每个 `sources.<name>` 视为候选输入源，任一时刻严格只激活一个。当前默认优先级为：`crsf`（`100`）> `gamepad`（`50`）> `keyboard`（`0`）。

```yaml
inputs:
  selection:
    scan_interval_ms: 100       # 设备可用性扫描周期
    promote_stable_ms: 500      # 高优先级设备连续可用满 500 ms 后抢占

sources:
  crsf:
    type: crsf
    device: /dev/ttyCRSF
    baud_rate: 921600
    priority: 100
    ready_timeout_ms: 1000
    loss_timeout_ms: 300
    cooldown_ms: 1000

  gamepad:
    type: joystick
    device: /dev/input/jsBattleDragon
    priority: 50
    ready_timeout_ms: 1000
    loss_timeout_ms: 300
    cooldown_ms: 1000

  keyboard:
    type: keyboard
    priority: 0
```

切换执行顺序固定：
1. 停止当前驱动并清空旧信号。
2. 发布一次零速度运动指令。
3. 启动新驱动并等待其就绪（`ready_timeout_ms: 1000 ms`）。
4. 恢复输入输出；切换期间抑制所有边沿事件（edge），必须松开后重新按下 `start`/`stop` 等按键才生效。

设备连续不可用超过 `loss_timeout_ms`（`300 ms`）时自动断开，并在 `cooldown_ms`（`1000 ms`）内不参与选择。无可用输入源时节点保持安全零输出。

- `--driver <type>` 与 `--keyboard` 仅用于本地调试过滤；正式部署由 `xbox_default.yaml` 优先级自动仲裁。
- 未安装 udev 规则进行本地测试时，可以临时将 `sources.gamepad.device` 改为 `/dev/input/js0`。

---

## 内置 CRSF 驱动（`usb_f2` 协议）与驱动扩展

`crsf` 驱动读取 `/dev/ttyCRSF`（默认波特率 `921600 bps`），支持 CRC 校验的 `0x16` 通道帧（地址 `0xC8`）与 `usb_f2` 地址 `0xEE`，输出 `crsf.channel.1..16` 与解码后的 `crsf.xbox.*` 原始信号。

`usb_f2`（ELRS Hybrid/Wide）通道位分配：
- `CH1`：左摇杆 X（7 bit）+ A/B/X（3 bit）。
- `CH2`：左摇杆 Y（7 bit）+ Y/LB/RB（3 bit）。
- `CH3`：右摇杆 X（6 bit）+ Back/Start 与双摇杆按压（4 bit）。
- `CH4`：右摇杆 Y（6 bit）+ D-pad 上/下/左/右（4 bit）。
- `CH5`：固定低电平，避免误触发 ELRS arm。
- `CH6` / `CH7`：LT / RT 扳机。

在默认映射中，CRSF 与手柄保持一致：`crsf.start` 触发 `system.start_event`，`crsf.back` 触发 `system.stop_event`，`crsf.xbox.right_y` 映射前进/后退，`crsf.xbox.left_x` 映射横移，`crsf.xbox.hat_x` 映射原地转向。未激活时驱动执行非阻塞探测，仅近期收到 CRC 有效帧才参与抢占。

添加新内置驱动时，继承 `InputDriverBase` 并调用 `register_input_driver_factory("<type>", factory)` 注册。`is_available()` 必须非阻塞，`is_ready()` 仅在收到完整安全快照后返回 `true`。

---

## 运行时调试启动

直接运行节点可以传入 `--DEBUG`（兼容 `--debug`），节点每秒打印各驱动诊断信息（含 CRSF 16 路归一化值）：

```bash
# 运行位置：主控板或开发机（无需 sudo）
ros2 run remote_controller remote_controller \
  --DEBUG \
  --config "$(ros2 pkg prefix remote_controller)/share/remote_controller/config/xbox_default.yaml"
```

通过 launch 启动调试必须传入 `DEBUG:=true`（`ros2 launch --debug` 仅调试 launch 框架本身）：

```bash
# 运行位置：主控板或开发机（无需 sudo）
ros2 launch remote_controller remote_controller.launch.py DEBUG:=true

# 仿真仅启用键盘输入
ros2 launch remote_controller remote_controller_keyboard.launch.py DEBUG:=true
```

---

## 有序停机与 IMU 接收诊断

### 统一命令行停机入口

手动或外部脚本停机时，必须调用安装后的统一停机脚本：

```bash
# 运行位置：主控板（无需 sudo）
bash "$(ros2 pkg prefix remote_controller)/share/remote_controller/scripts/stop_robot.sh"
```

> **警告**
> 严禁使用宽泛 `pkill` 误杀常驻服务（`bxi_hardware`、`bxi-imu`、`bxi-bms`、`bxi-audio`、`bxi-rl-manager`、`bxi-input-controller`），也严禁先停 IMU 再等待控制器超时。

`stop_robot.sh` 执行流程：
1. 优先调用 `/rl/runtime/set_active`（`SetBool` `data=false`，超时 `25 s`）优雅停机。
2. 若服务不可达或仍有残留，仅对按需 RL Worker（`bxi_example_py_elf3_demo` / `bxi_example_py_elf3_mjlab`）依次发送 `SIGINT → SIGTERM → SIGKILL`。
3. 进程全部退出返回 `0`；若仍有残留返回非零，支持幂等重复调用。

### 两个独立的 IMU 接收观察点

排查 IMU 超时或断流保护时，结合同一时间窗内的两处日志定因：

1. **控制器日志（`bxi_fast_io` / `bxi_example_py_elf3_demo`）**：
   - 每 `30 s` 输出 `IMU receive diagnostic` 汇总；触发锁存的错误行附带 `imu_receive_diag={...}`。
   - 关键字段：`last_entry_age_ms`（距最近一次回调入口耗时）、`last_valid_update_age_ms`（距最近一次有效更新耗时）、`max_entry_gap_ms`（最大入口间隔）、`last_header_age_ms`（本机墙钟减消息时间戳，受校时跳变影响，不可单独作为采样延迟结论）。
2. **独立接收诊断日志（`/var/log/bxi_log/imu/imu_*.log`）**：
   - `IMU independent receive window` 每 `30 s` 记录消息数、最大间隔与无效帧数。
   - `IMU independent receiver silent` 在首帧后静默达 `50 ms` 时告警（持续静默每 `5 s` 节流一次）。

排障判定顺序：
- 若独立接收连续但控制器无入口，先查控制器订阅与线程调度。
- 若两端同时断档，再结合 IMU 驱动日志排查串口与传输链路。无回调入口记录不直接等同于 DDS 丢包。

---

## 单元测试

```bash
# 运行位置：开发机或主控板（无需 sudo）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
python3 -m pytest -q src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test
```
