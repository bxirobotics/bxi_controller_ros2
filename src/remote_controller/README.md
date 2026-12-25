# remote_controller

`remote_controller` 提供手柄、CRSF 与键盘输入驱动，负责多设备仲裁、指令映射以及有序停机入口。

## 按键说明

1. 按键映射对照图：![手柄](./ps4_key_map.png "keymap")
2. `AXIS` 为线性轴，箭头方向为正，范围 `-32767..32767`；除扳机 L2/R2 外初值均为 `0`。
3. `BT` 为常规按键，按下为 `1`，松开为 `0`。
4. 方向键属于线性轴但仅有两个极值，图示两端分别对应最小值与最大值。
5. L2/R2 扳机初值为 `-32767`，按下线性增至最大值，并同步触发图示常规按键。

## 多设备自动选择

节点将每个 `sources.<设备名>` 视为候选输入，严格只激活一个。仲裁按 `priority` 从高到低进行；高优先级设备连续可用满 `promote_stable_ms` 后自动抢占低优先级设备。

```yaml
inputs:
  selection:
    scan_interval_ms: 100       # 驱动可用性扫描周期
    promote_stable_ms: 500      # 高优先级设备稳定多久才允许抢占

sources:
  gamepad:
    type: joystick
    device: /dev/input/by-id/usb-...-joystick
    priority: 50
    ready_timeout_ms: 1000
    loss_timeout_ms: 300
    cooldown_ms: 1000
    signals: { ... }

  keyboard:
    type: keyboard
    priority: 0
    signals: { ... }
```

切换顺序固定：先停旧驱动并清旧信号，再发一次零运动指令。随后启动新驱动并等待就绪，再恢复输入。切换期间抑制全部 edge 输出。切换后须先松开再按下 `start/stop` 等边沿键，防止误触发。设备连续不可用超 `loss_timeout_ms` 即断开，并在 `cooldown_ms` 内不参与选择。

- `signals.*.timeout_ms` 仅用于 UDP/TCP 持续流字段过期保护，不用于手柄或 CRSF 断连判断。
- `--driver <type>` 与 `--keyboard` 仅作调试过滤；正式部署不传该参数，由 YAML 优先级决定。

## 内置 CRSF 驱动与新驱动扩展

### 内置 `crsf` 驱动（`usb_f2` 协议）

`crsf` 支持标准 CRC 校验的 `0x16` 通道帧（地址 `0xC8`），也支持 `usb_f2` 地址 `0xEE`。驱动输出 `crsf.channel.1..16`（按 `172..1811` 归一化至 `[-1, 1]`）。同时按 `usb_f2` ELRS Hybrid/Wide 还原 `crsf.xbox.*` 原始信号。

最小配置如下（默认配置已内置）：

```yaml
sources:
  crsf:
    type: crsf
    device: /dev/ttyCRSF
    priority: 100
    ready_timeout_ms: 1000
    loss_timeout_ms: 300
    cooldown_ms: 1000
    baud_rate: 460800
    signals:
      crsf.left_x:        {from: crsf.xbox.left_x}
      crsf.left_y:        {from: crsf.xbox.left_y}
      crsf.right_x:       {from: crsf.xbox.right_x}
      crsf.right_y:       {from: crsf.xbox.right_y}
      crsf.trigger_left:  {from: crsf.xbox.trigger_left}
      crsf.trigger_right: {from: crsf.xbox.trigger_right}
      crsf.a:             {from: crsf.xbox.button.a}
      crsf.b:             {from: crsf.xbox.button.b}
      crsf.x:             {from: crsf.xbox.button.x}
      crsf.y:             {from: crsf.xbox.button.y}
      crsf.lb:            {from: crsf.xbox.button.lb}
      crsf.rb:            {from: crsf.xbox.button.rb}
      crsf.back:          {from: crsf.xbox.button.back}
      crsf.start:         {from: crsf.xbox.button.start}
      crsf.dpad_left:     {from: crsf.xbox.button.dpad_left}
      crsf.dpad_right:    {from: crsf.xbox.button.dpad_right}
```

`usb_f2` 通道位分配：
- `CH1`：左摇杆 X（7 bit）+ A/B/X（3 bit）
- `CH2`：左摇杆 Y（7 bit）+ Y/LB/RB（3 bit）
- `CH3`：右摇杆 X（6 bit）+ Back/Start 与双摇杆按压（4 bit）
- `CH4`：右摇杆 Y（6 bit）+ D-pad 上/下/左/右（4 bit）
- `CH5`：固定低电平，避免触发 ELRS arm
- `CH6` / `CH7`：LT / RT

按钮按位并行传输，组合键不再互斥。默认配置中 `Start` 映射 stop，`RStick` 映射 start。D-pad 左/右映射为 CRSF yaw 的 `+1/-1`。未激活时驱动执行非阻塞 probe，仅近期收到 CRC 有效帧才参与抢占。激活后断流超 `loss_timeout_ms` 立即断连。遇未编译 `type` 时节点记警告并跳过。无可用设备时保持安全停止。

### 添加内置驱动

新驱动继承 `InputDriverBase`（或实现 `InputDriver`），调用 `register_input_driver_factory("类型名", factory)` 注册。`InputDriverBase::set_signal()` 已处理与 mapper 的同步。`is_available()` 须非阻塞；`is_ready()` 仅在收到完整安全快照后返回 `true`。

## 运行时驱动调试

直接运行节点传入 `--DEBUG`（兼容 `--debug`）。节点每秒调用各驱动 `debug()` 输出诊断，含 CRSF 16 路归一化值：

```bash
ros2 run remote_controller remote_controller --DEBUG --config /path/to/xbox_default.yaml
```

launch 启动需传 `DEBUG:=true`（`ros2 launch --debug` 只调试 launch 系统，不传给驱动）：

```bash
ros2 launch remote_controller remote_controller.launch.py DEBUG:=true
```

## 有序停机与 IMU 接收诊断

### 统一停机入口

默认 `system.stop` 调用安装后的停机脚本：

```bash
bash "$(ros2 pkg prefix remote_controller)/share/remote_controller/scripts/stop_robot.sh"
```

脚本优先调用 `/rl/runtime/set_active`（`std_srvs/srv/SetBool`，`{data: false}`）有序停机。若服务不可达或存在残留，按 `SIGINT → SIGTERM → SIGKILL` 仅停止按需 RL Worker（`bxi_example_py_elf3_demo` / `bxi_example_py_elf3_mjlab`）。

**严禁误杀常驻的 `bxi_hardware`、`bxi-imu`、`bxi-bms`、`bxi-online-voice`、`bxi-rl-manager` 与 `bxi-input-controller` 服务。** 若 Worker 仍未退出，脚本返回非零，不伪报成功。脚本支持幂等重复执行。

外部 App/API 若自行执行 `pkill`，须改为调用此脚本。严禁先杀 IMU 再让控制器等待超时，也严禁关闭 IMU 保护来掩盖停机告警。

Python 控制器在 ROS context shutdown 时仅执行非阻塞取消。流程设 stopping 标记并唤醒控制与维护线程，再由析构流程 join。进入 stopping 或 context 关闭后，不再触发 IMU 故障切换，也不发新电机指令。正常运行断流仍按阈值锁存。

### 两个独立的 IMU 观察点

1. **控制器日志**：`IMU receive diagnostic` 每 30 秒汇总；触发锁存的错误行附带 `imu_receive_diag={...}`。计数为累计值，最大耗时为最近窗口值，最多保留 16 条异常。
   - `last_entry_age_ms`：距最近一次 IMU 回调入口耗时。
   - `last_valid_update_age_ms`：距最近一次有效更新耗时。
   - `active_callbacks`：活跃回调、耗时与阶段；`wait_input_lock` 表示已进回调正在等输入锁。
   - `max_entry_gap_ms` / `max_callback_ms` / `max_input_lock_wait_ms`：最大入口间隔、回调耗时与等锁耗时；无效帧与异常退出单列计数。
   - `last_header_age_ms`：本机墙钟减消息 header 时间，含传输与调度延迟。该值**不是设备采样年龄**，墙钟跳变时不可作定因依据。
2. **独立 C++ 接收日志**：外部 IMU fallback 后，`imu_publisher_guard` 自动启用 `receive_diagnostics:=true`。节点复用已有订阅，日志写入 `/var/log/bxi_log/imu/imu_*.log`。
   - `IMU independent receive window`：每 30 秒记起止时间、消息数、最大间隔和无效帧累计；计入全部 publisher，所有权检查仍按 GID 执行。
   - `IMU independent receiver silent`：收到首帧后静默达 50 ms 告警，100 ms 巡检，持续静默每 5 秒限一条。仅观测不改状态与驱动。
   - 支持的 RMW 输出 `rmw_source_to_receive_ms` 与 `rmw_receive_to_callback_ms`，不支持时为 `null`。数据来自独立订阅者，不代表 Python 端精确排队耗时。

排障时须对齐同一时间窗。若驱动 CSV 与独立接收均连续，但控制器无入口，优先查 Python 订阅与 executor。若控制器长时间停在 `wait_input_lock`，则锁定输入锁阻塞。若两端同断档，再结合驱动 CSV 查发布与传输。**无入口记录不直接等同于 DDS 丢包。** 诊断仅观测，不改校验、阈值与保护增益，且禁止逐帧写日志。

## 单元测试

离线单测不启动硬件也不发控指令。先 source ROS 2 与 `bxi_ros2_pkg`，再运行：

```bash
python3 -m pytest -q src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test
```
