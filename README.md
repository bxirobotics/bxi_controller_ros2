# bxi_controller_ros2

[English](./README.en.md)

本仓库提供 BXI ELF3 人形机器人的强化学习（RL）运控框架与零全局解释器锁（零 GIL）C++ 实时控制引擎。仓库运行在主控板（RK3588）或仿真开发机（Ubuntu 22.04）上。系统通过 ROS 2 默认 Domain 0（`/etc/bxi/dds.env` 绑定 `eth0`）与底层硬件节点、遥控器及深度相机通信。

全栈参考文档位于 `bxi_rc_ros2`：
- 运控生命周期与扩展模块（Mod）开发：`bxi_rc_ros2/docs/05-motion-control-and-mods.md`
- 仿真环境与机器人描述文件（URDF）说明：`bxi_rc_ros2/docs/09-simulation-and-urdf.md`
- GitHub Wiki：<https://github.com/bxirobotics/bxi_controller_ros2/wiki>

---

## 核心架构与数据流

### 1. 常驻管理与按需上电时序

主控板开机后常驻运行 `bxi-rl-manager.service`（进程 `bxi_rl_manager`）与底层硬件服务。收到 App 或手柄启动请求后，管理器拉起运控子进程（Worker），并发执行硬件上电与模型加载。

```mermaid
sequenceDiagram
    participant Caller as App 或手柄
    participant Mgr as bxi-rl-manager 常驻待机
    participant Worker as RL Worker
    participant HW as bxi-hardware 1 kHz 常驻

    Caller->>Mgr: 调用 /rl/runtime/set_active data=true
    Mgr->>Worker: 按配置或 /run/bxi/rl_override.json 拉起进程
    par 并发分支 A：硬件上电抢锁
        Worker->>HW: 等待首帧 IMU 后调用 /hardware/robot_reset step=1 owner_id 租约 15000 ms
        HW-->>Worker: 返回成功，一步进入全参数闭环控制
    and 并发分支 B：模型加载
        Worker->>Worker: 加载 Mod 状态机与 ONNX/RKNN 策略模型
    end
    Worker->>HW: 发布首帧 /hardware/actuators_cmds
    Worker->>Mgr: 发布 /rl/runtime/worker_ready worker_id:owner_id
    Mgr-->>Caller: 返回成功并更新 /rl/runtime/status
```

### 2. 零 GIL 实时控制数据流

`bxi_fast_io`（Python 扩展模块名为 `bxi_rt_native`）用 C++ 线程接管高频传感器收发与策略调度，避开 Python 全局解释器锁（GIL）抖动。常规步态周期为 `50 Hz`，产线悬挂测试周期为 `200 Hz`。

```mermaid
flowchart LR
    IMU["/hardware/imu_data (IMU 200~500 Hz)"] --> FIO
    JS["/hardware/actuator_states (关节反馈 1 kHz)"] --> FIO
    MC["/motion_commands (遥控与速度指令)"] --> FIO

    subgraph FastIO["bxi_fast_io (bxi_rt_native)"]
        FIO["C++ FastIoBridge 接收线程 (CPU 5, BXI_FAST_IO_CPU=5)"]
        ENG["C++ RtControlEngine 实时循环 (CPU 4, SCHED_FIFO 90, 50/200 Hz)"]
        FIO -->|"无锁三缓冲快照"| ENG
    end

    ENG -->|"/hardware/actuators_cmds (带 owner_id)"| HW["bxi_hardware 1 kHz 主循环 (CPU 7, SCHED_FIFO 85)"]
```

### 3. 开发调试与正式安装流向

`./build.sh` 支持仅编译、一次性真机试跑（`--once`）与正式原子安装（`--install`）。

```mermaid
flowchart TD
    SRC["源码修改 (开发目录)"] --> BUILD["执行 ./build.sh"]
    BUILD -->|"默认 (无安装参数)"| LOCAL["输出到当前 ./install (不改动 /opt/bxi)"]
    BUILD -->|"--once (可配 --no-build/--factory/--launch/--package)"| OVR["写入 /run/bxi/rl_override.json"]
    OVR -->|"下一次 App 或手柄 Start 上电"| TEST["Worker 从当前 ./install 启动"]
    TEST -->|"停机、重启或执行 ./build.sh --clear"| RECOVER["自动恢复 /opt/bxi/bxi_controller_ros2 正式版"]
    BUILD -->|"--install (需先停机且无 OTA 锁)"| STAGE["原子替换 /opt/bxi/bxi_controller_ros2 并写入 .version"]
    STAGE --> SVC["同步 systemd unit 并重启 bxi-rl-manager 与 bxi-input-controller"]
```

---

## 包清单与模型描述

### 仓内包（`src/`，6 个 ROS 2 包）

| 包名 | 运行位置 | 职责说明 |
| :--- | :--- | :--- |
| `bxi_rl_framework` | 主控板 / 开发机 | 通用运控框架与常驻管理器 `bxi_rl_manager`，读 `/var/lib/bxi/bxi_rl_manager.conf` |
| `bxi_fast_io` | 主控板 / 开发机 | C++ 零 GIL 传感器桥接与实时调度引擎（Python 模块 `bxi_rt_native`） |
| `bxi_example_py_elf3` | 主控板 / 开发机 | ELF3 策略、状态机配置、内置 Mod 与产线工厂 Mod |
| `remote_controller` | 主控板 / 开发机 | 手柄、CRSF（921600 bps）与键盘多源输入仲裁节点 |
| `bxi_depth_camera` | 主控板 / 算力板 | 独立 C++ 深度相机节点（RealSense 与 Orbbec Gemini 335，默认 `30 Hz`） |
| `remote_py_test` | 开发机 / 主控板 | Python 遥控测试工具包（含 `COLCON_IGNORE`，由 `tools/remote_motion_test.py` 直接调用） |

### 内置 Mod 与工厂 Mod（`src/bxi_example_py_elf3/`）

- **内置 Mod（`mods/`，正式模式默认加载）**：
  - `com.bxi.basic_actions`：走路、零力矩、IMU 失联保护、初始姿态、零位、跳舞、起身、中速/高速奔跑、鼓掌、挥手、躺下。
  - `com.bxi.forward_flip`：前空翻（公开）。
  - `com.bxi.back_flip`：后空翻（`visibility: protected`）。
- **工厂 Mod（`factory_mods/`，工厂模式自动加载）**：
  - `com.bxi.suspended_tests`：自动前后行走与 `200 Hz` 悬挂关节行程、扫频振动、跑动及顺序测试。
  - `com.bxi.execution_suite`：CXK、SONIC 06、SONIC 11 动作跟踪评测与后台报告生成。

### 底层依赖包（`/opt/bxi/bxi_ros2_pkg`，8 个 ROS 2 包）

底层驱动与仿真包来自 [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg)，包含 `communication`、`bxi_hardware`、`bxi_hardware_head`、`hardware_canfd`、`bxi_imu`、`bxi_bms`、`bxi_audio` 与 `mujoco`。

ROS 2 仿真拓扑：![ROS2 structure simulation](docs/ROS2_structure_simulation.png)

ROS 2 硬件拓扑：![ROS2 structure hardware](docs/ROS2_structure_hardware.png)

### 机器人描述文件（`resources/`，8 组 URDF）

| 目录 | 自由度与构型 | URDF 文件 |
| :--- | :--- | :--- |
| `elf3_dof29` | 29 DoF 基础版 | `urdf/elf3.urdf` |
| `elf3_dof29_hand` | 29 DoF 带手掌 | `urdf/elf3.urdf` |
| `elf3_dof31_head1` | 31 DoF（Head1 头部） | `urdf/elf3_dof31_head1.urdf` |
| [`elf3_dof31_head1_gripper`](resources/elf3_dof31_head1_gripper/README.md) | 31 DoF Head1 + 双腕夹爪 | `urdf/elf3_dof31_head1_gripper.urdf` |
| `elf3_dof31_head1_modelhand` | 31 DoF Head1 + 模型手 | `urdf/elf3_dof31_head1_modelhand.urdf` |
| `elf3_dof31_head2` | 31 DoF（Head2 头部） | `urdf/elf3_dof31_head2.urdf` |
| [`elf3_dof31_head2_gripper`](resources/elf3_dof31_head2_gripper/README.md) | 31 DoF Head2 + 双腕夹爪 | `urdf/elf3_dof31_head2_gripper.urdf` |
| `elf3_dof31_head2_modelhand` | 31 DoF Head2 + 模型手 | `urdf/elf3_dof31_head2_modelhand.urdf` |

外部 USD/XML 参考模型：[unofficial models](https://github.com/MelodyAI/TienKung-Lab-bxi/tree/main/legged_lab/assets/elf3_lite)。

---

## 快速编译与仿真

系统要求：`Ubuntu 22.04`、ROS 2 `Humble`；运行 MuJoCo 仿真必须安装 `libglfw3-dev`。

### 1. 增量编译（开发机或主控板，无需 sudo）

1. 加载 ROS 2 与底层驱动环境。
2. 在仓库根目录执行 `./build.sh`。
3. 加载当前工作空间产物。

```bash
# 运行位置：开发机或主控板（无需 sudo）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
./build.sh
source ./install/setup.bash
```

在 RK3588（ARM64）上执行 `./build.sh` 时，脚本自动检查并生成缺失的 RKNN 模型文件。

### 2. 运行 MuJoCo 仿真（开发机，无需 sudo）

仿真话题使用 `simulation/` 前缀，与实机对齐同一套首帧 IMU 检查与 `reset_step=1` 一步全控流程，额外提供 `simulation/odom` 里程计话题。

1. 在终端 1 启动仿真器与运控节点（`demo` 就绪后自动通过 `step=1, release=true` 释放虚拟悬挂并切入 `normal`）。
2. 在终端 2 启动键盘遥控器并控制行走。

```bash
# 运行位置：开发机（终端 1，无需 sudo）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source ./install/setup.bash
ros2 launch bxi_example_py_elf3 example_launch_demo.py

# 运行位置：开发机（终端 2，无需 sudo）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source ./install/setup.bash
ros2 launch remote_controller remote_controller_keyboard.launch.py
```

---

## 真机调试、安装与服务部署

> **警告**
> 大型人形机器人具备高能量运动风险。所有策略与代码改动必须先在 MuJoCo 仿真中验证通过，再上实机。实机测试前必须备好急停按钮，确保周围无无关人员。

### 1. 一次性真机试跑（主控板，脚本按需提权）

使用 `--once` 在不改动 `/opt/bxi/bxi_controller_ros2` 的前提下，仅对下一次上电运行当前 `./install`。

```bash
# 运行位置：主控板（写入 /run/bxi/rl_override.json 时脚本自动调用 sudo）
./build.sh --once

# 跳过编译并指定自定义 launch
./build.sh --once --no-build --package bxi_example_py_elf3 --launch example_demo_hw.launch.py

# 提前取消待生效的临时试跑
./build.sh --clear
```

> **注意**
> `--once` 仅替换按需启动的 Worker。常驻的 `bxi_rl_manager` 与 `remote_controller` 仍使用 `/opt/bxi` 版本；修改这两个服务时必须执行 `--install`。

### 2. 原子安装到系统目录（主控板，脚本自动调用 sudo）

> **警告**
> `./build.sh --install` 会原子覆盖 `/opt/bxi/bxi_controller_ros2` 并重启常驻运控与输入服务。执行前必须通过手柄 Back 键或 App 停止运行中的运控。

```bash
# 运行位置：主控板（脚本自动调用 sudo）
./build.sh --install

# 可选参数：跳过服务重启 / 指定版本标识 / 指定安装目录
./build.sh --install --no-restart --version local-dev --target /opt/bxi/bxi_controller_ros2
```

### 3. 手动启动真机运控与硬件（主控板，无需 sudo）

常驻模式下，建议统一由 `bxi-rl-manager.service` 托管运控。仅在人工排障时手动启动（`example_launch_demo_hw.py` 指向 `example_demo_hw.launch.py`）：

```bash
# 运行位置：主控板（手动排障，无需 sudo）
ros2 launch bxi_example_py_elf3 example_demo_hw.launch.py \
  imu_runtime_timeout_sec:=1.0
```

`example_demo_hw.launch.py` 仅接受 `imu_runtime_timeout_sec`（默认 `1.0 s`）。头部配置参数属于 `bxi_hardware_launch.py`：

```bash
# 运行位置：主控板（底层硬件手动排障，无需 sudo）
ros2 launch bxi_hardware bxi_hardware_launch.py \
  robot_config_file:=/opt/bxi/robot_config.yaml \
  enable_head:=auto
```

### 4. 设备规则与常驻服务部署（主控板）

系统统一加载 `/etc/bxi/dds.env`（默认 Domain 0，锁 `eth0`、隔离 `wlan0`），不得设置 `ROS_DOMAIN_ID`。

```bash
# 运行位置：主控板（脚本内部调用 sudo）
bash ./script/deploy_device_links.sh
bash ./script/deploy_autostart.sh
```

更多脚本说明见 [`script/README.md`](script/README.md)。

---

## 实时绑核、保护机制与运维

### RK3588 主控板核亲和性

配合 `/etc/bxi/rt_pinning.env` 与 `src/bxi_example_py_elf3/config/elf3_state_machine.yaml`：
- `CPU 4`（A76）：RL 推理与主控循环 `bxi-control`（`BXI_RL_CONTROL_CPU=4`，`SCHED_FIFO 90`）。
- `CPU 5`（A76）：C++ 零 GIL 传感器接收 `bxi-fast-io`（`BXI_FAST_IO_CPU=5`）。
- `CPU 7`（A76）：`1 kHz` 硬件主循环（`BXI_HW_CONTROL_CPU=7`，`SCHED_FIFO 85`）。
- `CPU 3`（A55）：IMU 专核（`irq/103` `SCHED_FIFO 85` + `bxi-imu-reader` `SCHED_FIFO 80`）。
- `CPU 2`（A55）：PCIe CAN-FD 接收轮询（`BXI_PCI_RX_CPU=2`）。
- `CPU 0, 1, 6`：非实时池（Python 后台线程 `BXI_EXAMPLE_BG_CPU=6`、网关、语音、诊断）。

### 上电控制权与看门狗保护

- **控制权锁**：Worker 生成唯一 `owner_id`，透传至 `/hardware/robot_reset` 与 `ActuatorCmds`。遇 `ERROR_LOCKED_BY_OTHER` 时立即退出，不得强抢控制权。退出时发送 `step=0` 下电释锁。
- **指令看门狗**：指令中断超 `50 ms` 输出告警；连续中断超 `1000 ms` 触发硬件下电失能，必须重新初始化。
- **错误计数器**：硬件错误计数超过 `100000`（`ERROR_CNT_MAX`）时电机失能。超速 `+21`，超力矩 `+29`，正常帧 `-1`（下限 `0`）。
- **位置限位**：超限时禁止继续向超限方向运动，不累加错误计数。

### 控制时序与 CPU 统计

默认参数位于 `src/bxi_example_py_elf3/config/elf3_state_machine.yaml`：
- 主控周期 `period_sec: 0.02 s`（`50 Hz`），计算预算 `compute_budget_sec: 0.005 s`（`5 ms`）。
- 唤醒延迟超过 `deadline_tolerance_sec`（`0.001 s`）计入 INFO 汇总；周期完成超时每 `5.0 s` 节流输出告警。
- 维护线程以 `maintenance_hz`（`5.0 Hz`）采样 `/proc/stat`，每 `statistics_interval_sec`（`60.0 s`）输出归一化 `0–100%` 整机 CPU 统计。

### RKNN 运行环境部署（主控板）

ARM64 发布包内置 RKNN 模型、`.rknn.build.json` 契约、RKNN Lite 2.3.2 与 `librknnrt.so`，并保留 ONNX 供回退。

```bash
# 运行位置：主控板（安装需 sudo，校验无需 sudo）
sudo -H /opt/bxi/bxi_controller_ros2/deploy_environment.sh
/opt/bxi/bxi_controller_ros2/deploy_environment.sh --check
```

开发机离线核查模型契约可以运行 `python3 tools/build_rknn_release.py --check`。

### 单元测试（开发机或主控板，无需 sudo）

```bash
# 运行位置：开发机或主控板（无需 sudo）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
colcon test --packages-select bxi_fast_io
python3 -m pytest src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test
```

---

## 子目录文档索引

- 部署与常驻服务脚本：[`script/README.md`](script/README.md)
- 深度相机节点：[`src/bxi_depth_camera/README.md`](src/bxi_depth_camera/README.md)
- 遥控输入与有序停机：[`src/remote_controller/README.md`](src/remote_controller/README.md)
- Head1 / Head2 双腕夹爪模型：[`resources/elf3_dof31_head1_gripper/README.md`](resources/elf3_dof31_head1_gripper/README.md)、[`resources/elf3_dof31_head2_gripper/README.md`](resources/elf3_dof31_head2_gripper/README.md)
- MuJoCo 万能测试地形：[`src/bxi_example_py_elf3/data/mujoco_simulation/terrains/universal_test/README.md`](src/bxi_example_py_elf3/data/mujoco_simulation/terrains/universal_test/README.md)
- 产线工厂 Mod：[`com.bxi.suspended_tests`](src/bxi_example_py_elf3/factory_mods/com.bxi.suspended_tests/README.zh-CN.md)、[`com.bxi.execution_suite`](src/bxi_example_py_elf3/factory_mods/com.bxi.execution_suite/README.zh-CN.md)
- 发布裁剪、基准与实机性能采集：[`tools/README.md`](tools/README.md)、[`tools/benchmark/README.md`](tools/benchmark/README.md)、[`tools/diagnostics/elf3_perf/README.md`](tools/diagnostics/elf3_perf/README.md)
