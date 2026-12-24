# bxi_rl_controller_ros2_example

[English](./README.en.md)

本仓库提供 BXI 人形机器人 ELF3 的强化学习运控框架与零 GIL 实时引擎。仓库还包含策略与 Mod 示例、遥控器节点和深度相机节点。

全栈文档位于 `bxi_rc_ros2`：
- 运控生命周期与 Mod 开发：`bxi_rc_ros2/docs/05-motion-control-and-mods.md`
- 仿真环境与 URDF 说明：`bxi_rc_ros2/docs/09-simulation-and-urdf.md`
- GitHub Wiki：<https://github.com/bxirobotics/bxi_rl_controller_ros2_example/wiki>

## 快速编译与运行

系统要求：`Ubuntu 22.04`、ROS 2 `Humble`；运行 MuJoCo 仿真需安装 `libglfw3-dev`。

### 1. 加载底层包并编译

先加载 ROS 2 与 `/opt/bxi/bxi_ros2_pkg`，再在仓库根目录编译。ARM64/RK3588 构建会自动校验并转换缺失的 RKNN 模型：

```bash
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
./build.sh
source ./install/setup.bash
```

### 2. 在 MuJoCo 仿真中运行

仿真话题使用 `simulation/` 前缀，启动时自带虚拟悬挂，并提供全局里程计话题 `odm`。启动后在仿真界面释放悬挂即可行走：

```bash
# 启动 MuJoCo 仿真与 ELF3 运控
ros2 launch bxi_example_py_elf3 example_launch_demo.py

# 启动键盘遥控器
ros2 launch remote_controller remote_controller_keyboard.launch.py
```

### 3. 在真实硬件上运行或本地安装

> 带 `hw` 后缀的 launch 面向真机硬件（话题前缀 `hardware/`）。所有改动须先通过仿真验证并备好急停按钮。

真机二次开发支持增量编译，并原子安装至 `/opt/bxi/bxi_rl_controller_ros2_example`。命令将 `.version` 设为 `local-dev`，再同步 systemd unit。脚本会重启 `bxi-rl-controller` 与 `ros_elf_launch`。后续 OTA 升级可随时覆盖本地安装：

```bash
./build.sh --install
# 可选参数：--no-restart / --version <tag> / --target <dir>
```

真机常驻模式下，`bxi-hardware.service` 独立运行，运控经 `/rl/runtime/set_active` 启停。手工启动运控（`example_launch_demo_hw.py` 指向 `example_demo_hw.launch.py`）：

```bash
ros2 launch bxi_example_py_elf3 example_demo_hw.launch.py \
  imu_runtime_timeout_sec:=1.0
```

`example_demo_hw.launch.py` 仅接受 `imu_runtime_timeout_sec`（默认 `1.0` 秒）。头电机参数属于底层 `bxi_hardware_launch.py`。参数包含 `robot_config_file`（默认 `/opt/bxi/robot_config.yaml`）与 `enable_head`（`auto`/`true`/`false`）：

```bash
ros2 launch bxi_hardware bxi_hardware_launch.py \
  robot_config_file:=/opt/bxi/robot_config.yaml \
  enable_head:=auto
```

## 核心架构与包结构

### 仓内包（`src/`，6 个 ROS 2 包）

| 包名 | 说明 |
| :--- | :--- |
| `bxi_rl_framework` | 通用运控框架与常驻生命周期管理器（`bxi_rl_manager`），按 `/rl/runtime/set_active` 启停 Worker，读取 `/var/lib/bxi/rl_controller.conf` |
| `bxi_fast_io` | C++ 零 GIL 传感器接收与实时调度引擎（Python 绑定模块 `bxi_rt_native`） |
| `bxi_example_py_elf3` | ELF3 控制策略、状态机配置（`config/elf3_state_machine.yaml`）、内置 Mod 与工厂测试 Mod |
| `remote_controller` | 手柄、CRSF 与键盘遥控器节点 |
| `bxi_depth_camera` | 独立 C++ 深度相机节点（支持 Intel RealSense 与 Orbbec Gemini 335） |
| `remote_py_test` | Python 遥控与动作测试工具包 |

### 底层依赖包（`bxi_ros2_pkg`，7 个 ROS 2 包）

底层驱动与仿真包位于 [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg)，安装于 `/opt/bxi/bxi_ros2_pkg`。包集合包含 7 个包：`communication`、`bxi_hardware`、`bxi_hardware_head`、`hardware_canfd`、`bxi_imu`、`bxi_bms` 与 `mujoco`。

ROS 2 仿真结构：![ROS2 structure simulation](docs/ROS2_structure_simulation.png)

ROS 2 硬件结构：![ROS2 structure hardware](docs/ROS2_structure_hardware.png)

### 机器人描述文件（URDF）

`resources/` 提供 8 组 ELF3 模型描述：

| 目录 | 自由度与构型 | URDF 文件 |
| :--- | :--- | :--- |
| `elf3_dof29` | 29 DoF 基础版 | `urdf/elf3.urdf` |
| `elf3_dof29_hand` | 29 DoF 带手掌 | `urdf/elf3.urdf` |
| `elf3_dof31_head1` | 31 DoF（2 DoF Head1 头部） | `urdf/elf3_dof31_head1.urdf` |
| `elf3_dof31_head1_gripper` | 31 DoF Head1 + 双腕夹爪（含 MuJoCo XML） | `urdf/elf3_dof31_head1_gripper.urdf` |
| `elf3_dof31_head1_modelhand` | 31 DoF Head1 + 模型手 | `urdf/elf3_dof31_head1_modelhand.urdf` |
| `elf3_dof31_head2` | 31 DoF（2 DoF Head2 头部） | `urdf/elf3_dof31_head2.urdf` |
| `elf3_dof31_head2_gripper` | 31 DoF Head2 + 双腕夹爪 | `urdf/elf3_dof31_head2_gripper.urdf` |
| `elf3_dof31_head2_modelhand` | 31 DoF Head2 + 模型手 | `urdf/elf3_dof31_head2_modelhand.urdf` |

外部 USD/XML 参考：[unofficial models](https://github.com/MelodyAI/TienKung-Lab-bxi/tree/main/legged_lab/assets/elf3_lite)。

## 关键配置与部署

### 设备别名与 udev 规则

遥控器读取 `/dev/input/jsBattleDragon`，IMU 映射为 `/dev/ttyIMU`，电池映射为 `/dev/ttyBAT`。在仓库根目录运行安装脚本（自动备份旧 `bxi-dev.rules` 并启用开机扫描）：

```bash
bash ./script/deploy_device_links.sh
```

本地调试未装 udev 时，可将 `src/remote_controller/config/xbox_default.yaml` 的 `sources.gamepad.device` 临时改为 `/dev/input/js0`。

### 常驻服务与模式切换

主控板通过 `bxi-rl-controller.service` 与 `ros_elf_launch.service` 托管运控与遥控器。两个服务加载 `/etc/bxi/dds.env`（默认 Domain 0，锁 `eth0`，严禁设置 `ROS_DOMAIN_ID`）与 `/etc/bxi/rt_pinning.env`。部署命令：

```bash
bash ./script/deploy_autostart.sh
```

在主控板切换 `bxi-rl-controller.service` 目标 launch（写入 `/var/lib/bxi/rl_controller.conf`）：

```bash
# 切至工厂模式（example_factory_hw.launch.py，加载 factory_mods 悬挂测试与执行评测）
bash ./script/switch_test_pro.sh

# 切回正式用户模式（example_demo_hw.launch.py）
bash ./script/switch_usr_pro.sh
```

更多脚本说明见 [`script/README.md`](script/README.md)。

### RK3588 主控板核亲和性

配合 `/etc/bxi/rt_pinning.env` 与 `elf3_state_machine.yaml`：
- `CPU 4`（A76）：RL 控制与推理 `bxi-control`（`SCHED_FIFO 90`）
- `CPU 5`（A76）：C++ 零 GIL 传感器接收 `bxi-fast-io`（`BXI_FAST_IO_CPU=5`）
- `CPU 3`（A55）：IMU 专核（`irq/103` `FIFO 85` + `bxi-imu-reader` `FIFO 80`）
- `CPU 2`（A55）：PCIe CAN-FD 接收轮询（`BXI_PCI_RX_CPU=2`）
- `CPU 7`（A76）：1 kHz 硬件主循环（`BXI_HW_CONTROL_CPU=7`，`FIFO 85`）
- `CPU 0, 1, 6`：杂活池（Python 后台线程 `BXI_EXAMPLE_BG_CPU=6`、网关、语音、诊断）

## 深入边界与发版/OTA

### 上电顺序与控制权锁

启动时电机默认失能。控制器生成唯一 `owner_id`，透传给 `/hardware/robot_reset` 与 `ActuatorCmds`：

1. `reset_step=1`：使能位置控制（`pos`/`kp`/`kd`），关节回零保持。
2. `reset_step=2`：使能全参数控制（`pos`/`vel`/`tor`/`kp`/`kd`），进入正常闭环。
3. 退出时发送 `reset_step=0` 下电释锁。遇 `ERROR_LOCKED_BY_OTHER` 立即退出，严禁强抢控制权。

### 通信看门狗与硬件保护

1. **指令看门狗**：指令中断超 **50 ms** 告警；连续中断超 **1000 ms** 触发下电失能，须重新初始化。
2. **错误计数器**：硬件错误计数达到 **`1000`** 时电机退出使能。速度超限 **`+21`**，力矩超限 **`+29`**，正常电机帧 **`-1`**（下限 `0`）。
3. **位置保护**：位置超限时禁止向超限方向继续运动，不累加错误计数。

有序停机与 IMU 接收诊断见 [`src/remote_controller/README.md`](src/remote_controller/README.md#有序停机与-imu-接收诊断)。

### 控制时序与 CPU 统计

默认参数位于 `src/bxi_example_py_elf3/config/elf3_state_machine.yaml`：
- 唤醒延迟超出 `deadline_tolerance_sec`（`0.001` s）时计入 INFO 汇总，不刷告警；周期完成超时输出节流告警。
- 维护线程以 `maintenance_hz`（`5.0` Hz）读取 `/proc/stat`。线程每 `statistics_interval_sec`（默认 **`15.0`** 秒）输出一次统计。指标为归一化至 `0–100%` 的整机 CPU 最低、最高与平均占用率。

### RKNN 部署与 OTA 2.0 发布

- **RK3588 / RKNN**：ARM64 发布包内置非量化 RKNN 模型与 `.rknn.build.json` 契约。包内附带 RKNN Lite 2.3.2 wheel 与 `librknnrt.so`，并保留原始 ONNX 供回退。解压至 `/opt/bxi/` 后运行：

```bash
sudo -H /opt/bxi/bxi_rl_controller_ros2_example/deploy_environment.sh
/opt/bxi/bxi_rl_controller_ros2_example/deploy_environment.sh --check
```

  本地核查模型转换可执行 `python3 tools/build_rknn_release.py --check`。
- **OTA 2.0 零拷贝发布**：`.github/workflows/auto_release.yml` 运行在 `[self-hosted, linux, x64, local-ota]` Runner。工作流构建并自检 x86_64 与 ARM64（含 RKNN）产物。随后调用 `/usr/local/bin/bxi-local-ota-ingest.sh` 签名入库至 `/OTA2/`。

## 验证与安全警告

### 单元测试

```bash
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
colcon test --packages-select bxi_fast_io
python3 -m pytest src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test
```

### 安全警告

大型人形机器人存在高能量运动风险。所有新策略与改动须先通过 MuJoCo 仿真验证，再上真机测试。发生异常时立即按下急停按钮。
