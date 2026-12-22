# bxi_rl_controller_ros2_example

[English](./README.en.md)

## 项目概览

本仓库提供 BXI 机器人控制器开发示例框架，包含：

* 基于强化学习控制策略的示例控制程序；
* 基于 ROS2 的 Mujoco 仿真环境；
* 基于 ROS2 的 BXI 硬件环境；
* 读取手柄或键盘输入的 ROS2 遥控器节点。

## 包结构

ROS2 环境和 Mujoco 的二进制 ROS2 包位于 [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg)。

在二进制 ROS2 包 `bxi_ros2_pkg/` 目录中：

1. `communication`：机器人通信包，包含自定义通信消息格式。
2. `description`：机器人描述文件，包括 URDF、XML 和 mesh 文件。
3. `mujoco`：基于 ROS2 的 Mujoco 仿真器。控制程序建议先在 Mujoco 中验证，再部署到机器人硬件。
4. `hardware`：机器人硬件包。该节点发布机器人所有传感器数据，并接收控制命令。
5. `hardware_arm`：机器人上半身版本的硬件控制包。该节点发布机器人上半身手臂信息，并接收控制命令。

[`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg) 是仿真和硬件共用的统一框架：

ROS2 仿真结构：![ROS2 structure simulation](docs/ROS2_structure_simulation.png)

ROS2 硬件结构：![ROS2 structure hardware](docs/ROS2_structure_hardware.png)

`src/` 目录包含：

1. `src/bxi_example_py_elf3`：Elf3 学习控制策略示例。
2. `remote_controller`：读取手柄或键盘输入并发布控制命令，可用于机器人硬件和仿真环境。

## 描述文件（URDF）

1. `elf3_dof29`：Elf3，29 自由度。
2. `elf3_dof31`：Elf3，31 自由度（头部 2 自由度）。

USD 或 XML 格式请参考：[unofficial models](https://github.com/MelodyAI/TienKung-Lab-bxi/tree/main/legged_lab/assets/elf3_lite)。

## 使用说明

### 中文扩展文档 / Wiki

新增遥控器/输入控制器、添加机器人业务状态、配置状态转移、过渡行为、`on_bind(ctx)` 状态订阅和 `get_cmd_vel(ctx)` 速度处理，请参考项目 Wiki：

* GitHub Wiki：<https://github.com/bxirobotics/bxi_rl_controller_ros2_example/wiki>

### 硬件和仿真环境切换

1. `hw` 是 `hardware` 的缩写，所有带 `hw` 后缀的 `launch` 文件都会启动真实硬件，请谨慎使用。
2. 仿真环境和机器人硬件共用同一套控制程序。只需要使用不同的 launch 文件即可在仿真和硬件之间切换。仿真代码的话题带有 `simulation/` 前缀，硬件话题带有 `hardware/` 前缀。详情请参考 `src/bxi_example_py_elf3` 中的话题参数配置。
3. 仿真环境中的机器人启动时带有虚拟悬挂，启动后需要释放悬挂。机器人硬件运行时会忽略悬挂相关信号。
4. 仿真环境中存在全局里程计话题 `odm`，硬件环境中没有该话题。

### 系统环境配置

1. 使用 `Ubuntu 22.04` 和 ROS2 `humble`。`mujoco` 需要安装 `libglfw3-dev`。
2. 遥控器默认使用设备路径 `/dev/input/jsBattleDragon`。个人开发者或本地调试环境需要先配置 udev 规则，才能稳定生成该设备别名。
3. 安装 Battle Dragon 手柄链接脚本并添加执行权限：

```bash
sudo install -m 0755 ./script/bxi-battle-dragon-link /usr/local/bin/bxi-battle-dragon-link
sudo install -m 0755 ./script/bxi-imu-link /usr/local/bin/bxi-imu-link
sudo install -m 0644 ./script/bxi-imu-link.service /etc/systemd/system/
```

4. 安装 IMU、BAT 和遥控器三份 udev 规则，并重新加载。若已安装旧版 `/etc/udev/rules.d/bxi-dev.rules`，请先备份并移出该目录，避免与新规则同时生效：

```bash
sudo install -m 0644 ./script/udev/70-bxi-*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --action=add
sudo udevadm trigger --subsystem-match=input --action=add
sudo udevadm settle --timeout=20
sudo systemctl daemon-reload
sudo systemctl enable bxi-imu-link.service
sudo systemctl restart bxi-imu-link.service
```

IMU 按 USB VID/PID 匹配，不区分架构或物理 USB 口，统一映射为 `/dev/ttyIMU`。开机服务扫描已有设备，udev 在插拔或 change 事件时更新映射；已有有效映射会保留。BAT 继续使用原有架构和端口限制。也可运行 `bash script/deploy_device_links.sh` 一次安装上述文件并启用 IMU 开机扫描。

重新插拔 Battle Dragon 手柄后，应能看到 `/dev/input/jsBattleDragon`。如果只是本地调试，也可以临时将 `src/remote_controller/config/xbox_default.yaml` 中的 `sources.gamepad.device` 改成当前系统对应的 `/dev/input/js0`。

5. 如需配置常驻运控管理器（`bxi-rl-controller.service`）与遥控器（`ros_elf_launch.service`）开机自启动，可运行 `bash ./script/deploy_autostart.sh`（OTA 升级时由 `scripts/postinstall.sh` 自动同步两个 unit 并经 `scripts/healthcheck.sh` 校验一致性）。两者统一加载 `/etc/bxi/dds.env`（默认 Domain 0，严禁硬编码 `ROS_DOMAIN_ID`）与 `/etc/bxi/rt_pinning.env`。

部署相关文件的用途见 [`script/README.md`](script/README.md)。

### OTA 2.0 自动发布

`.github/workflows/auto_release.yml` 完成 x86_64 与 ARM64（含 RKNN）编译、打包与自检后，统一创建 Draft GitHub Release 并调用 `bxirobotics/bxi_rc_web` 的 `reusable-ota-sign-ingest.yml` 离线 Ed25519 签名、上传 `.sig.json` 并原子转正发布，再由 `bxi_rc_web` GitHub App Webhook 自动同步入库至 `/OTA2/`（已移除旧下载站 SSH/SCP 上传与 `.github/scripts/prune-downloads.sh`）。

> 近期架构收口说明：已移除 3 个零引用空兼容 shim（`bxi_example_py_elf3/imu_diagnostics.py`、`bxi_example_py_elf3/imu_freshness.py`、`bxi_rl_framework/runtime/control_scheduler.py`）以及 `crsf_input_driver` 旧配置键 `baudrate` 兼容（统一使用 `baud_rate`）。

### RK3588 / RKNN 发布包

ARM64 CI 默认生成包含 RKNN 的 `*_arm64.tar.gz` 和 SHA256 校验文件。
该 ARM64 包用于 **RK3588、Ubuntu 22.04、ROS 2 Humble、Python 3.10**，包含同一提交的
ARM64 编译产物、全部内置策略的非量化 RKNN 模型及 `.rknn.build.json` 契约、
RKNN Lite 2.3.2 wheel 和 `librknnrt.so`。原始 ONNX 保留用于回退和轨迹输出。

包解压到 `/opt/bxi/` 后，在目标板执行以下依赖安装命令。板端需已有 ROS 2 Humble、
`bxi_ros2_pkg` 的 ARM64 版本及兼容的 RKNPU 内核驱动；此包不包含内核驱动。

> 安装会更新 Python 依赖并替换 `/usr/lib/librknnrt.so`，请先停止使用这些依赖的控制程序。
> 基础 Python 依赖仍需联网安装；`--check` 只检查导入和动态库加载，不代表 NPU 推理通过。

```bash
sudo -H /opt/bxi/bxi_rl_controller_ros2_example/deploy_environment.sh
/opt/bxi/bxi_rl_controller_ros2_example/deploy_environment.sh --check
```

运行时会优先尝试同名 RKNN，失败时回退 ONNX；确认日志中的 `selected_backend=rknn`。
CI 的 ARM64 runner 负责转换、契约验证和打包，板端推理精度与实机动作仍需单独验收。

RK3588 主控默认 8 核实时亲和性（配合 `/etc/bxi/rt_pinning.env` 与 `elf3_state_machine.yaml`）：
- `CPU 4`（A76 大核）：RL 控制与推理 `bxi-control`（`SCHED_FIFO 90`，`cpu_affinity: [4]`）
- `CPU 5`（A76 大核，同 Cluster 1）：C++ 零 GIL 传感器接收 `bxi-fast-io`（`BXI_FAST_IO_CPU=5`，与 CPU 4 共享缓存、零杂活干扰）
- `CPU 3`（A55 小核）：IMU 专核（`irq/103` `FIFO 85` + `bxi-imu-reader` `FIFO 80`）
- `CPU 2`（A55 小核）：PCIe CANFD 接收轮询（`BXI_PCI_RX_CPU=2`）
- `CPU 7`（A76 大核）：1 kHz 硬件主循环（`BXI_HW_CONTROL_CPU=7`，`FIFO 85`）
- `CPU 0, 1, 6`：全局杂活池（含 RL Python 后台 `BXI_EXAMPLE_BG_CPU=6`、语音、网关、诊断）

在已安装 `rknn-toolkit2==2.3.2` 的 Python 3.10 环境中，可独立运行或复查转换：

```bash
python tools/build_rknn_release.py
python tools/build_rknn_release.py --check
```

### 在仿真器中运行示例控制程序

1. 将 ROS2 二进制包 [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg) 拉取到 `/opt/bxi/bxi_ros2_pkg`：

```bash
mkdir -p /opt/bxi/
cd /opt/bxi/
git clone https://github.com/bxirobotics/bxi_ros2_pkg.git
```

然后激活环境（在机器人硬件上请使用 `root` 用户执行）：

```bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
```

2. 在 `bxi_rl_controller_ros2_example` 目录中运行 `bash build.sh`，编译 `./src` 目录下的所有源码。若当前系统是 RK3588/aarch64，脚本会先检查每个 ONNX 的 RKNN 和构建契约；缺失时自动检查或安装匹配的 `rknn-toolkit2==2.3.2`，再生成 RKNN。编译完成后运行 `source ./install/setup.bash` 激活当前包环境。
3. 运行全身控制策略：

```bash
ros2 launch bxi_example_py_elf3 example_launch_demo.py
```

该命令会启动仿真环境和基于学习的控制程序。

4. 启动键盘控制节点：

```bash
ros2 launch remote_controller remote_controller_keyboard.launch.py
```

### 在硬件中运行示例控制程序

0. 使用 `root` 用户登录。
1. 将 ROS2 二进制包 [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg) 拉取到 `/opt/bxi/bxi_ros2_pkg`：

```bash
mkdir -p /opt/bxi/
cd /opt/bxi/
git clone https://github.com/bxirobotics/bxi_ros2_pkg.git
```

然后激活环境（在机器人硬件上请使用 `root` 用户执行）：

```bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
```

2. 在 `bxi_rl_controller_ros2_example` 目录中运行 `bash build.sh`，编译 `./src` 目录下的所有源码。若当前系统是 RK3588/aarch64，脚本会先检查每个 ONNX 的 RKNN 和构建契约；缺失时自动检查或安装匹配的 `rknn-toolkit2==2.3.2`，再生成 RKNN。编译完成后运行 `source ./install/setup.bash` 激活当前包环境。
   - **真机本地二次开发一键安装**：在机器人源码目录（如 `/home/bxi/bxi_ws/bxi_rl_controller_ros2_example`）修改代码后，运行 `bash build.sh --install` 即可增量编译并原子安装到 `/opt/bxi/bxi_rl_controller_ros2_example`（自动将 `.version` 标记为 `local-dev`、同步不带 `ROS_DOMAIN_ID` 的 systemd unit 并重启 `bxi-rl-controller` 与 `ros_elf_launch` 服务），使 App 与手柄直接启动最新代码；后续仍可随时通过 OTA 覆盖回正式版本。
3. 运行全身控制策略：

```bash
ros2 launch bxi_example_py_elf3 example_launch_demo_hw.py
```

该命令会启动机器人硬件和控制策略。

如果已经使用 `bxi_robot_config_tool` 生成 `/opt/bxi/robot_config.yaml`，硬件 launch 会自动读取该文件；文件不存在时继续使用内置默认值。也可以手动指定：

```bash
ros2 launch bxi_example_py_elf3 example_demo_hw.launch.py \
  robot_config_file:=/opt/bxi/robot_config.yaml \
  enable_head:=auto
```

`enable_head:=auto` 会读取 `modules.head.enabled`。如需覆盖配置，可使用 `enable_head:=true` 或 `enable_head:=false`。

### 控制程序运行提示

1. 话题中的控制命令必须按照指定关节顺序发送。关节顺序请参考 `src/bxi_example_py_elf3` 中的示例。
2. 仿真环境和硬件机器人都有失控保护。如果控制命令丢失超过 100 ms，保护会被触发，电机将失能，系统必须重新初始化后才能继续使用。
3. 遥控器默认设备为 `/dev/input/jsBattleDragon`。如果 udev 规则尚未配置，或调试时只想使用系统当前识别到的手柄设备，可将配置中的设备路径临时改为 `/dev/input/js0`。

IMU 停机告警与接收断档排查见 [有序停机与 IMU 接收诊断](src/remote_controller/README.md#有序停机与-imu-接收诊断)。App/API 和遥控器应共用有序停机入口，不能先撤销 IMU 再停止控制器。

### 控制性能与整机 CPU 统计

`control_runtime` 的性能日志采用以下口径（硬件与仿真共用）：

- 仅调度唤醒延迟超出 `deadline_tolerance_sec` 时不再打印 warning，但仍计入 INFO 性能汇总的时序异常次数和 P99 唤醒延迟。真正的周期完成截止超限仍打印节流后的 warning；IMU 等安全告警不受影响。
- 维护线程按 `maintenance_hz` 读取 `/proc/stat` 的整机累计 CPU 计数；当前示例配置为 5 Hz，即约每 200 ms 采样一次。不新增线程、子进程或第三方依赖，控制周期不读取文件。
- 按 `statistics_interval_sec` 输出统计窗口内的整机 CPU **最低、最高、平均**占用率；当前示例配置为 60 秒。最低和最高是各采样区间的平均占用率极值，并非瞬时峰值；平均值按 CPU 时间增量加权。
- 数值是全部 CPU 核心合计后归一化的 0–100%，不是控制进程占用率，也不是各核心占用率之和。idle 和 iowait 不计为忙碌时间，不重复计算 guest 时间。
- 首次采样只建立基线；读取失败或计数异常不会中断控制。日志同时列出有效/无效采样次数，无有效区间时显示“不可用”，不伪装成 0%。

例如，性能汇总末尾会追加：`整机CPU占用率：最低12.50%，最高47.20%，平均23.10%（有效采样300次，无效采样0次）。`

### 启动流程

在仿真和硬件环境中，启动时电机都处于失能状态，所有参数不可控。启动流程分为两步：

1. 使能电机位置控制。电机可通过设置 `pos kp kd` 三个参数实现位置控制。以 Elf2 硬件为例，收到第 1 次 `reset` 命令后，关节会转到零位并保持 10 秒。
2. 使能所有控制参数。电机可设置 `pos vel tor kp kd`。以 Elf2 硬件为例，收到第 2 次 `reset` 命令后，关节开始接收控制输入。

启动示例请参考 `src/bxi_example_py_elf3`。

### 硬件保护

除通信超时保护外，硬件节点还包含力矩保护、超速保护和位置保护。

1. 硬件节点内置错误计数器。当错误计数达到 `1000` 时，电机会退出使能状态。
2. 错误计数逻辑：收到电机速度超限时错误计数增加 `50`；收到力矩超限时错误计数增加 `100`；收到正常电机消息时错误计数减少 `1`，最小值为 `0`。
3. 触发位置超限保护时，不会增加错误计数。超限方向的控制会被禁止，电机只能向相反方向旋转。
4. 详细超限值请联系我们获取。不建议在非必要情况下修改这些数值。

## 重要提示

大型机器人可能带来风险。操作前请仔细确认说明！

所有控制程序必须先经过仿真验证，再部署到机器人硬件。

如发生任何异常，请立即按下急停按钮！
