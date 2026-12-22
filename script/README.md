# ELF3 部署文件

| 文件 | 用途 |
| --- | --- |
| `switch_test_pro.sh` | 一键切至**工厂模式**（写 `/var/lib/bxi/rl_controller.conf` 为 `example_factory_hw.launch.py`，启用 `factory_mods` 悬挂测试与执行评测，不覆盖 `bxi_ws` 与 systemd unit）。 |
| `switch_usr_pro.sh` | 一键切回**正式用户模式**（写 `/var/lib/bxi/rl_controller.conf` 为 `example_demo_hw.launch.py`，不加载工厂测试 Mod）。 |
| `usr_pro.sh` | 正式版部署辅助脚本。 |
| `test_pro.sh` | 测试版部署辅助脚本。 |
| `download_imu_tool.sh` | 按 Linux x86_64／ARM64 下载 IMU 配置工具，校验 ELF 架构后保存为 `imu-tool`。 |
| `generate_robot_config.sh` | 生成机器人配置；默认无头，参数 `1` 为有头，覆盖 `/opt/bxi/robot_config.yaml`。 |
| `deploy_device_links.sh` | 安装设备规则和链接助手，备份移出旧规则、重载 udev 并启用 IMU 开机扫描。 |
| `deploy_autostart.sh` | 校验、备份并同步安装/启用 `bxi-rl-controller.service` 与 `ros_elf_launch.service`（校验 `lib/bxi_rl_framework/bxi_rl_manager` 及两套启动脚本）。 |
| `ros_elf_launch.service` / `ros_elf_launch_start.sh` | ROS 遥控器开机自启动 systemd 服务与启动脚本（加载 `/etc/bxi/dds.env` 与 `/etc/bxi/rt_pinning.env`，`CPUAffinity=0 1 6`）。 |
| `bxi-rl-controller.service` / `bxi_rl_controller_start.sh` | 常驻运控管理器（`bxi_rl_manager`），按 `/rl/runtime/set_active` 请求启停 Worker。 |
| `bxi-camera.service` / `bxi_camera_start.sh` | 深度相机常驻服务与启动脚本。 |
| `stage_runtime.sh` | 将服务文件与启动脚本装入指定安装目录。 |
| `bxi-battle-dragon-link` | 创建和维护 Battle Dragon 手柄的固定设备链接。 |
| `bxi-imu-link` | 按 udev 标记扫描 IMU，维护唯一的 `/dev/ttyIMU` 链接。 |
| `bxi-imu-link.service` | 开机扫描已有 IMU，在 ROS 遥控服务之前运行。 |
| `udev/70-bxi-bat.rules` | 按 `ttyACM*` 与 `1a86:55d3` 创建 `/dev/ttyBAT`。 |
| `udev/70-bxi-imu.rules` | 不限制架构或 USB 口，标记匹配 IMU 并在插拔和 change 事件时更新映射。 |
| `udev/70-bxi-remote.rules` | 在手柄插拔时调用链接助手。 |

## 部署与 DDS 约定

两个部署脚本自动使用脚本同目录文件，无需传参：

```bash
cd script
./deploy_device_links.sh
./deploy_autostart.sh
```

- **双机统一 Domain 0**：双机架构下已彻底废除旧单板按主机名计算 `31～232` 域号的 `generate_ros_config.sh`；`bxi-rl-controller.service` 与 `ros_elf_launch.service` 统一经 `/etc/bxi/dds.env` 运行在默认 Domain 0（锁 `eth0`、隔离 `wlan0`），严禁硬编码 `ROS_DOMAIN_ID`。
- **OTA 自动同步**：OTA 升级时由 `scripts/postinstall.sh` 自动同步 `bxi-rl-controller.service` 与 `ros_elf_launch.service`（按既有启用状态保持）并由 `scripts/healthcheck.sh` 核验一致；CI 已移除旧下载站 SSH/SCP 上传，改为统一 OTA 2.0 签名转正发布。
- **阶段部署模式**：`deploy_autostart.sh` 支持 `BXI_AUTOSTART_MODE=deploy|prepare|start`，分别用于完整部署、构建前安装 unit 与构建后校验启动；旧服务配置自动备份到 `/var/backups/ros-elf-launch.*`。

## IMU 自动识别与独立配置工具

`bxi_imu`（归属 `bxi_ros2_pkg_src`）启动时按参数协议识别元生（Yesense）／超核（HiPNUC），探测 921600、115200、460800，读回配置后只修改不符的参数：统一 921600，元生 200 Hz、超核 HI91 500 Hz；配置验证失败时退出。udev 助手只维护 `/dev/ttyIMU` 映射，不在插拔事件内发送配置命令。

独立检查或人工配置可运行（不要与 IMU 读取进程同时使用）：

```bash
./download_imu_tool.sh
./imu-tool
```

下载工具需要 Bash、`curl` 或 `wget`；默认保存到当前目录，也可传一个保存目录。驱动自身完成自动识别与配置，不依赖下载工具。
