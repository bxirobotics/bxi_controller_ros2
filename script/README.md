# ELF3 部署脚本

本目录存放 ELF3 主控板的部署脚本。内容覆盖设备别名规则、systemd 常驻服务、模式切换与 IMU 工具下载。

## 脚本清单

| 文件 | 用途 |
| --- | --- |
| `switch_test_pro.sh` | 切至**工厂模式**（写 `/var/lib/bxi/bxi_rl_manager.conf` 为 `example_factory_hw.launch.py`，启用 `factory_mods` 悬挂测试与执行评测，不覆盖 `bxi_ws` 与 systemd unit） |
| `switch_usr_pro.sh` | 切回**正式用户模式**（写 `/var/lib/bxi/bxi_rl_manager.conf` 为 `example_demo_hw.launch.py`，不加载工厂测试 Mod） |
| `usr_pro.sh` | 正式版部署辅助脚本 |
| `test_pro.sh` | 测试版部署辅助脚本 |
| `download_imu_tool.sh` | 按 Linux x86_64/ARM64 下载 IMU 配置工具，校验 ELF 架构并存为 `imu-tool` |
| `generate_robot_config.sh` | 生成 `/opt/bxi/robot_config.yaml`；默认无头，传参 `1` 为有头 |
| `deploy_device_links.sh` | 安装设备 udev 规则与链接助手，备份旧规则、重载 udev 并启用 IMU 开机扫描 |
| `deploy_autostart.sh` | 校验、备份并同步安装 `bxi-rl-manager.service` 与 `bxi-input-controller.service`（核验 `lib/bxi_rl_framework/bxi_rl_manager` 与两套启动脚本） |
| `bxi-input-controller.service` / `bxi_input_controller_start.sh` | 输入控制常驻服务与启动脚本（加载 `/etc/bxi/dds.env` 与 `/etc/bxi/rt_pinning.env`，`CPUAffinity=0 1 6`，日志 `control/input-controller_*.log`） |
| `bxi-rl-manager.service` / `bxi_rl_manager_start.sh` | 常驻运控管理器（`bxi_rl_manager`），按 `/rl/runtime/set_active` 启停 Worker（日志 `control/rl-manager_*.log`） |
| `bxi-camera.service` / `bxi_camera_start.sh` | 深度相机常驻服务与启动脚本 |
| `stage_runtime.sh` | 将服务 unit 与启动脚本装入指定安装目录 |
| `bxi-battle-dragon-link` | 创建并维护 Battle Dragon 手柄固定设备链接 |
| `bxi-imu-link` | 按 udev 标记扫描 IMU，维护唯一 `/dev/ttyIMU` 链接 |
| `bxi-imu-link.service` | 开机扫描已有 IMU，在 ROS 遥控服务前执行 |
| `udev/70-bxi-bat.rules` | 按 `ttyACM*` 与 `1a86:55d3` 创建 `/dev/ttyBAT` |
| `udev/70-bxi-imu.rules` | 跨架构与 USB 口标记匹配 IMU，插拔和 change 事件时更新映射 |
| `udev/70-bxi-remote.rules` | 手柄插拔时调用链接助手 |

## 部署与 DDS 约定

两个部署脚本自动定位同目录文件，无需传参：

```bash
cd script
./deploy_device_links.sh
./deploy_autostart.sh
```

- **双机统一 Domain 0**：已废除按主机名生成 `31..232` 域号的 `generate_ros_config.sh`。`bxi-rl-manager.service` 与 `bxi-input-controller.service` 统一加载 `/etc/bxi/dds.env`。系统默认走 Domain 0，锁 `eth0` 并隔离 `wlan0`，严禁设置 `ROS_DOMAIN_ID`。
- **OTA 自动同步**：升级时 `scripts/postinstall.sh` 同步两项服务并保持原启用状态，`scripts/healthcheck.sh` 核验一致。CI 运行在 `[self-hosted, linux, x64, local-ota]` Runner。构建后调用 `/usr/local/bin/bxi-local-ota-ingest.sh` 零拷贝入库至 `/OTA2/`。
- **阶段部署模式**：`deploy_autostart.sh` 支持 `BXI_AUTOSTART_MODE=deploy|prepare|start`。三档分别对应完整部署、构建前装 unit 和构建后启动校验。旧配置备份至 `/var/backups/bxi-rl-autostart.*`。

## IMU 自动识别与配置工具

`bxi_imu` 归属 `bxi_ros2_pkg_src`。节点自动识别元生（Yesense）与超核（HiPNUC）。启动时依次探测 921600、115200 与 460800 波特率。驱动读回参数并仅修改不符项。波特率统一 921600 bps，元生 200 Hz，超核 HI91 500 Hz。验证失败时节点直接退出。udev 助手只维护 `/dev/ttyIMU`，不在插拔时下发配置。

独立排查或手动配参可运行以下命令（严禁与 IMU 驱动并发使用）：

```bash
./download_imu_tool.sh
./imu-tool
```

下载脚本依赖 Bash 与 `curl` 或 `wget`。默认下载到当前目录，也可传入目标目录。驱动自身不依赖该工具。
