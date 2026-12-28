# ELF3 部署与常驻服务脚本

本目录提供 ELF3 主控板的部署与运维脚本，用于配置设备固定别名（udev 规则）、安装 systemd（Linux 系统服务管理器）常驻服务以及切换正式/工厂模式。全部脚本在主控板本地运行，并通过 `/etc/bxi/dds.env`（默认 ROS 2 Domain 0，锁 `eth0`）连接系统服务。

---

## 脚本清单

| 文件 | 用途 |
| :--- | :--- |
| `switch_test_pro.sh` | 切换至工厂模式：先优雅停机，再写 `/var/lib/bxi/bxi_rl_manager.conf` 为 `example_factory_hw.launch.py` |
| `switch_usr_pro.sh` | 切回正式用户模式：先优雅停机，再写 `/var/lib/bxi/bxi_rl_manager.conf` 为 `example_demo_hw.launch.py` |
| `deploy_device_links.sh` | 安装手柄、IMU、电池与深度相机 udev 规则，安装 `/usr/local/bin/bxi-*-link`，启用 `bxi-imu-link.service` |
| `deploy_autostart.sh` | 校验、备份并同步安装 `bxi-rl-manager.service` 与 `bxi-input-controller.service` |
| `bxi-rl-manager.service` / `bxi_rl_manager_start.sh` | 常驻运控管理器服务与启动脚本，加载 `/etc/bxi/dds.env` 与 `/etc/bxi/rt_pinning.env`，日志写 `control/rl-manager_*.log` |
| `bxi-input-controller.service` / `bxi_input_controller_start.sh` | 常驻输入控制服务与启动脚本，启动 `remote_controller.launch.py`，日志写 `control/input-controller_*.log` |
| `bxi-camera.service` / `bxi_camera_start.sh` | 深度相机常驻服务与启动脚本（用户 `bxi`），启动 `cameras.launch.py`，日志写 `camera/camera_*.log` |
| `stage_runtime.sh` | 将本目录服务 unit 与启动脚本复制至目标安装目录（供 `./build.sh --install` 与打包调用） |
| `generate_robot_config.sh` | 生成 `/opt/bxi/robot_config.yaml`；默认无头（`0`），传参 `1` 启用头部模块 |
| `download_imu_tool.sh` | 按 Linux x86_64/ARM64 下载并校验独立 IMU 配置工具，保存为 `imu-tool` |
| `usr_pro.sh` / `test_pro.sh` | 正式版与测试版整机部署辅助脚本 |
| `bxi-battle-dragon-link` | 维护 Battle Dragon 手柄固定设备链接 `/dev/input/jsBattleDragon` |
| `bxi-imu-link` / `bxi-imu-link.service` | 扫描 IMU 设备并维护 `/dev/ttyIMU`，开机自动运行 |
| `udev/70-bxi-bat.rules` | 匹配 `ttyACM*` 与 `1a86:55d3`，创建电池串口 `/dev/ttyBAT` |
| `udev/70-bxi-imu.rules` | 跨架构匹配 IMU 设备，在插拔与 change 事件时触发 `bxi-imu-link` |
| `udev/70-bxi-remote.rules` | 手柄插拔时触发 `bxi-battle-dragon-link` |

---

## 安装设备规则与常驻服务

> **注意**
> 两个部署脚本不得传参，内部自动调用 `sudo`。系统不得设置 `ROS_DOMAIN_ID`，所有服务必须使用 `/etc/bxi/dds.env`（默认 Domain 0，锁 `eth0`、隔离 `wlan0`）。

1. 进入 `script` 目录。
2. 安装设备别名规则并重载 udev。
3. 安装并启动 `bxi-rl-manager.service` 与 `bxi-input-controller.service`。

```bash
# 运行位置：主控板（脚本内部调用 sudo）
cd /opt/bxi/bxi_controller_ros2/script
./deploy_device_links.sh
./deploy_autostart.sh
```

`deploy_autostart.sh` 支持通过 `BXI_AUTOSTART_MODE` 分阶段执行：
- `deploy`（默认）：校验 unit、备份旧配置至 `/var/backups/bxi-rl-autostart.*`、安装并重启生效。
- `prepare`：仅校验、备份并安装 unit，不启动服务。
- `start`：核验 `/opt/bxi/bxi_controller_ros2/lib/bxi_rl_framework/bxi_rl_manager` 与两套启动脚本可执行后，启用并启动服务。

---

## 切换正式用户模式与工厂模式

> **警告**
> 工厂模式加载 `factory_mods`（含 `200 Hz` 悬挂测试与动作评测）。切换模式前脚本会调用 `/rl/runtime/set_active` 停止运行中的运控；实机执行悬挂测试前必须可靠物理悬挂机身。

```bash
# 运行位置：主控板（脚本内部调用 sudo）
# 切换至工厂模式（写 /var/lib/bxi/bxi_rl_manager.conf 为 example_factory_hw.launch.py）
bash ./script/switch_test_pro.sh

# 切回正式用户模式（写 /var/lib/bxi/bxi_rl_manager.conf 为 example_demo_hw.launch.py）
bash ./script/switch_usr_pro.sh
```

切换命令只更新 `/var/lib/bxi/bxi_rl_manager.conf`，不修改 `/opt/bxi/bxi_controller_ros2` 与 systemd unit。切换完成后，按手柄 Start 键或通过 App 重新上电即按新模式启动。

---

## 生成机器人配置与排查 IMU

### 1. 生成 `/opt/bxi/robot_config.yaml`

```bash
# 运行位置：主控板（写入 /opt/bxi 需 sudo）
# 无头构型（默认）
sudo bash ./script/generate_robot_config.sh 0

# 有头构型
sudo bash ./script/generate_robot_config.sh 1
```

### 2. 下载与使用独立 IMU 工具

`bxi_imu`（归属 `bxi_ros2_pkg`）开机自动识别元生（Yesense，`200 Hz`）与超核（HiPNUC，`500 Hz`），统一配置为 `921600 bps`。日常运行不依赖 `imu-tool`。

> **警告**
> 严禁在 `bxi-imu.service` 运行期间并发启动 `imu-tool`。手动排查前必须先停止 `bxi-imu.service`。

```bash
# 运行位置：主控板（停止服务需 sudo，下载工具无需 sudo）
sudo systemctl stop bxi-imu.service
bash ./script/download_imu_tool.sh
./imu-tool
```

下载脚本依赖 Bash 与 `curl` 或 `wget`，可以传入目标保存目录。排查结束后必须执行 `sudo systemctl start bxi-imu.service` 恢复常驻服务。
