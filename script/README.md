# ELF3 部署文件

| 文件 | 用途 |
| --- | --- |
| `download_imu_tool.sh` | 按 Linux x86_64／ARM64 下载 IMU 配置工具，校验 ELF 架构后保存为 `imu-tool`。 |
| `generate_robot_config.sh` | 生成机器人配置；默认无头，参数 `1` 为有头，覆盖 `/opt/bxi/robot_config.yaml`。 |
| `generate_ros_config.sh` | 根据 service 模板和 ROS domain 生成服务配置，输出到标准输出。 |
| `deploy_device_links.sh` | 安装设备规则和链接助手，备份移出旧规则、重载 udev 并启用 IMU 和 BAT 开机扫描。 |
| `deploy_autostart.sh` | 备份并替换旧服务配置，安装、启用并重启 ROS 服务。 |
| `ros_elf_launch.service` | ROS 遥控器开机自启动的 systemd 服务模板。 |
| `bxi-battle-dragon-link` | 创建和维护 Battle Dragon 手柄的固定设备链接。 |
| `bxi-imu-link` | 按 udev 标记维护统一的 `/dev/ttyIMU` 链接。 |
| `bxi-imu-link.service` | 开机扫描已有 IMU，在 ROS 遥控服务之前运行。 |
| `bxi-bat-link` | 向候选串口发送只读 BMS 状态查询，收到有效回复后创建 `/dev/ttyBAT`。 |
| `bxi-bat-link.service` | 开机执行一次 BAT 扫描。 |
| `udev/70-bxi-bat.rules` | 匹配 `1a86:55d3` 的 `ttyACM*`，插拔时调用 BAT 助手。 |
| `udev/70-bxi-imu.rules` | 不限制架构和 USB 口，在插拔及 change 事件时更新 IMU 映射。 |
| `udev/70-bxi-remote.rules` | 在手柄插拔时调用链接助手。 |
| `bxi-dev.rules` | 保留的旧版合并规则；部署脚本使用 `udev/` 下三份规则。 |

部署入口统一在 `dev` 分支维护，经 `main` 的发布流程上传到下载站。
请按需要下载 [正式版入口](https://download.bxirobotics.cn/d/ELF3/bxi_rl_controller_ros2_example/bxi_ws/usr_pro.sh)
或 [测试版入口](https://download.bxirobotics.cn/d/ELF3/bxi_rl_controller_ros2_example/robot_test/test_pro.sh)。

本分支的机器人 YAML 和自启动服务按 `(设备编号 + 29) % 232 + 1` 计算 ROS domain，
在 `1～232` 循环，例如 `124→154`、`202→232`、`203→1`、`233→31`、`255→53`。
显式生成 service 时同样拒绝 domain 0。
原来可用的编号映射不变，仍只接受最多三位数字的设备编号，无编号或超长时退出。
每隔 232 个编号会复用 domain；默认 CycloneDDS 仅使用 `lo`，跨机通信时需另行隔离或分配。
多匹配设备保留当前有效映射，拔插后读取进程仍需正常 Stop/Start 重开串口。

下载工具需要 Bash、`curl` 或 `wget`。执行 `./download_imu_tool.sh` 后运行
`./imu-tool`，默认保存到当前目录，也可传一个保存目录。使用前停止其他 IMU
读取进程，避免占用同一串口。

BAT 助手依赖 Python 3 和 `fuser`（`psmisc` 包）。它以 9600/8N1 发送只读状态查询，
收到校验有效的 BMS 回复后才创建别名。无回复或串口被占用时，可在释放端口后重试。

```bash
sudo /usr/local/bin/bxi-bat-link scan
readlink -f /dev/ttyBAT
```
