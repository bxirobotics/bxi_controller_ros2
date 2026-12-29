# ELF3 部署文件

| 文件 | 用途 |
| --- | --- |
| `usr_pro.sh` | 无参数下载并部署正式版源码包。 |
| `test_pro.sh` | 无参数下载并部署测试版源码包。 |
| `download_imu_tool.sh` | 按 Linux x86_64／ARM64 下载 IMU 配置工具，校验 ELF 架构后保存为 `imu-tool`。 |
| `generate_robot_config.sh` | 生成机器人配置；默认无头，参数 `1` 为有头，覆盖 `/opt/bxi/robot_config.yaml`。 |
| `generate_ros_config.sh` | 无参数按主机名计算 domain，读取同目录模板并输出服务配置；集中提供编号解析和计算逻辑。 |
| `deploy_device_links.sh` | 安装设备规则和链接助手，重载 udev，启用 IMU/BAT 开机扫描。 |
| `deploy_rt_performance.sh` | 按架构生成绑核配置，安装并启动全核高性能服务。 |
| `deploy_autostart.sh` | 备份并替换旧服务配置，安装、启用并重启 ROS 服务。 |
| `ros_elf_launch.service` | ROS 遥控器开机自启动的 systemd 服务模板。 |
| `bxi-battle-dragon-link` | 创建和维护 Battle Dragon 手柄的固定设备链接。 |
| `bxi-imu-link` | 按 udev 标记扫描 IMU，维护唯一的 `/dev/ttyIMU` 链接。 |
| `bxi-imu-link.service` | 开机扫描已有 IMU，在 ROS 遥控服务之前运行。 |
| `bxi-bat-link` | 对候选串口发送只读 BMS 状态查询，校验成功才建立 `/dev/ttyBAT`，保留已验证的有效映射。 |
| `bxi-bat-link.service` | 与 IMU 一样只在开机扫描；插拔由 udev 直接调用同一个脚本处理。 |
| `udev/70-bxi-bat.rules` | 按 `ttyACM*` 与 `1a86:55d3` 标记候选并直接调用脚本探测，不直接创建别名，不限制架构、USB 口或序列号。 |
| `udev/70-bxi-imu.rules` | 不限制架构或 USB 口，标记匹配 IMU 并在插拔和 change 事件时更新映射。 |
| `udev/70-bxi-remote.rules` | 在手柄插拔时调用链接助手。 |

部署模块自动使用脚本同目录文件，不需要传路径或 domain：

```bash
cd script
./deploy_device_links.sh
./deploy_rt_performance.sh
./deploy_autostart.sh
```

正式版和测试版均在设备链接配置后运行实时性能模块。无屏设备的 Plymouth 可能一直等待图形登录界面，
因此 `cpu-performance.service` 保留 `WantedBy=multi-user.target` 开机自启，启动顺序设为
`After=basic.target`。任务含排队限时 60 秒，启动命令限时 20 秒。重启服务失败时，部署脚本打印
systemd 作业和服务状态并返回非零。此模块不会主动退出 Plymouth。

仅预览生成的绑核配置、性能脚本和 systemd unit，不写入系统：

```bash
./deploy_rt_performance.sh --dry-run --arch x86_64 --nproc 16
./deploy_rt_performance.sh --dry-run --arch aarch64 --nproc 8
```

Domain规则只定义在 `generate_ros_config.sh`，机器人YAML生成器通过 `source` 复用其 `load_ros_identity`，自启动模块无参数执行它。部署入口先生成候选YAML、读取其中的Domain，再执行包内生成器：新版无参数调用，旧版传入同目录service模板与该Domain，避免直接source旧脚本时缺参退出。生成后校验YAML与service的Domain完全一致。统一按 `(设备编号 + 201) % 202 + 31` 计算 ROS domain，
在 `31～232` 循环，例如 `01→31`、`05→35`、`124→154`、`202→232`、`203→31`、`255→83`。
`generate_ros_config.sh` 不接受参数，模板固定为同目录 `ros_elf_launch.service`，输出到标准输出；不安装或启动服务。
编号 `1～202` 的映射不变，仍只接受最多三位数字的设备编号，无编号或超长时退出；编号 `0`（含 `000`）映射到232。
每隔 202 个编号会复用 domain；默认 CycloneDDS 仅使用 `lo`，跨机通信时需另行隔离或分配。
下载失败只清理暂存工程并重试一次，第二次仍失败则退出，保留现有工程和服务。主机名和配置预检在下载后、备份替换前完成。兼容旧源码包时保留包内原有Domain规则，不在入口增加公式；新包仍使用上述31～232规则。

```bash
# 从任何目录运行，按当前主机名生成服务配置
bash /path/to/script/generate_ros_config.sh > /tmp/ros_elf_launch.service
```

usr/test 内部通过
`BXI_AUTOSTART_MODE=prepare/start` 分别在构建前安装 unit、构建后启动服务。
部署会替换工程、规则和服务，入口保留 5 秒取消窗口。
旧工程归档到 `/home/bxi/bxi_archive/`，下载暂存到 `/home/bxi/.cache/bxi-build/deploy/`。

AMD64、ARM64 和测试分支发布 CI 将两个入口覆盖上传到下载站的
`bxi_ws/usr_pro.sh`、`robot_test/test_pro.sh`。IMU 依赖 `udevadm`、`flock` 和 systemd；
多匹配设备保留当前有效映射，串口读取进程在拔插后仍需 Stop/Start 重新打开串口。

BAT 探测额外依赖 Python 3 和 `fuser`（`psmisc` 包）。与 IMU 相同，udev 的
add/change/remove 事件直接调用同一个脚本，开机由一次性 service 执行 scan。
没有每个候选的独立 service。按现有驱动使用
9600/8N1，仅发送状态查询 `dd a5 03 00 ff fd 77`，最多查询三次，
校验回复帧头、长度、结束字节、校验和及温度字段长度后才生成 `ttyBAT`。
探测后恢复原串口设置，不写参数、不发送电源开关指令。没有有效回复、
串口被占用或探测期间设备变化时，不建立别名；协议不同的 BMS 也不会匹配。

已有已验证且未重新插拔的 BAT 会保持，新的同 VID/PID 非 BMS 设备不会抢占。
拔掉 BAT 后清理别名并扫描其余候选；多个真正的 BMS 同时接入时，
优先保留当前已确认设备。部署时旧规则生成的未验证别名会被撤下，不能作为已确认结果使用。
探测失败或当时端口被占用，释放端口后可手动重试（将编号替换成实际候选）：

```bash
sudo /usr/local/bin/bxi-bat-link add ttyACM0
# 或扫描全部候选
sudo /usr/local/bin/bxi-bat-link scan
# udev 事件的脚本输出在 systemd-udevd 日志中
journalctl -u systemd-udevd.service -n 30 --no-pager
readlink -f /dev/ttyBAT
```

这些命令只探测身份，不启动持续的 BMS 发布节点。
udev 会同步等待探测完成：每个无回复候选最多等待约 2.7 秒，多候选由锁串行处理。`ttyFIQ0` 等调试控制台
不在候选范围。部署入口会检查新 helper 与 unit 是否齐全，不兼容缺少它们的旧源码包。

`bxi_imu` 启动时按参数协议识别元生（Yesense）／超核（HiPNUC），探测
921600、115200、460800，读回配置后只修改不符的参数：统一 921600，
元生 200 Hz、超核 HI91 500 Hz；配置验证失败时退出。udev 助手只维护映射，
不会在插拔事件内发送配置命令。

独立检查或人工配置可运行（不要与 IMU 读取进程同时使用）：

```bash
./download_imu_tool.sh
./imu-tool
```

下载工具需要 Bash、`curl` 或 `wget`；默认保存到当前目录，也可传一个保存目录。
驱动自身完成自动识别与配置，不依赖下载工具。

## App 中继与硬件发现

设备编号决定遥控服务和机器人 YAML 的 `ROS_DOMAIN_ID`。例如 76 号使用 106，
App 主进程可以保留 22，中继按设备域连接硬件。部署时 `apply_gateway_dds.py` 仅从
`/opt/bxi/bxi_rc_ros2/env.conf` 读取 `RMW_IMPLEMENTATION`、`ROS_LOCALHOST_ONLY`
和 `CYCLONEDDS_URI`，不执行配置文件，也不复制 App 的域或其他变量。
未安装网关时沿用模板的 lo 组播配置。

支持 CycloneDDS 单行内联 XML 和 `file:///绝对路径`。文件 URI 继续引用原文件，
部署预检会检查 XML 可读且能解析。无效路径、格式错误或不支持的 RMW 会在替换服务前报错。
引用的 XML 可能启用有线网卡。跨机使用时须检查 peers 及域复用，避免同域设备互通。
网关配置路径或发现设置改变后，需重新生成服务，并在安全停机时应用。

## 切换版本时的 sudo 验证

`usr_pro.sh` 和 `test_pro.sh` 先检查已有 sudo 授权。需要密码时可通过环境变量
`BXI_SUDO_PASSWORD` 提供预设值，脚本只尝试一次。未提供或验证失败时由 sudo 在终端
隐藏输入，后续命令使用系统授权缓存。没有可用终端时会在下载源码与替换工程前退出，
远程交互请使用 `ssh -t`。请勿把密码写进命令行、脚本或日志。
