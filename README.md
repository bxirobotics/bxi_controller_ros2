# bxi_rl_controller_ros2_example

[English](./README.en.md)

## ARM-03 悬挂测试（2026-12-21）

从 PD 按 LB+B 测试双臂、双腿成对同步 ROM，LB+Y 扫频（峰值 ±0.20 rad，随频率限幅），LB+X 悬空跑步。只允许在可靠悬挂、双脚离地时使用。详见[测试说明](src/bxi_example_py_elf3/mods/com.xmz.motor_tests/README.md)。以下为 ARM-05 历史配置。

## ARM-05 按键与模型速查（2026-11-29）

适用设备：`elf3-arm-05`；工程：`/home/bxi/bxi_ws/bxi_rl_controller_ros2_example`。以下按已安装的遥控 YAML、启用 Mod 的事件/路由、模型加载入口与资产哈希核对，表示磁盘配置；不代表当前进程已重新加载或实机动作已验收。

### 启动与基础控制

| 按键 | 功能 | 说明 |
| --- | --- | --- |
| Start / Menu | 启动硬件与 example | 先保证遥控监听服务正常 |
| Back / View | 正常停止机器人程序 | 走有序停机流程 |
| RB+B | 进入 / 返回 PD 默认姿态 | 进入下表模型或测试前先回 PD |
| RB+A | 全身零力矩 | 立即失去主动支撑 |
| RB+Y | 全零目标角 | 位置控制，区别于零力矩；部分模型须先回 PD |

### 已启用模型与测试

模型文件均相对于 `install/share/bxi_example_py_elf3/mods/`；源码目录为 `src/bxi_example_py_elf3/mods/`。

| 手柄按键 | 键盘别名 | 模型 / 功能 | Mod 与实际加载文件 |
| --- | --- | --- | --- |
| RB+X | 1 | XMZ 原行走入口；当前磁盘单模型 | `com.xmz.walk/assets/policy.onnx` + `config.json` |
| LT+X | 6 | **XiBaoShi AMP Walk 65027** | `com.xmz.odm_walk/assets/AMP_walk.onnx` |
| LT+B | — | **XiBaoShi WithoutArm 8600**；腰腿策略、双臂固定默认角 | `com.xmz.odm_without_arm/assets/withoutArm.onnx` |
| LB+A | 2 | `no_arm_3k` 腰腿策略；双臂循环鼓掌→举手→挥手 | `com.xmz.no_arm/assets/policy.onnx` + `arm_cycle.npz` |
| RT+X | 0 | V6 全向迈步，原模型 `pi_omni_step.onnx` | `com.xmz.v6_omni/assets/policy.onnx` |
| RT+B | 8 | V6 站立 / 深蹲，原模型 `pi_stance_squat.onnx` | `com.xmz.v6_stance/assets/policy.onnx` |
| LB+Y | 4 | 悬挂扫频：10→20 Hz、±0.15 rad、300 秒 | `com.xmz.motor_tests`；无 ONNX |
| LB+B | 5 | 悬挂逐轴全行程测试：29 轴，按 URDF 与碰撞约束 | `com.xmz.motor_tests`；无 ONNX |

键盘别名需要键盘输入源处于当前有效状态。遥控 YAML 的部分注释仍沿用通用动作名（如“后空翻”“恢复站立”）；本表按当前启用 Mod 实际接收的事件解释。

### 操作顺序与退出

1. Start / Menu 启动，等待初始化与反馈就绪，再按 RB+B 进入 PD；先确认支撑、急停和动作空间。
2. 按住一个肩键 / 扳机，再按面键进入对应模式；其它肩键 / 扳机松开，避免生成另一组合事件。LB/RB 是上方肩键，LT/RT 是下方扳机。
3. XiBaoShi 两模式可用 LT+X / LT+B 直接互切（0.6 秒）；V6 两模式可用 RT+X / RT+B 直接互切（0.24 秒）。跨组切换先按 RB+B 回 PD。
4. RB+B 从 XiBaoShi / V6 用 2 秒返回 PD，从 LB+A 双臂轮播用 5 秒返回；原 RB+X 使用原有切换。电机测试按 RB+B 或再次按对应测试键请求正常结束，全行程测试会先回中心再回 PD。
5. RB+A 立即零力矩。PD、全零目标和零力矩均不能保证落地平衡，须有可靠支撑；扫频和全行程测试必须可靠悬挂、双脚离地。

行走方向：**右摇杆上下前进/后退，左摇杆左右横移，十字键左右转向**。V6 深蹲模式中，逻辑前进方向正向行程用于下蹲，松杆逐渐站起，最大高度偏移约 −0.28 m。

当前没有启用 LB+X 的旧站立 Mod；其它已映射组合不代表已安装对应模型。`com.xmz.walk/assets/` 内的 `policy_1.onnx`、`policy_xmz.onnx`、`new_3w.onnx` 当前均不由 RB+X 加载。RB+X 实际 `policy.onnx` 的 SHA256 为 `1b41b1a91177f79216aa680eb5c1f100e795f9d8d5851831e62ae3f0139c20ef`；已与源码副本一致，区别于旧 Mod README 的历史 `arm_003_60k` 记录，本次未确认其训练来源。

ARM 按键与本机 `xmz_fanzhen` 的 RB+Y / LB+Y 配置不同：ARM 上 RB+Y 保留全零目标、LB+Y 保留扫频、RB+A 保留零力矩，新 XiBaoShi 模型使用 LT+X / LT+B。

验证边界：本次只更新文档，未改按键配置、模型、常驻服务，也未启动电机。WithoutArm 8600 原包 ONNX 与配套 golden 向量仍有已知差异（最大动作误差约 1.2517567），不将其视作导出一致性通过；遥控失联时 LB+A 模式只清行走指令，双臂轮播继续。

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

5. 如需设置遥控器开机自启动，先根据实际路径和 ROS 配置编辑 `./script/ros_elf_launch.service`，然后复制到 `/etc/systemd/system/` 并启用服务：

```bash
sudo cp ./script/ros_elf_launch.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now ros_elf_launch.service
sudo systemctl status ros_elf_launch.service
```

部署相关文件的用途见 [`script/README.md`](script/README.md)。

### 源码发布包

`main` 的 AMD64 发布流程在编译成功后，用 `git archive` 打包当前提交的源码，
不包含 `.git` 或未跟踪的构建产物。压缩包顶层目录为 `bxi_rl_controller_ros2_example/`。
CI 复用现有 SSH Secrets，将固定文件名上传到
`${DEPLOY_PATH}/bxi_rl_controller_ros2_example/bxi_ws/`，覆盖旧源码包。
下载地址：[bxi_rl_controller_ros2_example.tar.gz](https://download.bxirobotics.cn/d/ELF3/bxi_rl_controller_ros2_example/bxi_ws/bxi_rl_controller_ros2_example.tar.gz)。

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
