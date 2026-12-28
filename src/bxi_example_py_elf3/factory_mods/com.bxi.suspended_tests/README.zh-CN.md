# com.bxi.suspended_tests（ELF3 悬挂测试与产线测试 Mod）

本目录是 ELF3 产线工厂模式下的悬挂电机测试与自动前后行走扩展模块（Mod），位于 `src/bxi_example_py_elf3/factory_mods/com.bxi.suspended_tests/`。模块运行在主控板（或开发机仿真）上，由工厂模式 `example_factory_hw.launch.py` 自动加载，依赖 `com.bxi.basic_actions`。

基础走路与前后行走运行在 `50 Hz` 控制周期；悬挂测试待机及各项悬挂测试运行在 `200 Hz` 控制周期，由单一 `bxi_example_py_elf3_demo` 进程独占发布 `/hardware/actuators_cmds`。

---

## 安全警告与启动方式

> **警告**
> 悬挂测试会让全机关节大范围高速运动或进行 `10–20 Hz` 扫频振动。在实机进入悬挂测试前，必须将机器人可靠物理悬挂，清空周围人员，并备好急停按钮。

1. 在主控板切换至工厂模式（写入 `/var/lib/bxi/bxi_rl_manager.conf` 为 `example_factory_hw.launch.py`）。
2. 通过手柄 `Start` 键或 App 启动运控（统一经 `/rl/runtime/set_active` 拉起）。
3. 产线测试结束后立即切回正式用户模式。

```bash
# 运行位置：主控板（脚本内部调用 sudo）
# 切换至工厂模式
bash /opt/bxi/bxi_controller_ros2/script/switch_test_pro.sh

# 测试完成后切回正式用户模式
bash /opt/bxi/bxi_controller_ros2/script/switch_usr_pro.sh
```

排障检查话题唯一发布者（无需 sudo）：

```bash
# 运行位置：主控板（无需 sudo）
ros2 topic info -v /hardware/actuators_cmds
ros2 topic info -v /hardware/imu_data
```

`/hardware/actuators_cmds` 必须仅有一个发布者。

---

## 按键映射

| 按键 | 生效状态 | 动作 |
| :--- | :--- | :--- |
| `Start` / `Back` | 常驻待机 / 运行中 | 通过 `/rl/runtime/set_active` 启动 / 优雅停止运控 Worker |
| `RB+B` | `zero_torque`、`normal`、`initial_pos`、`forward_back` | 进入 `pd_brake`（初始姿态） |
| `RB+X` | `pd_brake` | 进入 `normal`（走路） |
| `RB+A` | 基础状态与 `forward_back` | 进入 `zero_torque`（零力矩） |
| `RB+Y` | `normal`、`forward_back`、`pd_brake`、`zero_torque` | 进入 `initial_pos`（零位模式） |
| `LB+RB+X` | `normal` / `forward_back` | 启动自动前后行走 / 返回 `normal` |
| `LB+RB+Y` | `zero_torque` 或 `pd_brake` | 进入悬挂测试待机（`idle`，`200 Hz`），开始 `3.0 s` 回中位准备 |
| `X` | 测试待机 / 跑动测试 | 启动悬挂跑动轨迹 / 受控停止并回中位 |
| `Y` | 测试待机 / 振动测试 | 启动 `10–20 Hz` 扫频振动 / 受控停止并回中位 |
| `A` | 测试待机 / 行程测试 | 启动全关节行程测试 / 受控停止并回中位 |
| `B` | 测试待机 / 顺序测试任一阶段 | 启动三阶段顺序测试 / 受控回中位并退出至测试待机 |
| `LB+RB+B` | 测试待机或任意测试阶段 | 立即退出至 `zero_torque` |

按键互锁规则：
- 单项测试（`X`、`Y`、`A`）运行时，不得直接切换其他测试，必须先再按当前键回待机；重新启动一律从头开始。
- 退出测试或因故障退出后，必须完全松开 `LB`、`RB`、`B` 及全部按键槽位后，新组合键才生效。

---

## 回中位准备与三阶段顺序测试（B 测试）

### 1. 回中位准备参数（`mod.yaml` 的 `idle.params`）

- `prepare_sec`：默认 `3.0 s`（允许 `3–20 s`），期间关节平滑过渡至测试中位，KP 从 `0` 增至 `JOINT_KP × 1.10`，KD 为 `JOINT_KD × 1.05`。
- `prepare_kp_scale` 与 `center_kd_scale`：默认 `1.1` 与 `1.05`，范围限制在 `0.5–1.2`。
- `command_limit_slack_deg`：默认 `10.0°`，仅放宽回中位命令的软件余量；动作执行仍采用原限位，反馈到位门槛保持 `5.0°`。

### 2. B 顺序测试执行流程

在测试待机完成回中位且反馈到位后按 `B`，日志输出 `FULL B TEST #<编号> START`，顺序执行三个阶段：
1. **阶段 1（关节行程）**：用 `3.0 s` 将全关节平滑移至 `0 rad`，确认到位后执行全关节行程轨迹（参数见 `mod.yaml`：`range_speed_deg_s: 180.0`、`move_sec: 1.5 s`、`hold_sec: 0.2 s`、`tracking_tolerance_deg: 2.0°`），结束后回中位。
2. **阶段 2（扫频振动）**：连续执行 `300 s` 振动测试，结束后回中位。
3. **阶段 3（悬挂跑动）**：持续运行跑动轨迹，直到手动按 `B` 或 `LB+RB+B` 退出（日志记 `SUCCESS`），或触发安全故障（记 `FAILED`）。在阶段 1 或阶段 2 提前人工退出记为 `INCOMPLETE`。

---

## 电机温度与安全保护配置

配置文件位于本目录 `config/`（修改后必须重启运控 Worker 生效）：
- `config/robot_joints.yaml`：按关节名声明 `motor_model`，并通过 `motor_model_counts` 独立声明各型号关节数量（当前共 31 关节：`BXI_50: 10`、`BXI_50L: 4`、`BXI_70: 10`、`BXI_85: 7`）。加载时严格核对引用数量，不符时拒绝启动 B 测试。
- `config/motor_models.yaml`：按型号配置 `temperature.torque_limit_c` 与 `temperature.shutdown_c`（单位 `°C`，前者必须小于后者）。当前预设 `BXI_50`/`BXI_50L` 为 `90 °C`/`105 °C`，`BXI_70`/`BXI_85` 为 `100 °C`/`120 °C`。

保护触发条件（任一触发即锁存故障并切至 `zero_torque`，必须重启运控 Worker 才可重新进入测试）：
- **温度超限**：测试停止阈值为 `torque_limit_c - 15 °C`（`90 °C` 对应 `75 °C` 停止，`100 °C` 对应 `85 °C` 停止；未配置型号默认 `75 °C`）。温度缺失、非数值或超 `0.5 s` 未更新同样锁存故障。
- **反馈与调度超时**：关节反馈超 `0.2 s` 未更新、控制周期中断超 `50 ms` 或命令越过软件限位。
- **IMU 断流**：由 `imu_protection` 接管锁存。

> **注意**
> `shutdown_c` 仅作第二级记录，不由软件执行硬件断电；硬件过温保护由驱动层独立生效。不得将 MuJoCo `ctrlrange` 或 URDF `effort` 直接填作实机电机扭矩规格。
