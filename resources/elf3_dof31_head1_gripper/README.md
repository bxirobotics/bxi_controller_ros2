# elf3_dof31_head1_gripper

本目录提供 ELF3 31 自由度（DoF）叉形支撑头（Head1）+ 双腕夹爪的机器人描述文件（URDF）与 MuJoCo 仿真模型（XML）。模型用于开发机上的 RViz 运动学预览与 MuJoCo 夹爪耦合仿真，通过 ROS 2 `robot_state_publisher` 加载。

---

## 文件清单

| 路径 | 说明 |
| :--- | :--- |
| `urdf/elf3_dof31_head1_gripper.urdf` | 装配完成的整机 URDF（Head1 + 左右双腕夹爪） |
| `urdf/elf3_dof31_head1_gripper.xml` | 配套 MuJoCo MJCF 模型（含从动手指等式约束） |
| `source/robot.urdf` | 夹爪源模型（供网格与命名核对） |
| `launch/display.launch.py` | RViz 预览启动脚本 |
| `rviz/display.rviz` | RViz 默认视图配置 |

---

## 装配与关节自由度

左右两侧夹爪共用 4 个网格文件（连杆与关节分别加 `l_`、`r_` 前缀）：
- `gripper_base.stl`：夹爪壳体。
- `gripper_wrist_adapter.stl`：腕部转接件（腕部安装偏移量 `0.08955 m` 为网格表面估计值，实机装调前必须与实物核对）。
- `gripper_drive_finger.stl`：主动手指。
- `gripper_follower_finger.stl`：从动手指。

关节与自由度说明：
- 整机共 `33` 个独立自由度：本体 `31 DoF` + 左右主动夹爪各 `1 DoF`。
- 每侧夹爪包含固定安装关节 `*_gripper_wrist_mount_joint`、主动滑动关节 `*_gripper_drive_finger_joint`（行程 `0..0.04 m`）与从动滑动关节 `*_gripper_follower_finger_joint`。
- 从动关节通过 URDF `<mimic>` 以相同位移反向联动，不增加独立自由度。

---

## MuJoCo 仿真约束

MuJoCo 不直接执行 URDF 的 `<mimic>` 标签。仿真时加载 `urdf/elf3_dof31_head1_gripper.xml`：模型为每侧从动手指配置等式约束，且仅为主动手指配置电机执行器。

修改 `urdf/elf3_dof31_head1_gripper.urdf` 后，必须同步更新 `urdf/elf3_dof31_head1_gripper.xml` 并重新验证双指耦合运动。

---

## RViz 运动学查看

URDF 内网格采用相对路径，RViz 无法直接解析。`launch/display.launch.py` 会在内存中将路径转为绝对 `file://` URI（不修改磁盘 URDF），将固定坐标系设为 `torso_link`，并开启 `use_mimic_tags` 隐藏从动滑块。

> **注意**
> 当前 `launch/display.launch.py` 第 8 行默认路径指向 `urdf/elf3_gripper.urdf`，与真实文件名 `urdf/elf3_dof31_head1_gripper.urdf` 不一致。运行前请将脚本内路径改为 `urdf/elf3_dof31_head1_gripper.urdf`（或在 `urdf/` 下建立临时符号链接）。

1. 确认开发机已安装 `ros-humble-joint-state-publisher-gui` 与 `ros-humble-rviz2`。
2. 在仓库根目录执行启动命令。
3. 在 `Joint State Publisher` 窗口拖动左右 `*_gripper_drive_finger_joint` 滑块，检查从动手指同步张合。

```bash
# 运行位置：开发机（无需 sudo）
source /opt/ros/humble/setup.bash
ros2 launch "$(pwd)/resources/elf3_dof31_head1_gripper/launch/display.launch.py"
```

不得使用 `urdf_tutorial display.launch.py model:=...` 打开本模型，该入口不转换相对网格路径且默认坐标系不匹配。RViz 仅用于验证运动学关系，物理接触与受力必须在 MuJoCo 中测试。
