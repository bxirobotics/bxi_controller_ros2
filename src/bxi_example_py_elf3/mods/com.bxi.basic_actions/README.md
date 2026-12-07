# 基础动作 Mod 的 RB+X 走路与省力站立

RB+X 通过 `btn_1=1` 进入 `normal`。该状态读取现有手柄速度，切到导航控制时读取 `/cmd_vel`。前进、横移或转向指令任一非零时使用 `assets/amp_terrain.onnx`，三个分量连续为零 0.3 秒后使用 `assets/dwaq.onnx`。

两个模型在启动时加载。每次切换都在 `normal` 内，以最近下发的关节位置为起点，在 0.3 秒内平滑过渡到新模型实时目标。每周期持续输出 MIT 控制帧，KP/KD 沿用 normal，目标速度和前馈力矩均为零。省力模型预热或推理异常时回到走路模型。

两个模型复用 normal 的 29 轴关节映射、默认姿态、PD 参数和 `action_scale`。31 轴布局的两个头部关节继续使用平台默认目标。ONNX 模型随 Mod 一起安装，运行时按现有推理后端选择规则加载。

在加载 ROS 2 和 example 安装环境后，可从 Mod 根目录运行切换回归。

```bash
python3 -m pytest -q tests/test_normal_policy_switch.py
```
