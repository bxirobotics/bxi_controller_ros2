# 基础动作 Mod 的 RB+X 走路

RB+X 通过 `btn_1=1` 进入 `normal`。行走和原地站立都使用 `assets/amp_terrain.onnx`，松开摇杆后不再切换到单独的站立模型。该状态读取现有手柄速度，切到导航控制时读取 `/cmd_vel`。

前进上限 1.0 m/s，后退上限 0.6 m/s，手柄（`mod.yaml` 的 `normal_walk`）与 `/cmd_vel`（`normal_state.py`）限制一致。

模型使用 `ELF3_ISAAC_PARAMETERS` 的 29 轴关节映射、PD 参数、`action_scale` 和默认姿态，双侧髋 y / 膝 y / 踝 y 为 −0.3 / 0.6 / −0.3 rad，双肘 y 为 0.6 rad。31 轴布局的两个头部关节继续使用平台默认目标。

`assets/amp_terrain.onnx` 已替换为新的走路模型，文件名保持不变。`assets/dwaq.onnx`（原省力站立模型）保留备用，当前没有状态加载它。
