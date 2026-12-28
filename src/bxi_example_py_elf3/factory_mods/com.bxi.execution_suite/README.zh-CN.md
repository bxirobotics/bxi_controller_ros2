# com.bxi.execution_suite（ELF3 动作精度测试 Mod）

本目录是 ELF3 产线工厂模式下的动作跟踪评测扩展模块（Mod），用于在实机或仿真中回放 CXK、SONIC 06 与 SONIC 11 动作并自动生成关节跟踪误差报告。模块位于 `src/bxi_example_py_elf3/factory_mods/com.bxi.execution_suite/`，运行在主控板（或开发机仿真）上，依赖 `com.bxi.basic_actions` 与 `com.bxi.suspended_tests`。

---

## 启用方式

> **警告**
> 动作精度测试属于产线工厂模式功能。实机运行前必须确保机器人四周留出足够净空，并备好急停按钮。

本 Mod 已内置在 `factory_mods/` 中，无需手动复制到 `mods/`。

1. 在主控板切换至工厂模式（启用 `example_factory_hw.launch.py`）。
2. 按手柄 Start 键或通过 App 上电启动运控。
3. 评测完成后切回正式用户模式。

```bash
# 运行位置：主控板（脚本内部调用 sudo）
# 切换至工厂模式
bash /opt/bxi/bxi_controller_ros2/script/switch_test_pro.sh

# 评测结束后切回正式用户模式
bash /opt/bxi/bxi_controller_ros2/script/switch_usr_pro.sh
```

---

## 手柄触发按键

仅在走路状态（`com.bxi.basic_actions/normal` 或 `com.bxi.suspended_tests/forward_back`）下允许触发：

| 组合键 | 对应信号槽 | 动作 |
| :--- | :--- | :--- |
| `LT+RT+A` | `btn_10=31` | 启动 CXK 跟踪测试 |
| `LT+RT+X` | `btn_10=33` | 启动 SONIC 06 跟踪测试（`ndance-1`，`1034` 帧，`20.68 s`） |
| `LT+RT+Y` | `btn_10=34` | 启动 SONIC 11 跟踪测试（`ndance-2`，`769` 帧，`15.38 s`） |
| `RB+X` | `normal` | 中止当前测试并返回 `normal` |
| `RB+A` 或 `LB+RB+B` | `zero_torque` | 紧急进入零力矩模式 |

每次只执行一个动作，经 `0.3 s` 平滑过渡进入，按 `50 Hz` 回放，结束后自动返回 `normal`。

---

## 模型资产与环境变量

本目录已内置参考动作与模型权重（`assets/cxk` 与 `assets/sonic`），校验信息记录在 `assets/selection.json`。按需可以使用以下环境变量覆盖：

| 环境变量 | 说明 |
| :--- | :--- |
| `BXI_CXK_ROOT` | 覆盖 CXK 模型根目录（必须含 `assets/cxkv5.npz` 与 `assets/cxkv5_15k.onnx`） |
| `BXI_SONIC_ROOT` | 覆盖 SONIC 模型根目录（必须含 `policy.py` 与 `assets/`） |
| `BXI_EXECUTION_SUITE=1` | 启动时预加载全部三个模型；未设置时在首次触发对应动作时按需加载 |
| `ELF3_EVAL_OUTPUT` | 覆盖评测报告输出根目录（硬件默认 `/var/log/bxi_log/execution_eval`，仿真默认 `~/.ros/execution_eval`） |

> **注意**
> 修改或替换模型目录时，必须保持模型权重与解码器版本配对。输出目录必须对控制器运行用户可写。

---

## 自动记录与报告输出

触发动作时，Mod 自动启动只读记录器，独立订阅最终电机指令、关节反馈、电机温度与状态机事件。动作结束后在后台生成以下产物：
- `report.html`：交互式可视化报告（支持筛选动作段、关节与对比曲线）。
- `report.json` 与 `metrics.csv`：逐关节计算“实际 − 模型”、“实际 − 指令”与“指令 − 模型”误差指标。
- `aligned.npz`：对齐后的原始时序数据。
- `session_*/run_*/report_status.json`：记录本次报告的绝对路径与结论状态。

记录器按 ROS 观察时间戳与周期边界严格匹配单发布者指令；遇到缺失或时序含糊周期时，模型误差项留空而保留指令与反馈对比。默认筛查门槛位于 `evaluation/elf3_eval/acceptance.py`，超限仅记录进报告，不中断回放；温度、姿态与反馈故障仍由底层保护逻辑接管。
