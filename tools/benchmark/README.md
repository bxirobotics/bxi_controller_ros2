# 推理与控制框架基准测试（tools/benchmark）

本目录提供模型推理后端基准、RKNN INT8 真实数据校准量化、策略热路径回归对比与控制框架周期开销测试工具。脚本可运行在开发机（x86_64）或主控板（RK3588 ARM64）上，报告默认写入被 Git 忽略的 `tools/benchmark/results/` 目录。

---

## 1. 全后端推理基准（`backend_benchmark.py`）

脚本无需设置 `PYTHONPATH`，自动发现 `src/` 下全部 `.onnx` 模型，在隔离子进程中依次测试 ONNX Runtime、OpenVINO（含 `AUTO`）与已存在的 RKNN 产物。以首个成功后端为数值参考，输出最大/平均绝对误差、RMSE、相对 L2 误差与余弦相似度。

```bash
# 运行位置：开发机或主控板仓库根目录（无需 sudo）
# 完整测试全部模型与可用后端
python3 tools/benchmark/backend_benchmark.py

# 快速冒烟检查
python3 tools/benchmark/backend_benchmark.py --quick

# 指定单个模型或外部目录
python3 tools/benchmark/backend_benchmark.py \
  src/bxi_example_py_elf3/mods/com.bxi.basic_actions/assets/model_normal.onnx

# 指定预热与迭代次数，输出到指定 JSON
python3 tools/benchmark/backend_benchmark.py \
  --warmup 500 --iterations 10000 \
  --json tools/benchmark/results/my-platform.json

# 指定动态维度或输入范围
python3 tools/benchmark/backend_benchmark.py path/to/model.onnx \
  --shape images=1,3,224,224 \
  --input-range obs_history=-1,1
```

ONNX Runtime 后端支持通过环境变量 `BXI_ONNX_INTRA_OP_THREADS`（正整数，默认 `4`）控制算子内线程数，并已关闭线程自旋等待。跨平台对比报告时，必须保持机器空闲、供电模式与测试参数一致。

### RKNN 转换基准（x86_64 转换，RK3588 执行）

转换默认输出到 benchmark 缓存目录，不改动源码目录：

```bash
# 运行位置：已安装 rknn-toolkit2==2.3.2 的 x86_64 开发机（无需 sudo）
PYTHONNOUSERSITE=1 \
BXI_RKNN_CONVERT_ON_LOAD=rk3588 \
python3 tools/benchmark/backend_benchmark.py --rknn-target rk3588

# 需要保留额外循环状态输出时显式声明 --rknn-output
BXI_RKNN_CONVERT_ON_LOAD='{"target":"rk3588","force_rebuild":true}' \
python3 tools/benchmark/backend_benchmark.py path/to/model.onnx \
  --rknn-target rk3588 \
  --rknn-output actions \
  --rknn-output recurrent_state
```

将缓存中的 `.rknn` 与 `.rknn.build.json` 原子安装到对应 ONNX 同目录：

```bash
# 运行位置：开发机仓库根目录（无需 sudo）
# 先预览，确认后再正式安装
python3 tools/benchmark/install_rknn_cache.py --dry-run
python3 tools/benchmark/install_rknn_cache.py
```

---

## 2. 真实输入采样与 INT8 量化（`collect_calibration.py` + `quantize_rknn.py`）

> **注意**
> 严禁使用随机张量校准控制策略。采集脚本会在推理线程复制预处理后的张量，仅用于生成校准集，不得与实机延迟评测同时运行。

1. 在主控板或仿真机启动采集包装器，遍历目标模型的代表性动作状态（采集至少 `100` 条样本）：

```bash
# 运行位置：主控板或开发机（无需 sudo；实机运行须遵守安全规范）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source ./install/setup.bash

python3 tools/benchmark/collect_calibration.py \
  --output /tmp/bxi_rknn_calibration \
  --every 5 \
  --max-samples 500 \
  --skip-first 10 \
  -- ros2 launch bxi_example_py_elf3 example_demo_hw.launch.py
```

2. 将 `/tmp/bxi_rknn_calibration` 复制到安装有 `rknn-toolkit2` 的 x86_64 开发机，先校验样本契约，再生成并原子安装 W8A8 产物：

```bash
# 运行位置：x86_64 开发机（无需 sudo）
# 仅校验输入数量、顺序、维度、float32 与有限值
python3 tools/benchmark/quantize_rknn.py \
  src/bxi_example_py_elf3/mods/com.bxi.basic_actions/assets/model_normal.onnx \
  --calibration-root /path/to/bxi_rknn_calibration \
  --validate-only

# 生成 W8A8 量化 RKNN 并原子安装至 ONNX 同目录（可选 --algorithm mmse 或 --quantized-dtype w8a16）
PYTHONNOUSERSITE=1 python3 tools/benchmark/quantize_rknn.py \
  src/bxi_example_py_elf3/mods/com.bxi.basic_actions/assets/model_normal.onnx \
  --calibration-root /path/to/bxi_rknn_calibration \
  --install
```

运行期若 `.rknn.build.json` 的 ONNX 摘要或输入输出契约与 `ModelSpec` 不一致，框架自动拒绝该缓存并回退至 OpenVINO 或 ONNX Runtime。

---

## 3. 策略热路径、关节映射与框架开销基准

```bash
# 运行位置：开发机或主控板仓库根目录（无需 sudo）
# 1. 与指定 Git 提交对比策略热路径耗时与 Python 内存分配
python3 tools/benchmark/inference_benchmark.py --baseline-ref HEAD

# 2. 测量 29/31 自由度观测映射与多源指令合成热路径
python3 tools/benchmark/joint_mapping_benchmark.py \
  --json tools/benchmark/results/joints-my-platform.json

# 3. 测量框架固定周期开销（不含模型推理耗时）
source /opt/ros/humble/setup.bash
python3 tools/benchmark/framework_performance.py \
  --json tools/benchmark/results/framework-my-platform.json
```

控制时序与日志审计回归测试：

```bash
# 运行位置：开发机或主控板（无需 sudo）
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
python3 -m pytest -q src/bxi_rl_framework/test/test_control_timing_and_logging_audit.py
```

---

## 4. 在线进程调度检查（`process_scheduling.py`）

无侵入读取主控进程树各线程的最后运行核、亲和性、`SCHED_*` 策略、实时优先级、上下文切换与 CPU 迁移次数：

```bash
# 运行位置：主控板或开发机（无需 sudo）
# 按 PID 连续采样 10 次（间隔 1 s）并导出 JSON
python3 tools/diagnostics/process_scheduling.py \
  --pid <PID> --count 10 --interval 1 \
  --json tools/benchmark/results/scheduling-my-platform.json

# 按正则自动匹配唯一进程
python3 tools/diagnostics/process_scheduling.py --match 'bxi_example_py_elf3'
```
