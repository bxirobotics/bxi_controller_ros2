# tools 运维、发布与测试工具集

本目录存放运控仓库的辅助脚本，覆盖公开发布树裁剪、RKNN 模型批量转换、推理基准测试、实机性能采集、MuJoCo 惯量同步与串口别名生成。脚本主要在开发机或主控板命令行运行，按需加载 ROS 2 环境。

---

## 工具总览

| 路径 | 运行位置 | 用途 |
| :--- | :--- | :--- |
| `sanitize_release.py` | 开发机 / CI | 按 `mod.yaml` 的 `visibility: protected` 裁剪受保护 Mod 并生成公开发布树 |
| `build_rknn_release.py` | 开发机 / ARM64 构建机 | 校验或批量构建 `src/bxi_example_py_elf3/mods/` 下的 RK3588 RKNN 模型与 `.rknn.build.json` 契约 |
| `remote_motion_test.py` | 开发机 / 主控板 | 独立 CLI 脚本，发布交替 `motion_commands` 测试指令（无需构建 `remote_py_test` 包） |
| `sync_mujoco_inertials.py` | 开发机 | 将 URDF 中的连杆惯量同步到 `elf3.xml` 与 `elf3_hand.xml` |
| `udev.sh` | 主控板 / 开发机（需 sudo） | 交互式 USB 设备 udev 别名规则生成助手 |
| [`benchmark/`](benchmark/README.md) | 开发机 / 主控板 | ONNX Runtime、OpenVINO、RKNN 后端基准、INT8 校准与框架热路径基准 |
| [`diagnostics/elf3_perf/`](diagnostics/elf3_perf/README.md) | 主控板（需 sudo） | ELF3 实机 A/B 内核与控制热路径性能采集套件 |
| `diagnostics/process_scheduling.py` | 主控板 / 开发机 | 无侵入查看运控进程树各线程 CPU 亲和性、调度策略与实时优先级 |

---

## 常用命令

### 1. 生成公开发布树（开发机，无需 sudo）

`sanitize_release.py` 复制仓库、删除声明了 `visibility: protected` 的完整 Mod 目录（例如 `com.bxi.back_flip`），并校验剩余 Mod 的依赖闭包完整性。若公开 Mod 依赖受保护 Mod，脚本直接报错退出。

```bash
# 运行位置：开发机仓库根目录（无需 sudo）
python3 tools/sanitize_release.py --out /tmp/public_release --self-check

# 额外排除指定公开 Mod
python3 tools/sanitize_release.py --exclude com.example.custom_mod --out /tmp/public_release
```

### 2. 校验与构建 RKNN 模型（开发机或构建机，无需 sudo）

```bash
# 运行位置：开发机仓库根目录（无需 sudo）
# 仅校验现有 .rknn 与 .rknn.build.json 契约
python3 tools/build_rknn_release.py --check

# 重新转换全部内置模型（需已安装 rknn-toolkit2==2.3.2）
python3 tools/build_rknn_release.py --force-rebuild
```

### 3. 运行推理基准与性能诊断

```bash
# 运行位置：开发机或主控板（无需 sudo）
# 快速评测当前平台可用的推理后端
python3 tools/benchmark/backend_benchmark.py --quick

# 与 Git 基线对比策略热路径耗时与内存分配
python3 tools/benchmark/inference_benchmark.py --baseline-ref HEAD

# 查看运行中运控线程的绑核与实时调度状态
python3 tools/diagnostics/process_scheduling.py --match 'bxi_example_py_elf3'
```

详细参数分别见 [`benchmark/README.md`](benchmark/README.md) 与 [`diagnostics/elf3_perf/README.md`](diagnostics/elf3_perf/README.md)。自动生成的 JSON 报告与 RKNN 转换缓存均被 `.gitignore` 忽略。
