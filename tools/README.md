# 按 Mod 生成公开发布树

`sanitize_release.py` 不再修改 Python class、状态机 YAML 或模型初始化代码。
它只复制仓库、删除 `mod.yaml` 中声明了 `visibility: protected` 的完整 Mod
目录，并验证所有保留 Mod 的依赖闭包仍然完整。

```bash
python3 tools/sanitize_release.py \
  --out /tmp/public_release \
  --self-check
```

临时额外排除某个公开 Mod：

```bash
python3 tools/sanitize_release.py \
  --exclude com.example.customer_feature \
  --out /tmp/public_release
```

共享推理器或模型应放在没有状态的资源 Mod 中。只要仍有公开 Mod 依赖该资源
Mod，它就会保留；如果公开 Mod 依赖了受保护资源 Mod，生成过程会直接失败。

## 诊断与性能监测工具

进程调度与 ELF3 控制热路径性能监测脚本位于 [`tools/diagnostics/elf3_perf/`](diagnostics/elf3_perf/README.md) 及 [`tools/diagnostics/process_scheduling.py`](diagnostics/process_scheduling.py)。

## 推理 benchmark

自动发现全部模型并测试当前平台可用的 ONNX Runtime、OpenVINO 和 RKNN 后端：

```bash
python3 tools/benchmark/backend_benchmark.py
```

快速检查：

```bash
python3 tools/benchmark/backend_benchmark.py --quick
```

与 Git baseline 比较策略热路径和 Python 内存申请：

```bash
python3 tools/benchmark/inference_benchmark.py --baseline-ref HEAD
```

完整参数和跨平台测试说明见 [`tools/benchmark/README.md`](benchmark/README.md)。
benchmark 脚本纳入 Git；自动生成的 JSON 报告和 RKNN 转换缓存不会纳入 Git。
