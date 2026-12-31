# D12 纯五点原地双手握椅 OneCode 示例（`onecode-pure-five/1`）

本目录收录自仿真组 `RSI3-PureFive-Deploy-20261230` 的公开纯文本/JSON 样例、工具契约、接口说明书与文件校验清单，用于配合
[`development/RSI-3.0-OneCode-20261227/adapter-sim2real`](../../development/RSI-3.0-OneCode-20261227/adapter-sim2real/README.zh-CN.md)
实现克隆即用的零硬件自检与原地握椅 OneCode 实验。

- **程序与工具契约**：`example/OneCode.json`、`example/tools.json`、`example/OneCode.zh-CN.md`
- **最小编译采样样例**：`example/request-30.json` / `state-30.json`、`example/request-46.json` / `state-46.json`、`example/d12.json`、`example/binding-inputs.json`、`example/onecode-requests.json`
- **协议与宿主排障文档**：[PUREFIVE_README.zh-CN.md](PUREFIVE_README.zh-CN.md)、[PUREFIVE_HOST.zh-CN.md](PUREFIVE_HOST.zh-CN.md)
- **完整性清单**：`SHA256SUMS`（覆盖仓库内置的 62 个 `purefive/` 模块与本目录 10 个 `example/` 文件，不含 386 MB 原版 ONNX 权重与大体积 `.npz` 轨迹）

## 快速验证

```bash
./development/RSI-3.0-OneCode-20261227/adapter-sim2real/sim2real-field.sh --purefive-check
```
