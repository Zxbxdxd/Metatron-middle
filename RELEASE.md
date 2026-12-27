# 公开快照的范围

本次发布从 RSI 3.0 工作区按文件选择，保留工作区相对目录，便于核对原始源码与依赖。以 [runtime3 的部署复盘](development/RSI-3.0-OneCode-20261227/adapter/runtime3/S0_DEPLOYMENT_REVIEW.zh-CN.md)为主要现场说明。原开发文档中部分附件仅在原工作区存在，公开版将这些链接改为文字。

## 原始身份

- 原始 [runtime.sha256](development/RSI-3.0-OneCode-20261227/adapter/runtime3/runtime.sha256) 文件摘要为 `56eefefa52822d6130d672d4f70221625a0501634842552d371f6a24a65a6ac7`。
- 原始 [toolkit.sha256](development/RSI-3.0-OneCode-20261227/adapter/runtime3/toolkit.sha256) 文件摘要为 `8eea992083b4fff7a6707ed919d73d0d29371092fea1204c8aa6ef7dac30f3d3`。
- [robot37.json](data/hardware/put_cup-20261217/metatron/robot37.json) 记录关节顺序、动作映射、版本和模型摘要，不包含神经网络权重。

原始部署清单按原件保存，用于追溯完整部署。它们引用未公开的资产和原现场文件，不能当作本公开快照的完整性检查。仓库根目录的 `SHA256SUMS` 覆盖本次发布的文件。现场绑定与历史证据不能通过重算公开摘要恢复。

## 公开版处理

- 仅对发布副本替换原现场的网络地址、接口、GPU UUID、主机账号、专用端口及路径等参数。示例地址和硬件标识均不能作为部署配置。
- 保留公共站姿、OneCode、依赖检查和交还逻辑以及本地测试源码。原始运行入口仍校验部署清单，缺少经核对的依赖时应中止。
- 不包含凭据、原始命令和传感器序列、相机图像、模型权重、ONNX、TensorRT 引擎、编译产物、设备 SDK、并行开发副本、其他项目或历史压缩包。
- C++ 现场宿主依赖与登记模型匹配的 ProtoMotions、TensorRT、CUDA、MuJoCo、Unitree SDK2、CycloneDDS 和站点配置。原始 C++ 回归中的部分用例需要未公开的历史采样。仓库提供离线检查入口与原有检查摘要，不能据此认定硬件已通过验收。
- NVIDIA 衍生引擎文件已按 37 输入契约调整，保留原版权和许可声明。上游见 [NVlabs/ProtoMotions](https://github.com/NVlabs/ProtoMotions)。附带的 Apache 2.0 文本适用于相应的上游及其衍生文件，未为其他项目源码另行指定许可。
