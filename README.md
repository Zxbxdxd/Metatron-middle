# Metatron Middle

**[中文部署教程｜环境配置、官方权重、TensorRT、G1 连接与 OneCode 测试](DEPLOYMENT.zh-CN.md)**

首次使用先做[离线收件](DEPLOYMENT.zh-CN.md#package)。构建本机引擎后请查看[受控站点的依赖清单](DEPLOYMENT.zh-CN.md#site)，确认哪些步骤还需要现场发布包。

RSI 3.0 的 G1 真机中间层源码快照，包含 Metatron S0 公共站姿宿主、OneCode v2 收件、实测反馈配对、原生位置提交和退出对账。对应 2026-12-27 台北时间 21:29 的主线资料。

**当前版本完成了本地修订，修订后的真机连续站立尚待复验。** 公开仓库适合源码审阅和无设备测试。网口、地址和 GPU 等现场标识已经替换，模型、运行库、设备配置和控制程序二进制未发布。原有部署校验保留，本仓库不能直接接管机器人。

[部署复盘](development/RSI-3.0-OneCode-20261227/adapter/runtime3/S0_DEPLOYMENT_REVIEW.zh-CN.md) · [仿真与适配契约](development/RSI-3.0-OneCode-20261227/ONECODE_RUNTIME_CONTRACT.zh-CN.md) · [源码范围与版本](RELEASE.md)

## 本次修订

| 模块 | 作用 |
| --- | --- |
| [S0 坐标转换](development/RSI-3.0-OneCode-20261227/adapter/runtime3/s0_frames.hpp) · [Idle](development/RSI-3.0-OneCode-20261227/adapter/runtime3/idle.hpp) | 使用 37 输入策略和独立 FK，分开处理骨盆 IMU、躯干锚点和初始朝向。身体 29 轴使用同一个原生策略 |
| [原生宿主](development/RSI-3.0-OneCode-20261227/adapter/runtime3/station.cpp) · [时间预算](development/RSI-3.0-OneCode-20261227/adapter/runtime3/feedback_budget.hpp) | 核对原始输入、最新实测状态与提交时限。原生策略按接受结果更新历史，额外保持单独记录 |
| [VIO 启动同步](development/RSI-3.0-OneCode-20261227/adapter/runtime3/vio_startup.hpp) · [反馈](development/RSI-3.0-OneCode-20261227/adapter/runtime3/feedback.hpp) | 启动阶段识别不连续观测，原点建立后保留时间、姿态与来源检查 |
| [执行锁与交还](development/RSI-3.0-OneCode-20261227/adapter/runtime3/run_custody.py) | 处理正常退出、异常中断、持锁子进程与遗留标记，保留送达未知的原始结论 |
| [任务包解析](development/RSI-3.0-OneCode-20261227/adapter/runtime3/packages.py) · [能力表](development/RSI-3.0-OneCode-20261227/adapter/runtime3/capabilities.json) | 离线识别握椅、推椅和入炉三种协议，区分按计划 ID 与分段执行的工具 |
| [OneCode 接入](development/RSI-3.0-OneCode-20261227/adapter/runtime3/onecode_entry.py) · [视觉与预演](development/RSI-3.0-OneCode-20261227/adapter/runtime3/aligned.py) | 包含非接触手标初始化、单帧视觉与几何预演逻辑。收件成功不能证明能行走、接触或握稳 |

## 无设备检查

在 Linux 和 Python 3.10 环境核对过。以下命令只检查公开代码、三种工具声明和合成数据。无需 G1、GPU、SDK 或现场凭据。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-offline.txt
.venv/bin/python -IB tools/offline.py
```

也可以只读检查已有的 OneCode v2 ZIP 或目录。将路径换成本地任务包，检查器不执行包内任务。

```bash
.venv/bin/python -IB tools/offline.py --package /path/to/onecode.zip
```

无参数检查覆盖 3 套契约共 12 个不同工具名、34 项模拟依赖检查和 7 项临时文件与执行锁测试。依赖原始设备采样的历史用例未纳入公开检查。原生代码的现场部署还需要独立的模型、软硬件依赖和站点核验。

## 历史证据与限制

| 历史场景 | 已确认策略提交 | 结果 |
| --- | ---: | --- |
| 独立站姿测试 | 737 | 约 14.73 秒，操作员退出，20 次阻尼返回 |
| 非接触抬臂 | 549 | 等待新反馈时中断，阻尼退出未确认 |
| 后续接管 | 41 | 第 252 笔位置写入返回越过时限，送达未知 |

这些记录来自不同构建和支撑条件。图中两次中断均发生在本次修订前。图示质心由运动学模型估计，未测量真实足载。详情见[历史摘要](development/RSI-3.0-OneCode-20261227/adapter/runtime3/evidence/kascb5c2/analysis.json)。

![两次历史试验的躯干、骨盆、质心和踝部目标对照](development/RSI-3.0-OneCode-20261227/adapter/runtime3/evidence/kascb5c2/posture.svg)

## 目录

- [runtime3](development/RSI-3.0-OneCode-20261227/adapter/runtime3) 是当前主线。现场文档描述原有受控工作区。
- [bridge3](development/RSI-3.0-OneCode-20261227/adapter/bridge3) 与 [握椅契约](development/RSI-3.0-OneCode-20261227/adapter/chair_approach_grip) 提供工具路由、参数校验和任务边界。
- [g0001_field](development/RSI-3.0-OneCode-20261227/adapter/g0001_field) 与 [stationary](development/RSI-3.0-OneCode-20261227/adapter/stationary) 保存主线依赖的准备、反馈和早期宿主实现。早期版本的八子步提交规则与当前站姿宿主有区别。
- [src/rsi_code](src/rsi_code) 仅包含该版本 Toolkit 清单绑定的模块。
- [37 输入适配实现](data/hardware/put_cup-20261217/metatron/engine37.cpp) 基于 NVIDIA ProtoMotions，相关许可见 [Apache 2.0](LICENSE-ProtoMotions.md)。

完整源码快照可在仓库根目录用 `sha256sum --check SHA256SUMS` 核验。该清单仅核对公开文件，不授予现场执行权限。
