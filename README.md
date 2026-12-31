# Metatron Middle

## 2026-12-31 仿真一致纯五点通用适配层（`adapter-sim2real`）

新增完全隔离的仿真一致通用真机适配层 [`development/RSI-3.0-OneCode-20261227/adapter-sim2real`](development/RSI-3.0-OneCode-20261227/adapter-sim2real/README.zh-CN.md)，直接内置仿真组官方纯五点翻译层 `purefive/`（`onecode-pure-five/1`，关闭运行期高频五点补偿），配合通用单一 Metatron S0 原生宿主（`native/sim2real-owner` + 8×2.5 ms `TargetRamp`）与仓库内置样例（[`deliveries/d12-purefive-standing-grip`](deliveries/d12-purefive-standing-grip/README.zh-CN.md)、[`onecodes/programs/c0020-chair-push`](onecodes/programs/c0020-chair-push/) 及任意 OneCode v2 ZIP），使其他工作站克隆仓库后即可开始 OneCode 验证与实验。

```bash
# 1. 克隆后零硬件、零私有资产直接校验 purefive 协议与 10,979B prompt 打包
./development/RSI-3.0-OneCode-20261227/adapter-sim2real/sim2real-field.sh --purefive-check

# 2. 放置工作站私有资产并编译本机原生宿主后，即可运行任意 OneCode（D12 / C0020 / --package）
SIM2REAL_GPU_UUID=auto bash development/RSI-3.0-OneCode-20261227/adapter-sim2real/native/build-sim2real.sh
cd development/RSI-3.0-OneCode-20261227/adapter-sim2real
./sim2real-field.sh --check --case D12
./sim2real-field.sh --feet --case D12 --hands-clear --login
```

完整克隆部署、环境变量与多 OneCode 实验指南见 [adapter-sim2real/README.zh-CN.md](development/RSI-3.0-OneCode-20261227/adapter-sim2real/README.zh-CN.md)。

---

**[R1 真机依赖独立部署与无动作自检](FIELD_DEPLOYMENT.zh-CN.md)**　已部署工作站使用 `./check.sh`。首次部署用 `./setup-field.sh --library "$LIBRARY" --kit "$KIT" --wheelhouse "$WHEELS"`。本机加载站位、双臂、视觉载荷和执行器，不接触机器人。

## 2026-12-29 新 OneCode 完整交付

本次同时上传当前 R1 现场适配层源码（`development/RSI-3.0-OneCode-20261227/adapter`，含 V2 注册、W/G 执行前加固、Hold VIO 传输容忍、执行优先数值 advisory 与 A4 空闲 GPU 自动选择），以及 D0280 单帧部署分支 `development/RSI-3.0-OneCode-20261227/adapter-d0281` 和四个新 OneCode 交付/候选：

- [`microwave_open_only` 独立开门 D0306 完整交付](deliveries/d0306-microwave-open-only-r3-512231/)：程序、工具、回执、源码与 50fps 录像 ZIP，附验收 `review.json`。
- [`still_grip` 原地单帧握椅 D0334 Agent 候选](deliveries/d0334-standing-grip-agent-candidate/)：最新 Agent 候选 ZIP、onecode/tools/task、recorded-grip 与 50fps 录像；同一 adapter-d0281 分支已绑定并离线通过。
- [`still_grip` 原地单帧握椅 D0280 完整交付](deliveries/d0280-standing-grip-r3-13316/)：单帧锁定 `locked_target` 直接握椅程序包 ZIP、独立验收 `review.json`、仿真说明与 50fps 录像；真机部署见 [adapter-d0281 复现说明](development/RSI-3.0-OneCode-20261227/adapter-d0281/README.zh-CN.md)。
- [`still_grip` 原地握椅 D0281 对照版完整交付](deliveries/d0281-standing-grip-r3-13316/)：完整程序包 ZIP、独立验收 `review.json` 与 50fps 录像。

详见 [deliveries/README.zh-CN.md](deliveries/README.zh-CN.md)。交付材料与验收记录不等同于真机独立握稳验收；现场边界仍按 `RELEASE.md` 与各入口文档执行。

## 基础版编译与任务加载

**[工作站独立安装、编译与 g0010 完整加载](INDEPENDENT_DEPLOYMENT.zh-CN.md)**　适用于已有同版模型和原生开发库的工作站。无需复制原始 Python 工作区。下面的例子只做编译和 CPU 校验，私有交付材料的导入见教程第 4 节。

```bash
./install.sh
./deploy.sh --configure --import-assets "$HOME/metatron-v1/real-ws4" --build --check
./run.sh --onecode g0010 --check
```

只读源程序显示 `catalog_only`。原版任务包、闭合证明和场景齐全时显示 `closed_simulation`。两者均不启动机器人或执行推理。没有资产库时请使用下方快速检查。

**[从零复现 OneCode 与部署 R1](REPRODUCE.zh-CN.md)** · [六个程序与八份仿真记录](onecodes/README.md) · [版本索引](onecodes/index.json)

在 Linux 和 Python 3.10 环境中，从仓库根目录运行下列命令。第一条会校验文件，在独立的 `.venv` 安装或复用离线检查依赖，并核对六份程序、已封存结果和适配层。无需 GPU 或机器人。

```bash
bash tools/quickstart.sh
.venv/bin/python -IB tools/offline.py --onecode g0010
```

| 推荐 OneCode | 原始独立仿真结果 | 公开适配范围 |
| --- | --- | --- |
| [g0010 走近握椅](onecodes/programs/g0010-ready-grip) | 双手接触 144/144，保持握持 | R1 专用四工具声明匹配。提供[完整握椅分支](development/RSI-3.0-OneCode-20261227/adapter/r1/FULL_GRIP.zh-CN.md)的源码，原始现场包与设备绑定另备 |
| [c0020 推椅停车](onecodes/programs/c0020-chair-push) | 轮座推进 2.0577 m，释放后停稳 6.24 s | runtime3 识别八工具协议，未开放真机推行 |
| [d0030 原地右手提杯](onecodes/programs/d0030-right-lift) | 杯心末态上升 94.76 mm，持稳 2.08 s | 七工具静态收件，限提杯阶段，未绑定真机执行端 |

也可以将编号换为 `g0001`、`c0006`、`c0012` 或 `all`。只有标准库时用 `python3 -IB onecodes/verify.py` 核对历史证据。所有结果均来自开发仿真。公开仓库没有分发完整仿真宿主、轨迹和现场运行包，不能由这些样本推断泛化成功率。详见[适用范围与复现条件](REPRODUCE.zh-CN.md#catalog)。

**[中文部署教程｜环境配置、官方权重、TensorRT、G1 连接与 OneCode 测试](DEPLOYMENT.zh-CN.md)**

首次使用先做[离线收件](DEPLOYMENT.zh-CN.md#package)。构建本机引擎后请查看[受控站点的依赖清单](DEPLOYMENT.zh-CN.md#site)，确认哪些步骤还需要现场发布包。

**2026-12-28 · R1 适配层更新**　[R1 自然垂臂握椅](development/RSI-3.0-OneCode-20261227/adapter/r1/README.zh-CN.md)接入 `R1-level-measured/1` 站立目标。接管时保留实测朝向，归正躯干目标的俯仰与侧倾。首次成功提交后，站姿保持和后续动作沿用同一参考。公共宿主继续使用 37 输入 Metatron S0、29 轴原生策略和真实提交历史。

本次同步还包括[动作确认与按需张手](development/RSI-3.0-OneCode-20261227/adapter/r1/CONFIRMATION.zh-CN.md)、[双踝时序复核和异步回执](development/RSI-3.0-OneCode-20261227/adapter/r1/STANCE_TIMING.zh-CN.md)、同侧髋部外展路径检查和断线重连后的依赖核对。仿真的站立数据不能证明真机握椅成功。现场协议与测试依赖详见[发布范围](RELEASE.md)。

| 入口 | 本次发布的源码 | 核验边界 |
| --- | --- | --- |
| [onecode-live.sh](development/RSI-3.0-OneCode-20261227/adapter/onecode-live.sh) | 站姿、任务包检查、g0001 非接触初始化和预演，新增常驻读端与视觉会话管理 | 常驻服务复用进程，每次仍须取得新反馈。历史上两轮抬手触发角度保护，见[复核记录](development/RSI-3.0-OneCode-20261227/adapter/runtime3/RESIDENT_AND_ANGLE.zh-CN.md) |
| [r1-chair.sh](development/RSI-3.0-OneCode-20261227/adapter/r1-chair.sh) | g0010 站姿、外展预演、双手入镜、换站及握持工具、分阶段回执 | `--to-view` 仅到第二次观测。完整任务依赖现场绑定和外部任务包，仍需独立握稳判定 |
| [teleop-trial.sh](development/RSI-3.0-OneCode-20261227/adapter/teleop-trial.sh) | 原地双手参考与双臂 IK 对照实验 | 单独构建和验证，不替换 S0 或 R1 的控制流程 |

**这是脱敏源码快照。** 公开包不含现场网络配置、原始传感器流、完整任务包、权重、TensorRT 引擎或运动二进制。原部署身份与安全检查保留，各入口的承托条件、授权和验收范围不能互换。本次发布验证不涉及机器人。

[部署复盘](development/RSI-3.0-OneCode-20261227/adapter/runtime3/S0_DEPLOYMENT_REVIEW.zh-CN.md) · [仿真与适配契约](development/RSI-3.0-OneCode-20261227/ONECODE_RUNTIME_CONTRACT.zh-CN.md) · [源码范围与版本](RELEASE.md)

## 公共模块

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

无参数检查覆盖 runtime3 的 3 套契约及独立 R1 工具声明，共 12 个不同工具名，另执行 34 项模拟依赖检查和 7 项临时文件与执行锁测试，再逐一核对六份内置程序。依赖原始设备采样的历史用例未纳入公开检查。清点现场依赖可用 `python3 -IB tools/check_site.py --details`。各清单的预期差异见[站点文件核对](REPRODUCE.zh-CN.md#install)。

同名 `chair_approach_grip` 的 g0001 与 g0010 使用不同的工具摘要。`protocol_known` 只反映 runtime3 注册表。`r1_tool_schema_match` 只核对 [R1 工具声明](development/RSI-3.0-OneCode-20261227/candidates/ready_grip/tools.json)及任务 ID，未核对现场执行权、仿真闭合凭据和安装资格。

另有 5 项常驻进程通信测试，使用临时目录中的模拟服务与 Unix 套接字，无需 G1、DDS、SSH 或 GPU。只在支持本机 Unix 套接字的 Linux 环境单独运行。

```bash
.venv/bin/python -IB development/RSI-3.0-OneCode-20261227/adapter/runtime3/tests/test_resident.py -v
```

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
