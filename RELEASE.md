# 公开快照的范围

**[R1 真机依赖独立部署与无动作自检](FIELD_DEPLOYMENT.zh-CN.md)**　已部署工作站使用 `./check.sh`。首次部署用 `./setup-field.sh --library "$LIBRARY" --kit "$KIT" --wheelhouse "$WHEELS"`。本机加载站位、双臂、视觉载荷和执行器，不接触机器人。

本版发布 104 个按字节固定的公共运行源码文件，并提供私有增量包导出、导入和独立依赖自检。RPent、ProtoMotions Python 运行材料、模型、现场资料与闭合记录按内部授权提供。

## 独立工作站部署

[独立部署入口](INDEPENDENT_DEPLOYMENT.zh-CN.md)包括本地依赖安装、模型和网格的定向复制、19 个原生目标的构建、CPU 输入核对以及 g0010 加载。原始 R1 站点清单保持不变。公开启动脚本在缺少原始工作区时仅提供独立验证。已编译的宿主、GPU 标识、站点配置、私有任务包、闭合文件与 MJB 均不提交。

`portable/rsi_sim2real` 采用原项目 r08 中的五个参考模块及部署版 IO 工具，供独立的参考构造和校验使用。调用者须自行提供有使用权且摘要匹配的 SDK、模型与库。

本次发布从 RSI 3.0 工作区按文件选择，保留工作区相对目录，便于核对原始源码与依赖。以 [runtime3 的部署复盘](development/RSI-3.0-OneCode-20261227/adapter/runtime3/S0_DEPLOYMENT_REVIEW.zh-CN.md)为主要现场说明。原开发文档中部分附件仅在原工作区存在，公开版将这些链接改为文字。

## 2026-12-31 仿真一致纯五点通用适配层（`adapter-sim2real`）

- 新增 `development/RSI-3.0-OneCode-20261227/adapter-sim2real/`：内置官方纯五点翻译层 `purefive/`（62 个模块，按 `onecode-pure-five/1` 校验和固定）、3 进程隔离桥接（`host_runner` / `worker_runner` / `native_bridge`）、通用单一 Metatron S0 原生宿主源码（`native/sim2real_station.cpp` + `target_ramp.hpp` + `build-sim2real.sh`）及通用 OneCode v2 包加载器。
- 新增 `deliveries/d12-purefive-standing-grip/`：收录 `RSI3-PureFive-Deploy-20261230` 的 D12 纯五点示例程序、工具契约、最小编译采样请求与说明文档（不含大体积 ONNX 权重与 `.npz` 轨迹）。
- 提供零硬件公开自检入口 `./sim2real-field.sh --purefive-check`，并在 `config.py` / `package_loader.py` / `sim2real-field.sh` / `native/build-sim2real.sh` 中增加便携路径回退与环境变量覆盖，方便独立工作站从 Git 克隆后快速部署和运行任意 OneCode 实验。所有已编译 ELF 二进制、`.pkg_cache/`、ONNX/TensorRT 引擎及现场回执仍不进入 Git。

## 2026-12-29 D0280 单帧真机部署分支

- 新增 `development/RSI-3.0-OneCode-20261227/adapter-d0281`：D0280 首帧椅背锁定（`rim_width.wide_fit` 宽度/一致性检查降 advisory）、单帧握椅预演 `static_chair_with_live_bilateral_fk`、执行优先数值提示、启动张手与原生 FixedSupport Raise/G 数值 advisory、A4 任意空闲 GPU 常驻切换；部署与复现步骤见该目录 `README.zh-CN.md`。
- 同步主线 `adapter`：`view_depth` 清理后点云子集校验、`runtime3/resident_vision.py` 空闲 GPU 自动切换与进度记录；其他 D0281 固定站位路径保持兼容。
- 新增 D0280 完整交付目录 `deliveries/d0280-standing-grip-r3-13316/`（ZIP SHA-256 `27feab7118ccf16a51152abafd309ba0b65db3865d016e2e33db0022a14c69dc`）。真机独立握稳验收仍未知，源码与离线证据不构成真机通过。

## 2026-12-28 适配层快照

### 通过开发仿真的 OneCode 目录

原始导出 `RSI-3.0-Passed-OneCodes-20261228.zip` 的 SHA-256 为 `ff6cf373bf83658dcb37bc8e20ae21f5a841e13e852af2bf89ab2a1f078f3ecb`。公开版把解压目录保存为 [onecodes/](onecodes/README.md)，79 个文件逐字节保留，包括内层摘要清单及换行属性。GitHub 整仓下载包与该原始导出是两种不同的压缩文件。

本次包括 g0010、c0020、d0030 和历史 g0001、c0006、c0012。八份记录属于开发仿真，没有重新运行物理仿真，没有独立的示范时限通过结论。d0030 的阶段审核仅适用于原地提杯。详见[版本和证据说明](REPRODUCE.zh-CN.md#catalog)。

公开版 [packages.py](development/RSI-3.0-OneCode-20261227/adapter/runtime3/packages.py) 增加了对 D01 字符串来源的受限解析，核对任务名和完整工具摘要，并限定为仿真输入。保留原站点的注册表、身份清单和运动权限。公开副本与原清单的差异可用 [check_site.py](tools/check_site.py) 核对。[快速检查](tools/quickstart.sh)只处理公开依赖和离线材料。

### R1 站立与入镜

- 现场参考进程使用 [FieldLane](development/RSI-3.0-OneCode-20261227/adapter/r1/reference.py) 与[归正目标](development/RSI-3.0-OneCode-20261227/adapter/r1/torso_target.py)，保留实测输入和提交历史。用于核对首帧的仿真张量及原始传感器样本未随源码分发。
- [R1 执行说明](development/RSI-3.0-OneCode-20261227/adapter/r1/README.zh-CN.md)记录按需张手、50 秒分段确认、起姿变化后撤回未执行的外展计划及断线重连核查。入镜限定模式禁用换站和握持。
- [双踝时序与控制线程](development/RSI-3.0-OneCode-20261227/adapter/r1/STANCE_TIMING.zh-CN.md)介绍独立反馈复核、外展离开同侧髋部的判定和异步回执。原始运行清单对应受控部署环境，公开副本继续使用示例站点标识。
- 新增的 `tests/model-start-O.json` 是用于网格测试的仿真姿态。带有本地归档、仿真平台或原生 SDK 依赖的测试只提供源码。公开检查仍使用根目录的 `tools/offline.py`。

### 共享模块与发布边界

- [R1](development/RSI-3.0-OneCode-20261227/adapter/r1/README.zh-CN.md) 和 [Teleop](development/RSI-3.0-OneCode-20261227/adapter/teleop_trial/README.zh-CN.md) 是独立入口。Teleop 的双臂 IK 对照只限该入口。R1 采用独立的包身份、起姿与设备范围，不能套用旧 g0001 的证明。
- [常驻服务及角度复核](development/RSI-3.0-OneCode-20261227/adapter/runtime3/RESIDENT_AND_ANGLE.zh-CN.md)保留分阶段汇总与分析代码，未发布逐帧数据和现场图像。R1 的安装几何仅描述原安装方式，换设备时需重新核验。
- R1 所需的原始任务 ZIP、仿真运行目录与完整站点依赖由部署方单独管理。Teleop 的 nlohmann/json 3.10.5 仅提供头文件校验清单，不重复分发第三方源码。现场回归的原始输入不在本仓库。
- 公开版新增 R1 静态工具摘要对照，独立于现场执行器及其准入判断。应用代码中的现场绑定仍使用原始清单，脱敏副本不能直接通过现场校验。

## 原始身份

- [R1 运行清单](development/RSI-3.0-OneCode-20261227/adapter/r1/runtime.sha256) 文件摘要为 `b6bde9ad5381907c3a44eaa711e74810ce1d6707bb6229e19ea8965b7eb687e2`。已同步 [g0010 完整握椅入口](development/RSI-3.0-OneCode-20261227/adapter/r1/FULL_GRIP.zh-CN.md)、分阶段回读和对应测试源码。未宣称实机握稳验收通过。
- [Teleop 运行清单](development/RSI-3.0-OneCode-20261227/adapter/teleop_trial/runtime.sha256) 文件摘要为 `3c1721a01c84e7757049da8f50402389de0c07772c8788fef1fc08db2c481c5a`。

- 原始 [runtime.sha256](development/RSI-3.0-OneCode-20261227/adapter/runtime3/runtime.sha256) 文件摘要为 `84282a11e2d1a609785c496e7d453cc08d600d5b3ceb3d5f77fdda55270f4e00`。
- 原始 [toolkit.sha256](development/RSI-3.0-OneCode-20261227/adapter/runtime3/toolkit.sha256) 文件摘要为 `1abfb9cbf10cd767a635d3d030bd9f9c9fc6c6694b06b2dfde01a458fec2fa38`。
- [robot37.json](data/hardware/put_cup-20261217/metatron/robot37.json) 记录关节顺序、动作映射、版本和模型摘要，不包含神经网络权重。

原始部署清单按原件保存，用于追溯完整部署。它们引用未公开的资产和原现场文件，不能当作本公开快照的完整性检查。仓库根目录的 `SHA256SUMS` 覆盖本次发布的文件。现场绑定与历史证据不能通过重算公开摘要恢复。

## 公开版处理

- 仅对发布副本替换原现场的网络地址、接口、GPU UUID、主机账号、专用端口及路径等参数。示例地址和硬件标识均不能作为部署配置。
- 保留公共站姿、OneCode、依赖检查和交还逻辑以及本地测试源码。原始运行入口仍校验部署清单，缺少经核对的依赖时应中止。
- 不包含凭据、原始命令和传感器序列、相机图像、模型权重、ONNX、TensorRT 引擎、编译产物、设备 SDK、并行开发副本、其他项目或历史压缩包。
- C++ 现场宿主依赖与登记模型匹配的 ProtoMotions、TensorRT、CUDA、MuJoCo、Unitree SDK2、CycloneDDS 和站点配置。原始 C++ 回归中的部分用例需要未公开的历史采样。仓库提供离线检查入口与原有检查摘要，不能据此认定硬件已通过验收。
- NVIDIA 衍生引擎文件已按 37 输入契约调整，保留原版权和许可声明。上游见 [NVlabs/ProtoMotions](https://github.com/NVlabs/ProtoMotions)。附带的 Apache 2.0 文本适用于相应的上游及其衍生文件，未为其他项目源码另行指定许可。
