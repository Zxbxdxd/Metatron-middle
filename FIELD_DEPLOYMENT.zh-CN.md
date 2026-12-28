# 在独立工作站验证 G1 R1 握椅依赖

适用 g0010、Linux x86_64、CPython 3.10、G++ 11、Git、Bash、binutils。建议预留 8 GiB 磁盘、8 GiB 可用内存。准备一份独立克隆，不覆盖正在测试的目录。

**验收目标是把 G1 真机入口用到的本地组件加载到同一套可复现环境。** 全流程在 CPU 上运行。无需 G1 网线、机器人 SSH、A4 连接或操作锁。不会启动运动宿主、DDS、设备检查、模型推理、相机、服务恢复或任务动作。启动测试会使用本机匿名套接字传递合成状态。现场操作授权和站点验收单独管理。

## 一次部署

需要三组材料。仓库提供安装器、适配器、公共规划源码、工具定义和精确校验表。

| 输入 | 目录内容 | 来源 |
|---|---|---|
| `--library` | 同版 G1 模型、原生开发库、头文件与引擎，另含原版 ONNX 和 YAML | 已有 `real-ws4`，详见[资产清单](INDEPENDENT_DEPLOYMENT.zh-CN.md#2-配置与导入) |
| `--kit` | `g0010.zip`、`g0010.scope-closed.json`、`chair.mjb`、`r1-field.zip` | 维护者提供的私有目录，已有前三件时仅需新增最后一件 |
| `--wheelhouse` | 61 个固定版本的 Linux x86_64 CPython 3.10 wheel | 推荐离线安装，可省略此参数联网安装 |

在待部署主机的终端执行。将路径替换为已收到的目录。如果通过 SSH 安装，使用专用目录保存缓存和临时文件。机器同时承担控制时应避开其控制任务的 CPU 和磁盘资源。

```bash
git clone https://github.com/Zxbxdxd/Metatron-middle.git
cd Metatron-middle
git rev-parse HEAD
sha256sum --quiet --check SHA256SUMS
export PYTHON=python3.10
export LIBRARY="$HOME/metatron-v1/real-ws4"
export KIT="$HOME/metatron-v1/deps"
export WHEELS="$HOME/metatron-v1/wheels"
ionice -c3 nice -n 17 ./setup-field.sh --library "$LIBRARY" --kit "$KIT" --wheelhouse "$WHEELS"
```

使用 `./setup-field.sh --library "$LIBRARY" --kit "$KIT"` 可从 PyPI 和 PyTorch 官方 CPU 源安装。联网路径同样固定 Python 版本和包版本，CPU 版 torch wheel 的摘要固定。离线路径额外逐一校验全部 wheel 字节。安装器会在克隆内创建 .portable/env，不需要 sudo。原生构建串行执行，重新编译 19 个目标，保留已验证的两个 TensorRT 引擎。请勿移动编译后的目录。

## 日常复核

```bash
./check.sh
```

在原来的任务入口也可以执行同样的检查。

```bash
cd development/RSI-3.0-OneCode-20261227/adapter
./r1-chair.sh --check --field
```

以本次命令返回码 0 和下列末行共同判断。检查失败时请保留首条错误，旧的成功记录可能仍在磁盘上。

```text
PASS R1 field dependencies; g0010 CPU only; no hardware or task execution.
```

在仓库根目录读取 `.portable/last-check.json`。已通过现场依赖检查的结果必须包含 `field`。仅出现 `task.scope=closed_simulation` 不能证明下表全部通过。

| 结果项 | 核查内容 |
|---|---|
| `compiled_targets=19` | 原 16 个目标加 runtime3 的 listen、owner 与 onecode-owner。检查动态库路径、符号和本地编译身份，运动程序不运行 |
| `cpu.dofs=29`、`inputs_equal=37`、`history_samples=8` | 独立无发送探针与 Python 对照。检查 TensorRT 10.9 ABI，不加载引擎推理 |
| `field.seals` | 六份原清单分别覆盖 285、147、60、23、24、11 项。每项按原始字节、公开版源码、重定位 XML、本地构建或已登记资产核对。重复引用不累加为独立文件 |
| `field.nested_seals` | adapter/DELIVERY.sha256 392 项、chair_approach_grip/SOURCE.sha256 26 项，保留原版历史校验材料 |
| `field.grip_files=111`、`r08_files=35` | 两套 inventory 均通过。实际导入 R08 的 rsi_cola.motion，摘要前缀 f69da0183b85。保留另一份 643a6d3acc07 |
| `field.g0001_release`、`g0001_binding` | g0010 继续复用 g0001 的原生布局和控制版本约束。独立核对 g0001 原包与发布记录，不执行其任务 |
| `field.rpent=loaded`、`tools` | 导入单元执行器，核对两个 cell 与 observe、change_stance、preview_bimanual、move_bimanual 四个工具的模式定义，不调用任务 |
| `scene_bodies=101`、`hand_channels`、`coordinated_planner` | 实载椅子场景及 3340 个 CAD 顶点，验证左右 Revo2 安装变换、各六轴、手部碰撞模型与双臂规划器实例 |
| `field.reference_bytes` | 用现场 FieldLane 的编码器构造静态 R1 与换站 FK11 两个不同的 10979 字节参考，历史提交数 0 |
| `field.vision_payload` | 用原始 SAM3/WAPR 来源记录在本地组装 10 项视觉载荷，核对 Insight9 内参及椅背区域。未传输，也未加载 A4 权重 |
| `hardware_contacted`、`dds_started`、`motion_authorized`、`robot_output`、`station_qualified` | 全部应为 false。独立环境不接受 --feet、--prepare、--login 或待命动作参数 |

## 分步安装与问题定位

以下步骤与一键入口等价。适合确认失败发生在环境、编译、导入还是现场模块加载。

```bash
./install.sh --field --wheelhouse "$WHEELS"
./deploy.sh --configure --no-gpu-probe --import-assets "$LIBRARY" --build
./deploy.sh --package "$KIT/g0010.zip" --scope "$KIT/g0010.scope-closed.json" --scene "$KIT/chair.mjb"
./deploy.sh --import-assets "$LIBRARY" --field-kit "$KIT/r1-field.zip"
./check.sh
```

- **路径布局**　公开固定代码来自 [portable/field-code](portable/field-code)。安装器用原始相对路径在 `.portable/field/` 中组合公开代码、私有材料和本机模型。所有工作文件都在新副本内，模型别名仅指向副本内部。实际构建目录是 `.portable/build/`。旧路径中为导入检查而存放的宿主文件没有执行权限。
- **原站点清单**　`tools/check_site.py --details` 按开发站旧路径与原二进制逐字节比较。独立构建的路径、站点脱敏值和二进制不同。保留原清单，不把本机摘要写回现场版本。新自检用独立的发布和 ABI 核验，再调用与 R1 共用的 `binding.verify_platform()`。原现场 `verify_local()` 仍先检查站点清单和 Toolkit。
- **模型与网格**　`--library` 中 `data/hardware/put_cup-20261217/metatron/` 需要 `generic/unified_pipeline.onnx`、`generic/unified_pipeline.yaml`、`fk.onnx`、`fk.yaml`。哈希不符时索取匹配版本，不能用其他模型覆盖。原有 .portable/assets 只包含基础版资产。
- **安装失败**　先查 Python 3.10、wheel 目录、磁盘余量和 `.portable/compile.log`。Unix 套接字路径过长时将 METATRON_TEST_TMPDIR 指向短且私有的现有可写目录。新环境与旧版基础环境不能混装。源文件、SDK、构建目录或站点配置变化时，在全新克隆中重建。
- **现场探针失败**　`missing or changed` 指向不一致文件，`private field kit membership mismatch` 表示增量包版本错误，`foreign module` 表示导入了独立副本以外的业务模块。缺包时不会降级成公开示例通过。
- **现场边界**　相机标定仍为 `calibration_qualified=false`。现场网卡、控制权、GPU 推理、机载 ROS 服务、视觉服务器和实物握持须另行核实。这套安装不启动任何已有服务，不使用历史成功记录授予运动权限。

## 维护者制作安装材料

原工作区只作读取。用本次发布的工具导出到仓库以外的新目录，已有 g0010 三件套可跳过第一条。增量导出器只收取 [565 项固定清单](configs/field-kit.sha256)中的文件，核对每项摘要、普通文件类型和相对路径。私有包包含历史仿真材料、站点相关源文件和第三方运行库，按内部授权交付，不要加入 Git。

```bash
python3 -IB tools/export_g0010.py --source "$RSI_WORKSPACE" --out "$KIT"
python3 -IB tools/export_field.py --source "$RSI_WORKSPACE" --out "$KIT/r1-field.zip"
sha256sum "$KIT/r1-field.zip"
```

准备离线包时，在同架构 Linux Python 3.10 机器执行。固定清单见 [field-wheels.sha256](configs/field-wheels.sha256)。使用独立目录，避免安装其他版本。

```bash
mkdir -p "$WHEELS"
python3.10 -m pip download --only-binary=:all: --no-deps --index-url https://download.pytorch.org/whl/cpu -d "$WHEELS" 'torch==2.6.0+cpu'
python3.10 -m pip download --only-binary=:all: --find-links "$WHEELS" -d "$WHEELS" -r requirements-standalone.txt -r requirements-field.txt
python3.10 -IB tools/verify_wheels.py "$WHEELS"
```

验收归档至少保留 Git 提交、SHA256SUMS 的摘要、检查返回码与本次 last-check.json。记录不可作为真机执行回执。
