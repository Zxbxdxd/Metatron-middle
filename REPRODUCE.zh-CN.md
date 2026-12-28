# 从 GitHub 核对六份 OneCode，再部署适配层

**[R1 真机依赖独立部署与无动作自检](FIELD_DEPLOYMENT.zh-CN.md)**　已部署工作站使用 `./check.sh`。首次部署用 `./setup-field.sh --library "$LIBRARY" --kit "$KIT" --wheelhouse "$WHEELS"`。本机加载站位、双臂、视觉载荷和执行器，不接触机器人。

有同版 `real-ws4` 模型与 SDK 的工作站请先看[独立安装、编译和完整任务加载](INDEPENDENT_DEPLOYMENT.zh-CN.md)。该流程使用独立环境和本地清单。本文的第 4、5 节针对受控站点。仅核验公开证据时使用第 1 节。

适用快照为 2026-12-28 的 [Metatron Middle](README.md)。第一次使用建议先跑第一节。无需机器人就可以核对六个程序、八份历史通过记录和适配层的收件结果。只想看具体结果，可直接打开[任务目录](onecodes/README.md)。

| 想完成的事 | 从哪里开始 | 成功依据 |
| --- | --- | --- |
| 在新电脑上检查发布物 | [1. 一键检查](#quick) | 公开文件摘要、41 项无设备检查、6 份程序、8 轮记录及 8 项目录回归全部通过 |
| 查一个程序及其适用范围 | [2. 选择程序](#catalog) | 程序版本、工具摘要、初态、执行绑定和原始结果可追溯 |
| 用完整仿真平台重新运行 | [3. 仿真复现](#sim) | 新进程、新试次、新物理评分与对账，环境和资源由部署方提供 |
| 准备 S0 推理、设备接口与 R1 | [4. 部署适配层](#install) | 检查原始绑定、缺件和推理输入，完成站点自己的无动作核验 |
| 在获准的站点测试入镜 | [5. 现场分段验证](#field) | 有效接管、真实回读、两次观测、同帧注册和控制交还分别有证据 |

**公开快照的范围**　随仓库提供的六份程序都是仿真开发记录，`simulation_only=true`、`robot_output=false`。公开副本没有逐帧物理轨迹、全部场景、完整仿真宿主、G1 站点配置或可直接发令的二进制。只凭 GitHub 下载内容可以复核封存证据和收件接口。要独立重跑物理仿真或执行实机动作，还需要下文列出的外部材料。

<a id="quick"></a>
## 1. 新电脑上从零开始

以下命令按 Linux、Bash、Git、GNU coreutils 和 Python 3.10 编写。新环境用到 `uv` 或带 `venv` 和 `pip` 的 Python。首次安装需要能读取 Python 软件源。无需 CUDA、SSH、ROS、真机权限或模型权重。

```bash
git clone https://github.com/Zxbxdxd/Metatron-middle.git
cd Metatron-middle
git rev-parse HEAD
bash tools/quickstart.sh
```

保存打印的 Git 提交号。复现实验时，在新克隆中用 `git switch --detach <保存的提交号>` 固定同一版本。不要在已有修改的工程里覆盖文件。下载 GitHub 源码 ZIP 的读者解压后从含 `SHA256SUMS` 的根目录运行最后一行即可。

[脚本](tools/quickstart.sh)先校验根目录清单，再在当前仓库创建 `.venv`。有 `uv` 时优先使用。已有本地 `.venv` 会直接复用，不会更改其中的包。Python 3.10 使用[固定版本](requirements-offline-py310.txt)，其他受支持的 Python 版本使用[依赖范围](requirements-offline.txt)。本次验证用 CPython 3.10.12、NumPy 2.2.6、jsonschema 4.26.0。请将公开检查的虚拟环境与 GPU 导出、仿真、现场环境分开。

**看输出中的验收点**

- `Ran 41 tests` 和 `OK` 覆盖原有契约、故障和交还检查。
- `Verified 6 OneCodes / 8 archived trials` 表示六个目录都已通过适配器读入及随附证据核对。
- `Ran 8 tests` 和 `OK` 涵盖六个版本的路由、目录与单任务 ZIP 一致性、证据篡改、D01 声明冲突、站点清点等。
- 最后的 `missing` 和 `different` 是与受控站点的文件差异。公开仓库预期有差异，详见[第 4 节](#install)。这里不会连接设备、启动任务或下载权重。

### 没有网络或不想安装依赖

只核对随附包时，Python 3.10 及以上的标准库就够用。第一条覆盖全仓库，第二条只核对任务包。

```bash
sha256sum --quiet --check SHA256SUMS
python3 -IB onecodes/verify.py
```

应出现 `6 programs / 8 accepted trials / 78 packaged files checked`。目录共有 79 个文件，内层清单不把自身计入 78 个受检文件。验证器会编译 cell 做语法检查，不执行其中的任务。索引里的 459 是导出时核对的完整封存成员总数，公开目录没有分发全部成员。

如果已有满足依赖的 Python，可指定 `PYTHON` 并跳过安装。以下示例假设环境位于仓库根目录。

```bash
PYTHON="$PWD/.venv/bin/python" bash tools/quickstart.sh --no-install
```

也可以手动建立 Python 3.10 环境，再逐条定位失败的步骤。

```bash
python3.10 -m venv .venv
.venv/bin/python -m pip install --only-binary=:all: -r requirements-offline-py310.txt
.venv/bin/python -IB tools/offline.py
.venv/bin/python -IB tools/test_onecodes.py -v
python3 -IB tools/check_site.py
```

<a id="catalog"></a>
## 2. 选择一个 OneCode

用 `--onecode` 查询仓库内置编号。返回 JSON，包括当前程序的完整摘要、工具、入选试次、运行时版本、初态、原始结果路径以及 `recorded_metrics`。所有数值来自核对过的历史材料。不会打开相机或调用控制器。

```bash
.venv/bin/python -IB tools/offline.py --onecode g0010
.venv/bin/python -IB tools/offline.py --onecode c0020
.venv/bin/python -IB tools/offline.py --onecode d0030
.venv/bin/python -IB tools/offline.py --onecode all
```

| 编号与源码 | 初态 | 原始开发结果 | 适配层能够确认的范围 |
| --- | --- | --- | --- |
| [g0010](onecodes/programs/g0010-ready-grip/source/01_task.py) | 13316 | [双手接触 144/144](onecodes/programs/g0010-ready-grip/evidence/r3-g0010-13316/result.json)，停在握稳状态 | R1 的四工具声明匹配。现场执行另需原任务交付包和站点绑定 |
| [c0020](onecodes/programs/c0020-chair-push/source/01_task.py) | 13316 | [轮座推进 2.0577 m](onecodes/programs/c0020-chair-push/evidence/r3-c0020-13316/result.json)，双触 5,144/5,144，释放后停稳 6.24 s | runtime3 识别八工具协议。公开入口不派发真机推椅 |
| [d0030](onecodes/programs/d0030-right-lift/source/01_task.py) | 1810301 | [杯心末态升高 94.76 mm](onecodes/programs/d0030-right-lift/evidence/r3-d0030-1810301/result.json)，[独立审核持稳 2.08 s](onecodes/programs/d0030-right-lift/evidence/r3-d0030-1810301/review.json) | D01 七工具可收件，尚无该版本的实机执行绑定。没有放盘、入炉或关门 |
| [g0001](onecodes/historical/g0001-grip/manifest.json) | 13316 | [早期双手握椅](onecodes/historical/g0001-grip/evidence/r3-g0001-13316/result.json) | runtime3 的早期四工具协议，原始登记 ZIP 才能进入其非接触预演流程 |
| [c0006](onecodes/historical/c0006-push/manifest.json) | 13316 | [c0006](onecodes/historical/c0006-push/evidence/r3-c0006-13316/result.json) 与 [c0008](onecodes/historical/c0006-push/evidence/r3-c0008-13316/result.json) 的不同控制绑定 | 早期推椅对照。两次共用程序，不应当作两个初态 |
| [c0012](onecodes/historical/c0012-push/manifest.json) | 13316 | [无足底力输入的早期推椅](onecodes/historical/c0012-push/evidence/r3-c0012-13316/result.json) | 与后续推椅共享工具摘要，程序版本及初态策略另查清单 |

三个主版本使用 `natural-inward/2` 自然垂臂、`kinematic-feedback/1`，控制端没有足底力反馈。仿真环境的接触与载荷用于独立评分。g8100 与 g0010 使用相同程序和初态。三个主版本的结果不能推断跨初态成功率。d0030 的纸杯向近侧调整了 12 cm，抓取中手部与桌面接触约 0.375 秒。后续三个新初态没有取得通过记录。`stage_accepted=true` 与 `full_accepted=false` 能同时成立。所有记录的 `timed_accepted` 均为 `null`。

### 如何读返回值

1. `program_version` 是规范化程序 JSON 的 SHA-256。`program_file_sha256` 在各自 `manifest.json` 中，是文件字节摘要。`trials[].runtime_program_sha256` 记录当次绑定后的版本。椅子任务允许按原回执核对运行时控制依赖的差异。不要拿三个值互相替代。
2. `protocol_known` 仅查 [runtime3 注册表](development/RSI-3.0-OneCode-20261227/adapter/runtime3/capabilities.json)。g0010 可以同时得到 `protocol_known=false`、`r1_tool_schema_match=true`。g0001 同为握椅任务，使用不同的工具摘要。d0030 两个字段均为假，因为只完成了静态收件。
3. `device_status=not_queried`、`motion_authorized=false` 和 `dispatchable=false` 是全部离线检查的预期结果。`--onecode` 会先核对整套内置证据；`--package` 只解析一个外部程序目录或单任务 ZIP，不验证它是否属于本次通过名单。

```bash
.venv/bin/python -IB tools/offline.py --package onecodes/programs/c0020-chair-push
.venv/bin/python -IB tools/offline.py --package onecodes/historical/c0006-push
```

收到整套导出 ZIP 时，先按独立提供的 ZIP 摘要核对，再解压到单独目录，运行其 `verify.py`，向 `--package` 传入其中一个程序目录。直接传入六套程序的根目录或整套 ZIP 会返回 `ambiguous_package_root`。不要直接运行 `source/01_task.py`，它使用受限 Runner 注入的 `robo` 接口和上下文。

<a id="sim"></a>
## 3. 在完整 RSI 3.0 仿真环境重新运行

下面的 `SITE_ROOT` 指部署方已有的完整工作区，`PUBLIC` 指本次 GitHub 克隆。两者必须分开。公开快照缺少 `lab/`、`ready_grip/`、`kinematic_push/`、`d01_parity/`、受限 Runner、场景及评测环境。没有这些内容时，保留第 1、2 节结果即可。文中的重跑命令按原工程接口整理，本次发布没有新派发仿真。

### 3.1 先核对来源和绑定

在公开仓库根目录开始。输入完整工作区的绝对路径。以下程序只读比较三个主版本的 `onecode.json`、`tools.json` 与对应候选目录。若字节不同，请先查原工作区版本和组装配置，不能用新文件覆盖已封存的候选。

```bash
export PUBLIC="$PWD"
export PROJECT="development/RSI-3.0-OneCode-20261227"
read -rp 'Full RSI workspace: ' SITE_ROOT
export SITE_ROOT
python3 -IB - <<'PY'
import hashlib, json, os
from pathlib import Path
catalog = Path(os.environ["PUBLIC"]) / "onecodes"
site = Path(os.environ["SITE_ROOT"])
if not site.is_absolute() or not site.is_dir():
    raise SystemExit("Expected an absolute path to the full workspace")
base = site / os.environ["PROJECT"] / "candidates"
idx = json.loads((catalog / "index.json").read_bytes())
for row in idx["programs"]:
    if row["group"] != "programs":
        continue
    dest = base / row["original_selector"]
    for filename, key in [("onecode.json", "program_file_sha256"), ("tools.json", "tool_file_sha256")]:
        f = dest / filename
        if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest() != row[key]:
            raise SystemExit(f"Missing or different: {f}")
    print(row["folder"], row["program_version"])
PY
```

完整环境还需要控制图、任务模型和场景、手型、观测实现、工具定义和评分器。逐项对照 `manifest.json` 的 `dependencies`，以及对应 `evidence/<试次>/run.json` 中的 `runtime_sha256`、`source_binding_sha256` 和 `control`。g0010 与 c0020 使用椅子模型，d0030 有自己的纸杯场景和 D01 资源。不能因三者共用 Metatron S0 就交换模型或手型。

### 3.2 生成计划，先不派发

沿用上一小节的变量。以下为完整项目的计划入口，可能写出本地计划和候选元数据。用隔离副本操作，编号仅为例子。如果被占用，换成未使用的同类编号。原项目的远端标识、GPU 和调度策略须与部署方的实际环境相符。

```bash
cd "$SITE_ROOT/$PROJECT"
RSI3_GRIP_START=natural-inward/2 bash ready_grip/try.sh plan g9001 13316 \
  --version 2f39e200b7564beb62ddc85f26522f0b06cccc28960b8c5102347682e4fc4b5c
bash trial.sh plan c9001 13316 \
  --version 759ea862b3916e078d1eb54ce99a5040130b5f9a7672fdc659dc8cf180309736
cd "$SITE_ROOT"
python3 -B scripts/rsi_experiment.py hand v2 --d01 plan
```

- g0010 和 c0020 检查 `PLAN` 行内的 `program`、`tool_contract`、`seed`、`natural_start` 和控制图。确认仅仿真、单次、无恢复、无真机输出。
- d0030 使用 `paper-dev03` 场景、初态 1810301、B 组、`D01.forehand_030/1` 与 Harness 进场。核对 `COHORT` 中 B 组完整摘要为 `f9fa70c70892ac8ff516765556f1c48929064d3653b608b56f7cfad2763e0d02`，并检查 `height_delta_m=-0.003`。如果新版装配器产生不同摘要，先恢复对应仿真环境，不要把另一个 B 组候选作为本次复现。

### 3.3 新试次与结果核对

仅限有完整环境、当次派发许可和可用资源的维护者。每次只选一个任务。椅子任务沿用已核对的单条计划，把该行的 `plan` 改为 `run`，保留初态和完整摘要。d0030 从完整工作区根目录执行以下单次仿真入口，示例编号须未使用。

```bash
cd "$SITE_ROOT"
python3 -B scripts/rsi_experiment.py hand v2 --d01 run B d9001 \
  --version f9fa70c70892ac8ff516765556f1c48929064d3653b608b56f7cfad2763e0d02
```

在 `$SITE_ROOT/$PROJECT/runs/r3-<新编号>-<初态>/` 保存新记录。核对 `binding.json`、`release.json`、运行报告、`job/receipt/closed.json` 和 `job/receipt/result.json`。确认程序版本、工具版本、执行绑定与审批范围一致，Runner 通过、工作进程退出码为 0、对账为 `RECONCILED`、独立物理结果 `accepted=true`，且没有恢复。D01 另查阶段审核的十项条件和独立持稳。变更场景、模型或初态时将结果单独归档。新数据不能替换历史证据，也不能用八份筛选记录推算成功率。

<a id="install"></a>
## 4. 从公开源码部署适配层

### 4.1 先清点缺件

回到公开仓库根目录。`tools/check_site.py` 只使用本仓库的三份原始清单，逐个比较文件，不查询 GPU、不连接设备、不执行目标目录中的代码。默认报告差异并返回 0，`--strict` 在存在缺件、文件不同或清单不同时返回 2。

```bash
cd "$PUBLIC"
python3 -IB tools/check_site.py
python3 -IB tools/check_site.py --details
python3 -IB tools/check_site.py --root "$SITE_ROOT" --json
```

| 清单 | 共计 | 公开文件一致 | 未分发 | 内容不同 |
| --- | ---: | ---: | ---: | ---: |
| `runtime3/runtime.sha256` | 147 | 40 | 96 | 11 |
| `runtime3/toolkit.sha256` | 60 | 51 | 3 | 6 |
| `r1/runtime.sha256` | 285 | 165 | 101 | 19 |

本次公开版更新了 `r1-chair.sh` 的独立检查分支，因此与原站点清单相比多一项内容差异。

各清单有交集，不能累加。公开副本含脱敏项和 D01 收件兼容修改，原始站点清单保持原样。`review` 表示符号链接、不可读或文件类型异常。即使文件完全一致，现场硬件状态、标定与执行权限仍需另行核实。不要把公开文件重算成受控清单来通过部署校验。

### 4.2 环境、权重与原生构建

[原生部署教程](DEPLOYMENT.zh-CN.md)给出了从官方权重到本机引擎的完整命令。使用它定义的独立 `LAB` 和输出目录。它的现场命令针对 runtime3。R1 在共享依赖之外还有自己的宿主、工具绑定和操作流程。

| 顺序 | 操作与核对 | 进入下一步前需要的结果 |
| --- | --- | --- |
| 1 | [固定工具链版本](DEPLOYMENT.zh-CN.md#environment)，准备 CUDA、TensorRT、ProtoMotions、Unitree SDK2、CycloneDDS、MuJoCo | 编译器、头文件、动态库和目标 GPU 一致。保留上游版本号 |
| 2 | [导出模型与 FK](DEPLOYMENT.zh-CN.md#weights)，[构建 FP32 引擎](DEPLOYMENT.zh-CN.md#engines) | 核对 37 个输入与 4 个输出、关节映射、动作历史和原生增益。记录 ONNX、策略 plan 和 FK plan 的摘要 |
| 3 | [原生构建与无运动验证](DEPLOYMENT.zh-CN.md#native) | SDK、策略、FK 和机器人模型的 29 轴顺序对齐，原生接口测试通过 |
| 4 | [专网与只读检查](DEPLOYMENT.zh-CN.md#network) | 直连接口正确，G1 本体、两手、相机元数据、VIO 及常驻服务满足站点配置。相机模拟一致性不代表现场外参合格 |
| 5 | [核对站点发布包](DEPLOYMENT.zh-CN.md#site)，并审查 [R1 入口](development/RSI-3.0-OneCode-20261227/adapter/r1/entry.py)和[绑定](development/RSI-3.0-OneCode-20261227/adapter/r1/binding.py) | 取得受控运行清单、专用接口与凭据、手部安装和相机标定、原始 g0010 闭合包、对应运行目录和二进制 |

维护者需在独立构建目录按[站点构建顺序](DEPLOYMENT.zh-CN.md#site)构建依赖，再用同版 [r1/build-entry.sh](development/RSI-3.0-OneCode-20261227/adapter/r1/build-entry.sh) 生成 `r1-owner`。该脚本会写入目标目录，不能在运行中的工作区执行。已取得维护者发布的二进制时直接核对版本。启动器使用固定 Python 环境及现场依赖目录，公开检查用的 `.venv` 无法替代。

### 4.3 g0010 的现场包与输入核对

仅在已审核安装且具备原始交付物的站点进行。`onecodes/programs/g0010-ready-grip/` 只含源程序和精选证据。完整交付包还需要原仿真闭合目录、观测资源、椅子 CAD、工具绑定和相机身份。重新压缩公开目录不会生成这些内容。

```bash
cd "$SITE_ROOT/$PROJECT/adapter"
PKG="../delivery/OneCode-chair-approach-grip-g0010.zip"
printf '%s  %s\n' b81a4d8f1f500d7307aefa74c924ea72757497936e4df8a2896c52895e9ac3d6 "$PKG" | sha256sum --check -
./r1-chair.sh --check --package "$PKG"
./r1-chair.sh --offline --package "$PKG"
```

上面的 ZIP 摘要来自本版本的默认入口。确认打印的程序摘要与 g0010 相同，完整交付物应能核对到 `closed_simulation`。`--offline` 还依赖原站点的历史测试样本。资料缺失时应报告缺件，不能跳过回归。若具备完整仿真工程，还可单独用 `./r1-chair.sh --sim-plan --package "$PKG"` 核对计划。`--sim` 会实际派发，不属于离线检查。

R1 使用 `R1-level-measured/1`。按首次成功提交的实测五点构造站姿参考，只将目标躯干旋转归正到实测航向，站姿保持期间持续沿用。实测 IMU、关节和历史不改写。原参考构造的起始躯干倾角范围小于 10°。比较 [torso_target.py](development/RSI-3.0-OneCode-20261227/adapter/r1/torso_target.py)、[参考进程](development/RSI-3.0-OneCode-20261227/adapter/r1/reference.py) 与 [37 输入核对代码](development/RSI-3.0-OneCode-20261227/adapter/r1/tests/level_input.py)。仿真输入文件只用于测试，不可作为现场传感器输入。

<a id="field"></a>
## 5. 现场分段验证及结果定位

本节只描述已完成站点发布、现场授权和风险核对后的流程。正式入口来自受控工作区。公开仓库及 `quickstart.sh` 都不会启动机器人。**现场人员必须按设备和实验室的操作规程完成承托、交接、净空与独立急停核对。** 未完成交还或状态不明时，禁止自动重试、强制解除执行锁或绕过保护。

### 5.1 先确认选对入口

| 入口 | 适用范围 | 主要限制 |
| --- | --- | --- |
| [tools/offline.py](tools/offline.py) | 本次六个内置程序，或单个外部目录和 ZIP | 不建立控制连接，不能直接执行仿真或真机 |
| [r1-chair.sh](development/RSI-3.0-OneCode-20261227/adapter/r1-chair.sh) | 站点登记的 g0010 系列 | 站点必须持有完整交付包、闭合证明与 R1 绑定 |
| [onecode-live.sh](development/RSI-3.0-OneCode-20261227/adapter/onecode-live.sh) | runtime3 独立站姿及已登记 g0001 非接触流程 | 不能用这个命令启动 g0010、推椅或 D01 提杯 |
| [teleop-trial.sh](development/RSI-3.0-OneCode-20261227/adapter/teleop-trial.sh) | 独立对照 | 不参与上述六个程序的审核 |

### 5.2 先准备，再单独验收入镜

1. 在单独的站点终端确认完整目录，使用 `cd "$SITE_ROOT/$PROJECT/adapter"`。只读站点核验参考[部署教程第 7 节](DEPLOYMENT.zh-CN.md#network)。`./r1-chair.sh --posture` 读取本体及双手。`--verify-standby` 会短时注册本体发布端，属于单独的现场步骤。
2. 在已获准准备现场时用 `./r1-chair.sh --prepare --login`。这一步可能恢复专用连接、释放原厂模式或维护设备服务。C 核对上轮交还，D 会撤去原厂支撑，M 可能使手指动作，I 可停启相机服务。必须按屏幕逐项确认，不能在脚本中预填。密码只交给现场认证提示。
3. 按[正式 R1 操作说明](development/RSI-3.0-OneCode-20261227/adapter/r1/README.zh-CN.md)核对实际承重条件后，先使用其中带 `--to-view` 的限定入口。`--hands-clear` 表示当轮明确授权，若双手没有持续张开，手指可能在 S 前移动。准备期间吊架须独立承托全重，手部上电空载，活动区域和线缆净空，全程有独立急停和监护。按 S 接管前依现场规程转为双脚承重、独立防跌。
4. S 保持站立。站稳后如选择外展，O 确认实际预演过的参考。V 采一对 RGB-D，A 确认空手抬臂，停稳后第二次 V 核对同帧双手和椅背注册。一次动作状态只取一帧。若重置了起姿或计划过期，旧按键不能用于新的计划。不要提前输入按键串。
5. `--to-view` 在此结束任务，禁用 P、W、G 及第三次取景。H 只锁定任务，宿主仍可能保持主动输出。由现场操作员确认已重新全承托、双手安全交还后才按 X。遇到中断或阻尼未确认，按现场应急流程处置。
6. 完整握椅需要另行核定移动、接触、持握和交还范围。按原包的观测判断是否需要 P 收臂和 W 换站，换站后重新观测，再按本轮授权确认 G。`secure` 之后仍需控制宿主持握和安全退出。按键、写入返回、实际双手接触和独立成功判定要分别核实。

只有需要验证完整 g0010 且已满足独立移动、接触和持握条件时，才按[完整握椅现场说明](development/RSI-3.0-OneCode-20261227/adapter/r1/FULL_GRIP.zh-CN.md)另开一次 `--full-grip` 试次。这个选项自动启用外展与末端跟踪，和 `--to-view` 互斥。公开代码中有该分支，但没有附实机整程成功证据。

### 5.3 如何检查完成到哪一步

在对应站点的 `adapter` 目录中，`--report` 默认读取最近一轮，带参数时使用程序打印的试次后缀。`--diagnose` 需要额外的本地几何和原始数据。三条均不应作为运动入口。

```bash
./r1-chair.sh --report
read -rp 'Existing R1 run suffix: ' RUN_SUFFIX
./r1-chair.sh --report "$RUN_SUFFIX" --json
./r1-chair.sh --diagnose "$RUN_SUFFIX"
```

| 记录 | 首先核对 |
| --- | --- |
| `receipt.json`、`before.json` | 本轮范围、程序版本、启动输入、依赖阻塞、模式与服务事件 |
| `opening.json`、`task.json` | 张手是否跳过、有效按键和提交计数。区分作废的计划和已开始的动作 |
| `spread-assessment.json`、`spread-result.json` | 区分外展预演与执行实测，核对起点、路径和末端稳定性 |
| `frame-*/observation.json`、`view-audit.json` | 图像时间配对、观测 ID、双手与椅背注册、抬手执行评估 |
| `landing.json`、`grip-plan.json`、`grip-readback.json`、`grip-execution.json` | 如有换站，核对停稳与新观测。核对握持五段的有效授权、回读、手指配对与保持。即便 `motion_complete` 为真，也需单独核实握稳判定 |
| `owner-timing.json`、`writer-time.json`、`feedback-tail.csv` | 写入周期、反馈到达、控制分段耗时。单独一个超时原因不足以判定传感器断流 |
| `return-audit.json`、`run-end.json` | 实际提交历史、末次送达是否已知、阻尼返回、是否等候现场交还 |

## 6. 常见问题

| 现象 | 处理方式 |
| --- | --- |
| `ensurepip is not available` | 选择带 `venv` 的 Python 3.10，或用已有 `uv` 运行快速检查。若上次失败留下不完整的 `.venv`，在干净目录重建，避免覆盖其他项目环境 |
| `No module named jsonschema` | 核对命令是否使用了正确的 `.venv/bin/python`。检查依赖与 `requirements-offline-py310.txt` 的版本是否匹配 |
| `digest mismatch`、`Unexpected bundled file` | 用同一提交重新检出原始文件，保留 `onecodes/.gitattributes`。不要手改格式、换行或通过重算清单来掩盖差异 |
| `unsupported_origin` | D01 支持本次确定的来源标记、任务和七工具契约。检查是否选中 d0030 目录及本次发布版本。未知来源继续拒绝 |
| `simulation_source_has_moved` | 当前候选与原闭合程序不同。比较文件摘要和候选组别，切回相符的独立工作区 |
| `--check` 报缺文件、摘要不同或缺少 `evidence/offline-audit.json` | 公开证据目录与完整站点交付物的结构不同。先用 `tools/check_site.py --details` 定位缺件，再从站点发布方取得同版素材 |
| 结果 JSON 显示通过，但无法握椅或推椅 | 比较 `simulation_only`、`task_id`、工具摘要、`--to-view` 和实际执行范围。公开核验不会授予设备控制权 |
| 完整握椅后退出码为 4 | 查 `run-end.json` 和 `grip-execution.json`，分别确认控制交还、动作完成和独立握稳。不要仅根据退出码重跑 |

复现反馈宜记录 Git 提交号、Python 版本、入口、程序编号、完整程序与工具摘要、初态、是否用完整仿真宿主、失败步骤和已脱敏的验收摘要。不要上传现场凭据、原始传感器流或未经授权的相机画面。
