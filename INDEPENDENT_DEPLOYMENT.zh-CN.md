# 独立部署 Metatron Middle 与加载 g0010

**[R1 真机依赖独立部署与无动作自检](FIELD_DEPLOYMENT.zh-CN.md)**　已部署工作站使用 `./check.sh`。首次部署用 `./setup-field.sh --library "$LIBRARY" --kit "$KIT" --wheelhouse "$WHEELS"`。本机加载站位、双臂、视觉载荷和执行器，不接触机器人。

适用 Linux x86_64、Python 3.10、G++ 11、Git、Bash、binutils。准备至少 4 GiB 可用空间。安装时需要带 pip 的 venv 或已有的 uv。本版本复用相符的本地引擎、SDK 和库，重新编译本机适配器，**不会启动真机、GPU 推理、DDS、相机、服务维护或仿真任务**。

| 可用材料 | 操作 | 输出 |
|---|---|---|
| 只有仓库和 Python | [六份程序的快速核验](REPRODUCE.zh-CN.md#quick) | 六个公开版本、八轮历史结果 |
| 另有同版本 `real-ws4` 和编译器 | 本文第 1 至 3 节 | 独立编译、37 输入 CPU 复核、g0010 源程序加载 `catalog_only` |
| 再加原始 g0010 任务包、闭合文件和椅子场景 | 第 4 节 | R1 收件器返回 `closed_simulation`，场景加载 `scene_loaded=true` |
| 已获准在现场执行 | [原站点发布与实机部署流程](REPRODUCE.zh-CN.md#install) | 需要另行核对站点、控制权和设备条件 |

## 1. 安装独立环境

所有命令从一个全新目录开始，禁止覆盖正在运行的工作区。

```bash
git clone https://github.com/Zxbxdxd/Metatron-middle.git Metatron-middle-isolated
cd Metatron-middle-isolated
git rev-parse HEAD
sha256sum --quiet --check SHA256SUMS
export PYTHON=python3.10
./install.sh
```

[安装器](install.sh)在 `.portable/env` 安装[固定版本依赖](requirements-standalone.txt)和 [rsi_sim2real 参考模块](portable/rsi_sim2real)，包括 metatron_walk、minimal、direct_pose、native_plant、tracking 和 io。只包含本次参考构造和校验需要的部分。无需复制原 RSI 的整个 Python 环境。出现 `Ran 41 tests`、`Ran 8 tests`、`Ran 9 tests` 且均为 `OK` 表示安装检查通过。

离线安装时先在同一架构和 Python 版本的准备机下载二进制 wheel，然后在目标机替换上面的安装步骤。

```bash
python3.10 -m pip download --only-binary=:all: -r requirements-standalone.txt -d ../wheels
./install.sh --wheelhouse ../wheels
```

如原环境的 `TMPDIR` 很长，先将 `METATRON_TEST_TMPDIR` 设为允许写入的短绝对路径。原 SSH 作用域测试要求生成的临时套接字路径不超过 88 字节。该测试不会登录设备。

## 2. 配置与导入

```bash
export ASSET_ROOT="$HOME/metatron-v1/real-ws4"
./deploy.sh --configure
./deploy.sh --import-assets "$ASSET_ROOT"
```

- 配置只创建 `configs/site.local.json`。检测本机 GPU 型号及 UUID，列出物理网卡。首次配置也可用 `./deploy.sh --configure --gpu-index 0 --nic 实际接口名`。未指定专网时不会选择网络连接，`robot_ipv4` 和 `vision_host` 可留空。禁止在配置中保存密码、令牌或私钥。
- [导入器](portable/assets.py)按相对路径和 SHA-256 匹配，复制后再次核对。模型来源目录保持只读，导入后运行时不依赖原文件夹的符号链接。只调整副本 `robot.xml` 的 `meshdir` 为相对目录 `meshes`，其余字节须符合已登记的模型。共 75 个文件、4 组头文件和一个重定位 XML。导入 63 个 STL，其中当前 XML 引用 35 个。
- 支持同版 `real-ws4` 或已核验的另一份 `.portable/assets`。更换源码、配置、编译位置或 ABI 时在新克隆中构建。ABI 相同但文件摘要未登记的版本也不会静默接收。若没有现成资产，先参阅[上游工具链与导出](DEPLOYMENT.zh-CN.md#environment)，由维护者独立核验新候选。

| 资产 | real-ws4 中的来源 |
|---|---|
| 两个 FP32 引擎、注册表、G1 XML、`engine37.o` 和两个 ProtoMotions 静态库 | `data/hardware/put_cup-20261217/metatron/` 以及 `build/` |
| 身体网格 | `data/hardware/put_cup-20261217/packages/RSI-G1-PaperCup-Flow-v2-20261216-Full/reference/dependencies/controller/mesh/G1/` |
| ProtoMotions 头文件 | `data/local-runtime/metatron/ProtoMotions/deployment/native/include/` |
| SDK2、CycloneDDS | `data/unitree/src/unitree_sdk2/` 下的 `include`、`thirdparty/include`、`lib/x86_64` 和 `thirdparty/lib/x86_64` |
| TensorRT 10.9、CUDA runtime 12 | `.ws3/trt/tensorrt_libs/`、`.ws3/trt/nvidia/cuda_runtime/lib/` 或已登记的 `data/hardware/ws2-import/runtime/` |
| MuJoCo 3.3.6 | `.ws3/gpu/mujoco/` 或 `data/validation/rsi-compact-20261224/sim-deps/mujoco/` |

## 3. 编译和公开任务校验

```bash
./deploy.sh --build
./deploy.sh --check
./run.sh --onecode g0010 --check
```

[构建器](portable/native.py)串行编译，检查生成物摘要与动态库来源。编译完后才将产物发布到独立的 `.portable/build/`。已匹配的引擎和静态库不重新导出或构建。

| 类别 | 目标 |
|---|---|
| 主宿主与对照 | `r1-owner`、`listen`、`model_only`、`runtime-listen`、`runtime-owner`、`onecode-owner` |
| 状态、模式与接收组件 | `feedback-reader`、`shutter`、`activity`、`mode`、`signals`、`switch_once`、`inspect`、`states`、`traffic` |
| 无设备测试程序 | `packet`、`input-probe`、`native-limits`、`entry-logic` |

检查只运行三个无 DDS 的 CPU 测试程序，通过匿名本机套接字核对 Python 和原生代码生成的 37 个输入、8 帧状态历史及初始静止参考。使用 MuJoCo 加载 G1 XML 并核对 29 轴顺序。TensorRT 核对版本、链接和 plan 文件摘要，不进行反序列化或推理。

没有私有材料时，[加载器](portable/runtime.py)读取[公开 g0010](onecodes/programs/g0010-ready-grip)，建立 v2 Program、编译两个 cell、检查四工具声明与三组入镜参考，返回 `catalog_only`。此处不调用任务 cell 或任何实际设备。

## 4. 载入完整 g0010 和场景

授权维护者可从原始工作区导出三个文件。输出目录须在 Git 仓库外且尚不存在。这个导出器不收集 SSH 凭据、真机日志或训练权重。三个文件请使用私有渠道交付。

```bash
python3 -IB tools/export_g0010.py --source /path/to/full-rsi-workspace --out ../g0010-private
```

在目标机把 `KIT` 设为已收到的私有资源目录。也可以直接按实际路径提供原版三个文件。

```bash
export KIT="$PWD/../g0010-private"
(cd "$KIT" && sha256sum --quiet --check SHA256SUMS)
./deploy.sh --package "$KIT/g0010.zip" --scope "$KIT/g0010.scope-closed.json" --scene "$KIT/chair.mjb"
./run.sh --onecode g0010 --check --require-full
```

原 [R1 收件器](development/RSI-3.0-OneCode-20261227/adapter/r1/binding.py)核对 `r3-g0010-13316` 的闭合身份、程序、工具、姿态和控制契约。仅把已核验的历史文件按原名放入本次独立副本的任务证据目录。旧的闭合证明不授予任何新的执行权限。检查同时加载任务 MJB，核实双侧 Revo2、躯干、椅子 CAD 和来源摘要。

验收时应看到 `PASS g0010 closed_simulation CPU only; no physical execution.` 和以下字段。

| 字段 | 期望 |
|---|---|
| `compiled_targets`、`cpu.dofs`、`cpu.inputs_equal` | 19、29、37 |
| `task.scope`、`task.scene_loaded` | `closed_simulation`、`true` |
| `task.cells`、`task.profile_count` | 2、3 |
| `task.tools` | `observe`、`change_stance`、`preview_bimanual`、`move_bimanual` |
| `task.scene_bodies`、`task.chair_vertices` | 101、3340 |
| `motion_authorized`、`robot_output`、`dds_started`、`task.task_executed` | 均为 `false` |

没有原站点环境的独立副本还可以从旧路径运行下列命令。省略参数时执行本机加载检查。`--require-full` 要求原始交付物和场景全部匹配。

```bash
cd development/RSI-3.0-OneCode-20261227/adapter
./r1-chair.sh --check --require-full
```

## 5. 排错与边界

- `.portable/installed.json` 记录 Python 依赖，`.portable/assets/import.json` 记录导入来源和摘要，`.portable/build/local.json` 记录编译身份与动态库，`.portable/last-check.json` 记录最近一次通过的校验。始终核对此次命令退出码。失败不会修改先前的成功记录。
- 编译失败看 `.portable/compile.log`。`Missing or changed dependency` 表示指定资产树缺文件或版本不同。`link drift` 表示加载库的解析位置发生改变。配置变动后请在新目录重建。
- `tools/check_site.py` 对比的是原站点受控清单。原始目录布局、二进制和设备参数与独立安装不同，旧清单中的缺项不能用来判定独立部署失败。独立安装的检查入口为 `./deploy.sh --check`。
- 独立环境不提供 `--feet`、`--prepare` 或取景功能，禁止直接启动编译目录中的控制程序。真实推理、视觉和运动需另外准备受控发布、对应站点标定和授权。旧站点已有原始环境时仍执行原验证链。
