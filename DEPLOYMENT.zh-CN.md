# 从下载到 G1 联调｜Metatron Middle 部署教程

**[R1 真机依赖独立部署与无动作自检](FIELD_DEPLOYMENT.zh-CN.md)**　已部署工作站使用 `./check.sh`。首次部署用 `./setup-field.sh --library "$LIBRARY" --kit "$KIT" --wheelhouse "$WHEELS"`。本机加载站位、双臂、视觉载荷和执行器，不接触机器人。

已有同版本地模型和原生库、需要独立安装和校验 g0010 时，使用[独立部署指南](INDEPENDENT_DEPLOYMENT.zh-CN.md)。该流程不需要原工作区的固定 Python 路径，也不启动真机。

首次使用请先阅读[六个 OneCode 的快速复现、仿真准备和 R1 操作说明](REPRODUCE.zh-CN.md)。该指南包含公开仓库一键检查、每个任务的原始结果和站点缺件清单。本文继续详述模型、SDK 与 runtime3 的部署流程。

本文以 [RSI 3.0 公开源码快照 d7cb0a9](https://github.com/Zxbxdxd/Metatron-middle/tree/d7cb0a9faf962e0588f3257c6b5abe8af6c2a986) 的 runtime3 为基础，已补充 2026-12-28 更新 · Linux x86-64 · G1 29 轴 · Metatron S0 · 37 输入 · TensorRT FP32

**本教程的真机步骤仅适用于 runtime3。** [R1 自然垂臂握椅](development/RSI-3.0-OneCode-20261227/adapter/r1/README.zh-CN.md) 与 [Teleop 双臂对照](development/RSI-3.0-OneCode-20261227/adapter/teleop_trial/README.zh-CN.md) 有各自的执行端、依赖与现场范围。不要把后文的按键或吊架模式直接用于其他入口。

**先确定自己能完成哪一段。** 公开仓库可独立做 OneCode 收件检查。配合上游源码、权重和 NVIDIA 环境，可以生成本机引擎并编译只读探针。实际站姿和 OneCode 预演还需要与本站硬件匹配、经过审核的部署包。公开版已替换现场地址和设备标识，没有可直接使用的真机发布包。[发布范围](RELEASE.md)与[原现场部署复盘](development/RSI-3.0-OneCode-20261227/adapter/runtime3/S0_DEPLOYMENT_REVIEW.zh-CN.md)说明了版本和已知中断。

| 你手上有什么 | 可以完成的步骤 | 完成标志 |
| --- | --- | --- |
| 只有本仓库和 Python | [1. 下载与离线检查](#download)、[2. 导入 OneCode](#package) | 工具契约和 41 项无设备测试通过，能读取自备包 |
| 有 NVIDIA GPU 和开发环境 | [3. 环境](#environment)、[4. 权重与导出](#weights)、[5. 双引擎构建](#engines) | 导出和接口检查通过，生成独立的策略与 FK 引擎 |
| 有 SDK2、合适的 G1 和实验室许可 | [6. 原生依赖与验证](#native)、[7. 专网与只读连接](#network) | 上游只读探针能核实该机型提供的状态与里程计 |
| 另有受控站点发布包和现场监护 | [8. 部署交接](#site)、[9. 站姿测试](#stand)、[10. OneCode 非接触测试](#onecode) | 同一轮的真实反馈、提交、退出及独立现场复核可对账 |
| 需要判断结果或排错 | [11. 回执与故障](#evidence) | 能区分未派发、已提交、部分执行、送达未知和任务验收 |

> **真机范围**　本文描述的 runtime3 现场测试只覆盖独立吊架全承重下的 29 轴站姿、非接触抬臂、单帧视觉和预演。`live` 不是任意 OneCode 的自由执行入口。没有开放行走、碰椅、合指、推行或入炉。修订后的连续站姿仍需现场复验。若缺少现场发布包，完成第 7 节后停止，不要跳过完整性检查或把模拟结果当作真机授权。

**教程核对范围。** 编写时使用固定版本的本地源码和已有模型，核对了离线收件、模型文件及 YAML、SDK2 本地安装、只读探针编译、参考 MJCF 轴序及 20 组 FK 参考样本生成。未在全新系统重装全部 GPU 依赖，未重新导出权重、编译 TensorRT 计划或在 G1 上执行本教程。第 9–10 节按公开提交的入口和回执语义编写，不构成对读者硬件的验收。

<a id="download"></a>
## 1. 下载中间层并验证公开副本

下文使用 Bash，逐段执行并检查结果。除单独注明的分支外，第 1–7 节在同一个终端依序完成，后续代码使用前文定义的变量。任一命令失败即停止，不能将全文直接粘贴为自动运行脚本。工作目录示例为用户主目录下的 `metatron-lab`，只在空目录中首次创建。重做构建时使用新的输出目录，保留原文件用于对比。

```bash
export LAB="$HOME/metatron-lab"
export REPO="$LAB/Metatron-middle"
export PROJECT="development/RSI-3.0-OneCode-20261227"
export ADAPTER="$PROJECT/adapter"
export RT="$ADAPTER/runtime3"
export PM="$LAB/ProtoMotions"
export NATIVE="$PM/deployment/native"
export SDK="$LAB/unitree_sdk2"
export SDK_PREFIX="$LAB/sdk2-install"
export BUILD="$LAB/native-build"
export ART="$LAB/artifacts/s0-37"
export PY="$LAB/export-env/bin/python"
mkdir -p "$LAB"
git clone https://github.com/Zxbxdxd/Metatron-middle.git "$REPO"
cd "$REPO"
git rev-parse HEAD
sha256sum --quiet --check SHA256SUMS
```

最后一条命令退出码应为 0。若仓库升级，以本次实际下载的提交和随附清单为准。离线收件只需要 Python 3.10、venv 和 [requirements-offline.txt](requirements-offline.txt)。

```bash
cd "$REPO"
python3.10 -m venv .venv
.venv/bin/python -m pip install -r requirements-offline.txt
.venv/bin/python -IB tools/offline.py
```

应看到 runtime3 的 4、8、9 三套工具数、R1 的 4 项工具声明、`Ran 41 tests`、`OK` 和 `Verified 6 OneCodes / 8 archived trials`。这些是无设备测试，包括预检故障与执行锁的模拟用例。它们不使用模型、网线、相机或机器人。

<a id="package"></a>
## 2. 导入 OneCode，先离线确认程序和能力

仓库内已有[六个仿真程序及精选证据](onecodes/README.md)，可先运行 `.venv/bin/python -IB tools/offline.py --onecode all`。它们保持原始仿真权限，不能替代原站点完整任务 ZIP。另有任务方提供的单程序 OneCode v2 ZIP 或目录时，把文件放在仓库外，下面以握椅 g0001 为例。路径含空格也应保留双引号。

```bash
export PKG="$LAB/packages/OneCode-chair-approach-grip-g0001.zip"
cd "$REPO"
.venv/bin/python -IB tools/offline.py --package "$PKG"
```

加载器会直接读取文件，不执行包内脚本。一个包只能有一个程序根目录，内含 `onecode.json` 和 `tools.json`。已有的 `version.json`、`manifest.json` 和 `SHA256SUMS` 应与原件一致。ZIP 中不要加入独立的目录条目、链接、绝对路径或多套程序。以[解析器](development/RSI-3.0-OneCode-20261227/adapter/runtime3/packages.py)的校验结果为准。

| 例子 | 公开任务 ID | 工具数 | 本版能力 |
| --- | --- | ---: | --- |
| g0001 | `chair_approach_grip` | 4 | 只有精确登记的原包可进入现场初始化与双手预演 |
| g0010 | `chair_approach_grip` | 4 | R1 专用协议。离线收件看 `r1_tool_schema_match`。本教程中的 runtime3 现场命令不接收此版本 |
| c0006、c0012、c0020 | `chair_push` | 8 | 可以收件，未开放推行 |
| d0030 | `d01_right_lift` | 7 | 可核对 D01 程序、工具和历史结果，未绑定实机执行端 |
| 入炉候选 | `cam4_putin_oven2` | 9 | 选择器为 `putin_oven2`，可以收件，未开放实机动作 |

- `protocol_known=true` 表示 runtime3 识别该工具契约。R1 的 g0010 可以同时返回 `protocol_known=false` 和 `r1_tool_schema_match=true`，只说明静态声明匹配 R1，不证明部署完成。`device_status=not_queried`、`motion_authorized=false`、`dispatchable=false` 是离线检查的正常结果。
- 检查 `needs` 与 `unbound`。即使任务名称一样，重压缩的 ZIP 也可能失去精确绑定。不要通过改名或删除元数据冒充原包。
- [能力表](development/RSI-3.0-OneCode-20261227/adapter/runtime3/capabilities.json)中原 g0001 ZIP 的 SHA-256 为 `a54e68d8d5781a4463986c90e1a9b59b81e5d4bd82980b32f48f2134f3cbbb09`。只对原文件使用 `sha256sum "$PKG"`。目录形式可供离线验证，不能据此获得同一 ZIP 的现场身份。

<a id="environment"></a>
## 3. 准备导出和编译环境

### 3.1 选择兼容的工具链

参考构建为 Linux x86-64、Python 3.10、支持 C++20 的 GCC、CMake 3.20 以上、CUDA 12.x、TensorRT **10.9.0.34**、MuJoCo **3.3.6**。原机器使用 RTX 5070 Ti Laptop GPU。别的 GPU 需要在目标机上重新构建和验证。驱动、CUDA Toolkit、PyTorch 的 CUDA wheel 和 TensorRT 是四项独立版本。`nvidia-smi` 显示的 CUDA 版本不能代替 `nvcc --version`。

在专用开发环境准备 Git、Git LFS、Python venv、GCC/G++、CMake、nlohmann/json、Eigen、yaml-cpp、Boost、fmt、OpenGL/EGL 运行库及开发头文件。Ubuntu 常见包名为 `git-lfs`、`python3.10-venv`、`build-essential`、`cmake`、`nlohmann-json3-dev`、`libeigen3-dev`、`libyaml-cpp-dev`、`libboost-all-dev`、`libfmt-dev`、`libgl1`、`libegl1`。由本机管理员按发行版提供这些依赖。参考 [Unitree SDK2 安装说明](https://github.com/unitreerobotics/unitree_sdk2)、[CUDA Linux 安装指南](https://docs.nvidia.com/cuda/archive/12.8.1/cuda-installation-guide-linux/index.html) 和 [TensorRT 10.x 安装指南](https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/installing-tensorrt/installing.html)。

```bash
uname -m
git lfs version
python3.10 --version
g++ --version
cmake --version
nvidia-smi --query-gpu=index,name,driver_version --format=csv
nvcc --version
```

**Ubuntu 可选的本地头文件安装。** 若 CMake 找不到 `nlohmann/json.hpp`，可以在用户目录提取发行版开发包。下面的命令使用一个新目录，并在提取前核对本机发行版软件源索引中的 SHA-256。已有头文件时直接跳过。

```bash
(
  set -euo pipefail
  work="$(mktemp -d "$LAB/json-download.XXXXXXXX")"
  cd "$work"
  apt-get download nlohmann-json3-dev
  pkg=(nlohmann-json3-dev_*.deb)
  test "${#pkg[@]}" -eq 1
  version="$(dpkg-deb -f "${pkg[0]}" Version)"
  expected="$(apt-cache show "nlohmann-json3-dev=$version" | awk '/^SHA256:/{print $2}' | head -n 1)"
  test "${#expected}" -eq 64
  printf '%s  %s\n' "$expected" "${pkg[0]}" | sha256sum --check -
  dpkg-deb --extract "${pkg[0]}" "$LAB/json-headers"
)
export CMAKE_INCLUDE_PATH="$LAB/json-headers/usr/include${CMAKE_INCLUDE_PATH:+:$CMAKE_INCLUDE_PATH}"
test -r "$LAB/json-headers/usr/include/nlohmann/json.hpp"
```

### 3.2 固定 ProtoMotions 和 SDK2 源码

以下两个提交对应本次核对的上游源码版本。[ProtoMotions 版本](https://github.com/NVlabs/ProtoMotions/commit/13de0cccd06f53ce5c9cf9ec7d1932c7da73610f)与[Unitree SDK2 版本](https://github.com/unitreerobotics/unitree_sdk2/commit/b7fec6020eb93d4c059a6edf19905e12a75a8d3d)需要与目标机器人和固件的支持范围一起核实。仅拉取 G1 需要的网格可避免下载整个演示库。

```bash
GIT_LFS_SKIP_SMUDGE=1 git clone --no-checkout https://github.com/NVlabs/ProtoMotions.git "$PM"
git -C "$PM" lfs install --local
GIT_LFS_SKIP_SMUDGE=1 git -C "$PM" checkout --detach 13de0cccd06f53ce5c9cf9ec7d1932c7da73610f
git -C "$PM" lfs pull --include='protomotions/data/assets/mesh/G1/**' --exclude=''
git -C "$PM" rev-parse HEAD
git clone --no-checkout https://github.com/unitreerobotics/unitree_sdk2.git "$SDK"
git -C "$SDK" checkout --detach b7fec6020eb93d4c059a6edf19905e12a75a8d3d
git -C "$SDK" rev-parse HEAD
```

### 3.3 单独建立模型导出环境

下面是 CUDA 12.8 的一组安装起点。若平台不同，先查 [PyTorch 官方版本表](https://pytorch.org/get-started/previous-versions/)和 NVIDIA 的兼容矩阵。保留固定版本的 ProtoMotions 依赖声明。遇到解算冲突时在新环境处理，不要改系统 Python 或复用其他工程的环境。

```bash
python3.10 -m venv "$LAB/export-env"
"$PY" -m pip install --upgrade pip setuptools wheel
"$PY" -m pip install torch==2.7.1 torchvision==0.22.1 torchaudio==2.7.1 \
  --index-url https://download.pytorch.org/whl/cu128
"$PY" -m pip install -e "$PM[mujoco]" "mujoco==3.3.6" \
  "onnx==1.17.0" "onnxruntime>=1.17,<2" PyYAML
"$PY" -m pip check
"$PY" -c 'import torch, mujoco, onnx, onnxruntime; print(torch.__version__, torch.cuda.is_available(), mujoco.__version__, onnx.__version__, onnxruntime.__version__)'
```

### 3.4 绑定本机 CUDA 和 TensorRT

从 [NVIDIA TensorRT 下载页](https://developer.nvidia.com/tensorrt/download)选择匹配本机的 Linux x86-64、CUDA 12、TensorRT 10.9 完整开发包，解压到用户目录。以下示例使用 tar 包的 `include`、`lib`、`python` 目录。**仅安装 Python wheel 不能满足 C++ 编译所需的全部开发文件。** 将下面两个目录改为实际路径。

```bash
export CUDA_ROOT=/usr/local/cuda-12.8
export TRT_ROOT="$LAB/TensorRT-10.9.0.34"
export CUDA_TARGET="$CUDA_ROOT/targets/x86_64-linux"
export PATH="$CUDA_ROOT/bin:$PATH"
export LD_LIBRARY_PATH="$TRT_ROOT/lib:$CUDA_TARGET/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
test -r "$TRT_ROOT/include/NvInfer.h"
test -r "$TRT_ROOT/lib/libnvinfer.so.10"
test -r "$CUDA_TARGET/include/cuda_runtime_api.h"
test -r "$CUDA_TARGET/include/crt/host_defines.h"
test -r "$CUDA_TARGET/lib/libcudart.so.12"
"$PY" -m pip install "$TRT_ROOT"/python/tensorrt-10.9.*-cp310-*.whl
"$PY" -c 'import tensorrt as trt; print(trt.__version__); assert trt.__version__.startswith("10.9.")'
"$PY" -m pip freeze > "$LAB/export-environment.txt"
```

如果上面任何检查不通过，先修正开发包目录或 Python ABI。多卡机器应先选定有权使用的目标 GPU，记录机型、驱动和构建环境。不要占用其他实验的 GPU。导出环境与后面的现场服务环境分别管理，切勿把构建目录下的库全局注入其他进程。示例仅设置当前 Bash 进程的变量。

<a id="weights"></a>
## 4. 从 NVIDIA 下载权重，导出策略和 FK

### 4.1 先辨认 37 输入与 39 输入

本中间层的 [engine37.cpp](data/hardware/put_cup-20261217/metatron/engine37.cpp) 消费官方**通用机器人导出**。它与上游 `metatron_v1_deploy_cpp` 所用的固定 39 输入启动包有不同的张量接口。不能把 39 输入的 `model.graphsafe.fp32.plan` 改名为 `robot37.fp32.plan`，也不能把浏览器演示图、赛车图或 37 输入计划文件交给默认 39 输入启动器。

对照 [NVIDIA 权重页](https://huggingface.co/nvidia/Metatron-v1)、[通用导出说明](https://github.com/NVlabs/ProtoMotions/blob/13de0cccd06f53ce5c9cf9ec7d1932c7da73610f/deployment/native/docs/metatron_generic_export.md)、[两套图的验证记录](https://github.com/NVlabs/ProtoMotions/blob/main/deployment/native/docs/metatron_export_verification.md)。先阅读权重包的模型卡和许可。生成的权重、引擎和带本机路径的侧车文件保存在仓库之外。

### 4.2 下载并核对官方 G1 包

```bash
cd "$PM"
cat data/pretrained_models/metatron/huggingface.json
"$PY" scripts/download_metatron.py
export CKPT="$PM/data/pretrained_models/metatron/G1/inference_last.ckpt"
printf '%s  %s\n' e5fc2e47a8f9ee9b96a674cabbf236b3c510f887427645a14bc1779b10f0b43a "$CKPT" | sha256sum --check -
stat -c '%s bytes' "$CKPT"
```

参考下载器固定 Hugging Face 提交 `ada816723d62c194c82ffd8fab97a3d8a001f94d`。该 checkpoint 大小为 **459,455,983 字节**。保留同目录的配置、生成脚本、模型卡和许可。只下载 `--configs-only` 不能完成模型导出。若已有目录的校验不一致，使用干净的独立目录核对版本，不要覆盖旧资产或忽略摘要错误。

### 4.3 使用相同 checkpoint 分别导出

```bash
cd "$PM"
export PYTHONPATH="$PM:$NATIVE"
export OMP_NUM_THREADS=4
mkdir -p "$ART/generic"
"$PY" deployment/export_to_onnx.py \
  --checkpoint "$CKPT" --output "$ART/generic" --host robot
"$PY" deployment/export_fk_to_onnx.py \
  --checkpoint "$CKPT" --output "$ART"
ls -lh "$ART"/generic/unified_pipeline.{onnx,yaml} "$ART"/fk.{onnx,yaml}
```

保留导出器的默认数值校验。策略图应有 37 个输入和 4 个 29 维输出。策略内部计算所需身体位姿，宿主另用 FK 图根据实测关节和躯干锚点构造目标。两个图使用相同的身体顺序和关节顺序。

### 4.4 构建前检查 YAML、权重、图和动作历史

以下代码只读本地文件。按本仓库附带的 [robot37.json](data/hardware/put_cup-20261217/metatron/robot37.json) 检查 G1 顺序与动作映射。使用普通 Python 运行，不要加关闭断言的 `-O`。

```bash
"$PY" - "$ART" "$CKPT" "$REPO" <<'PY'
import hashlib, json, sys
from pathlib import Path
import yaml

out, ckpt, repo = map(Path, sys.argv[1:])
def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()

policy = yaml.safe_load((out / 'generic/unified_pipeline.yaml').read_text())
fk = yaml.safe_load((out / 'fk.yaml').read_text())
ref = json.loads((repo / 'data/hardware/put_cup-20261217/metatron/robot37.json').read_text())
assert sha(ckpt) == ref['checkpoint_sha256']
graph = sha(out / 'generic/unified_pipeline.onnx')
assert graph == policy['metadata']['onnx_sha256']
assert policy['dt'] == policy['timing']['control_dt'] == 0.02
assert policy['control'] == ref['control']
for key, count in [('joint_names', 29), ('body_names', 33)]:
    assert policy[key] == fk[key] == ref[key]
    assert len(policy[key]) == len(set(policy[key])) == count
assert policy['robot']['anchor_body_name'] == fk['anchor_body_name'] == 'torso_link'
assert policy['robot']['anchor_body_index'] == fk['anchor_body_index'] == 16
assert [policy['body_names'].index(n) for n in
        policy['robot']['conditionable_body_names']] == [16, 13, 7, 24, 32]
inputs = {i['name']: i for i in policy['policy_inputs']}
assert len(inputs) == len(policy['policy_inputs']) == 37
assert inputs['current_action']['steps_back'] == [1]
assert inputs['noisy_historical_raw_actions']['steps_back'] == list(range(2, 10))
outputs = {o['name']: o['shape'] for o in policy['policy_outputs']}
assert outputs == {k: [1, 29] for k in
    ['joint_pos_targets', 'stiffness_targets', 'damping_targets', 'actions']}
assert {v['name']: v['shape'] for v in fk['inputs']} == {
    'noisy_dof_pos': [1, 29], 'noisy_anchor_pos': [1, 3], 'noisy_anchor_rot': [1, 4]}
assert {v['name']: v['shape'] for v in fk['outputs']} == {
    'body_pos': [1, 33, 3], 'body_rot': [1, 33, 4]}
print('S0 layout OK. Policy ONNX SHA-256:', graph)
print('Identical to archived ONNX:', graph == ref['graph_sha256'])
PY
```

参考 ONNX 摘要为 `8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344`。若侧车与实际图不符，停止构建。如果二者一致但与参考图摘要不同，按新候选记录导出器与库版本，在对等验证完成前不能作为原部署使用。不要手改名称、张量顺序或轴序让检查通过。

<a id="engines"></a>
## 5. 在目标 GPU 构建 TensorRT FP32 引擎

以下构建命令都不连接 G1。请在输出文件尚不存在的新目录中操作。参考构建使用完整 TensorRT 10.9、静态批次 1、关闭 TF32 和辅助流。若系统已装多个 CUDA 或 TensorRT 版本，应核实当前 Python 与 C++ 链接的实际版本。参考 [TensorRT Python API](https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/python-api-docs.html) 和 [上游 FK 构建工具](https://github.com/NVlabs/ProtoMotions/blob/13de0cccd06f53ce5c9cf9ec7d1932c7da73610f/deployment/native/tools/build_metatron_fk_tensorrt.py)。

### 5.1 先构建 FK

```bash
cd "$NATIVE"
"$PY" tools/build_metatron_fk_tensorrt.py \
  --onnx "$ART/fk.onnx" --sidecar "$ART/fk.yaml" \
  --output "$ART/fk.fp32.plan"
test -s "$ART/fk.fp32.plan"
```

这里用通用导出的 `fk.yaml`。不要将 OneCode 的任务清单或中间层的 `robot37.json` 作为上游 39 输入工具的 `--manifest` 参数。

### 5.2 构建 37 输入策略

上游 39 输入专用构建器不能直接替换项目的通用图构建流程。以下完整示例对应本项目的 37 输入构建逻辑，输出到 `$ART`。先完成第 4.4 节。脚本会从侧车固定输入形状、检查张量、构建策略、重新载入两个引擎，并生成**本地候选** `robot37.json`。它不修改公开版或现场版的任何清单。

```bash
"$PY" - "$ART" "$CKPT" <<'PY'
from pathlib import Path
import hashlib, json, sys
import yaml
import tensorrt as trt

out, ckpt = map(Path, sys.argv[1:])
if not trt.__version__.startswith('10.9.'):
    raise RuntimeError('This engine adapter expects TensorRT 10.9.x')
def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()

graph = out / 'generic/unified_pipeline.onnx'
side = yaml.safe_load(graph.with_suffix('.yaml').read_text())
fk = out / 'fk.fp32.plan'
dest = out / 'robot37.fp32.plan'
meta = out / 'robot37.json'
tmp = out / 'robot37.fp32.plan.partial'
if any(p.exists() for p in (tmp, dest, meta)):
    raise FileExistsError('Use an empty build directory for this candidate')
if not fk.is_file() or not fk.stat().st_size:
    raise RuntimeError('Build the matching FK plan first')
if side['metadata']['onnx_sha256'] != sha(graph):
    raise RuntimeError('Policy graph and sidecar differ')
spec = {i['name']: i for i in side['policy_inputs']}
expected = {'joint_pos_targets', 'stiffness_targets', 'damping_targets', 'actions'}
log = trt.Logger(trt.Logger.WARNING)
builder = trt.Builder(log)
net = builder.create_network(0)
parser = trt.OnnxParser(net, log)
if not parser.parse_from_file(str(graph)):
    raise RuntimeError([str(parser.get_error(i)) for i in range(parser.num_errors)])
if net.num_inputs != 37 or len(spec) != 37 or net.num_outputs != 4:
    raise ValueError('Expected 37 inputs and 4 outputs')
if {net.get_input(i).name for i in range(37)} != set(spec):
    raise ValueError('Input names differ')
for i in range(net.num_inputs):
    x = net.get_input(i)
    decl = spec[x.name]
    shape = tuple(decl['shape'])
    dtype = {'float32': trt.float32, 'bool': trt.bool}[decl['dtype']]
    if (not shape or shape[0] != 1 or tuple(x.shape)[1:] != shape[1:]
            or x.shape[0] not in (-1, 1) or x.dtype != dtype):
        raise ValueError(f'Unexpected input {x.name} {x.shape} {x.dtype}')
    x.shape = shape
if {net.get_output(i).name for i in range(4)} != expected:
    raise ValueError('Output names differ')
cfg = builder.create_builder_config()
cfg.builder_optimization_level = 0
cfg.max_aux_streams = 0
cfg.clear_flag(trt.BuilderFlag.TF32)
cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 2 << 30)
blob = builder.build_serialized_network(net, cfg)
if blob is None:
    raise RuntimeError('Build failed')
with tmp.open('xb') as f:
    f.write(bytes(blob))

runtime = trt.Runtime(log)
def inspect_plan(path, input_shapes, output_shapes, dtypes):
    engine = runtime.deserialize_cuda_engine(path.read_bytes())
    if engine is None:
        raise RuntimeError(f'Cannot load {path}')
    names = {engine.get_tensor_name(i) for i in range(engine.num_io_tensors)}
    if names != set(input_shapes) | set(output_shapes):
        raise ValueError(f'Unexpected tensors in {path}')
    for name in names:
        mode = trt.TensorIOMode.INPUT if name in input_shapes else trt.TensorIOMode.OUTPUT
        shapes = input_shapes if name in input_shapes else output_shapes
        if (engine.get_tensor_mode(name) != mode
                or tuple(engine.get_tensor_shape(name)) != tuple(shapes[name])
                or engine.get_tensor_dtype(name) != dtypes.get(name, trt.float32)):
            raise ValueError(f'{path}: {name} mismatch')
    print(path.name, 'I/O verified', len(names))

fs = yaml.safe_load((out / 'fk.yaml').read_text())
inspect_plan(fk, {i['name']: i['shape'] for i in fs['inputs']},
             {o['name']: o['shape'] for o in fs['outputs']}, {})
inspect_plan(tmp, {k: v['shape'] for k, v in spec.items()},
             {k: [1, 29] for k in expected},
             {k: trt.bool for k, v in spec.items() if v['dtype'] == 'bool'})
tmp.rename(dest)
info = dict(schema='metatron-local-robot37/1', graph_sha256=sha(graph),
            plan_sha256=sha(dest), fk_sha256=sha(fk), checkpoint_sha256=sha(ckpt),
            joint_names=side['joint_names'], body_names=side['body_names'],
            control=side['control'], tensorrt=trt.__version__)
with meta.open('x', encoding='utf-8') as f:
    json.dump(info, f, indent=2)
    f.write('\n')
print('Candidate:', dest, info['plan_sha256'])
PY
```

期望看到 FK 的 5 个输入输出张量、策略的 41 个输入输出张量均通过检查。若构建失败，保留日志和 `.partial`，从新目录处理版本或内存问题。**此步骤只验证引擎可以加载且接口吻合。** 现场前还要用相同输入对比实际数值。

```bash
cd "$ART"
sha256sum generic/unified_pipeline.onnx generic/unified_pipeline.yaml \
  fk.onnx fk.yaml robot37.fp32.plan fk.fp32.plan robot37.json \
  > CANDIDATE.sha256
sha256sum --check CANDIDATE.sha256
```

GPU、TensorRT 版本或构建策略变化都可能产生不同的计划文件。按 GPU、驱动、CUDA、TensorRT、源码提交和构建参数分别归档。不得从未知来源加载序列化引擎。

<a id="native"></a>
## 6. 构建 SDK2、原生依赖和无运动验证程序

### 6.1 SDK2 安装到个人工作区

上游[原生 CMake 配置](https://github.com/NVlabs/ProtoMotions/blob/13de0cccd06f53ce5c9cf9ec7d1932c7da73610f/deployment/native/CMakeLists.txt)查找 SDK2 的**源码树**，本仓库的编译脚本查找 SDK2 的**安装树**。两个目录都要保留。下面不用全局安装，不启动 SDK 示例。这里以 CMake 3.31.6 核对了 SDK2 安装和独立探针构建。

```bash
cmake -S "$SDK" -B "$LAB/sdk-build" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF \
  -DCMAKE_INSTALL_PREFIX="$SDK_PREFIX" -DCMAKE_INSTALL_LIBDIR=lib
cmake --build "$LAB/sdk-build" --parallel 2
cmake --install "$LAB/sdk-build"
ls -l "$SDK_PREFIX"/lib/{libunitree_sdk2.a,libddsc.so,libddscxx.so}
test -d "$SDK_PREFIX/include/ddscxx"
```

### 6.2 构建上游原生库、FK 对照程序及只读探针

完整构建示例使用 Python wheel 提供的 MuJoCo 头文件与库。若当前只做网络验收，无需构建策略引擎，可用本节末尾的独立探针构建方式。

```bash
export MJ_ROOT="$("$PY" -c 'import pathlib, mujoco; print(pathlib.Path(mujoco.__file__).resolve().parent)')"
test -f "$MJ_ROOT/include/mujoco/mujoco.h"
test -f "$MJ_ROOT/libmujoco.so.3.3.6"
cmake -S "$NATIVE" -B "$BUILD" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF \
  -DPROTOMOTIONS_BUILD_UNITREE_SDK2=ON -DUNITREE_SDK2_ROOT="$SDK" \
  -DPROTOMOTIONS_BUILD_EVDEV_INPUT=ON \
  -DPROTOMOTIONS_BUILD_MUJOCO=ON -DMUJOCO_ROOT="$MJ_ROOT" \
  -DPROTOMOTIONS_BUILD_METATRON_NATIVE=ON \
  -DTENSORRT_ROOT="$TRT_ROOT" -DTENSORRT_LIBRARY_ROOT="$TRT_ROOT" \
  -DCUDA_RUNTIME_ROOT="$CUDA_TARGET" -DCUDA_TOOLKIT_INCLUDE_ROOT="$CUDA_TARGET" \
  -DPython3_EXECUTABLE="$PY"
cmake --build "$BUILD" --parallel 2 --target \
  protomotions_deployment protomotions_metatron_v1_engine \
  metatron_v1_fk_parity unitree_sensor_probe
export PROBE="$BUILD/unitree_sensor_probe"
```

如果只需要验证 SDK2 与 G1 通信，可在第 3.2 节和第 6.1 节之后直接执行以下替代步骤，使用另一个构建目录。此路径仍需 C++20、CMake 与 `nlohmann/json.hpp`。

```bash
cmake -S "$NATIVE" -B "$LAB/probe-build" -DCMAKE_BUILD_TYPE=Release \
  -DPROTOMOTIONS_BUILD_UNITREE_SDK2=ON -DUNITREE_SDK2_ROOT="$SDK" \
  -DPROTOMOTIONS_BUILD_METATRON_NATIVE=OFF -DPROTOMOTIONS_BUILD_MUJOCO=OFF
cmake --build "$LAB/probe-build" --parallel 2 --target unitree_sensor_probe
export PROBE="$LAB/probe-build/unitree_sensor_probe"
```

### 6.3 生成 37 输入适配对象并对照 FK

以下需要完成第 5 节和第 6.2 节的完整构建。编译使用本仓库的适配文件。链接现场宿主时按 [runtime3/build.sh](development/RSI-3.0-OneCode-20261227/adapter/runtime3/build.sh) 的顺序使用 `engine37.o` 和上游静态库，不能直接把本项目的 37 输入图交给 39 输入示例。

```bash
export S0_SRC="$REPO/data/hardware/put_cup-20261217/metatron"
g++ -std=c++20 -O3 -DNDEBUG -fPIC \
  -I"$NATIVE/include" -I"$TRT_ROOT/include" -I"$CUDA_TARGET/include" \
  -c "$S0_SRC/engine37.cpp" -o "$ART/engine37.o"
cd "$NATIVE"
"$PY" tools/make_metatron_fk_fixture.py --onnx "$ART/fk.onnx" \
  --sidecar "$ART/fk.yaml" --output "$ART/fk-test.bin" --samples 20
"$BUILD/metatron_v1_fk_parity" "$ART/fk.fp32.plan" "$ART/fk-test.bin" --cuda-graphs
```

该对照检查 FK 的 33 个身体位姿。另需在站点的无写端验证环境里，用完全相同的 37 路实测或测试输入对照 ONNX Runtime 与 TensorRT 的四项输出，保存最大误差和基线，检查初始历史、限幅和重复状态。**本仓库没有独立发布一套通用的 37 输入整机资格验证器。** FK 通过不能代替策略、闭环或现场验收。参考 [NVIDIA 原生验证说明](https://github.com/NVlabs/ProtoMotions/blob/main/deployment/native/docs/metatron_v1_native_qualification.md)。

### 6.4 准备几何对照模型

```bash
cd "$NATIVE"
"$PY" tools/prepare_metatron_mujoco_xml.py \
  --source "$PM/protomotions/data/assets/mjcf/g1_holo_compat.xml" \
  --output "$ART/g1-reference.xml"
"$PY" - "$ART" <<'PY'
from pathlib import Path
import sys, json, mujoco
p = Path(sys.argv[1])
m = mujoco.MjModel.from_xml_path(str(p / 'g1-reference.xml'))
joints = [m.joint(int(m.actuator_trnid[i, 0])).name for i in range(m.nu)]
assert (m.nq, m.nv, m.nu) == (36, 35, 29)
assert joints == json.loads((p / 'robot37.json').read_text())['joint_names']
print('G1 reference geometry and actuator order OK')
PY
```

上游脚本会根据源树定位网格。不能单独移动 XML 并丢弃网格目录。若报 STL 解析错误，先检查网格是否仍是 Git LFS 指针。`g1-reference.xml` 只用作对照。现场 `robot.xml` 还需匹配具体机型、安装位置、关节方向、限位、躯干锚点、双手安装和足部几何，必须由站点核对。参考 [robot.hpp](development/RSI-3.0-OneCode-20261227/adapter/runtime3/robot.hpp) 和 [S0 坐标系转换](development/RSI-3.0-OneCode-20261227/adapter/runtime3/s0_frames.hpp)。

<a id="network"></a>
## 7. 连接 G1，从只读诊断开始

### 7.1 物理连接与有线网络

先核实 G1 型号、29 轴配置、固件及 SDK2 开发权限。按[宇树 G1 文档](https://support.unitree.com/home/en/G1_developer/quick_start)和现场操作流程准备机器人。操作员与独立监护人员确认设备状态，保留现有支撑与急停。此阶段只接入网络并读取状态，不释放原有控制模式，不运行运动示例。

1. 将控制电脑的专用有线口连接到 G1 指定开发网口。用 `ip -br link` 找到真实接口，读取该接口的链路状态。不要使用 Wi-Fi、虚拟网桥或其他任务的网口。
2. 在网络管理器中为该接口设置同网段且不冲突的静态 IPv4，不设置默认网关和 DNS，不更改全局路由。以机器实际配置为准。可参考 [Unitree 有线网卡与 DDS 配置](https://github.com/unitreerobotics/unitree_ros2)。
3. 下列命令会提示输入网口和机器人地址。这里的地址用于核对直连路由。G1 的 DDS 设备地址、机载计算机 SSH 地址和相机管理地址可能不同，需分别确认。公开源码里的 `192.0.2.*`、`g1demo0`、`compute.invalid` 都是占位符。

```bash
ip -br link
read -rp 'G1 dedicated NIC: ' NIC
read -rp 'Verified G1 device IPv4: ' G1_IP
ip -br address show dev "$NIC"
cat "/sys/class/net/$NIC/carrier"
ip route get "$G1_IP"
ping -I "$NIC" -c 3 "$G1_IP"
```

应看到有线口已连接、`carrier` 为 1、路由使用指定接口和正确的本机源地址。ICMP 结果不能代替 DDS 检查。网络配置异常时先解决地址冲突、网口、子网和路由问题。

### 7.2 只读检查 SDK2 本体与里程计

按 [ProtoMotions 原生指南](https://github.com/NVlabs/ProtoMotions/blob/13de0cccd06f53ce5c9cf9ec7d1932c7da73610f/deployment/native/docs/metatron_v1_native.md)使用 [unitree_sensor_probe 源码所定义的只订阅模式](https://github.com/NVlabs/ProtoMotions/blob/13de0cccd06f53ce5c9cf9ec7d1932c7da73610f/deployment/native/examples/unitree_sensor_probe.cpp)。它不释放 MotionSwitcher，也不创建本体或手指运动写端。先关闭其他诊断程序，避免 DDS 参与者编号冲突。

```bash
if [[ ! -x "$PROBE" ]] || ! deps="$(ldd "$PROBE")" || [[ "$deps" == *"not found"* ]]; then
  printf '%s\n' 'Probe missing or runtime dependencies unresolved. Stop.'
elif [[ -z "$NIC" || ! -d "/sys/class/net/$NIC" ]]; then
  printf '%s\n' 'Choose the verified direct Ethernet interface first.'
elif [[ -n "${CYCLONEDDS_URI:-}" ]]; then
  printf '%s\n' 'Existing CYCLONEDDS_URI takes precedence. Check its interface and participant before probing.'
else
  "$PROBE" --net-if "$NIC" --participant-index 0 --seconds 15
fi
```

若存在 `CYCLONEDDS_URI`，先由网络负责人核对已有配置，再在匹配的终端中运行探针。动态库出现 `not found` 时先修复环境，不要继续。应查看每秒的 LowState 和 odometry 计数、时龄、最大间隔、CRC 与 tick 是否倒退。该版本成功时输出 `sensor-only result=fresh` 并返回 0。若只有 LowState，查本机型是否提供探针所订阅的里程计以及对应发布源。不要关闭防火墙或启动运动示例来排查。

**特别注意**　这个探针测的是 SDK2 原生里程计。RSI 现场宿主另用机载骨盆 VIO，且同时检查 BrainCo 双手，二者不能互相代替。探针通过只说明相应订阅在该观测窗口满足上游检查。

### 7.3 RSI 须另外具备的输入

| 设备或服务 | 对应输入 | 应核对的内容 |
| --- | --- | --- |
| G1 SDK2 / CycloneDDS | 域 0，`rt/lowstate` | 29 轴顺序、IMU、CRC、模式、时间推进和反馈时龄 |
| 外部控制活动 | `rt/lowcmd`、`rt/arm_sdk`、`rt/brainco/left/cmd`、`rt/brainco/right/cmd` | 区分端点存在与实际发令。无法确认唯一控制权时不接管 |
| BrainCo Revo2 | `rt/brainco/left/state`、`rt/brainco/right/state` | 左右手各 6 通道都有连续新值，USB 身份、手侧、发布端及时间对应。原宿主即便只站姿也校验双手 |
| 机载纯 VIO | ROS 域 84，`/visual_navigation_preview/vio_base_pose` | 骨盆坐标系、时间戳、频率、连续性、与本体的配对。见 [VIO 读端](hardware/walk_vio/pose_node.py) |
| Insight9 | ROS 域 3，彩色压缩图、深度图、两路 CameraInfo 与静态变换 | 仅任务视觉需要。正立彩色高 × 宽 1088 × 1920，深度 544 × 640，核对同帧时间、内外参、视野与朝向 |
| 视觉后端 | SAM3、WAPR、物体 CAD 和手壳配准 | 原站点使用独立的远端 GPU。数据传输需要现场同意。普通 S0 站姿不依赖远端视觉推理 |

机载 ROS 2 环境由站点提供。若已具备只读终端权限，可在**机载端**已加载对应 ROS 2 环境的终端分别查看话题信息，不拉取图像，不发送任何命令。

```bash
ROS_DOMAIN_ID=84 ros2 topic info /visual_navigation_preview/vio_base_pose --verbose
ROS_DOMAIN_ID=3 ros2 topic info /camera/camera/color/image_rect_raw/compressed --verbose
ROS_DOMAIN_ID=3 ros2 topic info /camera/camera/depth/image_rect_raw --verbose
```

话题存在不等于实时流可用，还需由站点检查实际样本和时钟配对。若机器人没有安装相应的手部、VIO 或视觉系统，记录缺失能力，不能用固定值、模拟数据或历史帧替代。

<a id="site"></a>
## 8. 从公开副本交接到受控站点

### 8.1 先列出缺件

回到仓库根目录。可用 `python3 -IB tools/check_site.py --details` 一并核对 R1 和 runtime3。下方代码只读文件和原始部署清单，**不启动任何设备程序，不修改摘要**。不把构建候选复制进公开仓库。在本次公开快照中，runtime3 的 `runtime.sha256` 共 147 项，有 96 项未打包、11 项因发布处理不同。`toolkit.sha256` 共 60 项，有 3 项未打包、6 项不同，包含 D01 离线收件兼容修改。这是下面两张清单的覆盖范围，另有程序内部校验。

```bash
cd "$REPO"
.venv/bin/python -IB - "$RT" <<'PY'
from pathlib import Path
from hashlib import sha256
from collections import Counter
import sys

root = Path.cwd().resolve()
rt = Path(sys.argv[1])
for name in ('runtime.sha256', 'toolkit.sha256'):
    counts = Counter()
    for line in (rt / name).read_text().splitlines():
        want, rel = line.split('  ', 1)
        p = root / rel
        if not p.resolve().is_relative_to(root) or p.is_symlink():
            status = 'review'
        elif not p.is_file():
            status = 'missing'
        else:
            h = sha256()
            with p.open('rb') as f:
                for b in iter(lambda: f.read(1 << 20), b''):
                    h.update(b)
            status = 'match' if h.hexdigest() == want else 'different'
        counts[status] += 1
        if status != 'match':
            print(status, rel)
    print(name, dict(counts))
PY
```

仓库根目录的 `SHA256SUMS` 用于核实公开文件。`runtime.sha256`、`toolkit.sha256`、`SOURCE.sha256` 与程序内的固定摘要用于核实特定部署。两类清单用途不同。**删除核对、让脚本无条件返回成功，或仅按当前目录重新生成摘要，都会丢失原有的部署身份与验证依据。**

### 8.2 需要向站点维护者取得什么

需要一个独立的完整工作区，包含站点批准的源码、真实设备绑定、构建产物以及对应的验收与发布记录。仓库没有自动签发新站点绑定的工具。若所在单位自行维护部署，以下表格也是移植时的文件检查表。路径均相对完整工作区根目录。

| 类别 | 参考路径与内容 | 从哪里核对 |
| --- | --- | --- |
| 运行环境 | `data/validation/rsi-compact-20261224/env/bin/python`、所需模块及 `agent-deps`。入口用隔离 Python，激活其他 venv 不会替代这个路径 | [外层入口](development/RSI-3.0-OneCode-20261227/adapter/onecode-live.sh) |
| 上游库 | `data/local-runtime/metatron/ProtoMotions/deployment/native`、`data/unitree/sdk2/{include,lib}`、`data/validation/rsi-compact-20261224/sim-deps/mujoco` | 第 3、6 节的源码版本、SDK 安装树和 MuJoCo 版本 |
| 运行时动态库 | `data/hardware/ws2-import/runtime/libnvinfer.so.10`、`libcudart.so.12` 以及部署清单列出的 DDS、MuJoCo 库 | [station.py 的库来源校验](development/RSI-3.0-OneCode-20261227/adapter/runtime3/station.py#L30) |
| S0 资产 | `data/hardware/put_cup-20261217/metatron/` 下的 `robot.xml`、实际网格、`robot37.json`、`generic/unified_pipeline.{onnx,yaml}`、`fk.{onnx,yaml}`、两个 plan、`engine37.cpp` 与 `engine37.o` | [原始运行清单](development/RSI-3.0-OneCode-20261227/adapter/runtime3/runtime.sha256)和现场机型核验 |
| 原生静态库 | 上行目录的 `build/libprotomotions_deployment.a`、`build/libprotomotions_metatron_v1_engine.a` | 第 6.2 节的 `$BUILD`，需确认相同工具链和 ABI |
| 现场身份 | 专用接口、主机与 G1 地址、GPU、机载 SSH 身份和主机指纹、DDS 域、运动模式、互斥锁、原厂交还与服务维护流程 | [网卡检查](development/RSI-3.0-OneCode-20261227/adapter/stationary/field_read.py)、[站点检查](development/RSI-3.0-OneCode-20261227/adapter/stationary/ready3/siteprobe.py)、[站姿入口](development/RSI-3.0-OneCode-20261227/adapter/runtime3/station.py) |
| 读端与机载服务 | `stationary/ready3`、`g0001_field/bin`、机载 BrainCo 服务、VIO 发布程序、ROS 2 环境及相机驱动。原项目还校验专用网卡准备工具 | [预检清单](development/RSI-3.0-OneCode-20261227/adapter/stationary/ready3/SOURCE.sha256)、[读端目标清单](development/RSI-3.0-OneCode-20261227/adapter/stationary/ready3/bin/targets.sha256)、[依赖恢复](development/RSI-3.0-OneCode-20261227/adapter/g0001_field/dependencies.py) |
| 任务与视觉扩展 | 原任务交付包、任务目录、程序与 CAD、配准参数、手标初态、`rsi_sim2real`、`rsi_vision`、Revo2 模块、SAM3/WAPR 及经许可的远端视觉配置 | [任务绑定](development/RSI-3.0-OneCode-20261227/adapter/g0001_field/delivery.py)、[预演依赖](development/RSI-3.0-OneCode-20261227/adapter/g0001_field/host/planning.py)、[工具清单](development/RSI-3.0-OneCode-20261227/adapter/runtime3/toolkit.sha256) |

公开版中的示例路径、默认 UUID 和测试网段不能用来定位现场设备。SSH 首次信任应由现场管理员核对主机指纹。密钥、密码、网络配置和设备身份只保存在本地受控环境。维护网络、切换原厂模式、重启手服务与授权身体接管是不同操作。

### 8.3 站点维护者的构建顺序

下面只适用于**已完成移植的独立候选工作区**。使用新的目录，不在运行中的设备目录覆盖二进制。`SITE` 是批准的本次候选根目录，不能填第 1 节的公开仓库。原有站点已提供完整二进制和清单时，直接核验其版本即可。

1. 把第 6 节的已验证库与引擎依照上表交给站点发布流程，同时核实实际网格、相机、手部、VIO 和站点的轴序与标定。硬件、网卡、GPU、库版本或模型变化时需要重新核验。
2. 从经审核的站点源码构建依赖读端。以下命令只生成新目录中的候选文件，不能替代正式安装或资格确认。`switch_once` 是有模式切换能力的二进制，构建不等于允许运行。

```bash
read -rp 'Approved isolated site build root: ' SITE
export SITE
[[ -n "$SITE" && -d "$SITE/$RT" && ! "$SITE" -ef "$REPO" ]] || { echo 'Stop: select a separate approved build root'; exit 1; }
export SITE_ADAPTER="$SITE/$ADAPTER"
export BUILD_OUT="$(mktemp -d "$LAB/site-build.XXXXXXXX")"
cd "$SITE_ADAPTER"
bash stationary/ready3/build.sh "$BUILD_OUT/readers"
bash runtime3/build-feedback.sh "$BUILD_OUT/feedback-reader"
bash g0001_field/build.sh          "$BUILD_OUT/signals"
bash g0001_field/build-activity.sh "$BUILD_OUT/activity"
bash g0001_field/build-mode.sh     "$BUILD_OUT/mode"
bash g0001_field/build-switch.sh   "$BUILD_OUT/switch_once"
```

3. 站点将新版常驻读端部署到 `runtime3/feedback-reader`，其余读端分别发布到 `stationary/ready3/bin` 和 `g0001_field/bin`，核对相应的部署清单和内置绑定。确认 `runtime3/headers.py` 所需的机器人配置与受信任基础头文件齐全。下面的脚本会写入候选工作区的 `runtime3`，应确保该目录独立且没有运行进程。

```bash
cd "$SITE_ADAPTER"
bash runtime3/build.sh
bash runtime3/build-entry.sh
bash runtime3/build-shutter.sh
for app in listen owner onecode-owner shutter; do
  ldd "runtime3/$app"
done
```

4. 审核每个动态库实际来源、无写端程序的符号、模型输出与反馈配对。用站点测试材料复核 [VIO 启动](development/RSI-3.0-OneCode-20261227/adapter/runtime3/tests/check-vio.sh)、[时限](development/RSI-3.0-OneCode-20261227/adapter/runtime3/tests/check-budget.sh)、[Idle 输入和历史](development/RSI-3.0-OneCode-20261227/adapter/runtime3/tests/check-idle.sh)及[退出对账](development/RSI-3.0-OneCode-20261227/adapter/runtime3/tests/test_custody.py)。部分用例需要未公开的历史采样，缺少材料时明示未验证。
5. 将核验过的候选交由站点发布，保留与它对应的受信任清单、内置摘要、部署记录和现场确认。所有可能控制同一设备的入口必须遵守同一独占机制，不得绕开原有控制权检查。

**仅有公开副本时。** 如果缺少上表中的站点绑定、设备服务、批准的构建、完整资产或独立防护条件，只做公开离线检查和获准的只读探测。模型和引擎构建完成仍不足以进入下面的运动步骤。

<a id="stand"></a>
## 9. 在已核验站点做独立站姿测试

> **危险提示**　以下命令仅供已了解 G1、完成设备与现场风险评估的操作人员使用。接管瞬间 29 轴可能突然出力。吊架必须独立承托全重，即使所有关节失去主动支撑也不会跌落或碰撞。保持双手空载，整个关节活动空间无人无物，现场有独立监护和可立即操作的物理急停。全程不卸载吊架，不让人员靠近。`H`、`X`、软件退出和拔网线都不能替代独立急停。参考 [Unitree 设备说明](https://support.unitree.com/home/en/G1_developer/quick_start) 和 [上游硬件资格说明](https://github.com/NVlabs/ProtoMotions/blob/main/deployment/native/docs/metatron_v1_native_qualification.md)。

**常驻进程的影响。** 更新版站姿准备可复用本机反馈读端。预演需要新的观测时，还可能使用已绑定的远端视觉进程。会话、反馈有效期和独占权每轮重新核对，进程存活不表示已经取得动作许可。只有完成站点绑定后才使用 [常驻服务说明](development/RSI-3.0-OneCode-20261227/adapter/runtime3/README.zh-CN.md)中的管理命令。运行中的控制和视觉会话不能被其他任务主动停止。

### 9.1 启动前只读核验

换到站点发布环境的本机前台终端，按该环境的部署说明加载依赖。这里使用新变量 `SITE_ROOT`，指向正式发布的完整目录。不要继承构建阶段的测试库搜索路径。以下每一步完成后检查回执再继续，禁止串联自动执行。

```bash
read -rp 'Approved deployment root: ' SITE_ROOT
export SITE_ROOT
[[ "$SITE_ROOT" == /* && -d "$SITE_ROOT/development/RSI-3.0-OneCode-20261227/adapter" ]] || { echo 'Stop: no approved deployment selected'; exit 1; }
export SITE_ADAPTER="$SITE_ROOT/development/RSI-3.0-OneCode-20261227/adapter"
cd "$SITE_ROOT"
sha256sum --quiet --check "$SITE_ADAPTER/runtime3/runtime.sha256"
sha256sum --quiet --check "$SITE_ADAPTER/runtime3/toolkit.sha256"
test -x "$SITE_ROOT/data/validation/rsi-compact-20261224/env/bin/python"
```

若任一项失败，回到第 8 节。确认原控制器已经按现场流程完成交还，设备支撑与监护不依赖将要退出的控制器。若原厂模式仍在维持姿态，先由现场操作员核实交接条件，不要通过强停进程或断电解决占用。

**第一个终端步骤只运行无运动写端的监听。**

```bash
cd "$SITE_ADAPTER"
./onecode-live.sh listen --login
```

`--login` 允许必要时在本机 SSH 提示中认证，不会代替任何运动许可。检查模式、实际发令端、本体、双手、VIO 配对和本机策略计时。`listen` 不负责切换模式或恢复依赖。它应报告没有身体、手指和阻尼写入。如果缺少服务，先由现场授权人员完成准备，再重新核对。已确认模式空闲且有合规任务包时，也可按第 10 节的 `prepare` 做独立准备。

**第二个步骤只验证发布端匹配。** 需要已有的 SSH 会话。该步骤会创建身体发布端，禁用 S，预期不写入运动指令。它与完全无写端的 `listen` 有区别。

```bash
cd "$SITE_ADAPTER"
./onecode-live.sh standby
```

核实 5 秒待命结束、`standby_verified` 为真、写入计数为零。匹配失败、未知控制者或存在未对账记录时停止。

### 9.2 独立站姿接管

仅在本轮现场明确批准站姿测试且所有条件仍然满足时，由操作员运行这一条命令。开始前已具备双手与 VIO，第一次不要追加手服务重启授权参数。

```bash
cd "$SITE_ADAPTER"
./onecode-live.sh stand --rig --login
```

| 提示或按键 | 含义与处理 |
| --- | --- |
| `C` | 先查看上一轮异常交还记录。只有现场确实核实控制已退出、设备静止、独立承托和监护仍有效时才确认。不确认就停止 |
| `D` | 仅在识别到特定原厂模式时提出的单独交接请求。可能撤去原厂主动支撑。未事先授权或原控制端仍需维持支撑时取消 |
| `M` | 仅维护缺失的双手服务。手指可能在 S 前初始化。未确认两手上电空载、净空和维护许可时取消。机载密码只输入实际 sudo 提示 |
| `S` | 看到接管提示后，现场操作员确认条件仍成立才单按。随后根据新反馈接管。不得预先排队按键、脚本代按或自动重试 |
| `H` | 锁定原生保持，不推进任务。保持依赖有效反馈和控制权，不能保证故障时继续支撑 |
| `X` | 接管前取消，接管后请求阻尼退出并撤去主动支撑。退出前确认吊架继续全重承托 |

第一轮只看站姿。观察机身和四肢有无异常跳变、倾斜、持续振荡或碰撞趋势。异常时按现场独立安全流程处置，不等待软件报错。正常退出后核对第 11 节的完整回执，并确认实际交还。站姿阶段不操作椅子或其他物体。

<a id="onecode"></a>
## 10. 导入已登记的 OneCode，进行非接触真机测试

只有独立站姿在**同一部署版本**完成现场复核后，才考虑把测试范围扩大到抬臂和视觉。上一轮必须已结束并核实交还。不要并行运行 `stand` 和 `live`，两者各自有身体执行端。

### 10.1 在受控工作区核对原包

```bash
cd "$SITE_ADAPTER"
export PKG="$SITE_ADAPTER/../examples/OneCode-chair-approach-grip-g0001.zip"
test -f "$PKG"
sha256sum "$PKG"
./onecode-live.sh check --package "$PKG"
```

检查程序版本、`task_id`、`selector`、完整工具摘要、依赖、`preview_installed`、`unbound`。`check` 还会核对本机部署与已登记的预演资产。`preview_installed=false` 时只保留收件结果，不提交现场任务。更换任务包应按[共同开发契约](development/RSI-3.0-OneCode-20261227/ONECODE_RUNTIME_CONTRACT.zh-CN.md)核实所需工具及物理证据。

### 10.2 按需要分别做准备和预演

以下是三个不同作用域的操作。每次选择一个。依赖已就绪时无需重复维护。独立预演已经使用当前状态的曝光后，不要立即在同一状态再次请求取景。

| 目的 | 在 `$SITE_ADAPTER` 中由获准人员执行 | 影响 |
| --- | --- | --- |
| 单独准备 | `./onecode-live.sh prepare --package "$PKG" --login` | 检查现场依赖，可能按确认恢复服务。没有身体写入，手服务初始化可能引起手指动作 |
| 检查 OneCode 待命 | `./onecode-live.sh live --rig --package "$PKG" --verify-standby` | 使用已有认证，注册发布端但禁用 S、A、V。不要附加 `--login` 或 `--hands-clear` |
| 单独检查视觉 | `./onecode-live.sh preview --package "$PKG" --login` | 无身体写端，不能维持站立。确认后采集并传输一对 RGB-D，进行单帧注册与几何检查 |

### 10.3 同一宿主从站姿进入非接触预演

确认原包与场景匹配、臂展及全部抬臂路径净空、运动不会接触椅背、摄像范围无无关人员、已获图像传输许可。保持独立全承重和急停监护。仅在站点已经核实对应动作及退场条件时进入本步骤。

```bash
cd "$SITE_ADAPTER"
./onecode-live.sh live --rig --package "$PKG" --login
```

1. **S 仅接管。** 先观察稳定性。未确认站姿就不申请下一阶段。
2. **A 启动非接触抬臂。** 等明确提示后再确认。程序按登记的双手标参考过渡，名义 150 次提交、约 3 秒。参考提交完成与实测到位分开核对。若前倾、姿态保护或限幅异常，不继续申请取景。
3. **V 请求单帧。** 现场确认稳定、手物无接触、椅背与双手同帧可见后，由操作员在提示时确认。该动作可能将图像发送至获准的视觉服务器。新观测要满足注册和标定条件。失败时保留原回执，不原地重复拍摄或用历史帧替代。
4. **H 锁定保持，X 退出。** 视觉或预演结束不会自动交还控制。保持独立承托直到现场人员确认退出。原生写入或交还不明时按异常流程对账。

本版的任务测试到**已对齐站位的双手预演和计划核对**为止。需要换站、注册失败、外参或物理测量缺失时保留相应阻塞。不得把同名工具、返回码 0、预演可行或模拟握稳当成真实接触完成。

<a id="evidence"></a>
## 11. 怎样确认测试走到了哪一步

### 11.1 先定位本轮目录

以控制台打印的目录为准。主线站姿和 OneCode 记录在完整工作区 `data/hardware/chair3-preflight-s0-…` 下。使用其他适配器的运行结果前先比对作用域、程序版本、宿主和源码摘要，不要只按时间挑最后一个目录。

```bash
read -rp 'Absolute path of this run: ' RUN
python3 -IB - "$RUN" <<'PY'
import json, sys
from pathlib import Path

folder = Path(sys.argv[1]).resolve(strict=True)
rec = json.loads((folder / 'receipt.json').read_text())
native = rec.get('native') or {}
if not native and (folder / 'native.json').is_file():
    native = json.loads((folder / 'native.json').read_text())
for k in ('scope', 'exit', 'fault', 'dependencies_ok', 'closed',
          'handover_review_required', 'task_dispatch', 'physical_acceptance'):
    print(k, rec.get(k))
for k in ('reason', 'requests', 'replies', 'accepted', 'history_commits',
          'body_attempts', 'body_returned', 'hold_packets', 'finger_writes',
          'damping_attempts', 'damping_returned', 'unknown'):
    print(k, native.get(k))
if native.get('key_S_ns') and native.get('key_X_ns'):
    print('S to X (s)', (native['key_X_ns'] - native['key_S_ns']) / 1e9)
PY
```

上例只打印记录，不推断成功。缺失字段显示为 `None`，不要把未知改成 0。保留本地文件和完整时间戳。公开分享时仅导出经审核且移除现场信息的摘要。

| 要判断的环节 | 看哪些记录 | 怎样判读 |
| --- | --- | --- |
| 依赖与控制权 | `before.json`、`receipt.json`、`feedback.json` | 实际模式、命令活动、本体、双手和 VIO 样本齐全，确认当前版本与独占状态 |
| 策略和发送 | `native.json`、`policy.bin`、`writes.bin` | 核对按键、首次变化目标、持续提交、丢弃、保持、时限和实测跟踪。写端返回不证明电机到位 |
| 历史与保护 | `return-audit.json`、`submission.json`、`feedback-tail.csv`，按实际版本和阶段生成 | 区分提案、成功提交和保持。原生历史仅按接受的策略命令推进，等待保持不增加策略拍 |
| OneCode | `initialization.json`、`onecode-result.json`、`preview.html` | 确认手标初始化、单次曝光、椅背及两手同帧注册和预演。当前 `preview_only_no_dispatch` 是握持请求未派发的预期边界 |
| 退出与现场确认 | `receipt.json`、`run-end.json`、`next-start-review.json` 及现场记录 | 核对正常 X 退出或具体异常、阻尼与未确认写入。锁归档与物理交还必须分别判断 |

独立站姿正常执行后，应能核对策略提交与历史数量、真实姿态和退出事件。正常带输出的 X 退出路径设计为 20 次阻尼返回。若未曾输出、发生故障或送达未知，不能套用相同的成功结论。详细规则在 [station.py](development/RSI-3.0-OneCode-20261227/adapter/runtime3/station.py)、[run_custody.py](development/RSI-3.0-OneCode-20261227/adapter/runtime3/run_custody.py) 和 [onecode_entry.py](development/RSI-3.0-OneCode-20261227/adapter/runtime3/onecode_entry.py)。

### 11.2 常见问题

| 现象 | 优先检查 |
| --- | --- |
| `No module named deployment` 或 `tools` | 核对 `$PY`、ProtoMotions 提交、`PYTHONPATH="$PM:$NATIVE"` 及当前工作目录。不要从本仓库的 `tools` 目录导入上游构建模块 |
| 出现 39 输入、输入缺失或动作历史形状不符 | 确认下载的是官方 G1 checkpoint 和同版本配置，导出使用 `--host robot`。回到第 4 节核对 37 输入和 4 输出 |
| TensorRT 解析错误、引擎反序列化失败 | 检查驱动、目标 GPU、TRT 头文件、Python wheel、运行库和 ONNX。使用本地受信任图重建并重新做数值核验 |
| CMake 找不到 SDK、CUDA、MuJoCo 或 JSON | 区分 SDK 源码与安装树，检查 `lib/x86_64`、CUDA target 的 `include/crt`、`lib`、MuJoCo wheel 根和 `nlohmann/json.hpp`。使用新构建目录避免旧缓存 |
| 公开仓库 `tools/offline.py` 成功，`onecode-live.sh` 仍报缺文件或摘要不符 | 这是两套不同的入口。清点站点资产、原始源码身份、固定二进制及现场配置，不要绕过校验 |
| `gpu_binding_or_capacity` | 当前版本的 `station.py` 还核对 GPU UUID、RTX 5070 Ti Laptop 型号和可用显存。即使另一张 GPU 可以构建引擎，也需要单独的站点绑定 |
| ping 正常，探针无数据 | 核对 DDS 网口、参与者编号、域、网段、发布源和防火墙策略。指定接口不一定等于系统默认接口 |
| 双手有话题但 0 样本，或重启后缺一侧 | 检查供电、空载、USB 枚举、进程实际绑定、左右手状态及时间戳。未核实手侧时不要按串口编号猜配 |
| `vio_discontinuity`、`moving_root`、接管前数据失效 | 核对 VIO 源时钟、接收间隔、配对、IMU 和实际摆动。保留原始诊断，不能用历史值替代当前测量 |
| `operator_lock_busy`、`pending_owner_review`、`delivery unknown` | 停止新派发，联系现场人员核对控制归属、实际姿态和上轮记录。不要删除锁、强杀控制程序、自动重试或重播动作 |
| 动作中断、前倾或触发角度保护 | 优先处理现场安全，核实支撑和交还。保留原始回执，核对姿态、目标、实测跟踪和时限。不要通过提高限位、改增益或取消保护继续试验 |
| 包能解析但不能预演 | 检查 `preview_installed`、工具摘要、相机与手部同帧注册、站点资源以及任务是否需要换站。查看[能力表](development/RSI-3.0-OneCode-20261227/adapter/runtime3/capabilities.json) |

### 11.3 交付给下一位操作员

记录源码提交、权重摘要、两份 ONNX 与两份 plan 的摘要、环境版本、机型、经核实的动作范围、最近一次结果和未验证项。把站点私有配置、原始图像、命令流、传感器记录和密钥留在受控环境。

当前快照有历史吊架接管记录，也有反馈超时、阻尼未确认和写入送达未知的记录。请将公开文件验证、引擎接口验证、无写端探测、实际站姿、非接触预演及完整任务验收分别报告。需要查看本项目操作范围时，以[现场入口说明](development/RSI-3.0-OneCode-20261227/adapter/runtime3/README.zh-CN.md)和对应部署的正式记录为准。
