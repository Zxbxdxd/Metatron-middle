# RSI 3.0 仿真一致纯五点通用真机适配层（`adapter-sim2real`）

本目录是**完全独立、零修改其他适配分支**的通用真机测试入口，核心设计原则是：**不重写从 OneCode 到 Metatron 的运动翻译层，直接内置仿真组官方纯五点翻译模块 `purefive/`（`onecode-pure-five/1`）**，并将其对接到通用单一 Metatron S0 原生宿主（`native/sim2real-owner`）与单帧视觉桥上。

任何克隆本仓库的工作站都可以：
1. **零私有资产、零硬件**立刻通过 `./sim2real-field.sh --purefive-check` 验证 `purefive` 协议、10,979 字节 18 通道参考打包与 D12 示例编译；
2. 补齐工作站私有资产（Metatron S0 TensorRT 引擎、Unitree SDK2、MuJoCo 与仿真任务导出包）后，一键编译 `native/sim2real-owner` 并直接加载 **任意 OneCode v2 任务**（`D12`、`C0020`、`D0444`、`D0468`、`D0454`、`D0499` 或任意 `--package <zip>`）开展离线闭环验证与现场实验。

---

## 1. 架构与核心约束（与仿真组 `onecode-pure-five/1` 一比一对齐）

```text
进程 3（独立 Host）：sim2real/host_runner.py
  任意 OneCode v2 (OneCode.json / candidate.json + tools.json)
    → 仿真原版 Program / Robot / RpentExecutor / guard_executor
    → JSON-line RPC ({"command": skill, "args": {...}})
        │
        ▼
进程 2（独立 Worker）：sim2real/worker_runner.py + field_plant.py + prompt_engine.py
  ├── observe(mode="capture") ──► vision_bridge.py（单帧 RGB-D + SAM3/WAPR + visual_fit）
  ├── grasp_candidates / generate_grasps / pair_hands / inspect_motion / evaluate_grip / hold / chair_push_tools
  └── move_bimanual / change_stance / push_bimanual / release_bimanual
        1. 内置官方 purefive（onecode-pure-five/1）：
           - 高层 move_bimanual → purefive.compile_move(args, state) → plan.sample(i)
           - 五点/推椅/站立保持 → purefive.Window.sample(...) → purefive.encode_window(...)
           - 严格区分手掌系与策略手标记系（world_T_marker == world_T_wrist @ T(+0.120, 0, 0)）
        2. 禁止运行期高频五点补偿：
           - 关闭 Tracking.correct()、位置/旋转误差积分、即时比例补偿、接触点误差补偿
           - 关闭 Landing.update()、StanceBrake、运行期 ArmSpan.guide() 与执行期 IK
           - 仅在独立传感器观测层做延迟根位姿时间同步（FieldDevice / propagate_root）；
             可选对照开关 --observer-arms（默认关闭）启用 purefive.feedback.FeedbackAtSlot
        3. 输出精确 10,979 字节 18 通道 masked_mimic_* prompt + 584B AlignedObs + 12 轴 Revo2 目标
        │  Unix SOCK_SEQPACKET v2（请求 3,104B / 回包 12,347B）
        ▼
进程 1（原生单一写端）：native/sim2real-owner（C++20 + TensorRT + Unitree SDK2 + MuJoCo 3.3.6）
  ├── 单一原版 37 输入 Metatron S0 TensorRT（精确原图 SHA-256 8022fb53…）
  ├── 唯一 29 轴 LowCmd + 12 轴 Revo2 HandCmd DDS 写端（不链接 MotionSwitcher）
  ├── 原生 8×2.5 ms 子步目标斜坡（native/target_ramp.hpp，与仿真 tracking.py::expand 逐位一致）
  ├── 原生动作历史仅由 C++ 宿主按实际接受拍独占维护（不重复更新历史、不重复注入延迟）
  ├── 仅保留最基本物理停机保护：29 轴关节限位、原生 PD 增益、硬件力矩保护、29.79° 实测倾角保护、
  │   DDS 独占/新鲜度看门狗、H 锁保持、X/急停 20 拍阻尼退出
  └── 通用操作员控制台：S 接管 → 任意次 V 拍照 / G 确认动作 → H 保持 → X 阻尼退出
```

---

## 2. 目录结构

```text
adapter-sim2real/
├── sim2real-field.sh          # 统一入口脚本（自动查找 Python 与依赖，支持环境变量覆盖）
├── README.zh-CN.md            # 本说明文档
├── compare_grip_runs.py       # 现场握椅回执指标对比脚本（抖动/倾角/到位误差/接受率）
├── purefive/                  # 逐字节内置的官方 onecode-pure-five/1 翻译层（含 vendor/protomotions）
├── native/                    # 通用原生单一写端宿主源码（C++20）
│   ├── build-sim2real.sh      # 便携构建脚本（支持环境变量覆盖路径与 GPU UUID）
│   ├── sim2real_station.cpp
│   ├── sim2real_idle.hpp
│   ├── sim2real_reference.hpp
│   ├── sim2real_session.hpp
│   ├── target_ramp.hpp        # 8×2.5 ms 子步目标斜坡
│   └── ...
├── sim2real/                  # 3 进程桥接与通用 OneCode 运行时
│   ├── config.py              # 便携路径解析、v2 协议编解码、Revo2 换算、现场腕部安装绑定
│   ├── entry.py               # CLI（--purefive-check / --check / --offline / --report / --feet）
│   ├── package_loader.py      # 通用加载器：支持 D12 / C0020 / deliveries / 任意 OneCode v2 ZIP
│   ├── prompt_engine.py       # 50 Hz 纯五点翻译引擎（直接调用 purefive + FieldDevice）
│   ├── field_plant.py         # 仿真 Worker 兼容壳（覆盖全套 OneCode 原子工具）
│   ├── chair_push_tools.py    # 推椅任务工具支持（change_stance / push_bimanual / release_bimanual）
│   ├── vision_bridge.py       # 单帧 RGB-D 视觉桥与离线归档视觉提供器
│   ├── agenthand_worker.py    # 独立 AgentHand 抓姿候选子进程（避免 GIL 干扰 50 Hz 回路）
│   ├── worker_runner.py       # 进程 2：独立 Worker + 50 Hz 参考服务
│   ├── host_runner.py         # 进程 3：独立 OneCode v2 Host（RpentExecutor）
│   ├── native_bridge.py       # 进程 1：现场预检/视觉/sim2real-owner 监督与离线 MockOwnerClient
│   └── tests/
│       └── test_parity_and_bridge.py
├── g0001_field/               # 现场预检、DDS 辅助与本地/远端视觉服务接口
├── stationary/                # 现场网络/状态探针与登录脚本
├── runtime3/                  # 常驻视觉/曝光/反馈头与公共设施
├── bridge3/                   # 公共端口映射依赖
├── chair_approach_grip/       # 公共工具契约依赖
└── site_vision/               # 现场手腕安装配置（profile.json）与单帧视觉几何拟合
```

---

## 3. 从 `git clone` 到开始 OneCode 实验（完整步骤）

### 第 1 步：克隆仓库并校验公开文件完整性

```bash
git clone https://github.com/Zxbxdxd/Metatron-middle.git
cd Metatron-middle
sha256sum --quiet --check SHA256SUMS
```

### 第 2 步：准备 Python 3.10+ 环境并做零硬件自检（无需私有资产）

只需标准科学计算依赖（`numpy`、`scipy`、`torch` CPU 版即可跑通纯五点翻译校验；如已按根目录 `./install.sh` 或 `bash tools/quickstart.sh` 建好 `.portable/env` 或 `.venv`，脚本会自动识别）：

```bash
# 若尚未创建 Python 环境，可快速建立本地 venv（或直接使用已有 Python 3.10 环境）
python3 -m venv .venv
.venv/bin/python -m pip install numpy scipy torch

# 运行公开零硬件 PureFive 自检（自动校验 62 个 purefive 文件、10,979B 打包、D12 编译与 C0020 契约）
./development/RSI-3.0-OneCode-20261227/adapter-sim2real/sim2real-field.sh --purefive-check
```

预期返回码 `0`，并输出 JSON 报告（含 `d12_move_30`、`d12_move_46` 的 `prompt_bytes=10979` 签名以及 `readiness` 就绪清单，明确列出后续真机实验还需放置哪些私有资产）。

### 第 3 步：放置工作站私有资产（开展完整离线闭环与真机实验所需）

本公开仓库不包含受版权/现场限制的私有资产（G1 Unitree SDK2、Metatron S0 ONNX/TensorRT 引擎、ProtoMotions 原生静态库、MuJoCo 场景包与完整仿真任务导出包）。请从内部维护者获取后按下列目录放置到仓库根目录（或保留在独立目录并通过 `SIM2REAL_WS_ROOT` 指定）：

| 资产 | 默认相对路径（或环境变量覆盖） | 用途 |
| --- | --- | --- |
| 仿真转换与任务导出包 | `exports/RSI3-OneCode-to-Metatron-20261229/`（`SIM2REAL_SIM_EXPORT_ROOT`） | `--offline` 与 `--feet` 加载 OneCode Host/Worker 支撑代码与机器人 MuJoCo 模型 |
| Metatron S0 原生资产 | `data/hardware/put_cup-20261217/metatron/`（`SIM2REAL_METATRON_DIR`） | `engine37.o`、`libprotomotions_*.a`、`robot.xml`、`fk.fp32.plan`、`robot37.fp32.plan` |
| ProtoMotions 原生头文件 | `data/local-runtime/metatron/ProtoMotions/deployment/native/`（`SIM2REAL_NATIVE_DIR`） | 编译 `native/sim2real-owner` |
| Unitree SDK2 | `data/unitree/sdk2/`（`SIM2REAL_SDK_DIR`） | `libunitree_sdk2.a` 与 CycloneDDS 头文件/动态库 |
| TensorRT / CUDA 运行库 | `data/hardware/ws2-import/runtime/`（`SIM2REAL_RUNTIME_LIB`） | `libnvinfer.so.10`、`libcudart.so.12` |
| MuJoCo 3.3.6 头文件与库 | `data/validation/rsi-compact-20261224/sim-deps/mujoco/`（`SIM2REAL_MJ_DIR`） | `libmujoco.so.3.3.6`（及 Python 环境中的 `mujoco`） |
| 历史站点绑定记录 | `development/RSI-3.0-OneCode-20261227/runs/r3-g0001-13316/` | 复用 `g0001_field` / `site_vision` 平台校验与相机内参核对 |

> **提示**：上述私有资产与本仓库原有的 `adapter` / `adapter-d0281` 目录布局一致，请直接放置（或软链）到仓库根目录对应路径；若仅做 `sim2real/` 编译与 PureFive 离线验证，也可设置 `export SIM2REAL_WS_ROOT="$HOME/RSI_CODE_ws"` 指向已有资产根目录。

### 第 4 步：编译本机原生宿主 `native/sim2real-owner`

在另一台带 NVIDIA GPU 的工作站上，推荐传 `SIM2REAL_GPU_UUID=auto` 自动绑定本机 GPU UUID：

```bash
SIM2REAL_GPU_UUID=auto \
  bash development/RSI-3.0-OneCode-20261227/adapter-sim2real/native/build-sim2real.sh
```

脚本会自动验证：
- 无缺失动态库、无外部残留路径；
- 存在 DDS 写符号且**不包含** `MotionSwitcher` 符号；
- 输出 `native/sim2real-owner` 的 SHA-256。

（其余现场预检辅助二进制 `g0001_field/bin/*`、`stationary/ready3/bin/*`、`runtime3/shutter`、`runtime3/feedback-reader` 可在对应子目录运行各自的 `build*.sh` 构建。）

### 第 5 步：完整离线核验与闭环回归（零硬件）

```bash
cd development/RSI-3.0-OneCode-20261227/adapter-sim2real

# 1. 核对原生二进制、purefive 校验和、OneCode 契约与手腕安装配置
./sim2real-field.sh --check --case D12
./sim2real-field.sh --check --case C0020

# 2. 运行完整离线一致性与双进程 SOCK_SEQPACKET 端到端闭环回归（零硬件）
./sim2real-field.sh --offline --case D12
./sim2real-field.sh --offline --case all
```

### 第 6 步：运行任意 OneCode 真机实验（须现场授权、独立防跌与急停就位）

```bash
cd development/RSI-3.0-OneCode-20261227/adapter-sim2real

# 1. 运行内置纯五点原地握椅（D12，默认用例）
./sim2real-field.sh --feet --case D12 --hands-clear --login

# 2. 运行内置推椅 OneCode（C0020，来自仓库 onecodes/programs/c0020-chair-push）
./sim2real-field.sh --feet --case C0020 --hands-clear --login

# 3. 直接运行任意 OneCode v2 交付 ZIP（例如仓库 deliveries/ 或自定义路径）
./sim2real-field.sh --feet --hands-clear --login \
  --package ../../../deliveries/d0334-standing-grip-agent-candidate/RSI3-D0334-StandingGrip-Agent-Candidate.zip

# 4. 可选：自定义任意 candidate.json + tools.json 覆盖执行
./sim2real-field.sh --feet --case D12 --hands-clear --login \
  --candidate /path/to/OneCode.json --tools /path/to/tools.json

# 5. 可选对照实验：开启 observer_arms 因果状态预测（默认关闭，仅做传感器时间同步）
./sim2real-field.sh --feet --case D12 --hands-clear --login --observer-arms
```

现场操作员通过原生终端逐键控制：`S`（接管站立）→ `V`（单帧视觉采集）→ `G`（确认并执行动作）→ `H`（锁定保持）→ `X`（20 拍平滑阻尼退出）。

查看最近实验回执与对比指标：

```bash
./sim2real-field.sh --report --recent 10
python3 -B compare_grip_runs.py
```

---

## 4. 常用环境变量一览

| 环境变量 | 作用 | 默认值 |
| --- | --- | --- |
| `SIM2REAL_WS_ROOT` | 私有资产与回执根目录 | 仓库根目录 |
| `SIM2REAL_PYTHON` | 指定 Python 3.10+ 解释器 | 自动按 `rsi-compact` → `.portable/env` → `.venv` → `python3` 查找 |
| `SIM2REAL_SIM_EXPORT_ROOT` | 仿真转换导出包路径 | `$SIM2REAL_WS_ROOT/exports/RSI3-OneCode-to-Metatron-20261229` |
| `SIM2REAL_PUREFIVE_ROOT` | PureFive 示例与清单目录 | 优先 `exports/RSI3-PureFive-Deploy-20261230`，否则自动回退仓库内置 `deliveries/d12-purefive-standing-grip` |
| `SIM2REAL_HARDWARE_STORE` | 现场回执 `sim2real-s0-*` 落盘目录 | `$SIM2REAL_WS_ROOT/data/hardware` |
| `SIM2REAL_NATIVE_OWNER` | 自定义原生宿主二进制路径 | `adapter-sim2real/native/sim2real-owner` |
| `SIM2REAL_GPU_UUID` | 编译与运行绑定的本机 GPU UUID（可设 `auto`） | 原工作站默认 UUID |
| `RSI_VISION_BACKEND` | 视觉后端选择（`local` 本地 GPU 或 `a4` 远端视觉服务） | `local` |

---

## 5. 安全与验收边界

- **单一控制写端与硬件互斥**：所有运动均通过唯一原版 37 输入 Metatron S0 宿主 `native/sim2real-owner` 发送，并遵守 `OPERATOR_LOCK` 与 `GPU_LOCK` 互斥锁；
- **换机核验要求**：`site_vision/profile.json` 中的 `revo2-site-20261225` 腕部安装四元数与相机内参对应原 G1 实机装配，更换机器人或重装灵巧手后必须重新核验；
- **诚实验收语义**：离线校验与运动执行回读完成均不等同于真机独立物理验收，回执中 `physical_acceptance` 在无独立外部验收通道时保持 `null`，适配层绝不伪造成功。
