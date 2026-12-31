# RSI 3.0 纯五点翻译层部署说明

**适用范围**　其他 G1 仿真组接入 Metatron S0。交付日期 2026-12-30。翻译协议 `onecode-pure-five/1`，OneCode 运动协议 `rsi-agent-motion/1`。本包无真机入口。

目标是让同一份 OneCode 请求、同一初始绑定和同一已确认拍序产生相同的策略目标。**先用包内样例核对输入，再接自己的机器人和场景。** 仅替换手腕修正函数无法复现这条链路。

## 1　选包和第一次验证

- 已有同摘要的 37 输入 S0 时用 `-lite.zip`。含代码、模型配置、案例、工具契约、记录和离线验证。
- 需要模型时用 `.zip` 完整版。两版程序相同，完整版多一份 `model/unified_pipeline.onnx`。只解压其中一份，进入包含 `verify.py` 的目录。
- 原图 SHA256 为 `8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344`。模型身份和关节顺序见 [robot37.json](model/robot37.json)。图相同且输入顺序不同也会造成动作差异。

建议在 Linux、Python 3.10 的独立虚拟环境中复核。以下命令在解压包根目录执行。自检不连接服务器，不启动物理仿真或电机。依赖安装需要可用的软件源或相应的离线 wheel。

~~~bash
python3.10 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python -B demo.py
python -B verify.py
~~~

`demo.py` 取握椅第二段的第 111 拍，应输出 `R1 111/386` 和 37 个字段。18 路目标 SHA256 应为 `d11e2e141a1760ac57066bbe65cdf581cca736a2fa883ff70eae34b2004526f7`。

原地 R1 编码只需要上述基础依赖。步行 FK11 使用 PyTorch、随包 ProtoMotions 子集和 MuJoCo 相关依赖。以下是独立 CPU 对照环境。已有 GPU 宿主应保留自己的 ORT 提供器，避免在该环境叠装 CPU 版。无窗口 Linux 机器需具备 MuJoCo 所用的 EGL 库。

~~~bash
python -m pip install -r requirements-full.txt
export MUJOCO_GL=egl OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
# 完整版
python -B verify.py --fk11 --onnx
# 精简版如需对照 S0，把下一行的路径替换为自己的同摘要模型
python -B verify.py --fk11 --onnx --model /path/to/unified_pipeline.onnx
~~~

脚本首先检查包内 `SHA256SUMS`，随后核对两个动作和状态历史。`--fk11` 加测一个既有步行窗口及合成支撑输入。`--onnx` 对照三个已记录时刻的 S0 CPU 原始输出。任一失败都会非零退出。建议保留原包作对照，在工程副本中接入。

## 2　应该接在哪一层

~~~text
OneCode 调用 move_bimanual
    ↓  宿主绑定当前状态、同帧对象、候选、手指和任务许可
compile_move(args, state) → 一次规划名义五点与双手手指序列
    ↓  由确认拍序取样
plan.sample(i) → 18 路 masked_mimic_* ─────┐
                                           ├─ merge_inputs → S0 的 37 个输入
时间对齐后的测量、已提交历史、场景占位 → 19 路 ┘
                                                    ↓
手指 fingers_rad → Revo2                  原生 29 轴目标及增益
                                                    ↓
                                         原保护、提交、物理回执
~~~

本包提供两种接法。**在同一台机器人上只用一条路径，保留一个状态历史所有者。**

| 对方已有的能力 | 应接入的文件 | 由原宿主继续负责 |
| --- | --- | --- |
| 已有工具调度、S0 推理和仿真电机 | 复制整个 [purefive/](purefive/) 到 Python 工程目录，使用 [api.py](purefive/api.py) | 取景、FK、时间戳、状态历史、执行、安全和独立验收 |
| 已有符合语义的完整五点数组 | `Window.sample` 加 `encode_window`，见下文 | 名义参考、支撑授权、动作判据和手指时间轴 |
| 已有同源 RSI 宿主，需逐行对齐 SIM-B | 对照 [原生宿主接法](HOST.zh-CN.md) 和 `native/<profile>` | 接好世界模型、机器人、单帧视觉与原场景判据 |

**移植默认用第一种。** `purefive` 通过相对导入独立使用，不需要原工作区路径。首次运行 FK11 会加载随包的 ProtoMotions。若同进程已有另一版 ProtoMotions，给翻译模块使用独立 Python 进程，避免混用。`source` 和 `native` 供对照，勿将四个场景目录同时加入模块搜索路径。

## 3　从 OneCode 请求接入

OneCode 继续调用 `robo.call("move_bimanual", **args)`。接收端取参数本体，去掉 RPC 外壳。宿主负责提供可信的 `state`，并核对当前分支和单帧身份。OneCode 不能自行提供 FK 真值、替换当前绑定或直接写入关节。

可运行的最小示例见 [demo.py](demo.py)。把下列两个 JSON 读取替换为自己的动作参数和当次绑定即可。示例用记录第 111 拍，真实新动作从第 1 拍开始。

~~~python
import json
from pathlib import Path
import numpy as np
from purefive import compile_move, merge_inputs, prompt_signature

ex = Path("example")
def read(name):
    return json.loads((ex / name).read_text(encoding="utf-8"))

args = read("request-46.json")
state = read("state-46.json")
plan = compile_move(args, state)
sample = plan.sample(111)
with np.load(ex / "obs-46-111.npz", allow_pickle=False) as obs:
    inputs37 = merge_inputs(sample.goals, dict(obs))

goal_hash = prompt_signature(inputs37).hex()
left_rad, right_rad = sample.fingers_rad
# 如需离线推理，session 是已有的同版本 S0 InferenceSession
# q_target, kp, kd, actions = session.run(
#     ["joint_pos_targets", "stiffness_targets", "damping_targets", "actions"], inputs37)
~~~

### 绑定字典

完整示例见 [入镜请求](example/request-30.json)、[入镜状态](example/state-30.json)、[握椅请求](example/request-46.json)、[握椅状态](example/state-46.json)。这两段之间有观察和候选选择。不能在其他场景直接复用旧的 ID 或世界坐标。

| `state` 中的键 | 来源与约定 |
| --- | --- |
| `state_id`、`frame_id` | 宿主当前状态与单次曝光的标识。注册对象、候选、配对必须来自该帧。无视觉依赖的动作可没有帧 |
| `floor_m` | 本段开始时的参考地面高度，单位米。整段固定 |
| `snapshot.anchor` | 上次接受的名义五点末态，形状 `(5,4,4)`。首次接管按实测五点初始化 |
| `snapshot.measured` | 当前同一时标的五点 FK，形状同上。与名义锚点分开保存 |
| `snapshot.base` | 当前 `world_T_pelvis`，4×4。规划器取其水平朝向 |
| `snapshot.palms` | `left/right` 两侧实测 `world_T_palm`，对应 Revo2 手掌基座 |
| `snapshot.mounts` | `left/right` 的 `palm_T_marker`。通过机器人刚性安装关系计算 |
| `snapshot.fingers`、`limits` | 左右手各 6 个已提交的手指指令及各自 `[lower,upper]`，单位 rad |
| `snapshot.objects` | 已登记对象 ID 到 `world_T_object` 的映射。无对象用空字典。只接受当前有效注册 |
| `snapshot.prior_prompt` | 仅声明 `join_s` 时需要。从上一拍已接受的手侧目标提取，见原版 `motion_binding.prior_prompt` |
| `candidates`、`pairs` | 当前候选 ID 到已解析的手侧、对象、帧、`poses` 和 `digits`，以及配对绑定。宿主先解析候选库 |
| `holds` | `carry/region` 所需的实测持物关系，按手侧给出 `grip_id / object_id / frame_id`。要求对象有当前注册 |

所有齐次矩阵遵循 `world_T_frame`，使用米、秒、弧度。动作中的四元数用 `xyzw`，MuJoCo 的 `xquat` 读出为 `wxyz`，转换一次。五点依次为胸部、左踝、右踝、左策略手标记、右策略手标记，对应模型槽位 `16,7,13,24,32`。掩码内部排序由编码器处理。

**手掌与策略标记的偏置最容易接错。** 原 G1 标记在同侧 `wrist_yaw_link` 局部 X 正方向 0.120 m。先算 `world_T_marker = world_T_wrist @ wrist_T_marker`，再算 `palm_T_marker = inv(world_T_palm) @ world_T_marker`。每拍实际传给策略的手标记由规划掌位乘该固定变换得到。手掌基座上不要额外再加 120 mm。`model/mount.json` 描述相机安装，不能当成掌腕偏置。

### 已有五点轨迹时的低层接法

~~~python
from purefive import Window, encode_window
import numpy as np

# points_m 为 [N+1, 5, 3]，rot 为 [N+1, 5, 3, 3]，第 0 行是起点
yaw = np.unwrap(np.arctan2(rot[:, 0, 1, 0], rot[:, 0, 0, 0]))
timeline = Window(points_m.copy(), rot.copy(), yaw, float(floor_m))
# 这些参数由当前 OneCode 时间轴决定。原地 gait=False，held=()
w = timeline.sample(i, gait=is_walking, held=occupied_sides)
goals18 = encode_window(w)
~~~

调用方须保持数组和地面锚点不变。按 `i+[3,8,15,24,35]` 取五个未来槽，分别为 60、160、300、480、700 ms，越过段末时重复末帧。`i` 是整条请求的拍号，多个 segment 共用同一个时间轴。原地使用 R1，授权摆步时间段使用 FK11，收步后回到 R1。`held` 仅在步行时按 `carry/region` 指定侧别。

## 4　运行时必须保留的语义

1. 编译发生在动作边界。两手都填 `tracking="native"`。移除旧请求中的 `tracking="fk"`、`fk_start_s`、`landing_blend_s`。旧源码中的 `Tracking.correct` 和 `Landing.update` 在当前原生宿主初始化时已禁用。独立 API 不会调用这两个函数。
2. 参考随已接受拍序前进。S0 仍在 50 Hz 使用新的本体测量。相同计划和相同拍号得到相同目标。传感器噪声、FK 偏差、胸倾误差都不得在翻译器里逐拍重写五点。要修正抓位，由 OneCode 在动作边界显式提交新计划。
3. `fixed + move` 可同时声明物理目标和显式 `reference_palm`。后者使用世界系 `xyz, xyzw`，只影响策略提示。碰撞、到位、握持和独立验收始终按原始物理目标。D12 的路点只用于本样例，不能当作跨任务常量。
4. `fixed` 不生成摆脚。`specified` 只执行请求中的落脚。`adaptive` 只在 OneCode 授权时窗内从其提供的选项中选取，允许不动。原宿主等价用法见 [HOST.zh-CN.md](HOST.zh-CN.md)。一旦选中就只重编译一次剩余参考。实测漂移不代表任务发出了步伐。
5. Revo2 左右手独立执行 `sample.fingers_rad`，形状 `(2,6)`。每手依次为拇指掌骨、拇指近节、食指、中指、无名指、小指近节。采用 [原关节定义](native/common/runtime/rsi_revo2/model.py)。它们不占用 S0 的 29 轴。
6. 原生目标、增益、保护、真实接触、独立验收和退出路径交给现有宿主。本包不加执行期 IK、外层伺服、第二套平衡控制、足底力反馈或辅助抓持。已开过一次的 SIM-B 延迟不要在下游再加一拍。

## 5　交接验收

| 对照 | 已有证据 | 对方需要复查 |
| --- | --- | --- |
| 原地 R1 | 208 拍入镜和 386 拍握椅，逐拍比对 18 路目标摘要、窗口、五点位置旋转和手指 | 相同软件版本下 594 拍摘要逐拍一致 |
| 历史 | 2,227 次提交和 4 次保持，抽 3 拍核对每个状态字段 | 保持时不滚动历史，关节顺序、时间戳和姿态格式正确 |
| FK11 | D0445 一个既有窗口及合成的调步与不动对照 | 掩码严格一致，浮点绝对误差不超过 `1e-6`。实际落脚效果须另在目标仿真核验 |
| 原图 | 3 个 S0 CPU 推理样本 | 位置目标绝对差不超过 `1e-4 rad`，原生增益不超过 `1e-6`。这是接口回归容差 |
| 真实任务 | [既有握椅回放结果](proof/integrated/result.json)来自固定观测与候选记录，11 项物理判据通过 | 目标仿真从自身初态、自然垂臂、单帧观测重新执行，独立判定。不以离线比对替代任务验收 |

[任务程序](example/OneCode.zh-CN.md) · [机器可读 OneCode](example/OneCode.json) · [工具契约](example/tools.json) · [原调用顺序](example/onecode-requests.json) · [组别记录](proof/results.csv) · [历史对比录像，含未通过组](proof/ABCD-grip-50fps.mp4)

本次交付覆盖运动翻译、可选状态打包、参考宿主源码和离线数据。对方需自备机器人场景、相机、视觉注册、候选生成、执行宿主与独立裁判。附带的物理成绩只属于原仿真记录。不同初态、新随机化和其他组环境尚未在本交付中复验。
