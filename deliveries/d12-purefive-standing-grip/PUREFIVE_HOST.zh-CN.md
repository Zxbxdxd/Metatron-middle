# 宿主集成与排障

本说明配合 [部署说明](README.zh-CN.md) 使用。第一次接入时先用 `demo.py` 和 `verify.py`。目标是复现仿真输入边界。原场景启动、在线视觉服务、机器人场景资产及 GPU 派发均由接收组管理。

## 1　冻结来源

| 场景组 | 上游宿主 | 组装后的关键代码 |
| --- | --- | --- |
| 原地握椅 | support51 | [chair](native/chair/) |
| 微波炉系列 | support51 | [oven](native/oven/) |
| 12.22 示例 | support51 | [cam4](native/cam4/) |
| M8 | support52 | [m8](native/m8/) |

以 [入口计划](proof/plan-check.json) 和 [工作端清单](manifests/workers.json) 查版本绑定。`source/support51` 和 `source/support52` 为各自发布中的关键模块，`manifests/support*.json` 是上游完整清单，`SHA256SUMS` 专门覆盖本交付。`native/common` 保存共用底层源码，场景目录覆盖同名文件。四组工作端的 `motion_direct.py` 对应同一实现。

`purefive` 属于移植接口。时间轴、原地和步行编码、状态观察器使用原实现。`_compile.py`、`motion_binding.py`、`_soles.py` 从原执行端提取所需函数，导入改到包内。`api.py` 和 `history.py` 是交付用的公开封装。`vendor` 含实际编码所需的 ProtoMotions Python 子集与 [原许可](purefive/vendor/LICENSE-ProtoMotions.md)。其余上游宿主、训练和调度环境无需复制。

各组入口的导入核对命令分别启动干净进程，检查 `SlotClock` 所在模块、`motion_direct` 和 `metatron_walk` 的路径。不连接设备或运行场景。

~~~bash
for profile in chair oven cam4 m8
do
  python -B native/check_imports.py "$profile"
done
~~~

## 2　已有同源 RSI 宿主

1. 对照 [组装脚本](source/support51/slot_install.py)。`native/chair/rsi_onepass_a4/slot` 已是组装结果。沿用宿主原始场景依赖和动作分派，不能把该目录作为完整仿真工程覆盖过去。`remote.py`、`worker.py` 等保留原宿主上下文，仅供源码对照。
2. 新仿真实例继承 [SlotMixin](native/chair/rsi_onepass_a4/slot/runtime.py)。在 `sim.d.time == 0`、尚未绑定 Native 且首个动作未提交时由宿主执行一次 `runtime.attach(sim, seed, seal)`，之后再进入初始化。`seal` 必须来自已绑定的场景，`feedback` 与 `runtime.PROFILE` 一致，`simulation_only=true`、`robot_output=false`、`scene_truth=false`。运行中途不热切换。
3. [encoder.install](native/chair/rsi_onepass_a4/slot/encoder.py) 在 attach 内重置旧补偿并禁用 `native.tracking.correct` 和 `native.landing.update`。保留原 [tracking.expand](native/chair/rsi_sim2real/tracking.py) 的电机子步插值。仅复制 `minimal.py` 或只改 `tracking="native"` 仍可能留下旧回写路径。
4. 保留 [motion_direct.drive](native/chair/rsi_chair_push/motion_direct.py) 的 `build → sealed_reference → schedule → tick` 路径。参考对象由原宿主创建。移植版 `Plan.sample` 返回 18 个输入及手指目标，用于外部宿主，避免将两个模块构造的同名 Reference 类交叉传递。
5. [输入采样](native/chair/rsi_sim2real/metatron_walk.py)、[原生提交](native/chair/rsi_sim2real/minimal.py)、[原生 PD](native/chair/rsi_sim2real/native_plant.py) 与场景判据保留。初始化、保持和步行切换均沿用同一 S0 及其动作历史。

## 3　独立宿主的 19 路输入

完整名称、张量维度和类型见 [onnx_schema.json](purefive/onnx_schema.json)。批量维固定 1。数值为 float32，掩码按图定义为 bool。`merge_inputs` 要求 18 路目标与 19 路状态名称互斥且完整。原 37 输入图只接收这些字段。

| 通道数 | 字段 | 来源 |
| ---: | --- | --- |
| 1 | `current_action` | 最近一次完整提交的 PD 位置端点，经图绑定的 offset 和 scale 反归一化 |
| 2 | `noisy_anchor_pos / noisy_anchor_rot` | 对齐后胸部 FK 的世界坐标和 xyzw 姿态 |
| 2 | `noisy_dof_pos / noisy_dof_vel` | 按 `robot37.joint_names` 排列的 29 路本体位置与速度 |
| 1 | `noisy_root_local_ang_vel` | 骨盆局部角速度，不能用胸部旋转差分替代 |
| 5 | `noisy_historical_*` | 前 8 次已接受的关节位置、速度、胸部旋转、骨盆角速度和动作，最近在前 |
| 8 | `scene_boxes_*` | 原图停用几何通道的占位。`scene_boxes_object_rot` 最后一维 w 为 1，其余置零，不注入仿真场景真值 |

已有同源历史缓冲区就继续使用。没有时可直接使用 [ObservationHistory](purefive/history.py)。以下片段描述宿主对应的三个调用时点，各变量由本地仿真提供。

~~~python
from purefive.history import ObservationHistory
from purefive import merge_inputs
import json
from pathlib import Path

# 每个 episode 一次，initial_q 是原生接管时的实测 29 轴位置
cfg = json.loads(Path("model/robot37.json").read_text())
hist = ObservationHistory(cfg, initial_q)

# 仅在控制时隙获准后，按当前对齐测量准备
obs = hist.prepare(chest_xyz=xyz, chest_xyzw=quat, q=q, dq=dq,
                   pelvis_gyro_local=gyro)
sample = plan.sample(i)
feed = merge_inputs(sample.goals, obs)
# 在这里由宿主执行 S0 推理、原保护、Revo2、原生电机和物理提交

# 仅在完整的原生回执确认后
hist.accept(applied_endpoint_rad, confirmed_substeps=confirmed_count)
i += 1
~~~

`applied_endpoint_rad` 为最后一个子步确认的目标位置。换算公式为 `(endpoint - pd_action_offset) / action_scale`。初始缺少历史时用首个测量填充，历史未满时复制最早的有效样本。不能把图输出 `actions`、实测关节位置或被拒的提案直接追加到历史。该模块不校验外部电机票据，原始执行端仍负责逐子步核对。部分提交、控制故障或未知回执要交还原保护处理，不可伪造完整提交。

## 4　SIM-B 压力档时序

- 仿真侧 [虚拟传感器](purefive/sensors_b.py) 负责噪声、时间戳及排队。原型参数为 `SIM-B / stress`，策略周期 20 ms，物理步 2.5 ms，策略延迟一个周期。记录见 [slot-feedback.json](proof/integrated/slot-feedback.json)。时间戳使用毫秒，MuJoCo 的 `data.time` 使用秒。已有同等传感器链路时只接一次。
- [FeedbackAtSlot](purefive/feedback.py) 属于状态支路。每个仿真实例使用独立测量 Walker 和独立 MjData。先将带时间戳的测量写入该副本，再调用 `prepare(mapped_ms, slot_ms)`。[observer_arms](purefive/observer.py) 使用上一条实际提交序列和当前测量，做根部运动学对齐及双臂状态预测。预测没有未来指令，不读足底力，也不写五点。Walker 需要同源 `model/data/q/v/e/feet/base/torso/arm_indices/sense` 及对应惯性参数，见 [原生接口](native/chair/rsi_sim2real/metatron_runtime.py)。
- 一次成功提案保持原生 PD，400 Hz 下共 8 个子步。原 G1 链前 2 个子步保留上一端点，再由 `expand` 插值到新端点，目标和增益不变。图推理后的保护、限位和子步确认均由原宿主负责。
- 8 个子步确认后才向观察器传 `committed(applied_slots)`，形状 `(8,3,29)`，每个子步依次为位置目标、Kp、Kd。原始历史缓冲也只确认一次。一次完整的延迟保持向观察器传 `held(last_native_endpoint)`，形状 `(3,29)`。在保持时不调用 `hist.prepare/accept`、不推进规划游标、不滚动动作历史。过期测量或中断沿用原保护，不自动续跑。
- `proof/integrated/slot-feedback.npz` 保留 2,231 个控制时隙。2,227 次接受，其余 4 个为延迟保持。`physical_ticks` 在该回执里计的是控制时隙，不是 MuJoCo 子步。该记录同时包含初始化和其他阶段，不能与两个动作的 594 拍直接等同。

## 5　可选步伐

自适应选择属于任务层。`feet.options` 的位移以当前水平骨盆轴表达，起点是上次接受的名义踝参考。用 `swing` 明确左右侧。缺省零平移保持支撑，显式选择才允许原地摆脚。固定请求不调用择步函数。

- 同源测量 Walker 可在每个获准的自适应动作拍开始时调用一次 `plan.evaluate_step(i, walker)`，随后 `plan.sample(i)`。从第 1 拍开始按序调用，历史用 FK 推算质心和捕获点，读取脚底 CAD 几何，无足底力。只有请求的时窗、阈值和授权选项允许时才重编译一次剩余参考。记录返回的 `selected`、候选余量和该时刻的实测踝位。
- 若原任务层已经运行相同的选择规则，仅在它确定选项后调用一次 `plan.select_once(option_index, at_tick)`，索引从 0 开始，在取该拍前调用。不要同时启用两种选步路径。仅 `sample` 不会替任务选择步伐。
- 比较结果时分开核对请求、名义五点、S0 目标、实际踝 FK 与任务进度。原地名义不摆脚仍可能伴随被动物理位移。

## 6　对方发现抖动时的核对顺序

1. 固定 `args/state/tick`，替换状态噪声。`prompt_signature` 应保持相同。若变化，检查逐拍重算锚点、旧 FK 回写、落脚修正、提前切换 R1/FK11 和时钟错位。相邻拍自然沿轨迹变化是正常行为。
2. 若 18 路一致，逐个对照 `example/obs-46-111.npz` 的 19 路，优先看胸部和骨盆混用、重复延迟、历史顺序、四元数和关节顺序。`example/state-trace.npz` 是 D 组已接受测量及端点的精简记录。
3. 若 37 路一致，核对图摘要、数值精度、执行提供器、输出字段名。对照 `example/output-46-111.npz`。随后比较原生限位、子步插值、增益和物理模型。
4. 若输入输出都一致但抓取不到位，复查手标记变换和任务参考。旧组 B、C 在停用反馈后未握稳，D 组通过显式路点改善到位，见 [原始对照](proof/results.csv)。仅关闭补偿不能保证任意动作成功，不能通过放宽独立验收或套用 D12 世界坐标解决。

已知覆盖范围为当前已登记对象、已解析候选和明确绑定的动作。独立接口不提供旧帧跟踪标签续用、在线视觉、候选库解析、回滚、抓持判断或独立评分服务。需要这些语义时在原宿主中保留相应工具。
