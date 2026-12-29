# Metatron S0 公共站姿宿主部署核对

2026-12-27　工作范围为本机代码、原有产物和历史真机回执。**本版待现场重新授权验证。** 本次没有连接 G1、切换模式、重启服务、启动 GPU 推理、取景或发送电机指令。已经按操作员确认归档本轮现场锁。后续优先验收纯站姿，之后再单独评价 OneCode 的双手动作。

[交互曲线](evidence/kascb5c2/posture.html) · [逐阶段测量](evidence/kascb5c2/analysis.json) · [部署核对明细](evidence/kascb5c2/deployment.json) · [18:27 基线归档](evidence/kascb5c2/baseline-fw5s6e7d.tar.gz) · [本次修改前的宿主](evidence/kascb5c2/pre-fix-host.tar.gz)

## 1. 部署范围和实测基线

保持原 37 输入、29 轴、50 Hz Metatron S0。共用入口为 [onecode-live.sh](../onecode-live.sh)。独立站姿和 OneCode 各自装载对应的宿主二进制，运行时只允许一个身体写端。控制与 FK 采用同一台本机 NVIDIA GeForce RTX 5070 Ti Laptop GPU，设备 UUID 为 `GPU-54a39c9d-2093-b4e2-5b9e-ba9206d29bee`。G1 继续使用 `enp130s0` 专口，主机 `192.168.123.98` 直连 `192.168.123.164`。A4 GPU3 仅服务 OneCode 视觉，公共站姿不依赖这台远端算力。

| 保留的原始文件 | SHA-256 |
| --- | --- |
| [robot37.fp32.plan](../../../../data/hardware/put_cup-20261217/metatron/robot37.fp32.plan) | `bd4f276f115bdd68454a0e3061288a6f17f736b5f3f50dd9e77b808ff2fad4e8` |
| [fk.fp32.plan](../../../../data/hardware/put_cup-20261217/metatron/fk.fp32.plan) | `16ded58494ae3c7be84c9ba8fec40b2740ff846bbbc76b35e2ba1166ebb8cc7f` |
| [unified_pipeline.onnx](../../../../data/hardware/put_cup-20261217/metatron/generic/unified_pipeline.onnx) | `8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344` |

原地重编译了本机 C++ 宿主，未重新导出 ONNX 或构建 TensorRT 引擎。保留 [OneCode 原包](../../examples/OneCode-chair-approach-grip-g0001.zip)、模型和增益。18:27 真机版本按[当轮清单](evidence/stand-fw5s6e7d/runtime.sha256)找回 11 个 runtime3 文件，逐项哈希相符，包含原站姿二进制 `a26894dff19a…`。归档只用于可追溯比较，不启动旧控制或重放历史动作。新版本见[运行清单](runtime.sha256)和[工具清单](toolkit.sha256)。

| 原始回执 | 从 S 到退出或中断 | 已确认策略提交 | 保持返回 | 阻尼返回 | 最远阶段 |
| --- | ---: | ---: | ---: | ---: | --- |
| [18:27 fw5s6e7d](../../../../data/hardware/chair3-preflight-s0-fw5s6e7d/receipt.json) | 14.732 s 至 X | 737 | 4,874 | 20/20 | 独立站姿，操作员 X 正常退出 |
| [20:58 o1ywnvhj](../../../../data/hardware/chair3-preflight-s0-o1ywnvhj/receipt.json) | 11.008 s | 549 | 3,574 | 0 | A 参考提交 150/150，继续保持约 2.216 s 后中断，未到 V |
| [21:01 kascb5c2](../../../../data/hardware/chair3-preflight-s0-kascb5c2/receipt.json) | 0.836 s | 41 | 210 | 0 | 仅 S 接管，第 252 笔返回超时，未收到 A 或 V |

两次故障轮次均为操作员报告双脚承重、吊架仅防跌。18:27 基线不提供同等承重条件下的独立稳定性证明。当前 `--rig` 的原有适用范围是独立吊架承托全重。**不将本次本地代码变更视作开放双脚承重实验的依据。**

## 2. 对照官方六份指南

| 文档与源码 | 核对结论 |
| --- | --- |
| [deployment/README.md](../../../../data/local-runtime/metatron/ProtoMotions/deployment/README.md) | 官方将原生部署树列为实验性实现。按合约、实际输入、引擎和提交边界核验，历史样例不能代替当前物理验收。 |
| [metatron_v1_native.md](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/docs/metatron_v1_native.md) | 维护者的固定启动器消费特定 39 输入。本站保留已经实测的 37 输入与配套引擎。启动前预热，独占和操作员确认沿用现场机制。 |
| [metatron_v1_policy.md](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/docs/metatron_v1_policy.md) | 8 行历史状态和 9 行历史动作。首帧测量填满状态，动作从零开始。仅接受新位置指令后更新，保持包不增加历史。 |
| [metatron_export_verification.md](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/docs/metatron_export_verification.md) | 37 输入通用导出有 8 路场景输入及 4 个输出。没有向网络传模拟器的身体位姿。场景盒在本次站姿任务中保持隐藏。 |
| [architecture.md](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/docs/architecture.md) | 输入由一个实时反馈样本组装。骨盆陀螺和躯干锚点分开处理。维持一个策略实例与提交点。宿主自有 R2 调度、占用检查和有限退出阻尼，不能宣称完整沿用了官方生命周期。 |
| [packet_gap_safety.md](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/docs/packet_gap_safety.md) | 官方最多 60 ms 的重复状态保持以最后有效样本为锚点。本机保留更严格的身体新样本和发送间隔检查。过期、失联、写入未知不会自动重发、复位或恢复任务。 |

对应的[上游原生指南](https://github.com/NVlabs/ProtoMotions/blob/main/deployment/native/docs/metatron_v1_native.md)和[策略约定](https://github.com/NVlabs/ProtoMotions/blob/main/deployment/native/docs/metatron_v1_policy.md)用于复核接口。对本机的判断以随部署保存的源码和实际文件摘要为准。

### 2.1 输入和历史

对照 [engine37.cpp](../../../../data/hardware/put_cup-20261217/metatron/engine37.cpp)、[导出侧车](../../../../data/hardware/put_cup-20261217/metatron/generic/unified_pipeline.yaml)和 [FK 侧车](../../../../data/hardware/put_cup-20261217/metatron/fk.yaml)。在主机内存读取 ONNX 接口，保持引擎所需批次 1，37 个输入的名称、形状和类型相符，4 个输出均为 29 维。两个侧车和 robot37.json 的 29 轴名称与顺序、33 个身体名称与顺序、躯干锚点 16 均一致。三轮记录中的位置命令增益逐轴与原表一致。

| 输入 | 对应关系 |
| --- | --- |
| `current_action` | 从原生第 30 槽的 9 行原始动作中取第 0 行，即上一个接受的动作 |
| `noisy_historical_raw_actions` | 第 28 槽的 8 行，对应从前 2 步到前 9 步的动作 |
| 当前与历史状态 | 原生第 20 至 29 槽中相应字段，历史顺序从前 1 步到前 8 步 |
| 任务目标和场景 | 第 2 至 19 槽和第 31 至 38 槽，隐藏场景盒和默认占位四元数由原生控制器清理 |

[原生历史实现](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/src/metatron_v1_contract.cpp)和[控制器](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/include/protomotions/deployment/metatron_v1_controller.hpp)保留原样。图内输出位置目标已经完成仿射变换。现场在关节限幅后仍校验动作映射、增益以及写出的实际位置目标，再对接受值做逆变换进入历史。未派发提案可抛弃，送达未知不能作为提交。没有把保持包算入策略历史。原始回执没有存储全部中间历史张量，当前证据能核对提交边界及输入类行为，无法证明历史真机逐张量完全一致。

### 2.2 坐标与 Idle 目标

- **修正躯干位置。** [官方 Unitree 后端](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/src/unitree_sdk2_backend.cpp)和本站现有 FK 图使用骨盆位置加上经骨盆姿态及腰偏航旋转的偏移 `[-0.0039635, 0, 0.044]` m。旧宿主直接使用 XML 躯干原点，零腰角时高度为 0.054 m。三轮原始记录按 1,327 笔已提交样本及最新一笔未确认样本的传感器状态核对，旧路径反算的骨盆位置偏差为 10.00 至 10.14 mm。使用现有 CPU FK 图复核新变换，最大数值残差小于 0.00001 mm。此值仅描述同一计算模型内部的数值闭合，不代表实机空间精度。
- **统一起始坐标。** [S0Frame](s0_frames.hpp)按首次同步后的躯干航向和初始平面位置定义策略坐标。高度、骨盆局部陀螺和原始传感器时标不重写。策略 base_position 采用骨盆位置，anchor_position 独立给出。相机继续保留原始登记坐标，避免二次旋转。
- **修正 Idle 航向更新。** 旧宿主始终使用接管时的航向。新版采用[官方任务构造](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/src/metatron_v1_task.cpp)的 0.5 秒时间常数，以角差绕回的方式跟随当前躯干航向，未提交的候选不改变已确认航向。保留原生静止目标、五个 0.1 至 0.5 秒的未来时刻、零速度、静止风格和遮罩。仅 OneCode 的 A 分支修改左右手标位置。
- **保留正确部分。** LowState 四元数按 wxyz 接收，转到 xyzw。腰关节按偏航、滚转、俯仰依次组合。原有旋转与独立公式一致，网络根角速度仍取骨盆局部陀螺。三轮 9,986 条位置写入记录通过[原生输入核对](evidence/kascb5c2/native-input-check.txt)。记录中没有逐笔 VIO 平移，校验时两种算法共用同一平移。未将投影或相对坐标当实测全局坐标。

## 3. 两次中断与修订

| 记录 | 实测链条 | 宿主调整 |
| --- | --- | --- |
| o1ywnvhj | 末个提案序号 15614。请求时左手年龄 31.312 ms，返回时为 41.401 ms，超过 40 ms。返回时原始本体年龄 10.392 ms，右手 19.879 ms，VIO 18.462 ms。末笔保持返回后 21.444 ms 进入停止。旧记录没有截止时刻的四路快照，无法证明最后没有新左手消息。 | [反馈预算](feedback_budget.hpp)在启动推理前检查双手及位姿时间是否够用，等待更新输入。既有在途提案不换时间戳。若退出时仅手反馈短暂过期，停止新位置输出，在一次 20 ms 总预算内等有效配对再尝试原阻尼退出。 |
| kascb5c2 | 第 252 笔以 4597 号样本推理、4611 号样本复核。写入开始时原提案年龄 19.943819 ms，只剩 56.181 μs。实际调用耗时 82.086 μs，返回时年龄为 20.025905 ms，晚 25.905 μs。因异常中断发生在提案行落盘前，旧审计误报目标变化。 | [提交检查](station.cpp)要求原输入、新观测和发送时限均保留 0.5 ms 余量。派发前不足则舍弃未发提案，不推进历史。真正发出后结果不确定时，原计划和返回记录分列，绝不补发。 |

本地[时限回归检查](evidence/kascb5c2/budget-check.txt)已验证上述两个具体样本会在相应边界被提前拦下。仍保留 8 ms 本体、40 ms 双手、20 ms 提案及发送间隔、60 ms 提交心跳。位置提交新增原生 100 ms 里程计上限，取景诊断解析仍保留 120 ms 窗口。真实断流仍会保护停止。未来回执多出 `submission.json` 及 `feedback-tail.csv`，分别提供发送余量、失效通道、阻尼异常及最近 256 条接收记录。

原生后端默认低层重复频率 500 Hz，本站沿用 18:27 验证过的 R2 2.5 ms 名义保持间隔和 50 Hz 策略，未强改到 500 Hz。官方启动后进入阻尼等待，本站在 S 前零运动写入，X 后尝试 20 次阻尼并退出。硬件故障时原生会锁止并持续保护，本站遇到不明写入或独占丢失时不会继续发令。上述差异属于今后现场资格验证的范围，不能用软件检查替代。

## 4. 前倾和站立性能

![两次前倾与踝部目标限位](evidence/kascb5c2/posture.png)

[上一轮基础数据](evidence/kascb5c2/o1ywnvhj.csv) · [最新一轮基础数据](evidence/kascb5c2/kascb5c2.csv) · [可交互查看](evidence/kascb5c2/posture.html)

- 抬手前 1 秒，躯干俯仰最大约 0.65°。抬手开始后第 2.52 秒，躯干前倾达到 4.67°。骨盆前倾峰值为 6.11°，骨盆复合倾角峰值 8.14° 含侧倾。按实测姿态计算的模型质心相对双踝中点前向距离，从抬手前约 74 mm 增至停止前约 127 mm。抬手过程中左右踝俯仰目标分别在 23 和 22 个提交点触及模型边界，随后保持 110 拍中左踝有 75 拍处于边界。
- 最新一轮没到 A。首次写入时骨盆相对双踝中点已前移约 168 mm，上一轮同口径约 127 mm。停止前躯干前倾已达 3.20°。41 次已确认提交中，两侧踝俯仰目标各有 6 次和 7 次触及模型边界。
- 踝部触限是**输出目标**抵达限位，不能据此断言实物撞到限位。质心是按原 G1 XML 计算的估计位置，实际末端载荷、足压中心、足底接触和吊架受力没有实测。姿态变化发生在停止前。初态差异与抬手时前向负荷变化都值得优先评估，现有记录不能证明前倾由单一原因造成，也无法证明锚点修订能消除前倾。没有加入手臂伺服、额外平衡器或经验力矩补偿。

| 版本 | 原始输入至成功提交 P50 / P95 | 原生提交间隔 P50 / 最大 | 位置写入间隔 P99 | 接收间隔达到 8 ms 的次数 |
| --- | --- | --- | --- | ---: |
| fw5s6e7d | 10.09 / 13.88 ms | 19.99 / 27.56 ms | 5.88 ms | 0 |
| o1ywnvhj | 11.26 / 16.28 ms | 20.00 / 27.44 ms | 5.98 ms | 0 |
| kascb5c2 | 12.96 / 19.05 ms | 20.07 / 30.18 ms | 11.30 ms | 34 |

三轮本体源间隔达到 8 ms 的次数均为 0。最近一轮接收端间隔偏大，但汇总值包含启动时段，不能由此单独定位 CPU、DDS 或网络原因。统计基于历史文件，不是当前机器负载测试。

## 5. 退出和后续核验

[现场锁管理](run_custody.py)在持有操作锁时核实子进程不再持有 GPU 锁，并核对本轮标记文件的路径、设备、inode 和内容。正常退出与故障退出都归档属于本轮的占用标记。原生进程仍存活、标记被其他程序替换或证据不符时不清除。父进程被强制终止时只能等本入口下次启动核对。异常交还单独留下审核记录，下一次涉及接管或维护的启动在本机前台输入 C 确认现场状态。归档不会重写原失败结果，也不会替用户重新发送动作。[锁及历史审计回归](evidence/kascb5c2/custody-check.txt)覆盖 8 个场景。

[最新一轮人工归档](../../../../data/hardware/chair3-preflight-s0-kascb5c2/operator-reconciliation.json)的前 251 笔可对账，第 252 笔送达未知。两轮阻尼返回均为 0，均不能认定正常退出。后续在获得新现场授权前只保留本机部署。先验收公共站姿的接管、持续保持和有记录的 X 退出，再进入手标初始化和预演。当前不宣称真实承重站稳、握椅完成或自动恢复已获现场验收。
