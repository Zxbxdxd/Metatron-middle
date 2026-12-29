# RSI 3.0 适配层进度与接口交接

**2026-12-27，台北时间。源码核对至 16:47，主线真机回执核对至 16:37:55。** 本文覆盖推椅入桌、拿杯入炉关门、前移握椅三项任务，以及 G1 真机主线 `g0001_field`。文中命令仅用于说明接口。编写本文时没有启动现场程序、连接设备或重新运行实验。

第 1–3 节说明交付范围和控制链，第 4–8 节列出公开工具与验收证据，第 9–13 节说明现场接口，第 14–17 节记录真机进度、故障和剩余工作。

## 1. 当前结论

**三项任务的公开工具都已完成离线适配。推椅整程和前移握椅有独立仿真通过记录。真机主线已读到本体、双手和骨盆位姿，也曾在操作员按下 `S` 后进入首拍推理，尚无成功写入本体并持续接管的回执。** 当前唯一对外开放的运动范围是吊架全承重下的 29 轴站姿接管与保持。原地握椅、前移、推行和入炉均未接入这个运动入口。

| 工作项 | 已完成 | 尚缺的可核验证据 |
| --- | --- | --- |
| 通用适配层 `bridge3` | 两套工具协议、参数校验、缓存、计划、状态、授权、异常和回执对账 | 各任务真实执行端的独立绑定 |
| 推椅入桌 `chair_push` | 8 个工具适配，c0006 在原仿真环境完成整程 | 现场换站、握持、推行、微调、释放与停车 |
| 拿杯入炉关门 `putin_oven2` | 9 个工具适配，支持抓姿、支撑面、双臂分段和持物换站的协议 | 仿真完整提起、搬运、炉内释放、关门及时间验收，真机执行端 |
| 前移握椅 `chair_approach_grip` | g0001 独立收件、4 个工具、正反例回放，仿真握稳 | 实机首次握稳、持续持握及原执行端交还 |
| 真机准备 | 有线链路、SSH、模式、命令活动、双手、VIO 和资源检查，曾恢复双手与 VIO 并复核 | USB 重新枚举后，服务仍引用旧端口的恢复闭环 |
| 站姿接管 | 3.0 原生宿主、TensorRT、现场按键、写入与阻尼回执代码 | 第一笔有效写入、持续完整策略拍、实测站姿和可核对的保持与退出 |
| 单帧视觉 | 现场读过相机元数据，单帧采集、GPU3 注册和几何预演已有代码 | 同一真实曝光的椅背及左右手注册、外参资格、可用于任务的预演 |
| 实机双手执行 | 已有现场任务端口、五段计划、手指写端类、持握和反馈接口 | 实际安装的站立执行端、配对足载、双手输出、独立握稳判定和退出 |

阅读时请区分四种证据。**代码存在**说明有实现。**离线通过**说明特定输入和回执符合契约。**仿真通过**说明该轮仿真环境给出了成功判定。**真机通过**还需要现场写入、实际反馈和相应任务判据。当前无法据已有记录估算真机动作成功率或运行中断率。

## 2. 版本、交付物与目录

现场主线位于 `/home/zxb/RSI_CODE_ws/development/RSI-3.0-OneCode-20261227/adapter/g0001_field`。本文中的源码链接相对于本文件，运行证据链接指向同一工作区的原件。

| 资料或目录 | 用途 |
| --- | --- |
| [开发任务书](../ADAPTER_HANDOFF.zh-CN.md) · [仿真组回信](../SIMULATION_TO_ADAPTER.zh-CN.md) | 任务分工、控制边界、旧回执解释和 41 轴映射 |
| [双任务离线报告](ACCEPTANCE.zh-CN.md) · [复核说明](README.zh-CN.md) · [固定输入清单](inputs/INPUTS.sha256) | 推椅、入炉的离线版本和验收范围 |
| [早期原地联调](stationary/ACCEPTANCE.zh-CN.md) · [接近段准备](approach_grip/README.zh-CN.md) | 历史诊断与 c0006 前段参考。独立 g0001 收件后以其专用契约为准 |
| [g0001 原包](../examples/OneCode-chair-approach-grip-g0001.zip) · [收件说明](../examples/chair_approach_grip-g0001/CONTRACT.zh-CN.md) · [版本](../examples/chair_approach_grip-g0001/version.json) | 冻结的 OneCode、工具、模型和原仿真记录 |
| [握椅离线包](OneCode-chair-approach-grip-g0001-adapter-offline.zip) · [握椅验收](chair_approach_grip/ACCEPTANCE.zh-CN.md) | 独立四工具收件器、回放、异常和控制检查 |
| [主线入口](g0001_field/g1.sh) · [命令分发](g0001_field/console.py) · [源码清单](g0001_field/SOURCE.sha256) | 3.0 现场命令及构建身份。源码清单会随开发更新 |
| [并行适配器](deepseek2_real_g0001/README.zh-CN.md) | 独立快照、启动器和运行参数。单独核对其构建与回执，本文不合并其结果 |

g0001 固定身份如下。前三项可与[主线回执中的 verified 字段](../../../data/hardware/chair3-preflight-6qt_lpuv/receipt.json)逐字对照。

| 标识 | SHA-256 |
| --- | --- |
| 交付 ZIP | `a54e68d8d5781a4463986c90e1a9b59b81e5d4bd82980b32f48f2134f3cbbb09` |
| OneCode 程序 | `2ac81dc2c60e52a75cb4a937a8d2f7bc60a9fea65bd99773152e7bf9f6932325` |
| 四工具契约 | `7e7d3d0c66edd391473cb109371870913288ca4ac8ee9e889ebd266442cee44c` |
| Metatron 控制图 | `8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344` |
| 16:37 主线回执的 `source_sha256` | `3f9941795ca0ba5399dc0ea2abd37f27246eefb3d14133b65f25351eb9118b4d` |

最后一项标识当轮 `SOURCE.sha256` 文件的摘要。16:43 已出现新的恢复逻辑，不能用 16:37 的回执证明后续代码已经生效。原交付包保留 `simulation_only=true` 和 `robot_output=false`。现场宿主独立核对程序与执行范围，原仿真包本身不提供真机授权。

## 3. 层间职责和控制链

```text
冻结 OneCode v2 程序
  └─ Runner / Toolkit
       ├─ 双任务离线 Session → Memory 或 Recording
       ├─ 握椅离线 Session → Fixture 或 Recording
       └─ 现场 FieldPort
            ├─ Survey → 单帧注册及几何诊断，无运动输出
            └─ Aligned → 需要已登记的现场执行端，当前未安装

独立吊架入口 live --rig
  └─ real.py → owner.cpp ↔ 本机策略进程 ↔ TensorRT Metatron
                 ├─ 读取本体、双手、VIO 和命令活动
                 ├─ 只允许站姿相位，唯一身体目标通道为 rt/lowcmd
                 └─ 本入口未创建双手命令写端
```

OneCode 选择观测、换站和握持分支。适配层检查请求、配对传感器、维护计划有效性、确认控制权、记录提交与返回。Metatron 负责包括肩、肘、腕在内的全部 29 个身体关节，使用原生目标位置和 PD 增益。Revo2 对应左右手各 6 个指轴。预演 IK、视觉和实测 FK 只参与五点参考生成与核对。现场主线不启动旧版 `chair20-live.sh`，也没有额外的 14 轴手臂伺服、增益放大或执行期 IK。

目前有两条不同的运行路径。吊架入口能进入真实控制宿主，但没有挂载握椅任务。单帧入口能进入冻结程序并做视觉诊断，但没有运动权限。要让握椅真正执行，需要在同一站立控制权下接好现场服务、测量、计划、手指与独立验收。

## 4. 通用适配器已经实现的接口

| 模块 | 输入和输出 | 负责的检查 |
| --- | --- | --- |
| [contracts.py](bridge3/contracts.py) | 程序、路由、工具 JSON Schema、预算 | 程序与依赖摘要、工具集合、字段类型和调用上限 |
| [ports.py](bridge3/ports.py) | 公开工具名及参数 → 服务名、位置参数、关键字参数 | 推椅 r08 与入炉 sim25w 分别翻译，保留服务原始返回 |
| [routes.py](bridge3/routes.py) | 任务状态、观测、候选和预演 → 允许、拒绝或计划 | 相位、手侧、实例、当前注册、持物声明和计划一致性 |
| [session.py](bridge3/session.py) | `api()`、`observe()`、`call()`、`task_success()`、`snapshot()`、`quiesce()` | 会话状态、缓存、确认、单次提交、故障锁止与事件账本 |
| [public_view.py](bridge3/public_view.py) | 原始服务结果 → 程序可见的公开结果 | 分开保存原件和宿主补充的信息，防止把内部判据交给任务程序 |
| [native.py](bridge3/native.py) · [control.py](bridge3/control.py) | 策略拍、原生增益、提交历史和子步记录 | 审核已有控制证据，区分可复算字段和缺失的现场写入证据 |

共用语义有三项。第一，`robo.observe()` 只读缓存，只有显式 `observe(mode="capture")` 才消耗曝光。第二，动作会使旧状态和计划失效，录制回执不能变成现场指令。第三，分别记录服务是否返回、是否实际派发、物理状态是否变化以及独立判定是否通过。

## 5. 推椅入桌的 8 个工具

公开选择器与任务 ID 都是 `chair_push`，基准为 r08。完整参数定义见[推椅工具契约](../candidates/chair_push/tools.json)。任务相位为 `free → grip → push → released`。

| 公开调用 | 内部服务 | 适配要点 |
| --- | --- | --- |
| `observe(mode)` | `vision.capture` | 一次显式曝光，更新当前注册帧 |
| `change_stance(xy_m, yaw_rad)` | `owner.change_stance` | 空手换站，移动后旧帧失效 |
| `preview_bimanual(observation_id)` | `chair.grip.preview` | 同帧视觉与机器人上下文参与预演，输出评估与计划 |
| `move_bimanual(plan_id)` | `chair.grip.move` | 只使用当前计划一次，核对双手反馈 |
| `push_bimanual(xy_m, yaw_rad)` | `owner.push_bimanual` | 已握持或正在推行，检查请求范围和返回状态 |
| `fine_translation(xy_m)` | `owner.fine_translation` | 推行阶段的小范围平移 |
| `release_bimanual(withdraw_m, raise_m)` | `owner.release_bimanual` | 核对释放、撤手与最终相位 |
| `hold(seconds)` | `owner.hold` | 单独确认保持并核对时间推进 |

固定协议允许最多 10 次曝光、8 次换站、4 次推行。握持许可不会自动授权后续推行或释放。成功样本 [c0006，种子 13316](../runs/r3-c0006-13316/offline-audit.json) 的轮座位移为 2.0358 m，椅座位移为 2.0420 m，双侧接触为 5,200/5,200，停稳 8.16 s。可查[逐调用记录](../runs/r3-c0006-13316/public-trace.json)和[电机复算](../examples/r3-c0006-13316-motor-replay.json)。这些结果属于该轮仿真。

## 6. 拿杯入炉关门的 9 个工具

公开选择器为 `putin_oven2`，任务 ID 为 `cam4_putin_oven2`，基准为 sim25w。下表列必填参数，可选字段和精确类型见[入炉工具契约](../candidates/putin_oven2/tools.json)。

| 公开调用 | 内部服务 | 适配要点 |
| --- | --- | --- |
| `observe(mode)` | `vision.capture` | 杯、炉门及把手等实例沿用当帧 ID |
| `change_stance(xy_m, yaw_rad, held)` | `owner.change_stance` | 核对占用手侧、回显、持物净空、旧帧失效。持物声明不能证明已抓稳 |
| `generate_grasps(object_id, observation_id, side, grasp_type)` | `geometry.generate_grasps` | 绑定物体、实例、区域、观测和手侧，保留抓姿候选来源 |
| `palm_contact_pose(side, zone, anchor_world, normal_world, fingers_world)` | `geometry.palm_contact_pose` | 核对世界坐标的接触点、法向与指向 |
| `register_support_surface(object_id, observation_id)` | `geometry.register_support_surface` | 绑定同帧支撑面，核对物体来源 |
| `rigid_hand_path(hands, object_id, observation_id, via)` | `geometry.rigid_hand_path` | 核对手与物体相对几何、路径点及测量来源 |
| `preview_bimanual(segments)` | `oven.segments.preview` | 可选 `clearance_mode`，保留直接路径或展开后的避障路径 |
| `move_bimanual(segments)` | `oven.segments.move` | 执行 1–14 段，核对实际段序列、手部回读和中断位置 |
| `hold(seconds)` | `owner.hold` | 时间推进与最终任务验收分别记录 |

入炉执行直接传分段序列。直接模式绑定预演原段，其他模式必须逐项匹配预演返回的 `clear_segments`。全程上限为 24 次曝光、16 次换站、64 次抓姿生成和 80 次预演。[入炉模型静态轴表](../examples/oven-static-axes.json)按零起始编号，0–28 为身体，29–34 为右手，35–40 为左手。现场通信另按其协议转换手侧。

[仿真汇总](../SIMULATION.zh-CN.md)中的 m0059、m0060、m0061 分别受对齐未确认、预抓路径受阻、换站扫掠检查影响。[m0062 原始结果](../runs/r3-m0062-17203/job/receipt/result.json)记录了 5 帧、7 次预演和 2 次移动，`accepted=false`，提起、搬运和炉内释放三项均为假。该原始结果的 `timed_accepted=null`。目前没有通过完整任务和 CAM4 16.767 s 时限的证据。

## 7. g0001 独立握椅的 4 个工具

g0001 只完成空手接近、停稳、重新观测、预演和握稳。终态为 `grip`，不调用推行、微调、释放、额外保持或终态补拍。完整参数见[四工具契约](../examples/chair_approach_grip-g0001/tools.json)。

| 公开调用 | 有效结果 | 现场接入情况 |
| --- | --- | --- |
| `observe(mode="capture")` | `observation.vision` 含当帧椅背与左右手注册、定位和引导 | 有单帧诊断入口，尚无经核实的现场三项同帧注册成功回执 |
| `change_stance(xy_m, yaw_rad)` | 实际 `actual_xy_m`、`actual_yaw_rad`、停稳反馈、旧帧失效 | 离线及仿真通过。当前现场端明确返回 `change_stance_outside_aligned_scope` |
| `preview_bimanual(observation_id)` | `preview=true`、同帧 ID、`assessment`，可执行分支另含 `plan_id` | 已有几何计算和计划绑定代码。单帧诊断不会签发执行计划 |
| `move_bimanual(plan_id)` | 五段结果、左右手跟踪误差、控制相位、独立握稳判定 | 已有一次消费和五段执行接口。现场服务尚未安装，吊架入口不能调用 |

常规分支共 5 次工具调用，顺序为首帧、一次换站及原生停稳、新帧、预演、握持。若首帧已满足原程序站位要求，则走观测、预演、握持的 3 次调用分支。站位由原程序依据当前观测选择。已对齐分支目前只有离线夹具证据。

### 仿真通过的具体范围

| 环节 | [g0001，种子 13316](../runs/r3-g0001-13316/offline-audit.json) 的固定记录 |
| --- | --- |
| 首帧 | 椅背法向距离 531.9 mm，横偏 +131.9 mm |
| 前移与停稳 | 实际前移 134.18 mm、向左 104.67 mm、偏航 +0.08509 rad，末 34 拍停稳 0.68 s |
| 新帧 | 法向距离 393.5 mm，横偏 +45.6 mm，离 50 mm 上限还有约 4.4 mm |
| 预演 | 预测最大倾角 13.465°，质心和捕获点余量均为 85.293 mm |
| 五段 | `raise → over → lower → grip → secure` 分别为 136、120、67、32、18 拍 |
| 反馈 | 五段共 373 拍、746 行双手 FK 记录，末端误差左 2.748 mm、右 7.084 mm |
| 终点 | 11 项独立判据通过，末 144/144 个子步双侧对握，共 0.36 s |
| 全程 | 1,645 个策略拍、13,160 个电机子步、32.90 s 仿真时间，无绑定示范时限 |

以上数值只描述该次运行，不可复用为下一次的位移、轨迹或计划。0.36 s 的独立接触证据覆盖握稳终点，现场持续持握和交还另需验证。[遮挡反例 g0002](../runs/r3-g0002-13312/offline-audit.json)在首帧报告 `backrest occlusion`，没有进入前移、预演或握持。

## 8. 离线验收覆盖了什么

| 证据集合 | 结果 | 解释 |
| --- | --- | --- |
| [双任务固定对照](evidence/saved-review.json) | 218/218 组、3,254 对工具调用、7,817 对缓存读取 | 固定程序和相同公开输入下核对分支与回执，包含预期拒绝和受阻 |
| [双任务验收](ACCEPTANCE.zh-CN.md) | 适配器单元 29/29，绑定与故障 147/147，控制异常 96/96 | 核对了 41,407 个原始策略拍中可用的字段 |
| [推椅旧流](evidence/v1/archives/push-r08-13314.json) · [入炉旧流](evidence/v1/archives/oven2-25w.json) | 22/22、166/166，另有 3.0 已关账样本 149/149 次工具确认 | 14 组公开响应有已记录的附加说明，原始服务返回保留 |
| [握椅单元](chair_approach_grip/evidence/tests.json) · [故障回归](chair_approach_grip/evidence/control_faults.json) | 44 个测试方法、261 个参数子用例、94 次故障注入 | 覆盖失配、过期、并发提交、拒绝、保护、未知结果等 |
| [握椅重复回放](chair_approach_grip/evidence/repeat.json) | 100 个新会话、500 次调用，均走完同一成功分支 | 复用同一组输入，独立成功仿真仍为 1 次 |
| [本地五段样例](../../../data/hardware/chair3-preflight-ljxe1g22/local-grip.json) | 合成输入下完整分支 344 拍，随后 3 拍保持 | 另外[一轮](../../../data/hardware/chair3-preflight-82_h2wm6/local-grip.json)和[另一轮](../../../data/hardware/chair3-preflight-jrzkl3r4/local-grip.json)记录了资源暂不可用。三轮都不计作实机握持 |

这些结果只覆盖对应版本和输入。更新后的仿真程序、现场代码和并行适配器应各自引用匹配的记录。

## 9. 现场命令和动作范围

主线命令由 [g1.sh](g0001_field/g1.sh) 校验源码和准备组件，再由 [console.py](g0001_field/console.py) 分发。下表用入口所在目录作相对路径基准，列出接口能力，不表示已获现场许可或已通过动作验收。

| 命令 | 会做什么 | 运动或其他副作用 |
| --- | --- | --- |
| `./g1.sh check` | 核对交付身份、组件及主机程序 | 不连接设备 |
| `./g1.sh probe` | 使用现有 SSH 检查网络、模式、命令活动、反馈、相机元数据及 A4 GPU3 | 只读，不取任务图像 |
| `./g1.sh test` | 做 6 s 定时读取与配对复算 | 不发令。源码为此诊断路径保留退出码 3，应读指标判断 |
| `./g1.sh prepare --login` | 准备网络，按需登录，检查并按现场确认恢复符合条件的依赖 | 可能改变网络或机载服务。手服务启动可能初始化手指 |
| `./g1.sh listen --login` | 原生只读宿主接收真机数据，在本机做 TensorRT 策略核对 | 不创建运动写端 |
| `./g1.sh view --login` | 单独确认后采一对 RGB-D，送 A4 GPU3 做 SAM3、WAPR 和原地几何预演 | 有图像采集及传输，无运动写端，无可执行计划 |
| `./g1.sh live --rig --login` | 吊架全承重下核对依赖、预热本机策略、等待前台操作员确认 | 仅允许 29 轴站姿接管、保持与退出，可能产生真实运动 |

**吊架模式的交互。** [owner.cpp](g0001_field/host/owner.cpp) 中，正常接管流程已去掉每次随机输入的 `RIG-XXXX`。现场提示出现后，操作员在 5 s 内单按 `S` 确认吊架独立全承重、近似站姿、双手空载、活动范围净空、监护和独立急停就位，并申请当轮接管。提示前的按键会被清理。按键后还须使用新反馈完成首拍。接管中 `H` 锁定保持，`X` 取消或进入阻尼退出，退出会撤去主动支撑。吊架入口不允许放下吊架、行走、操作椅子或主动发手指命令。

**服务维护与接管分别确认。** [dependencies.py](g0001_field/dependencies.py) 中，符合恢复条件时仍有独立的 `RIG` 或 `FEET` 维护确认。维护会核对服务、串口、模式和其他发令端，实际恢复后再验反馈。`--login` 仅允许前台处理登录，不能替代服务授权、接管按键或握持许可。常规吊架站姿不请求远端视觉 GPU，也不采任务图像。

**版本快照。** 16:43 查阅时，[恢复分类](g0001_field/recovery_plan.py)已包含 USB 改号、服务停止、未绑定和工作线程静默等情况。[a4_gpu3.py](g0001_field/a4_gpu3.py) 和 [preflight.py](g0001_field/preflight.py) 的内容当时已不同于 16:37 的源码清单。入口启动时会校验清单，该开发中间状态不能作为新的可运行交付。新版本是否完成恢复，需看匹配版本的服务事件与新反馈。

16:46 的开发中源码还出现了两项可选参数。它们均缺少同版本现场回执，不能计为已验证能力。

- `view` 的 `--prepare` 用于取景前准备网络、双手、相机和 VIO。[相机服务模块](g0001_field/insight_service.py)包含状态检查和仅在关闭时启动服务的逻辑。图像采集仍有单独确认。
- `live` 的 `--hands-clear` 表达当轮已确认吊架全承重、双手上电空载、净空、监护、急停和无其他控制器，允许按需重启一次手服务。手指可能在按下 `S` 前初始化。此参数与本体接管及握椅授权相互独立。

## 10. 真机数据接口

| 通道 | 方向 | 内容与用途 |
| --- | --- | --- |
| 专用有线口 `enp130s0`，DDS 域 0 | 双向 | G1 与宿主的本体和手部链路。核对网口、模式、端点、实际命令活动与控制权 |
| `rt/lowstate` | 输入 | 29 轴位置、速度、估算力矩，IMU 四元数及角速度，源 tick、模式和接收时间 |
| `rt/brainco/left/state`、`rt/brainco/right/state` | 输入 | 每手 6 通道，位置、速度、电流或力矩估计字段，记录左右手各自的时间戳 |
| ROS 域 84，`/visual_navigation_preview/vio_base_pose` | 输入 | 骨盆位姿流，核对源时间、时钟映射、重复、间隔与本体配对，供根部状态计算 |
| `rt/lowcmd` | 输出并监听 | 本体 29 轴原生位置命令，接管前核对是否已有实际发令，运行中核对独占 |
| `rt/arm_sdk` | 监听 | 识别其他手臂控制活动，主线不通过该话题叠加手臂目标 |
| `rt/brainco/left/cmd`、`rt/brainco/right/cmd` | 监听，另有独立写端类 | 仅注册握椅执行端可装配手指写端，`--rig` 不实例化 |
| ROS 域 3，`/camera/camera/color/image_rect_raw/compressed` | 输入 | Insight9 正立彩色图，高 × 宽为 1088 × 1920 |
| ROS 域 3，`/camera/camera/depth/image_rect_raw` | 输入 | 544 × 640 左目深度，按独立内外参投影到 RGB，缺测保持未知 |
| `/camera/camera/color/camera_info`、`/camera/camera/infra1/camera_info`、`/tf_static` | 输入 | 成像参数、坐标系和发布源一致性检查 |

实现可查 [sensors.hpp](g0001_field/host/sensors.hpp)、[机载检查](stationary/ready3/siteprobe.py)、[单帧采集](g0001_field/host/one_frame.py)及[手部与几何转换](g0001_field/host/planning.py)。现场进程内部的 12 个指通道先左后右，每手按 `[1, 0, 2, 3, 4, 5]` 重排，使用手型上下限将归一化位置转换成关节弧度。该次序与模型静态执行器编号需分别核对。

### 为什么本体约 1 kHz，400 Hz 仍会有缺槽

本体状态流的到达率、接收线程按时拿到新样本的比例、控制器实际提交率是三个量。6 s 的 400 Hz 统计有 2,400 个时隙。接收线程迟醒、时隙内未读到推进的状态、源时间映射后数据已过期，都会让有效槽数下降。单凭缺槽数无法判断 IMU 接错，也不能从接收频率推断电机已按 400 Hz 执行。

16:27 的预检有 6,101/6,101 个本体时点与双手及 VIO 配对成功，另一次严格定时取样中有 2,279/2,400 个有效槽。两者采样窗口和判定条件不同。后者缺少的 121 个槽分为 98 次唤醒迟到和 23 次无推进样本。该轮最大源间隔约 1.394 ms，最大接收间隔约 6.852 ms。现场首拍停止原因另见第 14 节。

## 11. 视觉、预演与现场任务端口

[capture.py](g0001_field/host/capture.py) 将曝光与身体、双手状态配对，[vision.py](g0001_field/host/vision.py) 和 [vision_worker.py](g0001_field/host/vision_worker.py) 对接 A4 GPU3 的 SAM3 与 WAPR，[planning.py](g0001_field/host/planning.py) 组织同帧注册、引导、预演与五段参考。手部几何还依赖该曝光对应的实测 FK。每个操作状态只允许一次显式采集，不用原地连拍或均值填补缺测。

| 公共对象 | 关键字段及条件 |
| --- | --- |
| `observation` | `time_s`、`robot`、`vision`、`task`。时间必须与反馈一致 |
| `robot` | `q_rad[29]`、`dq_rad_s[29]`、`base_T[4,4]`、`stationary_ready`、`control_phase`、`hands.left/right` |
| `robot.hands[side]` | `command_rad[6]`、`encoder_rad[6]`、`fk[4,4]`、`wrist_fk[4,4]`，区分指令与实测 |
| `vision` | `status=captured`、`stale=false`、`registered=true`、`source=sam3_wapr_rgbd`、`registered_pose`、`guidance.source=registered_region` |
| `registration_frames` | `chair`、`left`、`right` 三项都必须与 `vision.frame_id` 相同 |
| `assessment` | 必须可行、问题列表为空、预测最大倾角小于 20°，`com_margin_mm` 和 `capture_margin_mm` 均为正 |
| `tracking` 与独立结果 | 记录 `command_vs_encoder_fk` 的左右手误差。指令与编码器差值是补充证据，握稳还要独立判定 |

**标定与权限。** 原相机档案保留 `calibration_qualified=false`，现场外参资格目前为 `field_extrinsics_qualified=null`。[view.py](g0001_field/host/view.py) 的 `Survey` 固定 `motion=False`，向程序提供 `support=False`。即使独立几何诊断可行，也只输出 `dispatchable=false`，不会给出可提交的 `plan_id`。相机元数据匹配不能证明现场外参已通过或实际握点已对准。

[FieldPort](g0001_field/host/taskport.py) 用原 v2 Runner 在冻结模式执行，保留 `api`、`observe`、`call`、`task_success`、`snapshot`、`quiesce` 和 `run`。现场快照标记为不可恢复。该端口目前只支持已对齐分支的一次曝光。握椅计划绑定程序、会话、动作序号、控制权标识、当前帧、注册内容、初始状态、路径和预演评估，生成后 5 s 内有效。提交前再次检查并单次消费。任务返回不会自动松手或退出原控制端。

## 12. 原生宿主、策略时序与进程间接口

主线由 [real.py](g0001_field/host/real.py) 编排，[owner.cpp](g0001_field/host/owner.cpp) 接收反馈并管理唯一身体写端，[policy.py](g0001_field/host/policy.py) 组装策略输入和已提交历史，[engine.cpp](g0001_field/host/engine.cpp) 负责本机推理。宿主使用本机 RTX 5070 Ti Laptop 的 TensorRT 10.9 FP32 CUDA Graph。A4 GPU3 用于视觉。两者职责独立。

- **策略输入与输出。** [布局表](g0001_field/host/layout.txt)定义 37 个输入张量，使用 8 份历史、实测状态和五点参考。输出为 `joint_pos_targets`、`stiffness_targets`、`damping_targets`、`actions`，每项 29 维。原始动作供策略历史使用。
- **调度。** 策略为 50 Hz，每拍 20 ms，展开为 8 个 2.5 ms 的电机子步。原生延迟为 5 ms，后续拍前两个子步沿用上次已提交驱动。以写端实际返回更新历史，预热与未提交的提案不推进执行进度。
- **首拍。** 吊架模式将六秒窗口计数、预热达标率和历史 tick 跳号作为诊断。新代码在等待 `S` 时持续做 `STANDBY` 推理并丢弃提案。按键后重新取新反馈，才建立 `ACTOR` 的首拍请求，单独记录首拍各阶段时间。
- **执行检查。** [控制契约](g0001_field/host/contract.hpp)与[传感器实现](g0001_field/host/sensors.hpp)分别检查控制权、时效、模式、轴序、关节和力矩范围、姿态与脚部漂移。代码定义本体硬件时效上界 8 ms、手部 40 ms、VIO 120 ms、调度余量 0.5 ms，具体提交还受子步时隙和策略截止时间限制。现场倾角保护 29.79° 与预演要求 20° 分属不同检查。

宿主与策略进程使用本机 Unix `SOCK_SEQPACKET`。下表为[序列化定义](g0001_field/host/field_wire.py)和 C++ 契约约定的消息长度，单位为字节。

| 消息 | 方向 | 长度 | 数据 |
| --- | --- | ---: | --- |
| `Sample` | 原生宿主 → 策略 | 1,184 | 12 个整数头字段，含序号、tick、模式、时标与标志，另含 29 × 3 本体量、7 个 IMU 量、6 个根部量和 12 × 3 手部量 |
| `Batch` | 策略 → 原生宿主 | 5,712 | 序号、相位、索引、段长、一次性标识、过期时间，8 组 29 轴位置与两组增益，12 指目标 |
| `Ack` | 原生宿主 → 策略 | 2,816 | 序号、已接受子步数、手部返回位、故障位和 8 × 87 个实际写端浮点值 |

软件侧 `Ack` 证明相应写端调用的结果。电机是否跟随、机器人是否站稳和双手是否真正握住，必须继续核对传感器、姿态、接触和独立验收。实机反馈不能由历史轨迹或策略输出补齐。

## 13. 已定义但尚未安装的握椅执行接口

[paired_service.py](g0001_field/host/paired_service.py) 定义了已对齐分支的 `Aligned` 服务。当前现场缺少能把这些方法和真实测量接到同一控制端的 `site`。该层需在取景、远端计算、预演和确认期间维持原生站立。

| 接口 | 应返回或保证的内容 |
| --- | --- |
| `lease`、`motion`、`commissioned`、`owns_channels()` | 当前执行端的控制权标识、运动能力与现场登记状态，确认身体及手指通道归属 |
| `expose_once()`、`latest()` | 一次同帧视觉及同步反馈，随后提供最新实测状态 |
| `frame_current(view, row)`、`unchanged_since(first, final)` | 注册仍有效，预演期间站位和握持起始条件没有变化 |
| `confirm_grip_once(request)` | 仅为当前会话和该计划确认一次 |
| `submit_once_and_wait_held(cursor, request)` | 单次提交，返回最终握持反馈和独立判定，不能用程序自行声明的成功代替 |
| `holding(plan_id)` | 验证该计划完成后仍由原端持握 |

`Feedback(lease, sensor, commands, load, five, phase)` 需要 12 个已确认的指令值、连续 8 个配对足载子步和形状为 `[5,4,4]` 的原生五点变换。每个 `Load` 包含 `substep`、`body_seq`、`body_ns`、`left_ns`、`right_ns`、`left_n` 和 `right_n`。左右足力必须是同一时基下的有限正值，且与对应本体时标相差小于 2.5 ms。目前未接入这类双足测量。操作员确认吊架承托、关节力矩估计和仿真载荷都无法填充该接口。

[grip_lane.py](g0001_field/host/grip_lane.py) 中的 `Cursor` 管理五段进度，`NativeLane` 把已批准的参考送入原生策略。每拍只有在序号匹配、身体 8 个子步齐全、双手返回位为 3 且无故障时才能推进。[grip_guard.hpp](g0001_field/host/grip_guard.hpp) 核对段序与支撑窗口。[grip_output.hpp](g0001_field/host/grip_output.hpp) 的 `MeasuredGripSite` 仍需实现 `consume_permission`、`paired_load`、`authorized`、`revo_holding`。吊架入口没有创建 `RevoPair`。

握稳结论要求五段完成、更新后的反馈、双手读回、同一会话和计划的独立判定，以及原控制端仍在持握。合指后未握稳应保留实际相位。提交结果未知时锁止并对账，禁止根据超时重发。持续持握、交还和阻尼退出归原执行端另行确认。

## 14. 真机主线时间线

时间均为 2026-12-27 台北时间。目录名末尾是现场运行编号。表中只对已核实来源的主线记录下结论。

| 时间和原件 | 现场观测 | 结果 |
| --- | --- | --- |
| 14:58 [u1nwtuh9](../../../data/hardware/chair3-preflight-u1nwtuh9/receipt.json) · [恢复后反馈](../../../data/hardware/chair3-preflight-u1nwtuh9/after_vio/summary.json) | 本体 6,354 条，左右手各 593 条，VIO 1,446 帧，6,096/6,096 个时点配对成功 | 该轮双手服务及 VIO 恢复后读回正常，未接管 |
| 16:18 [oy2mimfx](../../../data/hardware/chair3-preflight-oy2mimfx/owner.json) | 2,256/2,400 个有效槽，104 次迟到，40 次无新值，251/252 个及时预热提案 | 旧版本以 `insufficient_observation_window` 停在观察窗口，未进入首拍，本体写入 0 |
| 16:27 [aax9i3vr](../../../data/hardware/chair3-preflight-aax9i3vr/receipt.json) · [写端记录](../../../data/hardware/chair3-preflight-aax9i3vr/owner.json) | 已收到 `S`。预检本体 6,355 条、左手 586 条、右手 584 条、VIO 1,443 帧。严格时隙 2,279/2,400，预热 280/281 | 已越过窗口统计，实际首拍返回 `native_actor_late`。推理 1、提交 0、完整控制拍 0、本体和双手写入 0、阻尼 0 |
| 16:37 [6qt_lpuv](../../../data/hardware/chair3-preflight-6qt_lpuv/receipt.json) · [现场快照](../../../data/hardware/chair3-preflight-6qt_lpuv/before.json) | 模式空闲，5 s 内四路有效命令均为 0。本体 5,176 条、VIO 1,455 帧，左右手各有 1 个状态发布端，实际各 0 条 | `dependencies_not_ready`，两侧绑定矛盾，无法配对，没进入新版本首拍 |

**16:27 的故障在首拍回复截止时间。** [原生策略摘要](../../../data/hardware/chair3-preflight-aax9i3vr/minimal.json)和[提交审计](../../../data/hardware/chair3-preflight-aax9i3vr/return-audit.json)均支持零提交结论。最后一次及时预热回复与按下 `S` 相隔约 2.68 s，这段时间包含等候操作员，不能作为首拍耗时。该轮缺少分段计时，无法确认耗时集中在策略初始化、推理、进程通信还是线程唤醒。

**16:37 的故障在双手绑定。** 服务记录指向左 `ttyUSB2`、右 `ttyUSB1`，当时枚举到 `ttyUSB0`、`ttyUSB3`、`ttyUSB4`、`ttyUSB5`。服务仍在运行、DDS 端点仍在，但两手没有样本。当轮 `eligible_repairs=[]`，没有走恢复流程。现有证据不能据此猜定新串口的左右归属，也不能评价新版本首拍是否已经修好。

## 15. 怎样读取一轮现场回执

现场记录通常位于 `data/hardware/chair3-preflight-<运行编号>/`。先核对来源与作用域，再判断执行到哪一步。没有进入对应阶段的轮次可能不会生成后续文件。

| 文件 | 重点字段或用途 |
| --- | --- |
| `receipt.json` | `schema`、`task`、`program`、`scope`、`source_sha256`、`events`、`fault`、`exit`、`physical_acceptance`。同一目录前缀下可能有不同适配器的记录 |
| `before.json`、`after_*/summary.json` | 模式、命令数、发布端、USB、绑定、左右实际样本、VIO、配对、`blockers` 与 `eligible_repairs` |
| `ingress.csv`、`slots.csv`、`active-slots.csv`、`vio-clock.csv` | 区分源时标、接收、唤醒、预检时隙和运行时隙 |
| `permission.json` | 当前现场许可、作用域和按键时间。不能用作下次授权 |
| `standby-timing.bin`、`first-policy.json` | 新代码在到达相应阶段后记录待命推理、首拍接收、引擎请求与回复、提案和发送时间 |
| `owner.json` | `reason`、`operator_S_ns`、`first_deadline_ns`、`first_reply_ns`、`body_attempts`、`body_returned`、`cycles_complete`、双手和阻尼返回、`unknown` |
| `minimal.json`、`proposals.bin`、`submissions.bin`、`damping.bin`、`return-audit.json` | 分开核对策略推理、提案、实际写端调用与阻尼回执。审计代码见 [returns.py](g0001_field/host/returns.py) |
| `field.jsonl`、`onecode/` | 进入 `FieldPort` 后的工具请求、确认、派发意图、结果及冻结程序事件 |

判断动作进度时，先看有没有进入原生宿主，再看是否收到当轮按键、是否有首拍回复、是否尝试写入、写入是否返回、完整周期是否持续增长，最后核对实测动作。只有 `dependencies_ok=true`、退出码为 0 或 `completed=true` 都不足以证明物理任务完成。

## 16. 典型失败的返回语义

| 情形 | 结果与后续处理 |
| --- | --- |
| 命令发布端存在但无样本 | 分开记录已匹配端点与实际发令端，运行时继续核对独占 |
| 承重或停稳缺失 | `support_or_settle_unconfirmed`，不申请握椅 |
| 旧帧、遮挡或缺手 | 保留注册失败原因，禁止沿用旧计划或隐式重拍 |
| 预演不可行或服务拒绝 | `preview_infeasible` 或原拒绝原因。即使调用已完成，也没有可执行计划 |
| 确认撤销、计划过期 | 派发前确认未发生动作时记 `dispatch=none`，作废计划 |
| 已提交但回执缺失或矛盾 | `dispatch=unknown`、`physical_state_unknown=true`，锁止待对账，不自动重发 |
| 双手合指但独立验收失败 | `independent_grip_not_verified`，保留实际 `grip` 相位，不自动张手 |
| 退出或阻尼未能确认 | 保留未完成证据和执行锁。程序结束本身不能证明已交还控制权 |

## 17. 剩余工作与验收顺序

下表按依赖关系排列，供现场、控制、视觉和仿真开发人员交接。每一项都应以同一轮、同一版本的证据为准。

| 顺序 | 待完成的工作 | 可判定完成的证据 |
| --- | --- | --- |
| 1 | 完成新恢复逻辑的版本绑定，确认 USB 重枚举后的两手身份 | 入口清单与源码匹配，维护事件清楚，左右手均有连续新值，四路实时配对恢复 |
| 2 | 证明首拍进入真实提交并连续保持 | 同轮 `S` 后新反馈、首拍分段计时、首笔写入返回、完整控制拍持续增长、姿态和关节实测均可核对 |
| 3 | 验证停止保持与退出 | 保持状态、退出请求、写端记录、实际状态及交还结果一致。现有阻尼路径设计为 20 次返回，仅在已有写入且满足退出条件时适用 |
| 4 | 核实单帧视觉与站位 | 一次曝光对应椅背和双手、现场外参结论、配对 FK、引导和预演评估完整 |
| 5 | 接入已对齐站位的现场握椅服务 | 配对足载、同一执行端持有身体与手指通道、单次计划、五段读回、独立握稳、后续持握和退出均有记录 |
| 6 | 接入 g0001 一次前移 | 原生换站、实移和停稳回执、旧帧作废、新帧注册、重新预演及独立握持确认 |
| 7 | 分别推进两项完整任务 | 推椅追加推行、微调、释放与停车。入炉先取得完整任务及时间验收，再独立绑定实机执行端 |

**交接判断。** 最靠近现场可见动作的缺口是主线成功完成 29 轴首拍并持续保持。握椅还依赖现场支撑、视觉、手指控制和独立判定。即使吊架接管成功，也应单独报告它与实地承重站立、双手接触及完整任务之间的差别。

