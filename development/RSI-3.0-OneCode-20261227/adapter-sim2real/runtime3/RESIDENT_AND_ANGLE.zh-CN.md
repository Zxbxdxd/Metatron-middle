# RSI 3.0 主入口常驻服务与抬手角度保护复核

2026-12-27，适用范围为 `adapter/onecode-live.sh`，握椅包 `chair_approach_grip / g0001`。

**主入口已接入按需启动和复用。新版完整只读预检通过。** 此次没有按 S、A、V，没有取景、传图、控制机器人、修改机载服务或切换模式。两次触发角度保护的动作发生在此次部署前。下文区分运行服务验证、历史真机记录和运动学复算。此前的异常结果仍然保留。

## 运行方式与边界

[主入口说明](README.zh-CN.md)列出了原有命令。正式 `live --rig --package … --login` 不增加参数。准备阶段在原有独占检查和交还确认后拉起本机只读服务，按需使用 A4 GPU3。每轮核实当前模式、命令端、实时配对和依赖状态。只在具备新观测条件时申请新的视觉会话。

| 运行项 | 复用范围 | 每轮重做 |
|---|---|---|
| A4 GPU3 | SAM3、WAPR、权重和 CAD。仅使用已登记 GPU UUID 和私有目录 | 模型身份、资源、独占和会话编号。仅 V 确认后接受一对 RGB-D。会话目录独立，返回前删除远端本帧工作目录 |
| 本机只读服务 | 进程、DDS 参与者和本体状态读端。空闲期丢弃采样，不积攒许可或结论 | 预检开始后取得新的本体、双手、VIO 数据，检查原始时间、CRC、来源、覆盖和配对 |
| BrainCo 状态订阅 | 仅在当前前台窗口打开 | 交还前关闭左右手读端，避开与 S0 的订阅冲突 |
| VIO | 连续预检可复用同一认证下的只读订阅，空闲 120 秒后释放 | 切入原生宿主前释放预检订阅。原生实时读端仍由原宿主启动 |
| Metatron S0 | 继续使用原版 37 输入、29 轴、RTX 5070 Ti 和原引擎 | 每轮独立接管、提交历史、原生保护及退出。后台不持有现场操作锁，不创建运动写端 |

服务使用同用户私有 Unix 套接字。启动互斥，同一时间只接受一个会话。空闲 30 分钟退出，下一次请求时按需启动。GPU3 保留专用锁，对其他进程仍按原有资源条件判断，不驱逐、不换卡。用户选择继续使用本次主入口。`isolated_adapter` 的独立资源检查仍要求空卡，没有改动该目录。如需切换，请先结束视觉会话，再用 `./onecode-live.sh services stop --only vision` 释放本服务。

[入口](main.py) · [预检接线](resident_services.py) · [本机读端](feedback_reader.cpp) · [窗口采集](resident_feedback.py) · [会话与互斥](resident_ipc.py) · [A4 客户端](resident_vision.py) · [A4 常驻端](a4_resident.py)

## 当前现场证据

| 核对项 | 结果与证据 |
|---|---|
| GPU3 权重、卡号与进程 | 启动前后空闲显存从 84,015 变到 79,098 MiB，相差 4,917 MiB。SAM3、WAPR 进程分别是 525369、525381。两次独立空会话用时 1.56 和 1.60 秒，进程相同、会话编号不同、零帧退出。[双会话回执](../../../../data/hardware/chair3-resident-vision-u9twnd35/receipt.json) |
| 可比的启动耗时 | 两次原抬手会话各自的模型冷加载为 [26.12 秒](../../../../data/hardware/chair3-preflight-s0-oqhap1jf/remote-boot.json) 和 [25.84 秒](../../../../data/hardware/chair3-preflight-s0-ks0_mhdb/remote-boot.json)。新计时包括模型会话建立和身份校验。视觉准备环节约节省 24 秒。全命令到 S 的时间未重测 |
| 双手读端冲突 | [独立入口 7r_9zyw_](../../../../data/hardware/chair3-preflight-s0-7r_9zyw_/before.json) 在试版运行期间发现两路发布者但没收到手状态，GPU3 也被计为有两个外部进程。[并行复核](../../../../data/hardware/chair3-resident-feedback-f6qb6ire/receipt.json)中临时读端左右各 0 条，试版各 159 条。仅最后约 1.63 秒配对成功，不能代表全窗完整。已停掉该试版，改为限定手状态订阅的生命周期 |
| 修订后的交接 | [交接回执](../../../../data/hardware/chair3-resident-feedback-awy31ptp/receipt.json)中本机服务第一窗收到本体 6,612、左手 619、右手 618 条。交还后，原独立只读端收到本体 6,355、左手 588、右手 591 条，全程未重启手服务 |
| 现场锁 | [一次单独预热](../../../../data/hardware/chair3-services-8j75bl9v/receipt.json)遇到现场操作锁被占用，本机服务未采集，未抢锁。后续在锁空闲时完成用户批准的完整预检 |
| 新版全量预检 | [预检回执](../../../../data/hardware/chair3-resident-check-1qumtoq2/receipt.json)和[完整快照](../../../../data/hardware/chair3-resident-check-1qumtoq2/before.json)记录同一读端 350727 的第二窗。10.88 秒内收到本体 6,612、左手 619、右手 614、VIO 1,027 条，配对 6,340/6,340，命令统计与反馈重叠 5.01 秒。模式空闲，四路命令各 0，依赖阻塞为空。GPU3 识别出自有进程 2 个、其他进程 0 个 |
| 交还后的状态 | [正式入口状态](../../../../data/hardware/chair3-services-2x8rjx3t/receipt.json)显示两模型和本机服务存活、会话空闲，VIO 预检读端已退出。状态页上的上一窗口只供核对 |
| 本机检查 | [收件核验](evidence/resident-20261227/intake.json)及[五项套接字测试](evidence/resident-20261227/ipc-test.log)通过。测试包括并发启动、占用拒绝、版本及会话校验、消息上限和残留套接字恢复 |

10.88 秒从开始预检到交还预检订阅，不含程序收件、用户认证和实际接管。仍有本体命令发布端已注册、400 Hz 取数间隔和 tick 跳号诊断。回执的 `timing_qualified`、`hardware_ready` 和 `field_submission_allowed` 仍为 false。此次没有验证新常驻端的实际图像推理、动作稳定性或握椅结果。

## 为什么抬手时触发角度保护

**两次中断都定位在返回提案的发令前检查。** 日志中实测姿态和已发位置目标对应的几何姿态差异很大。当前检查对二者使用同一条 29.79° 保护线。位置控制的目标值参与计算控制力矩，不能把它直接解释成机器人已经倾斜到的角度。

[打开交互曲线，可放大最后 0.5 秒](evidence/resident-20261227/angles.html) · [逐轮指标](evidence/resident-20261227/angles.json) · [复算代码](evidence/resident-20261227/analyze.py)

| 同版真机回执 | 进度与停止时点 | 停止时实测骨盆 / 躯干 | 已发目标复算的躯干峰值 | 策略提交 / 阻尼返回 |
|---|---|---|---|---|
| [ks0_mhdb](../../../../data/hardware/chair3-preflight-s0-ks0_mhdb/receipt.json) | 按 A 后 3.003 秒，149/150 | 5.02° / 6.70° | 29.780°，距线 0.010° | 727 / 20 |
| [oqhap1jf](../../../../data/hardware/chair3-preflight-s0-oqhap1jf/receipt.json) | 150/150，提交完毕 19.475 秒后 | 9.13° / 7.95° | 29.599°，距线 0.191° | 1,263 / 20 |
| [x2svvja5](../../../../data/hardware/chair3-preflight-s0-x2svvja5/receipt.json) | 同版未按 A，按 S 后 26.353 秒由操作员退出 | 2.33° / 0.37° | 5.282° | 1,313 / 20 |

以上三轮的宿主 SHA-256 完全相同。复算从每条写入回执取同一时刻的 IMU 四元数和关节角，用原版 `robot.xml` 做正运动学，不推进物理仿真。停止姿态取自首笔阻尼记录，其反馈序号与停止快照分别同为 18619 和 36971。角度由各自竖轴相对竖直方向计算，包含俯仰和侧倾。

1. [实时采样](station.cpp#L158)先对新状态执行 [实测姿态检查](feedback.hpp#L461)。[写入前验证](station.cpp#L204)再对同一实测状态和未发的关节位置目标分别计算正运动学。[骨盆和躯干检查](robot.hpp#L39)在两处使用同一错误名。原回执的 `peak_tilt_deg` 只统计通过检查的实测状态，不统计目标。
2. [回包和提交顺序](station.cpp#L409)显示，及时提案会先通过 `send` 中的检查，随后才写入策略记录。最新一轮收到 728 个及时回包、0 个超时，提交 727 个。前一轮收到 1,264 个及时回包，提交 1,263 个，另有 3 个超时记录。两轮均有一个收到后未写入策略日志的提案，均在派发之前停止，送达未知为 false，停止时失效掩码均为 0。两轮均未按 V、未取景、未发手指命令。
3. 两轮最后一笔位置写入时，腰部俯仰的实测值与 PD 目标分别为 −1.13° 和 −24.16°、−0.32° 和 −29.79°。最近一次共有 728 个及时回包，失败位置与最后一次抬手参考推进相符。另一轮在进入保持后才发生保护，单独延长抬手时长不能解释两轮现象。
4. [手部参考构造](entry_goal.hpp#L33)把双手向前伸到相对躯干约 36 厘米的位置，五个前瞻点更新的是双手位置。[其余部分沿用 Idle](idle.hpp#L128)，包括原生[静态站姿风格模板](../../../../data/local-runtime/metatron/ProtoMotions/deployment/native/include/protomotions/deployment/metatron_v1_goals.hpp#L80)。最近一轮按 A 前已有 51 个左踝、65 个右踝俯仰目标到达模型边界，未抬手对照轮这两项都是 0。初始姿态和外部承托差异值得独立核实。这些记录没有实测足载，无法据此判断承重、滑移或外力来源。

**证据边界和下一步**　29.780° 与 29.599° 是成功写入历史中的峰值。拦下的那个提案没有保存目标向量，无法报出它的精确越界量。建议后续先独立核对双手前伸参考与 Idle 站姿模板、初态和承托条件的匹配，并在后续获准改宿主时分别记录拒绝分支、候选角度和反馈序号。本次没有修改参考、控制器或保护阈值，未将中断记为通过。

## 发布核对

- [原文件备份](evidence/resident-20261227/before-services.tar.gz)、[运行时清单](runtime.sha256)和[工具清单](toolkit.sha256)均保留。原始回执没有被改写。
- `owner` 仍为 `303ef3d120bba89fb8207a117937187b954fd20d2ff44b5efcdf56ea1694a4f8`，`onecode-owner` 仍为 `02137bb063f9456962197682bd719b3c0d205527f7ad98f013f1b6f9f03b2e93`。未重新导出 ONNX 或重建 TensorRT。
- A4 服务目录为 `/shared/zxb-1/runtime/rsi-code/checks/onecode-g3f-e8edaab852eacfff37`。本机套接字目录为 `data/hardware/.onecode-feedback`。两处均使用用户私有目录。若没有活动会话，可用 `./onecode-live.sh services stop` 同时结束这两个服务。
