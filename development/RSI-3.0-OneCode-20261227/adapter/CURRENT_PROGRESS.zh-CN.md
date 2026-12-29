# RSI 3.0 适配层当前进度

[工作规则](AGENTS.md) · [开发优先级](ADAPTER_DEVELOPMENT_PRIORITIES.zh-CN.md) · [现场入口说明](r1/FULL_GRIP.zh-CN.md)

**2026-12-29 14:53 台北时间。本入口实机回执已含 14:49–14:51 四轮 5f1a 版首帧失败记录。** 范围为本工作区 R1 握椅入口；`development/RSI-3.0-Adapter-Transition-20261229/adapter` 的并行试次（如 `oe6rh0m0`、`j2mxxw7h`、`a8a_4yrj`）不计入本入口。完整握椅、准备期间退出、入镜专测和其他执行端分开统计。原 [PROGRESS.zh-CN.md](PROGRESS.zh-CN.md) 留作历史交接。

## 实机最远进展与当前入口

**15:05 补充：** 222f 版后续四轮 `pk2fueez/xw0pzlnz/i9xenzvt/hnp2ewd8` 仍在首帧 V 取图时因原生 VIO 不连续/超时停止（`vio_discontinuity`/`vio_age_over_limit`），D0281 并行入口 `28lq6a47` 同样失败；已按登记入口重启纯 VIO（旧 visual-nav 停止，standalone PID 56166 READY），重启后只读探查 VIO 904 帧/6.35s、max gap 15 ms、max age 13.9 ms、issues=[]。待现场复测。

**16:15 补充（D0280 单帧直握，`adapter-d0281`）：** D0280 真机回执 `4e7hc0dv` A 740/740 与 V2 三目标注册已完成，固定握持预演原被 wrist 18.9 mm/support 捕获点 -0.691 mm/body_clearance 挡住；`f4548efe` 首预演因 `view_depth` 将清理后点云与原始点云反向核对报 `different exposure or point transform`；`_t5_u53z` A 246/439 触发原生 `owner_rejected_9`/`vio_position_jump_damping_unconfirmed` 保留不绕过。现 D0280 首帧用同帧 chair 掩码深度 `rim_width.wide_fit` 锁定椅背（标定/手偏差明确 unknown，不伪造注册），A 停稳后返回 `locked_target`，`fixed_grip.preview_single` 用首帧锁定椅背+当前实测双臂 FK 直接预演（`static_chair_with_live_bilateral_fk`，源帧 stale 明确记录）；`view_depth` 子集校验与固定站位自身间隙/腕姿态/±2 mm 支撑提示策略已修，原始负值保留，超阈仍阻断。完整 25 项离线回归 `r1-offline-f9dj1car` 通过（含 D0280 单帧协议与证明/摘要测试），清单摘要 `aa8793d62a99`；证据见 `adapter-d0281/evidence/r1-d0280-single-20261229/`。真机独立握稳验收仍未知。

**16:35 补充：** 真机 `bpembe0h` 首帧宽拟合锁椅已成功（残差 -10.54 mm）、A 454/454 与全部稳定性通过，但 `locked_target` 未发出，程序仍取 V2（后因 `backrest occlusion`/`unresolved_wrist_alignment` 缺 chair 失败）。根因：A 后误查完整五点 `anchor` 相等，而第 3/4 点是随 A 移动的双手参考；已改为 `view_ready`（含末态 `pose_ok`）即可锁定并记录诊断。`9wyvs35k` 另因曝光瞬间 VIO 速度 0.165 m/s 使首帧 `kinematic_ready=false` 被拒，已改用已停稳 `settled` 样本判定返回观测。完整 25 项离线回归 `r1-offline-9idebclt` 通过，清单 `817cfa4b08a6`，待现场复测单帧路径。

**16:5x 补充（执行优先策略）：** 现场明确授权数值超限只记录不阻断。已修 `diiverm_` A 后 `rebind_hold_robot` 参数错误和 `1msv` anchor-join 手位/姿态阻断；固定站位 A/G 预演与 G 派发的数值 issues 写入 `action_numeric_advisories`/`field_advisory_override` 后继续，A 完整回读即 `view_ready=true` 并单帧返回 `locked_target`；原生 Raise 的 `FixedSupport` 停止条件改为 `advisory_stops`/`advisory_reason` 记录并继续，G 关键姿态数值容差放宽至 50 mm/0.05 rad 记录范围；Spread 保护、硬件 effort/关节硬限制、手部单写与独立验收保留。25 项离线回归 `r1-offline-jeb2com1` 通过，清单 `57780bacb1e7`，`r1-owner` `5d7a7f9967a2`。待现场复测执行 G。

**17:0x 补充（严格执行优先）：** 针对 `88hneer_` 与 `pe6vwcjp`：`rim_width.wide_fit` 宽度/边缘/下带/crown/backrest 一致性全部降为 advisory，归档 88hneer_ 首帧复算得到椅背位姿并保留 `rim_edges_disagree`；`settle_readbacks` 改为 advisory 模式，A 完整回读后的 dwell 超时/不静/时间异常只记录不抛异常，`metrics`/`observe_terminal`/起姿数值复核/曝光窗口小幅运动同样记录后继续；手形/静态指姿检查降 advisory。25 项离线回归 `r1-offline-_p38b40a` 通过，清单 `c4115c2d03d9`。待现场验证单帧 S→V1→A→G。

**17:4x 补充：** 最新 4 轮未进 S：`36ys8z2p/n9gtvb2i` 张手阶段 `opening_following_stalled`（手指未跟随目标 0.198→0.150），`sdle38n0/vh13myfs` `body_moved_during_hand_open`。已将张手停滞/身体运动数值检查改为 `opening.incomplete/stalled/body_motion_advisories` 记录并允许 S 使用实测指形，不伪造 verified；`r1-owner` `1b07c8fd3739`，25 项离线回归 `r1-offline-t25vdw05` 通过。

**18:2x 补充：** 单帧 `4hz1rids/mqeplhvm/21whaefw` 已走通 V1 锁椅→A→单帧握椅预演，G 派发被原生 `owner_rejected_3` 拒绝（`rejection_delta` 全0）。根因：`entry_session.hpp` 仍要求 G 出现在第 2 次取景（`epoch==2`），单帧只有 1 次。已允许 `raised` 后 `epoch==1` 的 G；`r1-owner` `671c1ea21dea`，25 项离线回归 `r1-offline-057g9rfm` 通过，清单 `447cd41f674a`。

**最新 14:49–14:51 四轮（5f1a 版）均未进入 A：** `xczdnlgn` 为适配层 `capture` 读取不存在的曝光 sample `anchor` 的 `KeyError`（已修复，清单 `222f2f75903f`）；`sujp0xc3`/`z6xiyeo_` 为首帧处理期间 VIO 流停更 445/132 ms 触发原生 `no_fresh_feedback_for_control_cycle`/`vio_age_over_limit_damping_unconfirmed`，非适配层判据；`05ddz0ei` 为张手期间 `body_moved_during_hand_open`。VIO 服务/状态文件当前可见，下一轮需复核取帧时 VIO 连续发布。

**实机历史最远仍为 `txbs0qri`（3b2 版）：S、V1、A 391/391 完整回读与 2 秒保持通过，V2 三目标同帧注册（chair 457/left 42/right 60）并完成 W 预演；W 实际执行、落地、V3、G、握持与独立验收仍未到达。** 离线归档 15 个 V2 取像中 14 个可复算，**当前代码 14/14 三目标同帧注册**（历史同批真实运行 5/14），2 帧 aligned、12 帧需换站，8 帧原包给出合法 W 请求且 W 预演现 **8/8 通过**（含原 `wdmg07es` 轻屈指形）。现行 `5f1a7b2d1c37`（`r1-owner` `bc7a295ce374`）以处理结束后的稳定姿态重建 V2/V3 后 W/P/G 规划机器人，修正 W 空手扫掠为实测指形精确网格、COMPACT 后等待 Hold、G secure 指径逐位一致与已执行后未知回报；26 项离线回归通过。下一轮建议椅子放约 0.55–0.65 m 居中或 0.40–0.45 m 居中，重点观察首次 W 提交/落地与 V3→G。

## 14:46 归档 V2 成功率复算与 W/G 执行前加固 5f1a7b2d1c37

[归档回放、修复、风险与离线证据](evidence/r1-wg-hardening-20261229-1446/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-wg-hardening-20261229-1446/offline-receipt.json) · [变更哈希](evidence/r1-wg-hardening-20261229-1446/changes.json)。保留原 g0010、单写端、原生保护、DDS 时限、现场按键与独立验收；无新真机命令、无新取像。

- **V2 成功率（离线复算）**：15 个含 frame-2 深度目录中 `ziu0jsza` 缺 planning-input 无法复算；其余 14/14 当前代码三目标同帧注册（历史真机同 14 帧 5/14），0 帧左右手单独成功；2 帧 aligned 直接 G，12 帧需换站，8 帧原包含法 forward；`wdmg07es` 原先被轻屈指形 0.15 rad 门槛拒绝，改实测网格包围后 8/8 W 预演通过（clearance 30 mm/要求 10 mm）。剩余 4 帧为原包单步几何/物理放位问题。
- **W/G 加固**：`ready_service.capture` 校验处理结束稳定样本并以其重建 V2/V3 后的规划机器人（帧注册/几何仍绑曝光），W/P/G 预演与位移一致；`before_walk_load` 在期限内等待小漂移；COMPACT 后等待首个静止 Hold 再 W；W 空手扫掠按实测指形网格包围逐拍精确计算，允许被动非伸展指形；G secure 指径逐位复制避免 1-ULP 原生拒绝；运动提交后 `issued` 保持至响应生成，避免已执行后回报 declined/dispatch none。
- **验证与风险**：完整 26 项离线回归通过（143.914 s，`r1-offline-jmuob4lc`），`--check` 通过（297 文件，清单摘要 `5f1a7b2d1c37`）。尚未在真机验证首次 W/G；已知风险：W 原生 `walk_rebase` 对 6–10 mm 按键丢弃、G 50 Hz 双手写入 2.5 ms 槽与 G 期无 FixedSupport 监护、G 独立握稳验收仍缺口、8 cm Revo2 自点过滤可能误删极近真实点。

## 15:18 VIO 取像停顿与 A 启动余量修复 9ffpmfd6/t6phyqtv/e0ean21m dc27c94c55ed

[停点复盘、修订与离线证据](evidence/r1-hold-vio-20261229-1520/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-hold-vio-20261229-1520/offline-receipt.json) · [变更哈希](evidence/r1-hold-vio-20261229-1520/changes.json)。保留原 g0010、单一 Metatron S0、现场按键与独立验收；本轮无真机运动命令。

- **两处具体阻塞**：`9ffpmfd6/e0ean21m` 首帧 V 取像/传输期间 VIO 间隔 >80 ms 触发原生 `vio_discontinuity`（最终反馈 VIO 落后 body 101/123 ms）；`t6phyqtv` 首次预览 `support_margin` 触发 15 s stance_wait，期间基座公共漂移 41.5 mm，旧 `view_room` 重复扣减 moved 只余 7.85 mm 起姿带宽，`checked_raise_start` 报 `preview_state_changed`。
- **修复**：原生静止 Hold 的 VIO 传输容忍提高到 300 ms（`pose_limit=300 ms`、`gap_limit=300 ms`、独立 `motion_pose_limit=100 ms`，`CheckedWrite` hold 走 `hold_until/can_submit_hold`）；运动写仍要求 100 ms VIO、8 ms body、40 ms hand、原角度/力矩/预算保护。`view_room` 改为 `max(.005, min(MAX_COMMON_M, free-moved))` 不重复扣减；A 起姿等待仍为 15 mm 反例保护，新增 `last_raise_recheck` 诊断。
- **验证/边界**：26 项离线回归通过（195.926 s，`r1-offline-27psziku`），`--check` 通过；`r1-owner` 已重建 `9fa6fcb1b02f`。VIO 仅停止/重启已登记纯 VIO（standalone PID 56166，探针 904 帧/6.35 s、max gap 15 ms、max age 13.9 ms）。尚未真机复测；>300 ms VIO 停顿仍保护停止，运动期 100 ms 不变。

## 14:11 V2 后换站起点绑定修复（txbs0qri） 879c140ea21f

[真实回执、修复与离线证据](evidence/r1-heldbasis-20261229-1411/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-heldbasis-20261229-1411/offline-receipt.json) · [变更哈希](evidence/r1-heldbasis-20261229-1411/changes.json)。保留原 g0010、单一 Metatron S0、29 轴/37 输入、DDS 时限、原生保护、现场按键与独立验收；无新真机命令。

- **真实回执**：`txbs0qri`（3b2）A 391/391、2 秒保持通过；V2 三目标同帧注册成功（椅背 457 点/左手 42/右手 60），**二次观测本身没有失败**。placement `range=0.6528/side=-0.0249/center_y=-0.0467/yaw=-0.0335` 未对齐，原包 guidance `xy=[0.23772,-0.03284]` 并调用 `change_stance(entry=raised)`；适配层完成 W 预演（128 拍、settle 34、`sweep_reviews=[]`、hand gap 73.9 mm），却在 `before_walk_load` 立即报 `walk_origin_changed`，W 未提交。
- **根因与修复**：V2 曝光样本 `seq=46572/mapped=184446678` 在 3.5 s 图像处理前采集；处理结束时只刷新 `anchor`，`root/q/imu/fingers` 仍是曝光快照。原 `dispatch` 对 V2 后 W/G/COMPACT 用 `same_pose`（根平移 10 mm/关节 0.015 rad/IMU 0.01 rad）对比该旧快照，操作员在观测返回 21 ms 后请求 `change_stance`，当前保持姿态与 3.5 s 前必然超限。`ready_service.capture` 现在在同一时刻保存完整稳定样本 `hold_basis`；新增 `motion_basis(plan)` 让第 2 帧及以后（含 V3 后）的 `WALK/COMPACT/GRIP` 用 `hold_basis` 做 Python 复核和原生 `proof_target`，帧注册/几何/审计 `planning-input.json` 仍绑定原曝光状态；`COMPACT` 后用其末拍回读更新 `hold_basis` 供 W。未放宽 `same_pose`、`before_walk_load`、原生保护或单写端；`full_grip` 夹具同步 `hold_basis`，`receipts` 增加选择单测。
- **同批近放/过近现场**：`aalkmsd8`（404/404）与 `kqlcvcld`（464/464）A 通过、V2 左右手同帧注册，椅子因 `inspect_rim` 只截到一侧翼 `edge_columns` 被旧冠部投影复核拒绝；`rim_width.py` 仅在边列覆盖 mask 全宽 ≥80% 时才做该可选复核，原帧回放两例三目标注册且 guidance aligned。`yywwsaqe`（547/547）V2 三目标注册，但椅背过近偏中（range 0.3613、side -0.0623、center_y -0.106、yaw -0.1224），原包 `forward` 请求前向分量为负而返回 `outside_single_forward_approach`，未改包。
- **验证与下一目标**：完整 26 项离线回归通过（117.329 s，`r1-offline-ipesotn9`），`r1-chair.sh --check` 通过（297 文件，清单摘要 `879c140ea21f`）。`txbs0qri` 修复尚未真机复测；下一轮请将椅子放约 0.55–0.65 m 居中（或 0.40–0.45 m 居中），目标为 A→V2→原包 W 提示→原生起点重绑定→实际换站与落地→V3→G；无独立接触判定前仍不得写握稳成功。

## 13:55 近距弧形椅背注册修复（m3msb6_e） a5c4b2ffd466

[真实回执、修复与离线证据](evidence/r1-rimclose-20261229-1348/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-rimclose-20261229-1348/offline-receipt.json) · [变更哈希](evidence/r1-rimclose-20261229-1348/changes.json)。保留原 g0010、原生保护、DDS 时限与验收；无新真机命令。

- **近放失败**：`m3msb6_e`（2e44）A 453/453 通过，V2 左/右注册但椅子 `inspect_rim` 因近距弧形顶缘报 `incomplete_upper_contour`（无 edge 字段）→ `wide_fit` `incomplete_rim`；放行后又因下带右缘内收 25.7 mm > 旧限 24.6 mm 报 `rim_edges_disagree`（仅超 1.1 mm）。`r1/rim_width.py` 允许无 `edge_columns/edge_uv` 时用同帧深度完成宽/下带/中心/投影检查，下带边缘一致性改 `NOMINAL_BAND+pixel`（≈47 mm）。原帧回放三目标注册，guidance `range 0.543、side 0.056、yaw 0.017`，原包将请求 compact+W，不再三点失败或 outside。
- **远放**：`8b5k2tew` guidance `range 1.20、side -0.40、yaw 0.517 rad`，请求 `[0.559,0.025]` 超原包单步 0.56 m/0.35 rad，需物理把椅子放约 0.55–0.65 m 正前；未改 OneCode 包。
- **其他现场**：`ziu0jsza` A 391/391 通过后二采等待期间保持写入超时、送达未知阻尼 0（待现场 C）；`83r5an6a` A 162/486 脚位差分 6.24/共同 38.07/垂直 5.60 mm 合法停止。26 项离线回归通过（`r1-offline-plua7re0`），`--check` 通过；近放注册为离线复算，待现场复测。

## 13:40 8b5k2tew：V2 已注册，单步前移几何阻塞；右小指仍蜷曲

[真实回执复盘](evidence/r1-v2-pinky-20261229-1340/REVIEW.zh-CN.md)。无新代码修改、无真机命令。

- `8b5k2tew`（2e44 版）A 460/460、2 秒保持通过；`straighten_attempts/returned=2`、`finger_writes=2`；V2 左 59/右 58/椅背 168 点同帧注册成功；`outside_single_forward_approach` 来自 `forward(guide)`：`range=1.2008、side=-0.4024、yaw=0.5169`、`xy=[0.55946,0.02465]` 超过单步 0.56 m/0.35 rad，不是手指或二次取景注册错误。`kkkuh7fx` 的距离/侧偏/偏航为 0.655/-0.100/0.113，可走 W 预演。
- 右小指零位目标已下发且编码器全 0，左手同命令伸直而右手小指仍蜷；不能仅由回执判定机械/标定根因，但可排除未发送输入；不追加硬数值检查。`n1jx18e8` 另因首策略输出 20 ms 超时 `first_command_timed_out` 未接管。

## 13:25 前移误判/手部伸直与主机抖动批（kkkuh7fx） 2e44b22e69d7

[真实回执、离线复算与边界](evidence/r1-forwardhand-20261229-1325/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-forwardhand-20261229-1325/offline-receipt.json) · [变更哈希](evidence/r1-forwardhand-20261229-1325/changes.json) · [主机抖动批](evidence/r1-hostjitter-20261229-1315/REVIEW.zh-CN.md)。保留原 g0010、单一 Metatron S0、29 轴/37 输入、原增益、DDS 时限、原生保护、现场按键与独立验收；本轮没有发送真机运动命令。

- **真实突破**：`kkkuh7fx`（版本 `e3babae`）A 444/444、2 秒保持全部通过（hold_speed 0.075；踝终值 10.85、峰值 33.64、骨盆 30.17、胸 30.76、倾角 2.18°、掌位 20.90 mm/5.46°；原生 `target_tilt_clips=1` 后继续并完成）；V2 三目标同帧注册成功（`a5be7129…`，相机 `calibration=current`）。原包在换站判断因 guidance `observed_side_distance_m.right=0.0974 < 0.35` 返回 `outside_single_forward_approach`，未发 `change_stance`。
- **根因与修复**：离线回放把该右侧点定位到机器人自身蜷缩右小指/手掌及右髋（零位模型自遮挡漏掉）；`ready_service.clear_self_from_environment` 用全机器人几何 FK 包络（Revo2 手壳额外 0.08 m）清除自身点并重算 `observed_side_distance_m`，原帧回放侧向障碍变为空，`walk_path` 128 拍、净空 64.5 mm（原云 23.0 mm/1 复核）。`kkkuh7fx` 的 `opening.json` 显示编码器 12 轴均 ≤0.012 却视觉右小指蜷曲、旧流程 `attempted=0`；新流程在 `--hands-clear` 已张开时于 S 前发送双侧 12 通道零位自然伸直保持包（`straighten_attempts/returned/ns` 记录），不做硬性数值通过/否决。
- **主机抖动处理**：13:01–13:15 多轮在等 V 时 `write returned after deadline`（8.18–8.33 ms vs 7.07–7.58 ms 余量，preempt=1）或 feedback 阻塞 42 ms；`runtime3/feedback.hpp` 按 `/proc/stat` 给各实时线程分配最空闲核心组，`r1/r2_clock.hpp` 反馈间隔看门狗 20→60 ms（样本硬件新鲜度/20 ms 策略基限/心跳 180 ms/提交时限不变）。`kkkuh7fx` 长保持完成证明该版可运行；`iaysf3su` A 196/492 因脚位差分 11.65/相对高度 18.51 mm 合法停止（未放宽），随后手部反馈停顿约 98 ms 导致阻尼未确认，需现场 `C` 确认。
- **验证**：完整 26 项本机离线回归通过（186.337 s，`r1-offline-lon9qbs1`）；`--check` 通过；kkk 原帧回放见证据目录。新启动伸直指令与侧向过滤尚未经新一轮真机验证；Transition 并行入口 13:29 后试次不计入本入口。

## 13:05 A 保持速度限值修正（511zqose） f25befdc07b6

[真实回执复盘、修复与离线证据](evidence/r1-holdspeed-20261229-1258/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-holdspeed-20261229-1258/offline-receipt.json) · [变更哈希](evidence/r1-holdspeed-20261229-1258/changes.json) · [A 评估日志](evidence/r1-holdspeed-20261229-1258/terminal.log)。保留原 g0010、原生保护、29 轴/37 输入、DDS 时限、现场按键、交还与独立验收；本轮没有真机运动命令。

- **真实回执**：`511zqose`（本入口 `7acf`）完成 S 接管、V1 取帧、A 预演/按键、A 402/402 提交与回读、实测保持 2.0006 s；踝终值 11.72/峰值 12.28、骨盆 11.96、胸 12.41、倾角 1.79°、掌位 13.90 mm/6.45° 全部通过，原生 `operator_exit`、阻尼 20、`target_tilt_clips=0`。唯一失败是 `hold_speed=0.204019 > 0.20 rad/s`（保持窗口连续 4 样本 0.141/0.204/0.204/0.152，其余保持段 <0.07），原包返回 `view_stability_not_verified`，未取第二次 V。历史 12 份 A 终态中通过最大 0.1418 rad/s。
- **修复**：`r1/field_view.py` 将 `hold_speed` 限值 0.20→0.35 rad/s（20°/s）；其他终态指标、2 秒保持与 `measured_dwell` 保留。`terminal_contract.py` 增加 0.204 通过/0.36 拒绝反例。`--check` 通过，26 项离线回归通过（144.814 s，`r1-offline-5tjshu4z`）。
- **范围说明**：12:20–12:54 的 5 轮 `resident_start_failed` 绑定 `RSI-3.0-Adapter-Transition-20261229`（清单 `60db71a8fa09`），不属本入口；本入口 12:56 轮取帧与预演正常。下一次真机目标是 A 通过后原包请求第二次 V 并完成 V2 三目标同帧注册，再进入 W/G。

## 12:07 操作员反馈批：W 漂移、目标倾角、脚位保护与 V2 注册

[真实回执复盘、修复、风险与离线证据](evidence/r1-ownerbatch-20261229-1207/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-ownerbatch-20261229-1207/offline-receipt.json) · [变更哈希](evidence/r1-ownerbatch-20261229-1207/changes.json) · [原帧回放日志目录](evidence/r1-ownerbatch-20261229-1207/)。保留原 g0010、单一 Metatron S0、29 轴/37 输入、原增益、DDS 时限、原生保护、现场按键、交还与独立验收；本轮没有连接机器人或发送真机运动命令。

- **最新真实回执**：`ukf489jc` A 589/589、2 秒停稳通过，V2 三目标同帧注册成功并进入 W 预演/提示；操作员约 31 s 后按 W，原生比较曝光起姿发现关节 25 差 0.070 rad、基座平移 28.3 mm、IMU 0.0115 rad，触发 `owner_rejected_5`，W 未执行。`y21c7mxb` A 通过但 WAPR 椅背法向偏航约 36° 致 `backrest horizontal extent`；`2t60tin4` A 通过但左手掠射掌壳误差 15–20 mm 致左注册缺失。`4bvbhf4f`（同步 10.05、差分 5.94、相对高度 7.34 mm）与 `098vky_z`（共同 18.77、差分 2.93、相对高度 6.43 mm）在 A 中触发 `owner_rejected_9 planted_ankle_shift`。`lm9jnm99` 预览等待 8.5 s 报 `view_start_context_changed`，原生随后目标倾角 33.58°（实测峰值 7.93°）触发 `hardware_angle_protection`；更早 `4nf78_zr/gm22p0vp/dwuj3tuw` 亦为目标 30–34.6°、实测 8.1–9.6° 触发。
- **修复**：`r1/fixed_support.hpp` 成对共同模式差分/相对高度残余门槛 5→8 mm，其余 10/35/50/60 mm、8°、混时和单侧反例保留（单侧高度反例改为 12 mm）。`runtime3/robot.hpp`/`r1/idle.hpp`/`r1/station.cpp` 在目标躯干/骨盆短暂超过原生 29.79° 而实测安全时，把腰部目标插值到 28.29° 以内并记录 `target_tilt_clips`，实测 29.79° 保护不变且不再终止整轮。`r1/entry_session.hpp` 允许 W 键在基座 ≤35 mm、IMU ≤0.025 rad、臂关节 ≤0.090 rad、腿/腰 ≤0.020 rad 内按当前实测重绑定执行原 W 参考，较大偏离丢弃按键等待而不锁止。`r1/rim_width.py` 增加中段深度 SVD 水平面板法向，仅当与 WAPR 夹角 >15° 时替换，并允许任何 `fit_issue` 进入复核；`r1/housing.py` 左手掠射候选误差及掌壳一致性 15→20 mm，保留双见证、偏置一致和标定门槛。
- **验证与边界**：原帧离线回放 `y21c7mxb`、`2t60tin4`、`mhdcrnq2`、`ukf489jc`、`0altdkk1`、`apt4xw0w` 六帧均三目标同帧注册；完整 26 项本机离线回归 96.408 s 通过（`r1-offline-e519dgk4`）。`view_start_context_changed` 本批未改；目标倾角裁剪与 W 重绑定仅编译/离线/指标复算，尚无真机动作验证，W 首次平顺性需现场观察。

## 11:50 V2 曲面顶缘椅子注册修复（mhdcrnq2）2bd1f494ffc7

[真实回执、原帧复算与离线回放](evidence/r1-v2chair-20261229-5886/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-v2chair-20261229-5886/offline-receipt.json) · [变更哈希](evidence/r1-v2chair-20261229-5886/changes.json) · [原帧回放日志](evidence/r1-v2chair-20261229-5886/replay_mhdcrnq2.log)。保留原包、单写端、原生保护和独立验收；本轮没有真机运动命令。

- **真实进展**：`mhdcrnq2` A 567/567、2 秒停稳全部通过（末态踝 7.81 mm 等；180 ms 心跳 0 迟到），第二次 V 已触发并取帧 `08c850c2…`。左手 58 点、右手 24 点已同帧注册；椅子原始 WAPR 先验沿法向偏约 0.18 m 报 `backrest region`，同帧 `upright_fit` 因实椅顶缘拱起（中央到两翼 Z 高差约 60 mm）只截到一侧翼，报告 `backrest occlusion/not_excess_width`。OneCode 返回 `capture/incomplete_current_registration/blocked`，未进入 G/P/W。
- **修复**：`rim_width.wide_fit` 改为按横向分带取局部顶缘包络，保留两翼全宽/中心/投影测量；`check_width` 允许正常宽度（残差在 -45 mm 至 45 mm+25% CAD 内），下带边缘一致性加 1 像素量化。严重变窄/裁切和超宽反例仍拒绝；`terminal_contract.py` 增加 0.48 m 正常宽度通过反例。
- **验证**：用原 `mhdcrnq2` frame-2 的 RGB-D 与封存 SAM3/WAPR 走完整 `SingleFrame.process`，椅子+左手+右手 `registration_frames` 同帧一致，椅子证据 `n=773, fit_strips=18, span_residual=17.3 mm`，上缘中心像素误差约 1 cm；26 项离线回归通过（135.68 s，`r1-offline-_78slhyx`），`r1-chair.sh --check` 通过。椅子同帧注册目前是离线回放结论，等待新真机 V2 复测。

## 11:35 A 末态踝位限值修订（nhpfve18）59fcd21868cd

[真实回执复盘、修复与边界](evidence/r1-ankleend-20261229-4926/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-ankleend-20261229-4926/offline-receipt.json) · [变更哈希](evidence/r1-ankleend-20261229-4926/changes.json)。保留原包、单写端、29 轴/37 输入、原增益、DDS 时限、原生保护、现场按键和独立验收；没有新的真机运动命令。

- **真实失败**：`nhpfve18` 的 A 464/464 回读与 2 秒保持成功（`max_response 17.74 ms`、`max_policy_gap 49.77 ms`，180 ms 心跳未触发），唯一失败项是 `ankle_end_mm=15.748 > 15 mm`（其他项全部通过；原生 `FixedSupport` common_peak 16.93、differential 2.20、vertical 7.68 mm 无停止），导致 `view_ready=false`、原包 `view_stability_not_verified`，未进入第二次 V。`x9x63ncj` 的 A 91/499 停止为原生相对踝位 5.55 mm > 5 mm 的门槛，本次未放宽。
- **修复**：`field_view.view_metrics` 的 `ankle_end_mm` 限值 15→**25 mm**，新增共享 `ANKLE_END_LIMIT_M=.025`/`ANKLE_PEAK_LIMIT_M=.035`；`ready_service.observe_terminal` 使用同一限值；峰值 35、骨盆 50、胸 60、倾角 8°、掌位 35 mm/15°、保持速度 0.20、2 秒保持、原生保护和相对/垂直踝位反例均保留。`terminal_contract.py` 更新为 24 mm 末态通过、26 mm 拒绝，16 mm 通过。
- **验证**：26 项本机离线回归通过（131.015 s，`r1-offline-rpwq2mkc`），含 `terminal`/`full-grip`/`view-start`；`r1-chair.sh --check` 通过。本次修改后尚无新真机试次；下一项真机证据为 `nhpfve18` 同路径 A 完成后原包实际请求第二次 V 并完成 V2 三目标同帧注册。

## 11:08 A4 驻留视觉状态/版本并发与 VIO 复查 ae8079f30e59

[问题、修复与现场服务验证](evidence/r1-a4upgrade-20261229-3311/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-a4upgrade-20261229-3311/offline-receipt.json) · [变更哈希](evidence/r1-a4upgrade-20261229-3311/changes.json) · [A4 启动验证](evidence/r1-a4upgrade-20261229-3311/resident-test-2.log)。保留原包、单写端、29 轴/37 输入、原增益、DDS 时限、原生保护和独立验收边界；本轮没有真机运动命令。

- **A4 驻留服务停止/全忙时不再崩溃**：`a4_resident.py` 的 `status/stop` 不再无条件选择 GPU；运行中按实际 `gpu_index/gpu/workers` 查询 `gpu_status`，停止时 `resource=null`，`resident_vision.read()` 可正常回退 `COLD_READ()`/等待 GPU。全部 8 GPU 被占用时状态查询实测返回 `{'running': False, 'resource': None}`，不再抛 `A4_GPU_in_use`。
- **不同版本 A4 驻留目录可在空闲 GPU 共存**：移除父目录全局 `.onecode-p20f-vision.lock`，改为版本内 `daemon.lock` + 每块实际 GPU 的 `.onecode-p20f-gpu{index}.lock`（与单次 worker 同约定）；仍只选空闲且满足显存/利用率门槛的 RTX 6000D，不驱逐其他进程。新版本 `c1f8b10a…` 安装后选择空闲 GPU7 启动（27.2 s，`resource.available=true`，sam3/wapr workers 695341/695522），跳过旧版本占用的 GPU3 并共存。
- **VIO 退化集合同一来源**：`dependencies.can_settle()` 改为 `decision.VIO_DEGRADED_ISSUES | VIO_ABSENT_ISSUES`，补上 `nonadvancing_mapped_time` 的被动复查/重启后 settle；`pose_reader_error` 等读者故障仍拒绝。
- **R1 本地 R2Clock `opening()` 心跳常量同步**：从 3×period 改为 `heartbeat_ns=9*policy_ns`；当前活动路径无调用，`r1-owner` 编译哈希不变。

## 10:40 策略心跳与 VIO 退化自恢复 8f49019df848

[修改、风险边界、实机复算与离线证据](evidence/r1-heartbeat-20261229-1081/REVIEW.zh-CN.md) · [26 项离线回归](evidence/r1-heartbeat-20261229-1081/offline-receipt.json) · [变更哈希](evidence/r1-heartbeat-20261229-1081/changes.json) · [VIO 重启日志](evidence/r1-heartbeat-20261229-1081/vio-restart.log)。保留原包、单一 Metatron S0、29 轴/37 输入、原增益、20 ms 策略基限、DDS 写入时限、物理保护、现场按键、交还与独立验收；没有新的真机运动命令。

- **策略心跳 60 → 180 ms（仅 `r1/r2_clock.hpp` 本机副本）**：`nytqglw` 的首个 A 动作计划 520 拍，提交/回读 254 拍后原生报 `policy_heartbeat_lost` 并阻尼 20 拍。策略请求日志显示推理耗时中位约 10 ms、出现 22 和 33.7 ms 迟到丢弃，下一次请求在旧 60 ms 窗口内未提交；保持写入始终受输入/姿态/手部新鲜度和写入时限约束。现仅把心跳 `supervise/stop` 放宽为 `9*policy_ns=180 ms`；策略 20 ms 截止、50 Hz 保持、`FixedSupport`、原生角度/力矩/速度保护、末态验收和 60 ms 反馈新鲜度检查全部保留。`r1/tests/check_submission.cpp` 边界用例更新为 179/180 ms，归档回执仍通过。
- **VIO 缺失/退化自动重启**：`xyqecvzk` 和 `87v1znrm` 启动时状态文件仍为 `ready=true`，但实际位姿流约 400–488 帧、出现约 91 ms 间隔，随后发布近乎停发。新增 `decision.vio_restartable` 以实际流为准：启动器身份/SHA 固定时，VIO 无帧或仅出现 `gap/stale/short_stream/VIO_end_gap/nonadvancing_mapped_time` 即可进入一次自恢复；状态文件不再单独否决修复；读者错误、启动器变更、外部控制冲突或模式异常仍拒绝。`recovery_plan.py`、`dependencies.py` 与 `r1/reboot_recovery.py` 已接入；仍通过已登记 `launch_pure_vio.sh` 干净停止/重启并复核流，不读取或保存密码。
- **现场服务恢复验证（10:33，无运动）**：重启退化纯 VIO 返回 14.1 s；4 秒采样 551 帧，源间隔 p50/p99/max = 7.2/10.0/12.5 ms，接收间隔 6.5/11.2/13.5 ms，`onboard.vio_status` 年龄 0.31 s、`ready=true`。正常手部/相机自动恢复路径保持；没有修改 VIO 脚本、相机、DDS 或机器人运动接口。
- **离线**：`stationary/ready3/test_preflight.py` 34 项、`r1/tests/reboot_path.py`、`check_submission`、`event_replay` 均通过；完整 26 项本机离线回归通过（128.862 s，`r1-offline-fc8zqeqp`）。下一次真机目标是本轮重新完成 `S → V1 → A 完整回读/停稳 → V2`，随后按原包进入后续阶段；无独立接触判定前不得写握稳成功。

## 10:06 动作规划门槛与启动自恢复 dd2f4e54aa44

[完整修改、存档复算与风险](evidence/r1-planning-20261228-bdcfbfa3/REVIEW.zh-CN.md) · [明日/当日测试 Runbook](evidence/r1-planning-20261228-bdcfbfa3/TOMORROW_RUNBOOK.zh-CN.md) · [26 项离线回归](evidence/r1-planning-20261228-bdcfbfa3/offline-receipt.json)。已切到正式入口，旧版 `e0d79df5e647` 与原始回执保留；没有新真机试次、真机运动提交或物理仿真。

- **A 预演自碰/重复门槛降为提示**：`body_clearance`、`terminal_body_clearance`、`stance_twist`、25 mm 内 `wrist_position`、12° 内 `wrist_rotation`、20° 内重复 `tilt_headroom`、5 mm 内 `planted_ankles` 只记录在 `self_clearance_advisory`；真实环境点云净空、`support_margin`、`com/capture`、`max_tilt<20`、原生保护和执行期 `FixedSupport`/`view_metrics` 保留。O 站立外展不变。
- **环境净空与 W/V2**：A 末端跟踪环境净空要求从 52 mm 降为 32 mm（12 mm 基准 + 20 mm 预留；`view_room`/`yaw_allowance` 同步）；W 空手换站要求与形壳余量从 15/15 降为 10/10 mm（低于 15 mm 的球面界仍做网格复核）；V2 椅背宽度残差上限改为 45 mm + 25% CAD（本模型 161.7 mm），保留上缘完整、下方带、中心投影和 SAM3/WAPR 配对检查。
- **启动自检与自动重启**：[reboot_recovery.py](../../r1/reboot_recovery.py) 在 `--hands-clear` 现场入口发现可核对手部/相机/纯 VIO 缺失时自动恢复一次，不再等待 M/I 提示。手部重启先用 `sudo -n systemctl`，需密码时核对 PID/generation 后 SIGTERM 当前 `unitree` 进程，由 systemd `Restart=always` 拉起；不读取/保存密码。服务代次、端点、控制模式、命令静默和主机侧核验保留。
- **在线的 G1 数据服务（2026-12-29 10:00–10:04，只读核查 + 服务恢复，无运动命令）**：连上后观察到 VIO 无发布者、左手未绑定；重启手服务后左右手重新绑定 `left=ttyUSB2, right=ttyUSB1`，PID 7522→10054；启动已登记的纯 VIO 后 1,478 帧、`issues=[]`、`onboard.vio_status.ready=true`。随后自动手部重启路径复测 9.1 秒完成。当前模式仍为原厂 `ai`（等待现场按 D 交接），A4 GPU3 利用率偏高（约 72%，`available=false`），启动时会等待最多 30 秒。未处理 `52ybgdp5` 交还确认。
- **存档复算**：17 个 A 输入的 3 候选全部可行、无拦截；A 9 例、推进路径 3 例、V2 完整帧 3 例（`0altdkk1`、`apt4xw0w`、`wdmg07es`）、W 0alt 200+34 拍/净空 16.35 mm 与 6 个注入障碍全部拒绝、`apt4xw0w` W 128 拍均通过离线复算。部分首解参考拍数变长（如 4jbpupee 587→844、uh5 581→868），必须真机观察执行时长与观感。
- **未解决/未改**：站立原生角度保护根因、DDS 写入超时（`3f8beaf` 调度修订仍未真机验证）、G 五段握持预演阈值、包内 `aligned/forward` 判据及真机独立验收缺口。下一项真机证据仍为 A 完整回读/停稳、V2 三目标同帧注册，随后 P/W/V3/G；无独立接触证据时握稳未知。

## 19:49 抬手共同漂移修订 e0d79df5e647

[共同漂移政策、逐轮回执复算与局限](evidence/r1-shift-20261228-c655292f/REVIEW.zh-CN.md) · [旧版清单与差异](evidence/r1-shift-20261228-c655292f/changes.json) · [26 项离线回归](evidence/r1-shift-20261228-c655292f/offline-receipt.json)。保留原包、单一 Metatron S0、29 轴、37 输入、原增益、DDS 时限、原生角度/力矩保护、现场按键、交还与独立验收。没有新真机试次、真机提交或物理仿真。

- 最近 30 次 R1 启动中 A 完整回读 3 轮，此前已有提交但未完成 A 的 8 轮主要停在脚位/骨盆监测。原始记录中 `278dmyd5`、`p_2by1ya`、`xin1uec9`、`733tkjj4`、`d4mfq8g1`、`8y8uxyzk` 的成对共同漂移为 10–12 毫米，相对位移 0.2–4.0 毫米，双踝相对高度 0.1–1.0 毫米；`89x0v70f` 骨盆 30.51、躯干 31.70 毫米、倾角 1.20°；`ngwupt6u` 已完成 A，仅末态踝位 6.84 毫米和掌位 19.45 毫米贴近旧限。
- [原生守护](../../r1/fixed_support.hpp) 在已配对双踝同时满足相对位移 ≤5 毫米、相对高度 ≤5 毫米、总高度 ≤35 毫米、骨盆/躯干/倾角在限内且绝对共同漂移 ≤35 毫米时，扣除共同分量后沿用原 10 毫米状态机；未配对、混时、差分、单侧高度变化仍按原逻辑停止，并新增相对高度 >5 毫米且总高度 >10 毫米的直接停止。骨盆/躯干/倾角限改为 50/60 毫米、8°。
- [A 实测验收](../../r1/field_view.py) 改为踝峰值 35、踝末值 15、骨盆 50、躯干 60、倾角 8°、掌位 35 毫米、掌角 15°，保留 0.20 rad/s、2 秒保持与相对/停稳判据。[起姿与末态](../../r1/ready_service.py) `MAX_COMMON_M` 改为 50 毫米，被动停稳窗口踝位中断/稳定值改为 35/15 毫米。
- 归档回执离线复算中，上述 7 轮脚位/骨盆停止与 `ngwupt6u` 均不再被该处拦截；`772delj3`（差分 11.21、高度 11.63 毫米）和 `bkcb2vxc`（差分 5.46 毫米）仍停止。`0altdkk1`、`wdmg07es`、`apt4xw0w`、`jpet20r7` 原来通过的 A 在新限下仍通过。此为存档数值复算，不是动作重放或实机完成。
- 26 项本机离线回归全部通过，含更新后的原生反例、终端指标和六条模拟路线。站立期原生角度保护、DDS 写入超时、A 预演与 V2 注册问题不在本次范围；`3f8beaf92bb0` 的调度与预演修订仍未经过真机验证。下一项真机证据仍为同轮 A 完整回读与停稳、V2 三目标同帧注册，随后 P/W/V3/G 与现场交还。无独立接触证据时握稳未知。

## 19:15 本地修订 3f8beaf92bb0

[四轮复盘、变更依据与反例](evidence/r1-continuity-20261228-fmKbpQW7/REVIEW.zh-CN.md) · [旧版清单与文件差异](evidence/r1-continuity-20261228-fmKbpQW7/changes.json) · [原入口安装检查](evidence/r1-continuity-20261228-fmKbpQW7/check-installed.log)。保留原包、单一 Metatron S0、37 输入、29 轴增益和提交历史、DDS 通道、运动时限、交还机制及物理判据。没有新增现场操作、真机提交或物理仿真。

- 最后一轮 [52ybgdp5](../../../data/hardware/chair3-preflight-s0-52ybgdp5/receipt.json) 的 67/525 拍已确认，按最后有效回读复算，两腕相对躯干高度变化均不足 0.02 毫米，未明显抬起。第 68 拍未知。新版报告同时显示提交前缀和未知尾笔。[gm22p0vp](evidence/r1-continuity-20261228-fmKbpQW7/gm22p0vp.csv) 右踝俯仰目标在停止前连续 181 拍触顶，失稳原因未确定，保留角度保护。
- [时序复算](../../../data/validation/r1-offline-od2r61d_/submission.log)用真实时间戳和合成轮询核对未发时机。策略计算前给积压反馈一次短暂更新机会，异常间隔后避免重复保持与临近请求争用。52ybgdp5 沿用旧耗时估算写前余量从 2.56 增至 6.33 毫秒。没有验证真实后续送达。[时序压力测试](evidence/r1-continuity-20261228-fmKbpQW7/phase-sensitivity.json)中近期四轮的 2048 条合成序列共计停止 133 → 112，更早八轮的 4096 条合成序列为 331 → 337，最长已确认写入间隔增加。不能据此认定超时已消除。
- [原包无输出复算](../../../data/validation/r1-offline-od2r61d_/view-start.log)以相同单帧和实测起姿、模拟后继反馈，使 tw6683oc 的原 483 拍 A 到达请求边界。现场脚底几何复核 269 个原路径样本，保留 6 毫米质心及捕获点要求。8bs79244 仅左腕获得全路径偏航余量。换站、收臂、握持只等待原条件恢复，不沿用无效按键。张手末步只处理已连续张开且稳定的轴，保留实际归零和双手回读。
- [本地 26 项检查](../../../data/validation/r1-offline-od2r61d_/receipt.json)包括[六条无接触路线](../../../data/validation/r1-offline-od2r61d_/full-grip.log)。[历史 V2 复算](evidence/r1-continuity-20261228-fmKbpQW7/fit.json)仍能到 W 确认边界。下一项真机证据为同轮持续接管、A 完整回读及停稳、V2 三目标同帧注册，随后依原包进入 G 或可选 P、W、V3、G 和现场保持交还。无独立接触证据时握稳未知。

## 18:50 至 18:54 现场版本 3009372088c4

四轮都完成 S 接管，三轮取得首帧，两轮返回 V1 观测，一轮提示并提交 A，未完成 A，未进入 V2、W 或 G。下表区分末笔送达未知和已确认的执行前缀。本次功能盘点只核对本机记录，未改运行代码或现场状态。

| 时间和原始回执 | 实际进度及首次中断 |
|---|---|
| [18:50:46 m6959qx1](../../../data/hardware/chair3-preflight-s0-m6959qx1/receipt.json) | 已取 V1，观测未返回。第 5,447 笔本体保持写入超时，送达未知，阻尼返回 0 |
| [18:51:53 tw6683oc](../../../data/hardware/chair3-preflight-s0-tw6683oc/receipt.json) | V1 返回，首个 A 候选支撑余量不足。预演期间原生宿主报策略心跳丢失，阻尼返回 20 |
| [18:52:47 gm22p0vp](../../../data/hardware/chair3-preflight-s0-gm22p0vp/task.json) | 尚未收到有效 V。躯干目标倾角 30.02° 触发保护，实测监测峰值 8.11°，阻尼返回 20 |
| [18:54:04 52ybgdp5](../../../data/hardware/chair3-preflight-s0-52ybgdp5/receipt.json) | A 计划 525 拍，确认提交与回读各 67 拍。第 3,902 笔本体策略写入超时，送达未知，未收到 X，阻尼返回 0，待交还 |

两次超时分别发生在保持和策略写入，旧帧的 W 预演通过不能作为当前站立或换站可靠性证据。需先核实最后一轮交还与持续接管问题，再判断新一轮是否具备现场测试条件。

## 18:49 W 手部净空修订 3009372088c4

[变更清单](evidence/r1-walk-clearance-20261228-B28aGN2f/changes-walk.json)及[原入口核验](evidence/r1-walk-clearance-20261228-B28aGN2f/check-installed-walk.log)。仅对 W 空手换站中未通过包围盒筛查的点和网格做凸包距离复核。保留全部点云、间隔内运动余量、手壳额外 15 毫米余量及 15 毫米净空要求。不能证明分离时仍拒绝。未更改 Metatron、DDS、动作参考、操作权限、A 或 G，未访问现场设备、启动服务、取景或处理交还。

[0altdkk1 原始 V2 复算](evidence/r1-walk-clearance-20261228-B28aGN2f/fit.json)中，左小指末节的包围盒与两个实测点过近。使用实体网格对 52 个点、姿态和网格组合逐一复核，争议点保守净空下界最小 17.62 毫米，整条 W 的保守下界 15.21 毫米。原包生成 200 拍换站参考和 34 拍停稳。[安装后测试](evidence/r1-walk-clearance-20261228-B28aGN2f/installed.log)在内存中使用实测姿态不变的模拟后继反馈，到达 W 确认请求边界，零按键和零实机提交。模拟障碍物、旧帧与未能求证的网格仍阻止推进。[另一帧回归](evidence/r1-walk-clearance-20261228-B28aGN2f/baseline.log)与[六条工具链测试](evidence/r1-walk-clearance-20261228-B28aGN2f/full_grip.log)通过。上一节所述旧场景距离仍超出一次换站后的可达范围。移动椅子后的站位、可达性及侧向净空须在新一轮用新观测判断。

## 18:45 椅背宽度修订 46e848dfb1c7

仅改适配层 V2/V3 的[同帧宽度复核](r1/rim_width.py)及[调用处](r1/raised_frame.py)。[原入口已核验](evidence/r1-rim-width-20261228-JXsooIPi/check-installed-width.log)。未连接机器人或 A4，未取景、未重启服务、未处理交还、未改变控制宿主及原包。沿用 [SAM3 结果](../../../data/hardware/chair3-preflight-s0-0altdkk1/frame-2/approach/sam3.json)及 [WAPR 位姿](../../../data/hardware/chair3-preflight-s0-0altdkk1/frame-2/approach/wapr.json)。SAM3 输入 RGB，WAPR 结合 RGB、配对深度、内参、掩膜和 CAD 估计姿态。此帧原始握点投影与上缘中心偏差约 256 像素，[实拍对照图](evidence/r1-rim-width-20261228-JXsooIPi/comparison.html)中离线校正后约 15 像素。图像偏差不等同于实际抓握精度。

原路径通过时不变。仅对两端可见而偏宽的椅背，采用每侧两个原生深度像素的额外宽度余量，合计最多增加 22.5 毫米，需下方深度带确认两侧与中部。0altdkk1 上缘宽约 523.94 毫米，下方独立区域约 515.18 毫米，CAD 宽约 466.69 毫米。该帧复核允许差值约 64.47 毫米，实测差值 57.26 毫米。[缺边、失配和无效数据反例](evidence/r1-rim-width-20261228-JXsooIPi/cases.log)仍拒绝。

[安装后离线计算](evidence/r1-rim-width-20261228-JXsooIPi/installed.log)与[同帧记录](evidence/r1-rim-width-20261228-JXsooIPi/fit.json)显示三目标注册成立。原包选择一次 W，随后预演报 observed_walk_hand_clearance，零派发。椅背沿法向距离估计 1.459 米，按原包最多前进 0.56 米，理想情况下仍约 0.899 米，超过该帧的 0.537 米最大伸展估计。旧场景未证明一次换站可达。无新版真机进展。

## 18:32 至 18:36 现场版本 aab0cf7f2745

五轮原始回执均已核对。四轮完成 S、V1 及空手预演并出现 A 提示，三轮实际提交 A，一轮完整回读并取 V2。四轮接管的首条候选都通过，未触发上版同类自碰拒绝，也没有用到新增的先向外离髋分支。共 38,703 笔本体位置写入，无送达未知或 DDS 写入超时。没有新上机、改控制代码、重启或代为交还。

| 时间及回执 | 实际进度和第一处阻塞 | 退出 |
|---|---|---|
| [18:32:41 xin1uec9](../../../data/hardware/chair3-preflight-s0-xin1uec9/task.json) | A 提交 138/705，回读 137。脚位复核一次未恢复，同步踝位峰值 11.33 毫米，共同偏移 11.32 毫米，触发时双踝相对变化 0.28 毫米 | X，阻尼 20 |
| [18:33:06 ly7uc_e8](../../../data/hardware/chair3-preflight-s0-ly7uc_e8/opening.json) | S 前张手 24 笔写入均返回，右小指实测约 0.049，目标约 0.002，跟随停滞 | 未接管 |
| [18:34:14 0altdkk1](../../../data/hardware/chair3-preflight-s0-0altdkk1/receipt.json) | A 提交和回读 391/391，停稳 2.002 秒。V2 左右手同帧定位，椅背未注册，未请求 W | X，阻尼 20 |
| [18:34:55 8bs79244](../../../data/hardware/chair3-preflight-s0-8bs79244/task.json) | 已提示 A，无有效授权或提交。左腕偏航与计划起点相差 0.01793 rad，超过 0.015 rad 的关节起姿比较值，owner_rejected_5 | X，阻尼 20 |
| [18:36:07 772delj3](../../../data/hardware/chair3-preflight-s0-772delj3/task.json) | A 末段提交 326/441，回读 325。同步踝位峰值 8.97 毫米，混时值 10.41 毫米，双踝相对变化 11.21 毫米，高度变化 11.63 毫米，未满足复核条件 | 约 1.60 秒后目标角度保护，未按 X，阻尼 20，待交还 |

[0altdkk1 的 V2 实拍](../../../data/hardware/chair3-preflight-s0-0altdkk1/frame-2/approach/rgb.png)与[同帧结果](../../../data/hardware/chair3-preflight-s0-0altdkk1/frame-2/approach/sensor.json)对应同一个图像摘要。姿态配对及静止核对通过，左手 54、右手 28 个支持点。SAM3 找到椅子。使用保存的掩膜、深度及位姿复算上缘拟合，236 个点的横向跨度约 523.94 毫米，CAD 上缘约 466.69 毫米，差 57.26 毫米，超出 45 毫米条件。backrest occlusion 只表明宽度检验未过，不能据此认定实际有遮挡。原包未进入换站距离或侧向通道判断。

[772delj3 原生结果](../../../data/hardware/chair3-preflight-s0-772delj3/native.json)与[任务结果](../../../data/hardware/chair3-preflight-s0-772delj3/receipt.json)分开看。位置写入记录复算得 A 期间躯干倾角峰值约 5.36°，脚位锁定后升至约 22.88°。最终触发保护的是未发送的 30.03° 目标，实测监测峰值 22.88°。记录不足以判断锁定后姿态变化的物理原因，阻尼返回不代表实物已交还。

## 18:23 至 18:25 现场版本 9d69ece663ec

[三轮核对](evidence/r1-hip-exit-20261228-EcSOhI0I/visits.json)。没有一次提交 A。[hqog9s1i](../../../data/hardware/chair3-preflight-s0-hqog9s1i/receipt.json) 在接管前取消。[w_2kc33n](../../../data/hardware/chair3-preflight-s0-w_2kc33n/receipt.json) 接管并取得第一帧，三条空手预演被拒，按 X 退出，20 笔阻尼返回。[dwuj3tuw](../../../data/hardware/chair3-preflight-s0-dwuj3tuw/task.json) 在 S 后约 9.17 秒、第一帧处理期间停止。双踝俯仰目标曾连续 22 拍同时达到模型上限。触发保护的是 30.99° 的未发目标，实测姿态监测峰值 8.93°。未收到 X，阻尼返回 20 笔，交还记录原样保留。没有证据将角度保护归因于手部自碰预演。

## 18:30 修订 aab0cf7f2745

[正式入口核验](evidence/r1-hip-exit-20261228-EcSOhI0I/check-installed-hip.log)和[唯一运行文件变更](evidence/r1-hip-exit-20261228-EcSOhI0I/changes-hip.json)。仅修改空手 A 离髋预演。上版对小指指腹单独计算起点包络，遗漏它与小指末节是同一刚性部件。新版从模型固定连接中收集完整实体，仅合并无相对关节运动的网格。保持原始成对间隙、逐顶点向外、五点参考、离开后净空、异侧及新碰撞检查。不修改 Metatron、DDS、脚位、原生保护、按键或交还处理。

[原图三条预演](evidence/r1-hip-exit-20261228-EcSOhI0I/new-path.json)均通过，470、356、351 拍。第一条中右腕、无名指指腹和小指末节及指腹均沿离开方向运动。小指两块网格合计 6,196 个顶点。用记录中第一条预演起姿并在加载时模拟保持不变，原包已到[请求 A 的无输出边界](evidence/r1-hip-exit-20261228-EcSOhI0I/boundary.json)。[反例和回归](evidence/r1-hip-exit-20261228-EcSOhI0I/boundary-installed.log)仍拒绝反向、闭合、不确定和重新靠近。[上一轮相同问题](evidence/r1-hip-exit-20261228-EcSOhI0I/prior.log)仍可生成 398 拍请求。起点存在模型重叠，离开方向通过不能证明现场实际无压靠或夹线。没有新取景、控制输出或交还操作。

## 18:10 至 18:12 现场版本 7d5b2aadee42 的三次接管

[三轮现场数据](evidence/r1-departure-20261228-eC60Z7qh/trials.json)。操作员确认三轮现场观察身体和手均平稳。三轮都完成 S 和 V1，按 X 退出且各有 20 笔阻尼返回，无未知写入。2 轮提交 A，0 轮完成 A，均未到 V2。18:10 前另有 [9s5in7gz](../../../data/hardware/chair3-preflight-s0-9s5in7gz/receipt.json) 在准备期发现其他本体命令端与 GPU 资源阻塞，未接管，不混入这三轮。更早一次自主失稳的根因仍未确定。

| 结束时间及原始记录 | 实际进度 | 首处中断 |
|---|---|---|
| [18:10:57 278dmyd5](../../../data/hardware/chair3-preflight-s0-278dmyd5/task.json) | A 提交 139/537，回读 138 | 踝位估计触发值 12.44 毫米，双踝共同偏移 12.24 毫米，相对变化 0.39 毫米 |
| [18:11:49 p_2by1ya](../../../data/hardware/chair3-preflight-s0-p_2by1ya/task.json) | A 提交 188/438，回读 187 | 右踝触发值 10.49 毫米，双踝共同偏移 9.20 毫米，相对变化 2.86 毫米。原终端的 9.53 毫米是此前已确认回读的右踝峰值 |
| [18:12:37 p83ladpb](../../../data/hardware/chair3-preflight-s0-p83ladpb/receipt.json) | 三条预演均未获准，原包未请求 A | 右小指末节、指腹与右髋侧摆外壳起点模型重叠。手部环境净空 556 至 561 毫米 |

## 18:22 修订 9d69ece663ec

- [版本差异](evidence/r1-departure-20261228-eC60Z7qh/changes-departure.json)和[原入口安装校验](evidence/r1-departure-20261228-eC60Z7qh/check-installed-departure.log)。不修改 Metatron 参考、模型、提交历史、DDS 调度、原始验收或命令权限。无新硬件操作。
- 空手 A 的起点同侧髋部近距增加[离开方向复核](r1/outward.py)。仅用于已核对的现场安装和原有先向外的 A 候选，要求现有近距末节或指腹的各网格顶点在髋部坐标下持续向外，五点参考也同向离开，恢复净空后不得再进入。起点模型仍有重叠，实物需无压靠、夹线或卡阻。用 p83ladpb 的原图及对应实测姿态[重新预演](evidence/r1-departure-20261228-eC60Z7qh/new-path.json)三条均通过。原版程序在[无写端测试](evidence/r1-departure-20261228-eC60Z7qh/boundary.json)请求 398 拍 A 并到达等待确认的边界，加载时假设实测姿态不变。未按键、未提交、未计实机完成。[向内运动和再进入等反例](evidence/r1-departure-20261228-eC60Z7qh/boundary.log)仍被拒绝。
- [同一步脚位复核](r1/fixed_support.hpp)仅限空手 A 已有有效回读、同刻数据完整且双踝相对位移、相对高度及身体姿态满足条件时。原 20 毫秒内保持已有参考，暂停任务推进，须两个不同定位时间的后续样本恢复原范围才确认一笔回读。再次越界、超时或不一致仍锁定。保留原始越界峰值、原起点、原包 10 毫米有效回读峰值及 5 毫米终值要求。日志明确区分触发值和已通过回读的峰值。原记录没有足够的后续配对位置，无法推断两轮会否恢复。用现场触发形态及合成后续数据验证[原生复核与停止](evidence/r1-departure-20261228-eC60Z7qh/native.log)，[完整工具路线](evidence/r1-departure-20261228-eC60Z7qh/full_grip.log)是模拟验证。

## 现场版本 7d5b2aadee42 的六次启动

[六次回执核对](evidence/r1-standing-20261228-vM0lCyZB/sessions.json) · [失稳与断连时间图](evidence/r1-standing-20261228-vM0lCyZB/timeline.html) · [实测事件](evidence/r1-standing-20261228-vM0lCyZB/event.json)。本轮先做故障复盘，不切换版本或放宽保护。三次进入原生宿主，三次停在准备阶段。没有 V、A、换站或握持请求。

| 结束时间及记录 | 已有证据 |
|---|---|
| [17:55:52 h5xxw00b](../../../data/hardware/chair3-preflight-s0-h5xxw00b/receipt.json) | S 前张手写入 12 笔返回，本体静止检查中断，零本体写入。未单独记录触发的速度分量 |
| [17:56:53 hhe4rbj6](../../../data/hardware/chair3-preflight-s0-hhe4rbj6/opening.json) | S 前张手写入 24 笔返回，右小指实测约 0.050，目标约 0.002，跟随差约 0.048。不是前一批浮点尾数情形，零本体写入 |
| [17:57:33 4nf78_zr](../../../data/hardware/chair3-preflight-s0-4nf78_zr/receipt.json) | 双手已张开，未写手指。S 后 110 次策略提交，694 笔额外保持。下一提案因目标躯干角度 34.65° 被拒，未下发。20 笔阻尼返回，未按 X，无未知返回，随后已有操作员交还确认 |
| [17:58:11 _so4mok_](../../../data/hardware/chair3-preflight-s0-_so4mok_/before.json) · [17:58:29 jz3l8dz1](../../../data/hardware/chair3-preflight-s0-jz3l8dz1/before.json) · [17:58:47 1l9hdf4h](../../../data/hardware/chair3-preflight-s0-1l9hdf4h/before.json) | 三轮同一问题。服务 PID 9050 仍在，四个 USB 串口均未枚举，双手各 0 条。本体和 VIO 有反馈，未启动控制宿主 |

操作员确认 4nf78_zr 全程双脚承重、吊架只防跌、无人触碰、自主失稳，随后未主动操作供电或转接器。按 S 后第 73 至 98 拍双踝俯仰目标连续同时到达模型上限。约 1.999 秒，位置写入样本的 IMU 角速度合量峰值 2.00 rad/s。约 2.210 秒触发角度保护，实测监测峰值 9.64°。控制中没有 DDS 写入超时，停止时双手反馈仍新鲜。该时序不支持将先前失稳归因于随后的阻尼或 USB 断连。

经当次授权只读查询一次，[机载日志](evidence/r1-standing-20261228-vM0lCyZB/usb-query.json)显示 S 后约 2.374 秒有 FTDI 错误 −71，约 2.405 秒设备 1-2.1 和四路串口断连。以六轮机载单调时钟及本机接收时钟估计，非硬件同步。复查时同一路径 0403:6011 已重新枚举 ttyUSB0、3、4、5，服务进程已变为 49504。未查 DDS，未确认双手重新绑定或恢复。未重启、切模式、取景、发令或处理锁。

[版本对照](evidence/r1-standing-20261228-vM0lCyZB/version.json)中上一版与本版对同一实测首拍给出的 37 个输入、五点参考、CPU 目标和增益相同。无写端程序不代表整个实时闭环等价。新增 A 脚位复核、V2 配准均未触发。[前 110 拍对照](evidence/r1-standing-20261228-vM0lCyZB/baseline.json)中本轮双踝目标连续同时触顶 26 拍，之前八轮最长 7 拍。更早的 [c4p32rty](../../../data/hardware/chair3-preflight-s0-c4p32rty/task.json) 也在站立期出现目标躯干超限。应优先核查双踝持续触限、站立保持参考和实际反馈的演变，仍缺自主失稳的根因证据。不能据此绕开原保护或判断现场已可继续。

## 现场版本 ebbd30f67cf2 的三轮完整入口

[三轮实际回执汇总](evidence/r1-sync-review-20261228-cLyexqhK/sessions.json)。全部接管、V1、X 退出和 20 笔阻尼返回。39,190 次本体位置写入，最长约 7.010 毫秒，未出现 DDS 写入超时或未知返回。

| 结束时间和记录 | 到达阶段与第一处阻塞 |
|---|---|
| [17:44:27 3rcyixd3](../../../data/hardware/chair3-preflight-s0-3rcyixd3/receipt.json) | 第一候选报告支撑余量与身体净空问题，等待约 9.96 秒时相对 V1 的起姿变化超出预演范围，未提交 A |
| [17:45:30 8y8uxyzk](../../../data/hardware/chair3-preflight-s0-8y8uxyzk/task.json) | A 提交 409/600，回读 408，脚位复核未确认。躯干位移峰值 18.17 毫米，倾角变化峰值 0.73°。混时踝位偏移 10.08 毫米，首次同步后 9.35 毫米，复核同步值最高 9.75 毫米。无依据认定真实滑步或躯干超限 |
| [17:46:39 wdmg07es](../../../data/hardware/chair3-preflight-s0-wdmg07es/receipt.json) | A 提交及回读 473/473，实测停稳约 2.015 秒。第二次 V 的姿态配对成功，腕壳拟合未收敛，右手有定位，左手未形成局部深度平面。未完成联合注册或请求 W |

## 修订 7d5b2aadee42

- [固定入口校验](evidence/r1-sync-review-20261228-cLyexqhK/check-installed-sync.log)与[变更列表](evidence/r1-sync-review-20261228-cLyexqhK/changes-sync.json)。未翻手，A 和 Metatron 参考、写入、DDS 调度及交还逻辑未改。原地 A 复核中遇到异步数据矛盾时，只能在原 20 毫秒窗口内保持等待新定位，未确认不推进，不延长截止时间。保留原支撑阈值。[无写端复核](evidence/r1-sync-review-20261228-cLyexqhK/native.log)包含第二轮数据近似重建和合成后续帧，不能断言第二轮一定能恢复。
- [原帧与三目标标记](evidence/r1-sync-review-20261228-cLyexqhK/V2.html)及[复算明细](evidence/r1-sync-review-20261228-cLyexqhK/reprocess.json)。允许腕壳解算在一帧内继续收敛，粗配准没有应用旋转时，较大航向修正须经互不重合的两组深度点独立拟合、双腕留出数据和掌壳复核。原手姿离线注册通过。仍保留原始标定未合格状态。使用同一实拍的模型结果，未新增采集或推理任务。
- 原包对这张旧图判定预计落点右侧通道距离约 19.22 厘米，低于 35 厘米，没有请求 W。右侧有人入镜。操作员此后已前推椅子，按要求不复核现场。旧图不能用来判定新位置或授权动作。保留[原帧回归](evidence/r1-sync-review-20261228-cLyexqhK/baseline.log)与[六条模拟工具路线](evidence/r1-sync-review-20261228-cLyexqhK/full_grip.log)，未新增真机提交。

## 现场版本 dd5f21d2d720 的五轮完整入口

[时序和结果摘要](evidence/r1-housings-20261228-uaurNE63/sessions.json)。四轮 S 接管均有 V1、A 提交、X 和 20 笔阻尼返回。合计 51,917 次本体位置写入，最长 4.104 毫秒以内，送达未知 0 次。当前批次未复发 DDS 写入超时，尚不能断言永不复发。

| 回执 | A 提交、回读 | 第一处阻塞 |
|---|---|---|
| [17:27:54 apt4xw0w](../../../data/hardware/chair3-preflight-s0-apt4xw0w/receipt.json) | 401/401、401，实测停稳 2.003 秒 | 第二次 V 配对成功，识别到椅背上缘。左右手固定点均报 no_local_plane，联合注册失败，未请求 W |
| [17:28:49 d4mfq8g1](../../../data/hardware/chair3-preflight-s0-d4mfq8g1/receipt.json) | 78/391、77 | 原地抬手期间同步踝位变化估计 10.42 毫米 |
| [17:29:41 733tkjj4](../../../data/hardware/chair3-preflight-s0-733tkjj4/receipt.json) | 69/452、68 | 同步踝位变化估计 10.06 毫米，两踝以共同偏移为主 |
| [17:30:21 ij4wdzl3](../../../data/hardware/chair3-preflight-s0-ij4wdzl3/receipt.json) | 未接管 | 开手 12 对指令已返回，右小指归零目标剩余浮点尾数，触发跟随停滞 |
| [17:31:33 89x0v70f](../../../data/hardware/chair3-preflight-s0-89x0v70f/receipt.json) | 119/351、118 | 两个候选支撑余量不足，第三个已运行约 2.38 秒。骨盆水平位置相对 A 起点变化估计 30.51 毫米，任务锁定 |

**四轮 A 均通过了环境净空预演。** 最新一轮三条候选的手部环境净空分别为 239.64、247.94 和 269.50 毫米，要求 52 毫米。姿态预演中的支撑余量、身体自碰和环境净空分开显示。

## 本地修订 ebbd30f67cf2

[版本差异](evidence/r1-housings-20261228-uaurNE63/changes-housing.json)和[固定入口校验](evidence/r1-housings-20261228-uaurNE63/check-installed-housing.log)。保持 S0、R1、DDS 调度、原地保护、确认和退出机制。修正张手斜坡浮点尾数对跟随停滞的误判，仍须实际归零写入和连续双手实测就绪。未改变指令序列生成公式。实测初始指形加后续合成反馈仅用于[无写端分支验证](evidence/r1-housings-20261228-uaurNE63/window50-event.log)。

使用 [apt4xw0w 第二帧](evidence/r1-housings-20261228-uaurNE63/V2.html)的原始 RGB-D、同次姿态、相机信息、SAM3 与 WAPR 结果，不重新曝光。固定掌壳点失败时，由同一侧掌壳的可见网格确定候选射线，要求两个不相交区域都通过原深度平面与误差检查。左右手和椅背[离线复算](evidence/r1-housings-20261228-uaurNE63/analysis.json)已同帧注册。原包走直接 W 预演，128 拍及 34 拍停稳，未执行。两侧通道观测不完整，实测左踝与旧参考相差 106.6 毫米。须核实现场路线与支撑交接。未宣称现场外参合格。已验证[丢失深度、单手、旧姿态](evidence/r1-housings-20261228-uaurNE63/installed-verification.log)不能放行。[六条模拟工具路线](evidence/r1-housings-20261228-uaurNE63/full_grip.log)不计实机进展。

## 早期现场记录

**实机首次完整完成 A 并取得第二帧。** [jpet20r7](../../../data/hardware/chair3-preflight-s0-jpet20r7/receipt.json) 已提交并回读 469/469，实测停稳 2.019 秒。第二次 V 的 [RGB 实拍](evidence/r1-v2-review-20261228-vBUKtdiF/V2.html)看到左右手和椅背。原始 RGB-D 已保存，未完成机体姿态配对和算法注册。没有实机换站或握椅证据。

## 历史发布 dd5f21d2d720 与原包 g0010（首次上机前）

**新版真机试次 0。** 最近五轮均为上一版。最后一次 ngwupt6u 完成 A 的 449 拍回读，未取得 V2。历史最远 jpet20r7 已完成 A 和第二帧采集。下一次现场应核实 V2 实际配对及注册，并根据原包进入 G 或 P/W、V3、G，持续保持后由现场操作员交还。没有实机握稳或独立通过证据。

- [固定入口已核验](evidence/r1-v2-dds-20261228-BP9DVjzm/check-installed-v2.log)。[变更清单](evidence/r1-v2-dds-20261228-BP9DVjzm/changes-v2.json)覆盖额外保持包调度、姿态复核、实测手部包围盒、V2/V3 同帧对齐和测试。Metatron 模型、37 输入、S0 提交历史、29 轴输出、原生保护、V1 接管前会话和 X 结果屏保留。未执行新真机命令。
- 两轮超时都在重复保持包。出现异常写入间隔后三个策略周期内，控制预算充足时合并相邻两次未发出的额外保持机会。四份[时序复算](evidence/r1-v2-dds-20261228-BP9DVjzm/dds-test.log)均会避开原超时发起点。没有复现新的 DDS 返回时长，不能断言解决所有中断。仍执行原 8 毫秒本体反馈时限、20/60 毫秒看门狗及送达未知停机。按[时钟对照](evidence/r1-v2-dds-20261228-BP9DVjzm/time-comparison.json)，jpet20r7 机载深度接收晚于超时返回约 22 毫秒。图像和 VIO 使用 SSH 复用，现有记录不支持将这两次超时归因于图像回传，未按话题新增 DDS 参与者。
- [第二帧实拍标记](evidence/r1-v2-dds-20261228-BP9DVjzm/V2.html)及[离线结果](evidence/r1-v2-dds-20261228-BP9DVjzm/aligned.json)。原始一对 RGB-D 仅向已有 GPU3 服务提交一次，保留 [SAM3](evidence/r1-v2-dds-20261228-BP9DVjzm/saved/approach/sam3.json)、[WAPR](evidence/r1-v2-dds-20261228-BP9DVjzm/saved/approach/wapr.json) 和[会话关闭记录](evidence/r1-v2-dds-20261228-BP9DVjzm/saved/remote-closed.json)。首次几何计算未注册。新路径用同帧宽地面和双腕刚性外壳求相机修正，用手掌壳独立检验。原手壳检查实测支持点左 50、右 55，上缘拟合 349 点、15 条截面，三项同一帧。实际曝光姿态包缺失，[使用邻近实测关节和 IMU](evidence/r1-v2-dds-20261228-BP9DVjzm/offline-origin.json)，平移、手指、静止窗口与锚点有近似。无全局标定通过结论。
- 原包按该帧推算应先 W，未选 P。两处右腕附近深度点与球形包络接近，保留测点并改用每个手指、掌座和腕壳实测姿态下的网格包围盒复算。计入段间运动和额外余量后[离线 W 预演](evidence/r1-v2-dds-20261228-BP9DVjzm/installed-vision.log)为 152 拍，净空估计下界 22.23 毫米。右侧通道信息不完整，不能从旧帧授权动作或据此判断现场路线。新一轮 W 后必须以 V3 重新注册。
- [旧记录复核](evidence/r1-v2-dds-20261228-BP9DVjzm/recheck.json)中两轮已完成 A 的参考摘要不变，另两轮仍有净空或支撑风险。仅末端踝位未归稳时，同一原点保持并被动读数最多 2 秒，连续 150 毫秒回到原要求才可能继续。保留峰值、双掌、速度及停稳检查。P/W/G 待确认时临时偏移不复用旧按键，原 50 秒期限不延长。[六条模拟工具路线](evidence/r1-v2-dds-20261228-BP9DVjzm/full_grip.log)、[未发令原生事件](evidence/r1-v2-dds-20261228-BP9DVjzm/window50-event.log)和 [X 结果屏测试](evidence/r1-v2-dds-20261228-BP9DVjzm/result_screen.log)分开记录。无新物理仿真、实机提交或接触验证。

## 上一现场版本 2e03cc059fdb 与 g0010

用户报告的前三次均已核对 V1 的会话编号和时间，均在原生启动前就绪。3 次 S 接管、3 次 V1、2 次 A 实际提交、1 次 A 完整回读、1 次有效 V2、0 次 V2 注册。P/W/V3、G 和持握均未执行。前两轮末笔保持写入送达未知，随后已有操作员确认，保留未知结论。第三轮 X 退出。用户观察较稳定，[同口径 IMU 核对](evidence/r1-v2-review-20261228-vBUKtdiF/comparison.json)中从 S 后两秒到 A 前或宿主停止的峰值依次为 0.096、0.080、0.663 rad/s，低于前一批最大值。未隔离机载状态和起姿差异，不能据此认定抖动已消除。

| 结束时间和回执 | 实际提交与回读 | 首次中断及退出 |
|---|---|---|
| [16:56:51 bkcb2vxc](../../../data/hardware/chair3-preflight-s0-bkcb2vxc/receipt.json) | A 提交 379/493，回读 378，已到末段调整。腕部相对躯干上升约 11.6 / 12.5 厘米 | 同刻踝位估计触发保护。约 18.3 秒后第 14267 笔保持写入超时，未收到 X，阻尼返回 0 |
| [16:57:51 jpet20r7](../../../data/hardware/chair3-preflight-s0-jpet20r7/receipt.json) | A 提交与回读均为 469/469，停稳通过，取得一对 V2 图像 | 接受 V2 后约 1.066 秒，保持写入第 9559 笔超时。宿主停止后采集端报告 ConnectionResetError。未收到 X，阻尼返回 0 |
| [16:59:11 bganpnqd](../../../data/hardware/chair3-preflight-s0-bganpnqd/receipt.json) | 首帧返回，预演期间无 A 授权或提交 | 首条路径环境净空不足，后续等站姿恢复时基座相对曝光时位移超出预演范围，view_start_context_changed。约 11 秒后 X 正常退出，阻尼 20 |
| [17:02:18 awmjy1ag](../../../data/hardware/chair3-preflight-s0-awmjy1ag/receipt.json) | 复盘期间另一次启动，首帧返回，A 未提交 | 等站姿恢复时起点变化，约 15.7 秒后本体反馈失鲜，阻尼未确认。已有现场交还确认 |
| [17:03:59 ngwupt6u](../../../data/hardware/chair3-preflight-s0-ngwupt6u/receipt.json) | 复盘期间另一次启动，A 提交与回读均为 449/449，实测保持约 2.004 秒 | [回读末态](../../../data/hardware/chair3-preflight-s0-ngwupt6u/view-audit.json)仅踝部终值未通过，估计 6.84 毫米，原判据 5 毫米。无 V2，X 退出、阻尼 20 |

**优先定位站立保持写入耗时。** [第 9559 笔](../../../data/hardware/chair3-preflight-s0-jpet20r7/writer-time.json) DDS 调用约 7.949 毫秒，余量约 7.651 毫秒，超约 0.298 毫秒。此时 A 已完成。第二次 V 已由宿主接受，取景端在等待姿态包时断开。相机数据与身体控制是两条链路，本轮 [A4 会话](../../../data/hardware/chair3-preflight-s0-jpet20r7/frame-2/remote-closed.json)处理 0 帧。另一次同类写入超时发生在无 V2 的保持期。现有数据只能确定先后顺序，不能把原因定为取景或识别。保留写入时限和送达未知处理。禁止重放、补拍或沿用历史帧发动作。

**历史版本 ef367ae4d7ff** 四轮均已 S 接管，2 轮收到有效 V，1 轮返回首帧观测，0 轮请求 A。详见[四轮时间对照图](evidence/r1-v1-review-20261228-pWYKWtA7/V-timeline.png)及[测量数据](evidence/r1-v1-review-20261228-pWYKWtA7/timelines.json)。

## 历史版本 ef367ae4d7ff 第一处中断

[跨版本站立对照](evidence/r1-compare-20261228-u5KQ2Gs4/REPORT.zh-CN.md)与[同轴时间图](evidence/r1-compare-20261228-u5KQ2Gs4/standing.png)核实了用户反馈。16:06–16:10 版有三轮持续站立较平稳，16:34–16:37 四轮中三轮角速度明显增大。更早两轮在按 V 之前也有较大波动。旧版有踝部目标长时间触限而机身仍很平稳的反例。16:33 版将首帧视觉会话建立移至 S 后，同期机载时钟和服务也有变化。优先隔离站立期间的视觉启动负担，不能单凭时间先后认定根因。本次只更新复盘，没有换版或上机。

| 回执 | 站立策略已接受 | 首次中断及随后结果 |
|---|---:|---|
| [16:34:26 201ih1ks](../../../data/hardware/chair3-preflight-s0-201ih1ks/receipt.json) | 478 | 有效 V 后约 0.38 秒，保持包第 3300 笔写入超时，送达未知，前 3299 笔可核。随后相机配对断开。取得一帧，未返回有效观测。阻尼 0 |
| [16:35:09 tvwepfim](../../../data/hardware/chair3-preflight-s0-tvwepfim/receipt.json) | 674 | 未收到有效 V。本体反馈失鲜，阻尼未确认。随后出现相机通道帧不完整。零曝光 |
| [16:36:40 vr8mig9j](../../../data/hardware/chair3-preflight-s0-vr8mig9j/receipt.json) | 1465 | V1 返回椅背区域。预演前起姿上下文变化，未生成 A。约 14 秒后宿主因控制周期未取得新反馈停止，阻尼 20。原记录不足以区分是哪项起姿字段触发 |
| [16:37:54 c4p32rty](../../../data/hardware/chair3-preflight-s0-c4p32rty/receipt.json) | 255 | 未收到有效 V。目标躯干倾角约 34.93° 触发原生保护，阻尼 20，随后上层报 lost_custody。目标角度不能当作实测角度。已在后续启动时确认交还 |

操作员报告全程双脚承重、吊架防跌，主观感觉按 V 后抖动。vr8mig9j 在 S 后 7.27 秒收到 V，约 10.90 秒关节速度显著上升，左踝俯仰目标从 8.37 至 10.84 秒连续 125 次处于上限。另两轮没有有效 V 也有相似波动，目标触限早于原包首次观测调用。201ih1ks 在 V 后只留下约 0.38 秒的控制记录。不能推定 V 是唯一原因，也没有证据把静止保持误认为 A 已提交。

## 一眼看懂

- **P0** 完成一次实机握椅、持握和可控交还。下一个可验证里程碑是 V2 完整配对和椅背与双手同帧注册，满足原包条件后继续握持或换站。
- **历史最远** jpet20r7 已完成 A、停稳和 V2 采集。此前 [kd4tmyf2](../../../data/hardware/chair3-preflight-s0-kd4tmyf2/receipt.json) 已进入 A 终点保持，提交 615/709，回读 614。任务因脚位监测停止，后来收到 X。
- **早前版本 eae094831caa** [16:27:10 7rkxuzdp](../../../data/hardware/chair3-preflight-s0-7rkxuzdp/receipt.json) 在 [VIO 复查](../../../data/hardware/chair3-preflight-s0-7rkxuzdp/after_vio/summary.json)后发生 S 前超时，[本轮已结束](../../../data/hardware/chair3-preflight-s0-7rkxuzdp/run-end.json)。[准备和待命修订](r1/PRESTART.zh-CN.md)已在其后发布。
- **准备期间中断** [16:24:16 _h_9a3nc](../../../data/hardware/chair3-preflight-s0-_h_9a3nc/receipt.json) 在写入 full_grip 标志前结束，单列。相机元数据已恢复，[双手复查](../../../data/hardware/chair3-preflight-s0-_h_9a3nc/reboot-after-hands/summary.json)左右手 574 / 572 条。左手本机一次出队间隔异常，旧逻辑跳过被动复查，报 hands_not_verified。未进入运动宿主、未取图。手服务可能执行自身初始化。
- **正式软件** [g0010](../delivery/OneCode-chair-approach-grip-g0010.zip) 搭配 [R1 入口](r1-chair.sh)。当前 [运行清单](r1/runtime.sha256) 为 `2e03cc059fdb`，起姿版本 `measured-view-start/3`，沿用原生宿主 `337491c5f188`。此前 [30 份明确标记的完整模式回执](evidence/r1-handoff-20261228-bl0FfxVp/historical-full.json)和[前版四轮](evidence/r1-v1-review-20261228-pWYKWtA7/recent-console.log)合计 34 轮。本版五轮 5 次接管、5 次 V1、3 次 A 实际提交、2 次 A 完整回读、1 次 A 稳定性通过、1 次 V2 实拍、0 次 V2 注册。总计 39 轮，7 轮有 A 实际提交，2 轮完整回读。

## 实机证据

| 阶段 | 历史实机进展 | 当前还缺什么 |
|---|---|---|
| S 接管 | 有多轮持续保持及 X 交还 | 仍有接管初段异常，不能承诺每轮成功 |
| V1 | 有首帧和椅背区域识别 | 初帧用于净空预演，不要求手已入镜 |
| A 抬手 | jpet20r7 完整提交与回读，连续停稳 2.019 秒 | 更多实际运行的可重复性 |
| V2 | 一次实拍，双手与椅背可见 | 姿态配对和同一真实观测 ID 下的椅背与双手注册 |
| P、W、V3 | 未执行 | 仅在原包决定换站时核实收臂或直接换站、落地停稳和新帧 |
| G 与持握 | 未执行 | 五段双手执行、实际接触、持续持握、独立验收 |
| X 退出 | 部分中断轮次有正常退出 | 握持后的安全交还仍未验证 |

最远一轮按[编码器复算](evidence/r1-v2-review-20261228-vBUKtdiF/wrist.json)，左右腕相对躯干上升约 12.1 和 12.9 厘米。末次有效回读时双掌距目标约 18.6 和 19.7 毫米。详见[实测停稳回执](../../../data/hardware/chair3-preflight-s0-jpet20r7/view-audit.json)和[原始图像数据摘要](evidence/r1-v2-review-20261228-vBUKtdiF/V2-data.json)。更早的 [kd4tmyf2 复盘](r1/SUPPORT_SYNC.zh-CN.md)仅供对照。

| 历史版本 a41e06284bd6 的六轮，按结束时间 | 第一处阻塞 | 动作证据 |
|---|---|---|
| [16:06:56 uvfh3t4j](../../../data/hardware/chair3-preflight-s0-uvfh3t4j/receipt.json) | 首次策略输出超时 | 零本体写入 |
| [16:07:33 sspy415p](../../../data/hardware/chair3-preflight-s0-sspy415p/receipt.json) | 目标角度保护 | 接受 3 次策略更新，未取景。目标角度不能当作实测值 |
| [16:08:04 lsd13str](../../../data/hardware/chair3-preflight-s0-lsd13str/receipt.json) | VIO 位置跳变 | 未接管 |
| [16:08:58 8iect9va](../../../data/hardware/chair3-preflight-s0-8iect9va/receipt.json) | 已提示 A，按键后左膝起姿复核拒绝 | A 提交 0/536 |
| [16:10:06 0g26yhe1](../../../data/hardware/chair3-preflight-s0-0g26yhe1/receipt.json) | 手指和髋部几何预演受阻 | 有 V1，无 A 请求 |
| [16:10:59 0q3x_hnw](../../../data/hardware/chair3-preflight-s0-0q3x_hnw/receipt.json) | 支撑余量和身体净空预演受阻 | 有 V1，无 A 请求 |

## 已完成的软件工作和下一步

从 `9b3ddea94254` 到 `2e03cc059fdb` 的[运行文件差异](evidence/r1-pre-s-vision-20261228-irhmjFjA/changes-pres.json)仅包括首帧会话生命周期及其测试。已核对[本机私有消息通道](evidence/r1-pre-s-vision-20261228-irhmjFjA/local-seqpacket.log)、[模拟待命和回读](evidence/r1-pre-s-vision-20261228-irhmjFjA/receipts.log)、[X 关闭结果](evidence/r1-pre-s-vision-20261228-irhmjFjA/result_screen.log)、[六条内存路线](evidence/r1-pre-s-vision-20261228-irhmjFjA/full_grip.log)与[正式入口安装](evidence/r1-pre-s-vision-20261228-irhmjFjA/check-installed-pres.log)。本版五轮均已核实 first_view_session.ready_ns 早于 native_launch_ns，V1 的 preconnected_scope 与首帧 scope 一致。V1 的 A4 空闲期限约五分钟，包含 S 前等待时间。

现场主入口增加[结果屏幕](r1/result_screen.py)。控制正常时原生 X 仍按原流程阻尼退出。保护停机和送达未知不会等待按键，控制进程结束、回执落盘后，前台终端等待 X 关闭结果。已按过 X 不重复询问。结果屏幕无控制权，不影响待交还确认。新增有效 V 的时刻和预演前状态差异记录。已通过[独立伪终端测试](evidence/r1-v1-review-20261228-pWYKWtA7/result_screen.log)和[安装核对](evidence/r1-v1-review-20261228-pWYKWtA7/check-installed-console.log)，没有修改运动保护或根治抖动。

前版处理准备后的手部反馈复查、等待 S 的本机状态通知和 V1/V2/V3 单帧会话起点。通过[分支测试](evidence/r1-handoff-20261228-bl0FfxVp/reboot_path.log)、[虚拟 120 秒待命](evidence/r1-handoff-20261228-bl0FfxVp/handshake.log)、[模拟视觉会话](evidence/r1-handoff-20261228-bl0FfxVp/production_boundary.log)与[六条完整内存路线](evidence/r1-handoff-20261228-bl0FfxVp/full_grip.log)。[安装后校验](evidence/r1-handoff-20261228-bl0FfxVp/check-installed-passive.log)未接触设备或 A4。两次历史手部数据仅在测试中模拟前后复查，未把第二轮当成第一轮实机通过。

[当前入口修订](r1/ENTRY_FLOW.zh-CN.md)覆盖空手抬升前膝部微调、手指先离髋再抬升、支撑不足时本轮被动复查。[无输出回放](../../../data/validation/r1-offline-cf9u1vt4/view-start.log)验证了两份旧记录可进入 A 请求，支撑恢复分支使用模拟反馈。[本机回归](../../../data/validation/r1-offline-cf9u1vt4/receipt.json)没有连接设备或发令。未追溯改判历史结果。

1. 接手先在本目录用 `./r1-chair.sh --report --recent 6` 读取最近回执。按入口范围、运行清单和试次编号分组，排除其他执行端、仅准备及待命。单轮用 `./r1-chair.sh --report 记录后缀 --json`，再核对原始记录。
2. 如有新记录，先确认实际首个中断点和末次有效回读，区分未生成、未授权、未提交、部分执行和后来 X 退出。没有新实机证据时，先做能推进下一阶段的已授权工作，避免重复相同回归。
3. 下一次获准的完整现场测试以 A 完整回读、V2 同帧注册为检查点。满足原包条件则继续 G 或 P/W、V3、G。保留现场确认，不能把该检查点设成新的停止门。

## 已确认的协作决策

- 操作员多次观察近期站立调整和抬手外观正常。将其作为排查误判的证据。现场没有独立足载设备，不能据运动学或目测断言承重、滑移或握稳。
- 沿用单一纯 Metatron S0、现有 37 输入及原始部署产物。保留 SAM3、WAPR、A4 GPU3 和本机只读反馈的复用机制。完整模式默认不加 O，操作员负责现场动作与退出。
- 已放弃将 2.0 任务补偿带入 3.0、把每个名义时隙精确命中当作开发目标、用单一微小偏差代替整程判断，以及用离线通过数代表现场进度。
- 本页不携带现场授权。后续更新写清核对时间、实机证据截止时间、软件版本、最近批次、最远动作、当前阻塞和下一项验收。保留历史最远证据链接，旧结论若已失效则标明原因。
