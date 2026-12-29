# D0280 首帧锁定单帧直握 + 固定站位预演放宽

- **真机回执结论（上一轮）**：`4e7hc0dv` 完成 A 740/740 且 V2 三目标注册；固定握持预演仅在 `wrist_position` 18.9 mm、`support_margin`（质心 2.017 mm、捕获点 -0.691 mm）、`body_clearance` 上被挡。`f4548efe` 首个 `view_ready` 预演在 `field_view.view_depth` 报 `different exposure or point transform`（本机环境云已被 `clear_self_from_environment` 过滤，旧代码把过滤后点云与未过滤点云方向核错）。`_t5_u53z` 在 A 提交中 246/439 帧触发原生 `owner_rejected_9` 与 `vio_position_jump_damping_unconfirmed`，属于原生保护，未绕过。
- **首帧锁定**：`raised_frame.first_frame_lock` 在 D0280 第一帧仍执行原三目标注册；椅背从同帧 SAM3 chair 掩码 + 深度用 `rim_width.wide_fit` 恢复（4e7 实测残差 -6.29 mm）。首帧手壳不可见、手部-相机偏差不可得，因此标定保持 `unknown`、`bias=None`，不伪造双手注册或偏差。A 完成后仅当 `view_ready` 且末态停稳才返回 `locked_target=首帧ID`；否则保留程序内置 V2 fallback。
- **单帧预演**：`fixed_grip.preview_single` 用首帧锁定椅背位姿 + 当前实测双臂 FK 生成 `static_chair_with_live_bilateral_fk` 预演；首帧视图保持 stale/unregistered，证据明确写 `source_frame_stale=true`、`calibration=unknown`、`bias_available=false`。`port.py`/`ready_service.py`/`grip_session.py` 允许 A 后直接预演/G，并在 G 证据与摘要中把单帧路径与三帧注册路径分开核验。
- **预演放宽**：`view_depth` 改为验证过滤后点云是当前曝光点云的精确子集并返回该子集；固定站位预演沿用 `view_clearance.relax_field_view`（自身间隙/近阈腕姿态仅记录），并把 -2 mm 以内支撑余量四舍五入作为记录提示，原始负值保留不改写，超出仍阻断；`planning.acceptable` 明确检查 `fixed_stance_advisory`。
- **验证**：完整 25 项离线回归通过（`r1-offline-f9dj1car`，见 `offline-receipt.json`），含 `fixed-contract` 新增 D0280 单帧协议路径（1 次曝光、A 返回 locked_target、直接 G 预演、终态仍 blocked grip_not_verified）与 `fixed-stance` 单帧证明/摘要测试；`--check` D0280/D0281 均通过。真机独立握稳验收仍未知，`task.success` 真机固定 False。

## 16:35 真机回执后的单帧锁定修复（bpembe0h / 9wyvs35k）

- **bpembe0h**：首帧 `fixed_chair` 已由 `rim_width.wide_fit` 成功锁定（宽度残差 -10.54 mm），A 454/454 回读且稳定性全部通过（`view_ready=true`），但程序仍调用了第二次 observe：适配层在 A 后检查了完整 `anchor` 数组相等。五点 `anchor` 的第 3/4 点就是随 A 移动的双手参考，A 后必然改变；该检查错误地阻止了 `locked_target`。已改为只用 `view_ready`（含末态 `pose_ok`）判断并记录 `hand_reference_moved`/`feet_reference_equal` 诊断，不再要求完整 anchor 相等。`bpembe0h` 的 V2 又因 `backrest occlusion`、`unresolved_wrist_alignment` 未完成注册；单帧锁定生效后不再需要 V2。
- **9wyvs35k**：首帧 `fixed_chair` 同样成功，但曝光瞬间 VIO 水平速度 0.165 m/s 让旧 `p.ready` 为 false，首帧预演被 `kinematic_stance_or_frame` 拒绝；成像处理结束时 `settled` 已通过 `pose_ok`。已让首帧返回观测的 `kinematic_ready` 接受已稳定的 hold 样本，预演仍按新鲜 settle 重新复核。
- **验证**：完整 25 项离线回归再次通过（`r1-offline-9idebclt`），清单摘要 `817cfa4b08a6`；真机未在本轮连接，等待现场下一轮确认单帧 `locked_target` 实际路径。

## 16:5x 执行优先策略（现场明确授权）

- 修复 `diiverm_`：`rebind_hold_robot(self.bundle, old_robot, endpoint, stale)` 参数改正，A 649/649 完成后不再在返回 `locked_target` 前 TypeError。
- 修复 `1msv9dlx`：`field_view.join_view` 的 anchor 手位/姿态偏差与连续性检查由阻断改为 `anchor_join_advisory` 记录，继续生成 A 参考。
- 数值检查降为记录：固定站位 A/G 预演经 `record_numeric_advisory` / `field_advisory_override` 记录原始 issues 与全部数值后继续生成计划；A 完成后只要动作回读完整且运动学有限，`view_ready=true` 继续单帧锁定和 G；`grip_session` 单帧证据/摘要接受 ADVISORY 完成；G 派发姿态数值超限记录后继续，原生 `unchanged` 对 G 容差放宽到 50 mm / 0.05 rad 的数值记录范围。
- 原生 `FixedSupport`：Raise 期间 `planted_ankle_shift`/时间配对等原停止条件改为 `advisory_stops`、`advisory_reason` 记录并继续发回读；Spread 保持原严格保护；硬件 effort/关节/倾角硬限制、手部独占、独立验收仍保留，`task.success` 仍固定 False。无配对 foot frame 时 `metrics` 记录 `support_missing_rows` 不再异常中断。
- 完整 25 项离线回归通过（`r1-offline-jeb2com1`），清单摘要 `57780bacb1e7`，`r1-owner` 摘要 `5d7a7f9967a2`。真机尚无本轮新验证。

## 17:0x 严格执行优先：去掉剩余 A/G 数值中断点

- `rim_width.wide_fit`：宽度/边缘/下带/crown/backrest 一致性检查不再抛异常；88hneer_ 首帧归档复算得到位姿 `[0.670,0.064,0.433]`，保留 `width_advisory.rim_edges_disagree`，首帧可产生 `locked_target`。
- `settle_readbacks(..., advisory=[])`：60 ms 截止、dwell 顺序/连续性/`pose_ok` 全部记录为 `raise_post_dwell` 后返回已有 motion rows，不再在 A 完整回读后抛 `dwell_not_quiet_or_late`；`metrics`/`observe_terminal` 异常同样记录并继续；A/G 起姿数值复核异常、`capture` 曝光窗口小幅运动都记录后继续。
- `field_view.preview_view` 手形与静态指姿检查改为 `hand_shape_advisory`/`digit_change_advisory`；A 参考 anchor join 偏差继续记录不阻断。
- 离线 25 项回归通过（`r1-offline-_p38b40a`），清单摘要 `c4115c2d03d9`；真机待复测。

## 17:4x 启动张手阶段不再拦截 S

- 最新四轮均停在 S 前：`36ys8z2p`/`n9gtvb2i` 为 `opening_following_stalled`（手部编码器停在 0.198，目标降到 0.150 后 lag>0.045 触发 600ms 超时）；`sdle38n0`/`vh13myfs` 为 `body_moved_during_hand_open`（HandoffGate 数值 still 阈值中断）。
- `Opening` 增加 `incomplete/stalled/body_motion_advisories`：张手跟随卡住记录后置 incomplete 并结束张手循环；`ready_for_S` 在 incomplete 且手指反馈有限/范围合法时继续允许 S（保留未验证真实状态，不伪造 verified）；`station.cpp` 中张手循环的身体静止数值检查改为计数记录，probe `inspect` 不再因身体小幅数值运动清空连续采样（仍要求 `s.good` 新鲜反馈）。
- 完整 25 项离线回归通过（`r1-offline-t25vdw05`）；`r1-owner` 重建摘要 `1b07c8fd3739`。手部物理未跟随复位的问题仍需现场观察（回执会记录 opening.incomplete/end/target）。

## 18:0x A4 任意空闲 GPU 选择

- 现状：`a4_gpu3.read`/resident worker 已支持 3→6→7→4→5→0→1→2 任意空闲 RTX 6000D；但常驻视觉进程原先固定在 GPU3，GPU3 被其他计算进程占用时 preflight 只看到 GPU3 `available=false`。
- 修复：`resident_vision._status_or_rebind` 在常驻视觉空闲且当前 GPU 不可用时，查询空闲 GPU，停止旧常驻并在空闲 GPU 重新加载；活动 lease 或仍无空闲 GPU 时不抢不重启。已实测：GPU3 有 8 个外部计算进程时自动切到 GPU6（pid 788048, sam3/wapr 就绪，available=true，切换含加载约37秒）。
- 25 项离线回归 `r1-offline-zyb6e4k3` 通过，清单摘要 `51685650910c`。VIO jump：最近25轮2次（8%），进入A的约10轮中1次（含更早_t5为2次）；mc2b3r VIO源间隔40ms高于常规12-25ms，更像VIO流抖动。

## 18:2x 单帧 G 被原生 epoch=2 误拒

- 真机 `4hz1rids/mqeplhvm/21whaefw` 均已成功完成首帧锁定、A、单帧握椅预演，G 派发被原生 `owner_rejected_3` 拒绝；`rejection_delta` 全 0。根因：`entry_session.hpp` 的 G 接受条件仍要求 `shot/epoch==2`（双帧），单帧模式 A 后 `epoch==1`。
- 修复：`op==Grip && raised && (walked ? epoch==3 : (epoch==2||epoch==1))`；重建 `r1-owner` `671c1ea21dea`，25 项离线回归 `r1-offline-057g9rfm` 通过，清单 `447cd41f674a`。
