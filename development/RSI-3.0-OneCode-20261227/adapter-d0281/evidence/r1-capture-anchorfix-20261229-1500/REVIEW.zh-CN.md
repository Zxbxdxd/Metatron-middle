# 15:00 D0281 适配分支同步 capture anchor 修复

主入口 5f1a 在 `xczdnlgn` 首帧后因 `settled["anchor"]` 与曝光 sample `s["anchor"]` 比较抛 `KeyError`；D0281 分支 `adapter-d0281` 复制自同一版本，存在相同代码。本轮仅修改 `adapter-d0281/r1/ready_service.py`：删除该 anchor 比较，保留 `pose_ok(settled)`、根漂移 `<=MAX_COMMON_M` 与 `s["anchor"]=settled["anchor"]`；同时更新 `runtime.sha256`（清单摘要 `00bb0e521a9e`）。

- 验证：`python -m py_compile` 通过；`./r1-chair.sh --check --package delivery/RSI3-StandingGrip-r3-d0281-13316.zip` 通过（`robot_contacted=false`）；完整 D0281 离线回归 25/25 通过（`r1-offline-agx1xhvo`，含 `fixed-contract`、`fixed-stance`）。无真机连接。
- 与主入口 `sujp0xc3`/`z6xiyeo_` 的 VIO 停更问题：D0281 分支使用同一 `runtime3/runtime.sha256`（`ab3c0db73777`）、同一反馈/VIO/原生守护链路；该问题不是 capture anchor 或 A 预演逻辑，D0281 测试同样受 VIO 持续发布影响。本轮未放宽或绕过原生 `no_fresh_feedback_for_control_cycle` / `vio_age_over_limit_damping_unconfirmed` 保护。
- 下一轮：确认 VIO 连续有新帧后，用 `adapter-d0281/r1-chair.sh --package ... --feet --full-grip --login --hands-clear` 测试原地流程 `S → V → A → V → G`。
