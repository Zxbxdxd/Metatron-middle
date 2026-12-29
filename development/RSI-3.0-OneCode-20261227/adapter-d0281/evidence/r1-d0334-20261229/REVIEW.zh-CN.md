# D0334 单帧原地抓椅 Agent 候选部署

- 包：`delivery/RSI3-D0334-StandingGrip-Agent-Candidate.zip`，SHA-256 `79a489d8732ec393fd92f6ad567497a6181e993c0970b2868fc1423092cf806b`。
- 程序 `711a02fab3e2da58ed3a7f48c28137acecb3cac68c1f3206ef226bb1e12d9d1e`，工具契约 `a8854feae3e69ddf8269b8f53dd2dce1e5b08b12007d93cb49748aab11b5aa8b`，closed run `r3-d0334-13316`。
- 适配层：`r1/profile.json` 增加 `fixed_stance_d0334`（agent candidate 证据绑定）；`r1/binding.py` 支持无 manifest 的 agent candidate 包并校验 candidate-seal、receipt/result、recorded-grip、report；`r1/fixed_grip.py` AST 解析支持 `for end in [...]` 三候选 view profile 与 `[0.046,0.065,0.083,0.028]` 多档左外让；`r1/raised_frame.py` 首帧暴露 `static_target_available`（D0334 程序要求）。
- 程序流程：stage `__initial_rgb` observe capture（`captures=1`）→ `robo.observe()` 检查 free/static_target_available/fresh → 三候选 view_ready A → 首帧 `locked_target` 单帧固定握椅预演（依次尝试外让 0.046/0.065/0.083/0.028）→ G。无 target 时保留程序内置第二次 V fallback（其 `registered` 字典检查在真机布尔视图下不适用，正常首帧锁定路径不进入该分支）。
- 验证：`./r1-chair.sh --check --package ...D0334...` 通过；25 项离线回归 `r1-offline-holr4fa5` 通过（`fixed_contract`/`fixed_stance` 均覆盖 D0334）；D0280/D0281 既有测试保持通过。真机独立握稳验收仍未知，`task.success` 固定 False。
