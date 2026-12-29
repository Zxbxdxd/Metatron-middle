# RSI 3.0 D0280 单帧锁定握椅 · 真机适配部署（adapter-d0281）

本目录是 `development/RSI-3.0-OneCode-20261227/adapter` 的 D0280 单帧部署分支，配套 OneCode 完整交付位于
[deliveries/d0280-standing-grip-r3-13316](../../../deliveries/d0280-standing-grip-r3-13316/)。

- 包身份：`RSI3-StandingGrip-r3-d0280-13316.zip`
  SHA-256 `27feab7118ccf16a51152abafd309ba0b65db3865d016e2e33db0022a14c69dc`
  程序 `c39108cc907bf9ca0ce42720ab7b76ddeb2b9eb75625d099fbfdf87bac297471`
  工具契约 `1383fbb76ed41bd9ea57c7e92f1d01d4b0705109b71769243cdf210890721f12`
- 本目录适配层运行清单：`r1/runtime.sha256` 摘要 `9c1bf19795f896c3f7d885b8b8e9de5dc8c7b754baf315b3cd5e604f211e28dd`
  （当前 `r1-owner` 重建摘要 `671c1ea21dea1d67728677fe73ca89afe5f4dac77a8edb80c77e3c54d6c9f640`）。
- 离线证据：[evidence/r1-d0280-single-20261229/REVIEW.zh-CN.md](evidence/r1-d0280-single-20261229/REVIEW.zh-CN.md)
  与 `offline-receipt.json`（25 项本机回归，`r1-offline-057g9rfm`，无真机连接）。
  历史真机独立握稳验收仍未知，`task.success` 在真机固定为 `False`，适配层不伪造成功。

## 本分支相对主线的行为

1. **D0280 首帧锁定（单帧直接握）**
   - 第一帧仍执行普通三目标注册；若双手壳未入镜，先从同一帧 `chair` SAM3 掩码和深度用
     `rim_width.wide_fit` 取椅背位姿（宽度/边缘/crown/一致性检查只记录 `width_advisory`，不再丢弃
     可计算位姿）。手-相机偏差不可得时如实保持 `calibration=unknown`、`bias=None`。
   - A 完整执行后（以动作回读完成为准，末态数值检查超限只记录），`move_bimanual` 返回
     `locked_target=首帧ID`。下一次 `preview_bimanual(observation_id=locked_target, raise_outward_m=0.046)`
     使用首帧锁定椅背 + 当前实测双臂 FK（`static_chair_with_live_bilateral_fk`），不再取第二帧。
   - 若首帧确实没有可锁定的椅背候选，不发出伪造的 `locked_target`，D0280 程序按其中内置 fallback
     显式取第二帧后再做固定站位握椅。回执 `views[0].fixed_chair_locked`、`grip_preview.single_frame`
     和 `route=fixed_stance` 可区分两条路径。
   - 原生 `entry_session.hpp` 已允许单帧（取景次数 `epoch==1`）在 A 后接收 G，修复了双帧假设导致的
     `owner_rejected_3`。

2. **执行优先的数值提示策略（现场明确授权）**
   - A/G 预演与派发的数值 issues 写入 `field_advisory`、`field_advisories` 与
     `action_numeric_advisories`（原始 issues、倾角、支撑余量、腕位、净空等保留不改写），并继续生成
     计划、执行动作。
   - A 完整回读后的 `settle_readbacks` dwell 超时/不静/时间不连续、`metrics` 异常、起姿数值复核、曝光窗
     小幅运动、手形/静态指姿检查均只记录，不再抛异常丢失已完成动作。
   - 原生 `FixedSupport` 在 Raise 期间的数值停止条件改为 `advisory_stops`/`advisory_reason` 记录并继续
     推进回读；G 键确认使用最新实测样本，数值容差窗为 50 mm / 0.05 rad 的记录范围。Spread 原严格保护、
     硬件 effort/关节硬限制、手部单写独占与独立验收边界仍保留。

3. **启动张手与 A4 多 GPU**
   - `Opening` 张手未跟随（`opening_following_stalled`）或张手期间身体小幅运动
     （`body_moved_during_hand_open`）改为 `opening.incomplete/stalled/body_motion_advisories` 记录；
     `ready_for_S` 允许在 `incomplete` 且反馈有限/合法时按 S 使用实测指形，不伪造 `verified=true`。
   - A4 常驻视觉默认可驻留在任意空闲 RTX 6000D（`a4_gpu3.py` 优先 3 后按 6/7/4/5/0/1/2）；当原常驻
     进程所在 GPU 被占用且空闲时，`runtime3/resident_vision.py` 自动换到空闲 GPU 重新加载。活动 lease
     或没有空闲 GPU 时不抢占不重启。


## D0334 Agent 候选（同分支支持）

同一 `adapter-d0281` 也绑定了最新 Agent 生成的单帧原地抓椅候选
`deliveries/d0334-standing-grip-agent-candidate/RSI3-D0334-StandingGrip-Agent-Candidate.zip`
（SHA-256 `79a489d8…`，程序 `711a02fa…`，工具契约 `a8854fea…`，run `r3-d0334-13316`）。
`profile.json` 的 `fixed_stance_d0334` 校验 candidate-seal、receipt/result、recorded-grip 与 report；
程序的三候选 view profile 与 0.046/0.065/0.083/0.028 多档左外让由 AST 解析绑定；首帧暴露
`static_target_available`。测试命令只需把 `--package` 换为 D0334 ZIP；证据见
`evidence/r1-d0334-20261229/`。该候选的程序未设置 outcome，真机仍取决于独立握稳验收，
不会伪装 `task.success`。

## 从克隆复现部署

本仓库不包含现场私有资产（G1 SDK、TensorRT/ONNX 引擎、模型/网格私有库、原始任务闭合包、站点环境、
机器人网络/SSH 配置等；见 [FIELD_DEPLOYMENT.zh-CN.md](../../../FIELD_DEPLOYMENT.zh-CN.md)）。在有现场
依赖材料的工作站上，按以下步骤复现本次 D0280 部署；材料未就位时不能把离线检查结果当作真机通过。

1. **取得代码与私有依赖**
   ```bash
   git clone https://github.com/Zxbxdxd/Metatron-middle.git
   cd Metatron-middle
   sha256sum --quiet --check SHA256SUMS
   ```
   按 [FIELD_DEPLOYMENT.zh-CN.md](../../../FIELD_DEPLOYMENT.zh-CN.md) / [DEPLOYMENT.zh-CN.md](../../../DEPLOYMENT.zh-CN.md)
   准备本机私有资产；`adapter-d0281/r1-chair.sh` 使用仓库根相对路径
   `data/validation/rsi-compact-20261224/env/bin/python`、`data/hardware/put_cup-20261217/metatron/`、
   `data/hardware/ws2-import/runtime/`、`data/unitree/sdk2/`、`data/local-runtime/metatron/...` 与
   `data/validation/compact-grip-20261224/deploy/allowlist/runtime/`。原工作站的 `/home/zxb/RSI_CODE_ws`
   布局与本仓库相对路径一致；其他机器请把这些私有目录放到克隆根下对应位置，或从同站点维护者取得经摘要
   核对的 `r1-field.zip` 与 `LIBRARY` 后按现有部署说明导入（私有目录不进入 Git）。
2. **重建本机原生宿主与二进制**
   ```bash
   bash development/RSI-3.0-OneCode-20261227/adapter-d0281/r1/build-entry.sh \
     "$PWD/development/RSI-3.0-OneCode-20261227/adapter-d0281/r1"
   ```
   其余被 `.gitignore` 排除的本地二进制（`runtime3/{owner,onecode-owner,listen,shutter,feedback-reader}`、
   `g0001_field/bin/*`、`stationary/ready3/bin/*`）可用各自目录的 `build*.sh` 重新构建，或使用现场已
   核对摘要的二进制；`r1/runtime.sha256` 是原现场身份清单，换机器/换工具链后须按站点流程重新核对，不能
   把不同的编译字节写成原清单摘要。
3. **无动作自检与协议离线回归**
   ```bash
   cd development/RSI-3.0-OneCode-20261227/adapter-d0281
   ./r1-chair.sh --check --package \
     "$PWD/../../../deliveries/d0280-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0280-13316.zip"
   ./r1-chair.sh --offline --package \
     "$PWD/../../../deliveries/d0280-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0280-13316.zip"
   ```
   预期 `--check` 返回 0；`--offline` 25 项通过并生成 `data/validation/r1-offline-*/receipt.json`。
   本机本轮证据摘要见 `evidence/r1-d0280-single-20261229/`。
4. **真机测试（现场授权、独立防跌、监护与急停就位后）**
   ```bash
   cd development/RSI-3.0-OneCode-20261227/adapter-d0281
   ./r1-chair.sh --package \
     "$PWD/../../../deliveries/d0280-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0280-13316.zip" \
     --feet --full-grip --login --hands-clear
   ```
   现场按终端提示逐步按键；操作员自行发送 S/V/A/G/H/X，适配层不代按。VIO/手部/相机/数据服务可由适配层
   自检与自动恢复，但不会自动重发已完成动作或代确认交还。完整流程为 S → V1（首帧锁椅）→ A → 单帧固定
   握椅预演 → G（备用时程序内置 V2 fallback）→ 保持 → X。回执查看：
   ```bash
   ./r1-chair.sh --report --recent 3
   ```
   判读重点：`views` 首帧 `fixed_chair_locked`/`fixed_chair.width_advisory`、`locked_target`、
   `grip_preview.single_frame=true` 与 `route=fixed_stance`、`action_numeric_advisories`、
   `fixed_support.advisory_stops`、`grip_execution.motion_complete`。真机尚无独立握稳验收通道，
   `grip_not_verified` 是当前如实状态，不是动作未执行；现场安全与交还仍按 `r1/FULL_GRIP.zh-CN.md`。
