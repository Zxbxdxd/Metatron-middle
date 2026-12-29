# 3.0 吊架站姿接管交付记录

2026-12-27，台北时间。对应[站立接管分析](../STANDING_TAKEOVER_REVIEW.zh-CN.md)第 8、9 节。代码已编译，**实机连续站姿接管尚未验收**。本次范围限于吊架承重下 S0 接管、保持和退出。没有接入握椅。

## 对照版本

- [2.0 实验 03](../../../../data/parallel/onecode20-chair-adapt-20261223/live20-coldseed-20261225-r2/runs/live-03-je_czjqx/owner.json) 和 [实验 04](../../../../data/parallel/onecode20-chair-adapt-20261223/live20-coldseed-20261225-r2/runs/live-04-lp_yzg40/owner.json) 分别接受 794、1,314 拍，最终均发生中断。[实验 37](../../../../data/parallel/onecode20-chair-adapt-20261223/live20-coldseed-20261225-r2/runs/live-chair20-live-37-tjynykpt/owner.json) 和 [实验 38](../../../../data/parallel/onecode20-chair-adapt-20261223/live20-coldseed-20261225-r2/runs/live-chair20-live-38-mjnxo5lb/owner.json) 分别接受 2,624、2,694 拍，记录为操作员退出。四次绑定的 owner 二进制摘要均为 `3bb6573e3ab9…`。37、38 的整体源码清单与 03、04 不同。以上均属 2.0 的记录。
- 本次将 [R2 原头文件](../../../../data/parallel/onecode20-chair-adapt-20261223/live20-coldseed-20261225-r2/site/submission_review.hpp) 原样复制至 [3.0 宿主](host/submission_review.hpp)，摘要均为 `a7ae3e60debeba50a1c536079e44503df4b9b966b0674367efbb921791a73721`。构建和启动都核对该摘要。
- [3.0 新版清单](SOURCE.sha256) 的 SHA-256 为 `ae9f07e5eb39c0044059d7ac93f77d619a23cc4b611ec717b1c24673053b786d`。已保存[复用前清单及宿主](evidence/pre-r2-clock/SOURCE.sha256)和 [16:54 实际中断的版本](evidence/rig-f8by_m8s/SOURCE.sha256)。此前回执均保留。

## 行为与边界

| 环节 | 3.0 写端的行为 | 核对位置 |
|---|---|---|
| 计时 | 按 R2 的实际返回时刻加 2.5 ms 得到下一笔最早时刻，等待新序号、新 tick，不积压补发。固定网格保留作诊断。实际频率可能低于名义频率 | [时钟](host/r2_clock.hpp)、[反馈检查](host/contract.hpp) |
| 提交 | R2 同一前次返回时标的写前、写后复核。第一笔与相邻写入期限 20 ms，完整策略心跳 60 ms。保留 3.0 本体断流、逐笔反馈年龄、首拍、原始策略输入、姿态、力矩、控制权与双手、VIO 时限 | [写端](host/owner.cpp)、[接收](host/sensors.hpp) |
| 等待策略 | 首批完整返回之前没有可保持的已确认端点。之后只允许写入上个已完成 S0 批次的原生末值。复核每轴目标及增益，额外保持单列，不能延长策略心跳 | [保持与计时](host/owner.cpp) |
| 过期处理 | 预计算只在原输入时间有效且能容纳原生延迟时才可消费。仅丢弃未进入原生命令、零子步的预计算，双方核对已完成计数。部分写入、未知或原生保护触发后保留现场记录，停止推进 | [策略](host/policy.py)、[进程协议](host/real.py) |
| 控制权 | 唯一的 3.0 S0 通过 37 张量核对，使用 29 轴原生目标及增益。8 次实际返回才提交完整历史。没有导入旧任务、手臂覆盖、额外增益、执行期 IK 或其他补偿 | [原生提交](host/grip_lane.py)、[写端审计](host/returns.py) |
| 退出 | H 锁定保持，X 取消或阻尼退出。正常退出核对写入和 20 次阻尼返回。结果不清楚时保留锁。已知时序中断只有在写入、原生历史及阻尼记录一致时才提供现场手动归档选项，归档不改变失败状态 | [前台入口](START.zh-CN.md) |

## 已取得的实机证据

1. [16:54 中断与人工对账](../../../../data/hardware/chair3-preflight-f8by_m8s/operator-reconciliation.json)记录本体 2 笔、完整拍 0、阻尼 20 笔。两笔都是未改变关节角目标的原生延迟段。已有操作员授权和交还确认，锁已归档，未补发。
2. [17:05 同期计时](../../../../data/hardware/chair3-preflight-chlk3cyu/owner.json)记录约 6 秒内固定网格 2,298/2,400，按反馈安排检查 2,221/2,221，约 369.9 Hz。两者分母不同。该轮在 R2 集成前，仅验证接收时序。
3. [17:17 交接记录](../../../../data/hardware/chair3-preflight-ju1erkoe/operator-handoff-once/handoff.json)记录一次 ReleaseMode，成功返回。前窗 5 秒本体 4,960 条命令，后窗本体、手臂、两手均为 0，模式为空闲。该记录只覆盖当时的观察窗。
4. [17:18 R2 只读启动](../../../../data/hardware/chair3-preflight-xt6k2y9l/receipt.json)对应源码清单 `a7214d5955df…`。[接收记录](../../../../data/hardware/chair3-preflight-xt6k2y9l/ingress.csv)中有 7,212 条本体记录，配对到 628 个不同的右手时间戳，左手与 VIO 均为 0。同步阶段出现 `vio_closed`，固定时隙和推理计数都为 0。未重启依赖、未创建运动写端、未发动作。随后补充了接收计数和 VIO 退出原因，最终编译版尚未在 G1 上运行。

## 下一次现场验收

按[现场启动说明](START.zh-CN.md)使用同一终端入口。保留同一轮的 `receipt.json`、`owner.json`、`return-audit.json`、`forecast.csv` 和 `forecast-drops.json`。先确认 `first_changed_ns` 与首次 8 笔返回，再核对完整策略拍持续增长、实际写入间隔分布、关节实测、躯干倾角和保持包数量。退出时核对 X 事件、阻尼、原生历史、最后部分拍和现场交还。没有现场观察或写端证据时，不能判定站立成功。
