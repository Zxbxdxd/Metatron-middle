# RSI 3.0 · 已通过的仿真 OneCode

2026-12-28 台北时间 13:28 取样。共 3 类任务、6 个不同程序版本、8 份已关闭且通过的开发试次。程序版本按规范化 JSON 的完整 SHA-256 去重。同一程序在不同执行绑定下的结果分别保留。

本目录适合放入 Git 仓库。校验入口为 [verify.py](verify.py)，完整索引见 [index.json](index.json)。每个任务目录均可单独查看 `onecode.json`、`tools.json`、`manifest.json`、分阶段 Python 源码及验证材料。

## 推荐查看的三个版本

三项均使用自然垂臂、掌心向内的 `natural-inward/2` 初态和无足底力反馈的 `kinematic-feedback/1`。Metatron S0 独占身体 29 轴，使用原生关节目标与 PD 增益。Revo2 独立执行手指参考。IK 只参与参考生成和预演。独立物理评分中的接触数据不输入控制程序。

| 任务 | 程序与源码 | 工具契约 | 通过的试次与适用范围 |
| --- | --- | --- | --- |
| 自然站姿走近并双手握椅 | [g0010](programs/g0010-ready-grip/onecode.json) · [源码](programs/g0010-ready-grip/source/01_task.py) | [4 项](programs/g0010-ready-grip/tools.json) | [g0010](programs/g0010-ready-grip/evidence/r3-g0010-13316/result.json) 和 [g8100](programs/g0010-ready-grip/evidence/r3-g8100-13316/result.json) 均为初态 13316。双手接触均为 144/144。到达持握终态，无推行或自动松手 |
| 双手推椅两米、释放、撤手并停车 | [c0020](programs/c0020-chair-push/onecode.json) · [源码](programs/c0020-chair-push/source/01_task.py) | [8 项](programs/c0020-chair-push/tools.json) | [c0020](programs/c0020-chair-push/evidence/r3-c0020-13316/result.json) 初态 13316。轮座推进 2.0577 m，双触 5,144/5,144，释放后停稳 6.24 s，躯干峰值 16.41° |
| 受控桌面右手抓纸杯并提起持稳 | [d0030](programs/d0030-right-lift/onecode.json) · [源码](programs/d0030-right-lift/source/01_task.py) | [7 项](programs/d0030-right-lift/tools.json) | [d0030](programs/d0030-right-lift/evidence/r3-d0030-1810301/result.json) 初态 1810301。杯心最终升高 94.76 mm，保持 2.08 s，[独立阶段审核](programs/d0030-right-lift/evidence/r3-d0030-1810301/review.json)十项均通过。到达持杯终态 |

### 解释提杯结果时请注意

- d0030 是 B 组的 `forehand_030` 派生抓姿加 Harness 进场，抓位相对历史模板下移 3 mm。只验证原地抓取、提起和持稳，不含放盘、入炉或关门。独立阶段结果与整程结果分开保留。
- `paper-dev03` 使用受控桌面，只有已登记的纸杯和盘子。相对原桌面布置，杯子向近侧移了 12 cm。在该场景允许记录遮挡告警，不能推及开放场景或现场。抓取时有约 0.375 s 手部与桌面接触。
- 这份程序的后续三个新初态未取得通过记录，其中一个启动中断，两个在预演或深度检查时受阻。d0030 仅证明该开发初态下的阶段能力。未计入失败版本、未关闭试次、仅预演通过或仅物理结果通过的程序。

## 历史通过版本

| 程序 | 验收证据 | 用途 |
| --- | --- | --- |
| [g0001](historical/g0001-grip/onecode.json) · [工具](historical/g0001-grip/tools.json) | [g0001](historical/g0001-grip/evidence/r3-g0001-13316/result.json) | 早期走近握椅，使用当时的初态与反馈契约 |
| [c0006](historical/c0006-push/onecode.json) · [工具](historical/c0006-push/tools.json) | [c0006](historical/c0006-push/evidence/r3-c0006-13316/result.json) · [c0008](historical/c0006-push/evidence/r3-c0008-13316/result.json) | 两次共用同一任务程序。c0008 单独绑定无足底力输入的仿真宿主。两次轮座分别推进 2.0358 m、2.0414 m |
| [c0012](historical/c0012-push/onecode.json) · [工具](historical/c0012-push/tools.json) | [c0012](historical/c0012-push/evidence/r3-c0012-13316/result.json) | 早期姿态的无足底力反馈推椅。轮座推进 2.0854 m，释放后停稳 7.96 s |

g8100 和 g0010 也共用程序摘要。两对复用程序的试次均保留各自的运行时程序、依赖身份和独立回执，不能当作不同初态。c0012 的原候选文件按该次执行副本和登记的原控制依赖还原，规范化摘要及文件字节摘要均与该次原始绑定完全一致。

## 如何核验

在解压后的本目录运行。只需 Python 3.10 或更新版本的标准库，不连接设备、网络、GPU 或模型，不调用仿真任务。

```bash
python3 -IB verify.py
```

- 首先核对 [SHA256SUMS](SHA256SUMS) 中的文件摘要，再核对程序版本、工具契约、内嵌源码、运行时绑定、原始物理结果与通过条件。若要提交 Git，保留 `.gitattributes`，避免自动换行转换改变已封存文件。
- `programs/` 与 `historical/` 下每个程序的 `onecode.json` 和 `tools.json` 是原受限 Runner 的输入。`source/00_initial.py` 和 `source/01_task.py` 逐字取自 cell，只供审阅。不要把 Python 片段当作独立脚本运行。
- `evidence/<试次>/bound-program.json` 为原运行器实际使用的文档。椅子程序会重绑定控制依赖，校验器只接受这一处差异。`run.json` 是运行报告和绑定的字段摘录，含原件摘要。`closed.json` 是原始回执清单，`result.json` 是未改动的原环境结果。其余专用复核只在有原件时提供。
- 导出时逐项核对了 8 份完整封存清单中的 459 个文件。公开包保留清单及关键回执，省去大体积原始轨迹、帧、录像、模型和作业目录。离线校验限于包中内容，不会从缺少的轨迹重新产生物理判定。

## 使用边界

只收录运行器通过、独立环境通过、对账成功、无未核验标志且作用域已关闭的原始开发记录。全部选入项的 `timed_accepted` 为 `null`，没有独立示范时间通过结论。不能由已筛选样本推导成功率或跨初态泛化能力。

需要已有的 RSI 3.0 仿真环境、相应工具实现、观测、场景、手型与控制资源。各程序的依赖身份见 `manifest.json` 和原始程序。没有包含现场适配层、设备配置、运行授权或可直接部署的模型。不得通过修改包内字段获得控制权限。
