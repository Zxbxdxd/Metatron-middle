# RSI 3.0 握椅适配器 · g0001

**前移、原生停稳、重新观测、双手预演、握稳返回。** 独立任务标识为 `chair_approach_grip`。成功回放共 5 次工具调用，已在合格位置时可走 3 次调用的分支。终态为 `grip`，任务不发起推行、保持、松手、交还、退出或补拍。

[验收报告](ACCEPTANCE.zh-CN.md) · [交付契约](../../examples/chair_approach_grip-g0001/CONTRACT.zh-CN.md) · [结果摘要](evidence/summary.json) · [现场缺项](evidence/site.json)

## 在当前工作区复核

```bash
cd /home/zxb/RSI_CODE_ws/development/RSI-3.0-OneCode-20261227/adapter/chair_approach_grip
./verify.sh
```

| 本机命令 | 成功条件与退出码 |
| --- | --- |
| `./verify.sh check` | 本地交付物、任务版本、模型和两次原始回执一致时返回 0 |
| `./verify.sh replay` | 默认操作。执行原版 v2 宿主、异常分支、控制记录核对及旧任务回归，与冻结证据一致时返回 0 |
| `./verify.sh repeat` | 同一条成功记录，独立创建 100 次离线会话。检查 500 次请求、回执、分支及终态相符，符合时返回 0 |
| `./verify.sh readiness` | 只评估存档与本机文件。现场条件没有被证明，返回 3。该命令不会访问设备或恢复服务 |
| `sha256sum --check --quiet SHA256SUMS` | 核验本目录交付件，包括说明和证据 |

可在上述入口添加 `--json` 输出结构化报告，或使用 `--package 路径` 指定相同字节的 g0001 ZIP。不同版本需另行核对。脚本在本机使用已有工作区的 Python、v2 宿主、r08 资产、原始记录和旧适配层。增量包按同名目录放置，不能脱离工作区用作启动镜像。不解压运行来件中的脚本。

## 现场边界

没有硬件输出端、自动恢复、`live` 或控制器回退入口。返回 0 只证明相应的离线检查通过。原来的 `stationary/chair3.sh` 准备工具仍固定在旧任务身份。新任务需要单独登记现场执行端、传感器、保护和原生持握退出回执。旧预检与离线确认都不能转为动作许可。

## 代码导航

- [binding.py](binding.py) 校验交付包、候选程序、部署身份和两套回执。[ports.py](ports.py) 仅连接封存回放和内存夹具。
- [session.py](session.py) 管理同会话、同帧、同状态的计划及一次确认。[guards.py](guards.py) 核对支撑、反馈、预演和五段终点。
- [custody.py](custody.py) 被动核对任务返回后的模拟交接证据，不拥有控制通道。
- [replay.py](replay.py) 用原宿主对照 RPC、cell、分支和异常。[audit.py](audit.py) 在任务外复核控制拍、足载和双手反馈。
- [readiness.py](readiness.py) 核对旧任务和历史现场资料。[verify.py](verify.py) 汇总检查。[工具与并发测试](tests/test_session.py)和[回执反例](tests/test_replies.py)覆盖断流、陈旧、重复调用、保护等情形。

