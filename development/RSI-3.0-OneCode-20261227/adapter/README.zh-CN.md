# RSI 3.0 双任务离线适配层

这里接收两份原始 v2 OneCode 和各自的完整工具契约。推椅走 `chair_push`，入炉走 `putin_oven2`，后者的公开任务 ID 是 `cam4_putin_oven2`。交付范围见[开发任务书](../ADAPTER_HANDOFF.zh-CN.md)，实测结论和缺证项见[离线验收报告](ACCEPTANCE.zh-CN.md)。

此目录只接受进程内测试服务和只读录制。没有设备初始化、控制权申请、自动派发、授权开关、候选写入或恢复入口。验证程序使用工作区已有 Python 环境。无需网络、GPU、机器人、相机、策略推理或新仿真。

## 复核

在本目录下执行以下命令。完整验证会比单项检查耗时，退出码为 0 表示指定的离线检查符合预期。预期可以是拒绝、受阻、宿主中断或保护。

```bash
# 只读交付包，独立复算程序、计划、工具原件、分支和回执。只需标准库
python3 -I -B verify_saved.py

# 复核交付文件、版本和源码
bash verify.sh --check evidence/v1

# 单元测试、绑定、故障、预算和控制权矩阵
bash verify.sh --quick

# 单个原程序与适配后程序的对照。显示工具参数轨迹
bash verify.sh --case chair_push nominal
bash verify.sh --case putin_oven2 stalled

# 回看已有控制记录。序号从 0 开始
bash verify.sh --tick r3-c0005-13316 2518

# 固定回归组，默认只读原件，临时文件自动清理
bash verify.sh

# 另外读取本次工作区的两个公开候选，按摘要去重
bash verify.sh --also-current

# 纳入指定的已关账整程。可多次指定，跳过已在固定集合中的轮次
bash verify.sh --include-run r3-c0006-13316

# 在全新目录保留本次检查证据。目录已存在时拒绝覆盖
bash verify.sh --record /tmp/rsi3-adapter-my-check-01
```

相对路径以运行命令的目录为准。默认回归包含双方各前 6 轮和两条历史流，以及[补充入炉快照](inputs/supplement/putin_oven2.py)。对应前 6 轮的不同公开程序共 194 组双路测试，入炉 `e42c355ed049` 另有 24 组。工作区候选若已更新，可用 [verify_saved.py](verify_saved.py) 复算全部 218 组已保存数据，用 `--also-current` 对照新输入。两个操作相互独立。

`--also-current` 也可与 `--case` 或 `--record` 同用。`--include-run` 仅接收已在上级 `runs/` 关账的同协议整程编号，要求有完整报告，复核封闭状态、程序、运行绑定和原始回执，并记录所读的清单摘要。它不轮询、不启动实验。

工作区程序会变动，以每次记录的完整摘要识别版本。新版本若改变预期分支，检查会报出差异，先对照原程序和服务证据，再决定是否单独增加回归样本。运行时间、会话标识和临时目录可变，复跑应对照程序摘要、请求与回执、计划、状态、分支和计数。不要把新一次运行的文件摘要当作上一次的签名。

## 阅读路径

| 位置 | 可复核内容 |
| --- | --- |
| [输入清单](inputs/INPUTS.sha256) · [契约加载](bridge3/contracts.py) | 固定候选、测试夹具和公开工具原件，校验任务、程序、依赖与部署发布清单。 |
| [服务翻译](bridge3/ports.py) · [两种协议](bridge3/routes.py) | r08 的位置参数和上下文，sim25w 的关键字参数、注册来源与精确可执行段绑定。 |
| [会话](bridge3/session.py) | 帧缓存、曝光、状态、确认范围、一次性消费、受阻前缀、保护及未知锁止。 |
| [公开视图](bridge3/public_view.py) · [旧记录扫描](checks/transcript.py) · [宿主账本](checks/host.py) | 分开核对 worker 原件、RPC 返回、宿主附加信息和程序实际收到的值。 |
| [程序双路对照](checks/runner.py) · [历史复核](checks/history.py) | 相同 v2 Runner 和受限执行器。每次比较使用全新夹具，录制只能响应下一条完全相同的请求。 |
| [控制记录](bridge3/native.py) · [逐拍校验](bridge3/control.py) | 读取已有记录，校验轴序、时序、增益、历史与已给出的写入证据。不会发出控制输出。 |
| [故障构造](checks/probes.py) · [控制故障](checks/control_cases.py) · [单元测试](checks/test_adapter.py) | 变更测试副本，记录每项前后计数、首次拒绝或停机原因，以及后续尝试的结果。 |
| [验证入口](checks/verify.py) · [证据封装](checks/evidence.py) | 校验源码和证据文件，整理原始回执、逐调用账本和逐拍索引。 |

## 接口与证据

- 传入公开 `Contract` 和 `Memory` 或 `Recording` 构造 `Session`。默认拒绝所有需确认的动作。测试中的确认回调只回传本次合成作用域的摘要，不能用作现场授权。
- `Session.observe()` 返回缓存副本。显式 `call("observe", mode="capture")` 才申请一次采集。首帧、上限及重复采集限制由同一会话和 Runner 各自记账。测试不清空全局计数。
- 用 `checks.runner.execute` 运行整份程序可同时记录阶段、cell、宿主错误与任务上下文。旧录制包含多个程序版本，`Transcript` 仅扫描证据，无执行接口。
- `physical_commands` 和 `device_connected` 只描述本次离线过程。`called` 记录是否进入测试服务，`dispatch` 是对所见执行事实的分类，须连同 `dispatch_basis`、`native_ack` 和原始回执解读。没有现场确认的字段保持未知。
- 证据中的 `*.json.gz` 为 UTF-8 JSON 的 gzip 文件，可用 Python 标准库 `gzip.open(path, "rt")` 和 `json.load` 读取。`ticks/*.npz` 是按源记录拍号检索的数值索引，使用 `numpy.load(path, allow_pickle=False)`。逐调用序号从 1 开始，旧流首次分歧的 `index`、数值拍号和合成子步号从 0 开始。
- 证据清单用于本地完整性复核，不签发授权。仿真、真机与原始录像均保持各自的资格和判定边界。
