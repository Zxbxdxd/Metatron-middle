# 新 OneCode 完整交付

本目录收录 2026-12-29 打包的四个新 OneCode 交付/候选，连同当前现场适配层源码一并上传。

其中 D0280 为单帧直接握椅交付；真机现场部署入口与复现说明见
[adapter-d0281 部署说明](../development/RSI-3.0-OneCode-20261227/adapter-d0281/README.zh-CN.md)。

| 任务 | 交付 | 程序/工具 | 验收/录像 |
| --- | --- | --- | --- |
| `chair_approach_grip` 纯五点原地握椅（D12 示例） | [纯五点目录与说明](d12-purefive-standing-grip/README.zh-CN.md) | [OneCode.json](d12-purefive-standing-grip/example/OneCode.json) · [tools.json](d12-purefive-standing-grip/example/tools.json) | 配套 [adapter-sim2real](../development/RSI-3.0-OneCode-20261227/adapter-sim2real/README.zh-CN.md) `--purefive-check` |
| `microwave_open_only` 独立开门（D0306） | [完整 ZIP](d0306-microwave-open-only-r3-512231/OneCode-microwave_open_only-r3-d0306-512231.zip) | [onecode.json](d0306-microwave-open-only-r3-512231/onecode.json) · [tools.json](d0306-microwave-open-only-r3-512231/tools.json) | [review.json](d0306-microwave-open-only-r3-512231/review.json) · 录像/回执在 ZIP 内 |
| `still_grip` / 原地握椅（D0334 Agent 候选） | [完整候选 ZIP](d0334-standing-grip-agent-candidate/RSI3-D0334-StandingGrip-Agent-Candidate.zip) | [onecode.json](d0334-standing-grip-agent-candidate/onecode.json) · [tools.json](d0334-standing-grip-agent-candidate/tools.json) | [recorded-grip.json](d0334-standing-grip-agent-candidate/recorded-grip.json) · [simulation-50fps.mp4](d0334-standing-grip-agent-candidate/simulation-50fps.mp4) |
| `still_grip` / 原地握椅（D0280 单帧直接握椅） | [完整 ZIP](d0280-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0280-13316.zip) | [onecode.json](d0280-standing-grip-r3-13316/onecode.json) · [tools.json](d0280-standing-grip-r3-13316/tools.json) | [review.json](d0280-standing-grip-r3-13316/review.json) · [simulation-50fps.mp4](d0280-standing-grip-r3-13316/simulation-50fps.mp4) |
| `still_grip` / 原地握椅（D0281 对照版） | [完整 ZIP](d0281-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0281-13316.zip) | [onecode.json](d0281-standing-grip-r3-13316/onecode.json) · [tools.json](d0281-standing-grip-r3-13316/tools.json) | [review.json](d0281-standing-grip-r3-13316/review.json) · [simulation-50fps.mp4](d0281-standing-grip-r3-13316/simulation-50fps.mp4) |

## SHA-256

```text
ee44b4049124370ea726a6828600495536d6006c5bbc8921ca870ad703fc318b  d0306-microwave-open-only-r3-512231/OneCode-microwave_open_only-r3-d0306-512231.zip
79a489d8732ec393fd92f6ad567497a6181e993c0970b2868fc1423092cf806b  d0334-standing-grip-agent-candidate/RSI3-D0334-StandingGrip-Agent-Candidate.zip
27feab7118ccf16a51152abafd309ba0b65db3865d016e2e33db0022a14c69dc  d0280-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0280-13316.zip
e4e1e35d29dec214101d4835d79f7bf8856193322474d0f4931692c409c8615d  d0281-standing-grip-r3-13316/RSI3-StandingGrip-r3-d0281-13316.zip
```

D0280 的 ZIP 包含 `onecode.json`、`tools.json`、`review.json`、`manifest.json`、`task.py`、单帧/仿真回执、源码和 50fps 录像；`adapter-d0281` 支持其首帧 `locked_target` 单帧直接握椅路径及双帧 fallback。D0306 的 ZIP 包含 `onecode.json`、`tools.json`、`review.json`、`identity.json`、运行/回执、源码、完整 50fps 录像和运行时模块；D0281 的 ZIP 包含 `onecode.json`、`tools.json`、`review.json`、`manifest.json`、部署/回执/两帧数据、完整轨迹与 50fps 录像。四个 ZIP 均由原打包流程生成，未改动内容。

这些是交付材料与验收记录，不代表已经取得真机独立验收。现场执行仍需遵循仓库根目录 `RELEASE.md`、`FIELD_DEPLOYMENT.zh-CN.md` 及适配层入口说明的承托、授权和交还边界。
