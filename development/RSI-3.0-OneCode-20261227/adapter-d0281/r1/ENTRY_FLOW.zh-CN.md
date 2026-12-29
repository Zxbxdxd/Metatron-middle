# 空手入镜与握椅证据 · measured-view-start/3

[正式入口](FULL_GRIP.zh-CN.md) · [上版最远真机记录](SUPPORT_SYNC.zh-CN.md) · [站立与入镜跟踪](VIEW_START.zh-CN.md)

## 现场进度

截至 2026 年 12 月 28 日 16:10:59，最近六轮的 A 实际提交均为零。此前 [kd4tmyf2](../../../../data/hardware/chair3-preflight-s0-kd4tmyf2/receipt.json) 完成抬升及末段调整，进入终点保持，提交 615/709，回读 614。无第二帧、换站、握持实机证据。下表是本机核对，未对已结束的真机结果做追溯改判。

| 现场记录 | 本版处理 | 验证边界 |
|---|---|---|
| [8iect9va](../../../../data/hardware/chair3-preflight-s0-8iect9va/receipt.json) | 现场空手 A 在按键前可容纳小幅膝部调整，独立复核双踝和躯干的实际相对位置。按键到首笔写入按刚刚确认的膝部姿态复核 | 采用旧错误返回前约 1.25 毫秒的编码器与 IMU 样本。未记录当时 VIO 平移方向，测试沿用预演基座。按键测试仅使用内存通道 |
| [0g26yhe1](../../../../data/hardware/chair3-preflight-s0-0g26yhe1/receipt.json) | 首段让双手先向外离开髋部，再进入抬升和转掌。原入镜目标、手指、起点、双足、首段最大侧向附加量不变 | 第一条候选从原 RGB-D 和保存的预演起姿生成 557 个 A 参考。原包调用 move_bimanual，内存通道在任何真实按键和动作之前终止 |
| [0q3x_hnw](../../../../data/hardware/chair3-preflight-s0-0q3x_hnw/receipt.json) | 抬手预演支撑不足且当前模型静态支撑也不足时，先保持站立等待，连续停稳后在本轮按新姿态重新预演一次。没有动作权限和新图像 | [实测关节与 IMU 复算](../../../../data/validation/r1-entry-flow-20261228-yYMbv742/standing-0q3x_hnw.csv)显示首帧附近模型支撑余量偏低。等待、超时、锚点变化和模拟恢复已经覆盖。原轮未取得真实的可执行路径 |

## 适用范围

另用[原生按键逻辑内存核对](../../../../data/validation/r1-entry-flow-20261228-yYMbv742/key-boundary/memory-only.log)输入 8iect9va 拒绝前的关节角、速度及 IMU。基座位置沿 X 轴加入与原记录同模长的模拟平移。该组数据在本机通过按键检查，提交数为零。测试没有连接 DDS 或使用真实按键。

- 仅已绑定现场实测起姿的空手 A，左右膝允许相对预演起姿各变化至 0.030 rad。其余轴保持 0.015 rad。双踝在骨盆局部系与起点的距离仍须在 10 毫米内。确认后到首笔写入，膝部同时受相对确认时读数的 0.015 rad 限制。O、P、W、G 的权限和判据未变。
- 只有同侧、空载、起始轻微模型重叠且整个离开区间逐点向外分离的手指才可采用先向外的候选。原路径会让小指更靠近髋部的部分仍被拒绝。新接近、重新进入、未证实分离、深度不足或支撑不足均不能据此通过。现场手指若实际压靠、夹线或受力，勿启动 A。
- 等待只发生在尚未绑定 A 的预演期间，每轮至多一次，最多 15 秒。实际姿态至少连续稳定半秒，仍须复核原观测、五点锚定与整段路径。没有重拍或补发动作。原 50 秒确认期从宿主提示开始。未改变 37 输入、Metatron、原生保护、同步脚位、GPU3 常驻或原包。

## 握椅验证

[交付包证据](../../../../data/validation/r1-entry-flow-20261228-yYMbv742/g0010-grip-evidence.json)来自既有开发仿真 r3-g0010-13316。核对了清单中 47 个文件，程序使用三次观测、一次换站，完成五段握持，双手同时满足判据 144/144。该记录没有独立冻结声明，也不是现场实物验收。

[本机回放](../../../../data/validation/r1-offline-cf9u1vt4/view-start.log) · [按键与控制权检查](../../../../data/validation/r1-offline-cf9u1vt4/operator-console.log) · [原包内存执行](../../../../data/validation/r1-offline-cf9u1vt4/full-grip.log) · [回归回执](../../../../data/validation/r1-offline-cf9u1vt4/receipt.json)
