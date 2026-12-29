# g0001 首次现场单帧记录

## 20:56 启动跳帧修订

上一轮[原生接收回执](../../../../data/hardware/chair3-preflight-s0-ev87zjsh/feedback.json)显示初始 4 帧后源时间最大间隔 87.5 ms，未建立原点。[新接收器](vio_startup.hpp)在首次对齐前清除跨缺口的窗口，自动等待后续连续 5 帧，保留真实时钟和保护。旧版源码与二进制已归档在 [ev87zjsh](evidence/ev87zjsh/before.tar.gz)。

- [接收器检查](evidence/ev87zjsh/vio-check.txt)用记录中的 87.5 ms 间隔构造边界输入，核对启动时清窗、后续 4 帧不放行、5 帧可配对、对齐后同样的间隔触发保护。原生失败窗口没有逐帧留档，另行读取的 1,464 帧来自前置检查。没有用历史数据派发动作。
- [新版真机待命](../../../../data/hardware/chair3-preflight-s0-isyytemv/receipt.json)完成四路预检配对 6,100/6,100。原生接收 982 帧 VIO，在本体序号 1,434 完成对齐。匹配两个接收端，待命 5.001 秒后退出 0。[接收统计](../../../../data/hardware/chair3-preflight-s0-isyytemv/feedback.json)中的启动重置为 0，本轮未在设备上复现跳帧。[写入审计](../../../../data/hardware/chair3-preflight-s0-isyytemv/return-audit.json)确认零派发，没有启动 A4、取景或执行接管。

## 20:47 重启后恢复

1. [启动原始回执](../../../../data/hardware/chair3-preflight-s0-mzeljsw5/receipt.json)显示原厂模式为 `ai`，命令端点发现与计数窗口不一致，左手与 VIO 缺失。此时未启动身体宿主，也没有重启服务。
2. [独立复核](../../../../data/hardware/chair3-preflight-n_ri_lk4/handoff.json)发现 5 秒内本体 4,959 条命令，只有一个端实际发令。操作员重新确认独立承托和现场条件。[原厂交接](../../../../data/hardware/chair3-preflight-n_ri_lk4/operator-handoff-once/handoff.json)紧邻交接的前窗为 4,964 条，释放请求 1 次，后窗空闲，四路命令计数均为 0。
3. [纯 VIO 恢复](../../../../data/hardware/chair3-preflight-n_ri_lk4/operator-handoff-once/restore-feedback/receipt.json)实际启动 1 次。随后[非交互维护](../../../../data/hardware/chair3-preflight-n_ri_lk4/operator-handoff-once/restore-hands/receipt.json)因机载 sudo 要求密码停止，手服务未换代。
4. 操作员在终端认证后，[准备回执](../../../../data/hardware/chair3-preflight-s0-j2t8xmcv/receipt.json)返回 0。手服务进程由 2215 变为 8249，左手 ttyUSB2、右手 ttyUSB1。本体 6,352 条，左手 597 条，右手 591 条，VIO 1,474 帧。四路配对 6,095/6,095，阻塞为空，模式空闲。恢复前后记录文件摘要均已核对。

后续 `live --rig` 已增加重启后的交接流程。原厂模式释放需现场输入 D 确认，手服务维护需 M 和必要的机载认证。已验证的原生宿主二进制未改变。此次由人工确认分步完成交接和维护，整合入口的 D 分支尚未在另一次重启上运行。本轮未接管、未取景，手服务自行初始化可能使手指移动。

## 后续现场入口更新

[原无动作预演 ivqeh9j0](../../../../data/hardware/chair3-preflight-ivqeh9j0/receipt.json)没有取得新图像，命令未派发。两次预检实测手臂关节末值最大差 0.000024 rad。按两路相机参数检视，左右手壳的特征点都在正立图像下边界外。仅按高度变化判断不合适。当前无动作入口改成核对两个视野的共同特征点和采样区域变化。

原包在初始化完成后就需要一张同时看见椅背和双手的图。新[现场入口](README.zh-CN.md)在原程序首帧前增加同一 S0 宿主下的非接触初始化，现场单按 S 接管、A 开始初始化，停稳后单按 V 同意取景和预演。原包初态的手标由绑定姿态计算并作为位置参考，旧图、旧关节命令和手部像素不传入新程序。[两路投影](evidence/ivqeh9j0/hand-view.json)只预测几何可见性，未确认实物遮挡和手掌到位。

本版[待命实测](../../../../data/hardware/chair3-preflight-s0-l8qkkxoj/receipt.json)配对 6096/6096、匹配端 2、待命 5.000291409 秒、退出 0。[原生回执](../../../../data/hardware/chair3-preflight-s0-l8qkkxoj/initialization.json)中初始化进度为 0，A、V 均未收到。[写入审计](../../../../data/hardware/chair3-preflight-s0-l8qkkxoj/return-audit.json)中本体、手指、阻尼均为 0。待命检查没有加载 A4 或取景，也未验证实际抬臂、视觉预演、接触或持握。

## 首帧留存与诊断

2026-12-27 · 当前结果为**椅背可见，等待双手入镜**。操作入口及继续命令见[启动说明](README.zh-CN.md)。本次在现场收到一张 RGB 与一张深度图，未启动身体或手指写端，未生成运动许可。定位分析使用原始记录，不增加取景次数。

![椅背上沿与 CAD 投影](../../../../data/hardware/chair3-preflight-zxeo4n2y/static-scene/diagnostic.png)

## 观测结果

| 项目 | 本次结果 |
| --- | --- |
| 现场输入 | [正立 RGB](../../../../data/hardware/chair3-preflight-zxeo4n2y/rgb-only/rgb.png) 1088 × 1920，深度左目 544 × 640。[原始时间和镜头元数据](../../../../data/hardware/chair3-preflight-zxeo4n2y/approach/frame.json) |
| 本体与双手、VIO 预检 | [启动快照](../../../../data/hardware/chair3-preflight-zxeo4n2y/before.json) 配对 6100/6100。曝光对应的本体姿态未确认，预检数据不能补作曝光时的手位 |
| 相机时钟 | RGB 晚于深度 51.339958 ms，设备时钟与 Unix 时间不在同一域。原始[采集回执](../../../../data/hardware/chair3-preflight-zxeo4n2y/receipt.json)及[只读回执](../../../../data/hardware/chair3-preflight-zxeo4n2y/reader.json)均保留未配对的结果 |
| A4 GPU3 | 在同一个已保存的观测上分别完成 [SAM3](../../../../data/hardware/chair3-preflight-zxeo4n2y/rgb-only/sam3.json) 和 [WAPR](../../../../data/hardware/chair3-preflight-zxeo4n2y/static-scene/wapr.json)。二者的 RGB 摘要一致。椅子分数 0.957、椅背分数 0.867。WAPR 使用椅子区域内 24,933 个有效深度点 |
| 青色轮廓 | 可见上沿横跨第 69 至 623 列，中点为 (346, 1057)。该像素的光轴深度为 0.752 m。光轴深度不等同于从机体到椅背的水平距离 |
| 橙色叉号 | WAPR 初始模型握点投影 (428.2, 1344.7)。在名义相机安装姿态下模型向上轴的竖直分量为 −0.821，握点落在椅背下方，舍弃此初值 |
| 黄色菱形 | 以 WAPR 水平方向、同帧 SAM3 区域和可见上沿深度重新确定朝上的初值。原 CAD 拟合得到 18 个有效横条，宽度与模型相差 3.57 mm。握点投影 (363.6, 1043.1)，与青色中点相距 22.45 像素。两者是不同几何量，这个差值不能作为独立精度验收 |
| 当前阶段 | [定位数据](../../../../data/hardware/chair3-preflight-zxeo4n2y/static-scene/localization.json)与[等待记录](../../../../data/hardware/chair3-preflight-zxeo4n2y/alignment-pending.json)已保存。未取得本机双手同帧测量、可执行握点、双手 IK 结果、实际接触、握稳或时间验收 |

按现场指定，未观察到机器人接触椅子时，将椅子视为静止。相机仍随躯干运动。上述拟合以名义安装方向作参考，只给出视觉诊断。两套图像没有经硬件同步确认，机体坐标保持未知。相机原始标定资格为 `false`，现场外参资格为空。

## 部署边界

原始 `chair_approach_grip` v2 程序和四个公开工具保持原样。[本机收件记录](evidence/intake/g0001.json)包含程序、控制图、工具、相机与配对程序摘要。相同入口也核对了[推椅](evidence/intake/OneCode-chair-c0006.json)和[入炉](evidence/intake/OneCode-putin-oven2-m0079.json)两种协议的收件范围，不代表真机已可派发。

第一次实际取景时原包调用到 `observe`，因相机时间不匹配停止。后续在原始样本上补做视觉定位，独立保留其结果。软件随后增加设备时钟估计、静态时间区间检查、上沿拟合，以及抬手后继续观测的入口。当前完整性和本机依赖已核对。该版尚未在新姿态上复测。双手入镜后才有条件验证手物对齐、原包分支、五段预演及拒绝真实派发的边界。

此前取景前的中断保留在[终端重定向回执](../../../../data/hardware/chair3-preflight-8j9cvdoj/receipt.json)和[静态变换订阅异常](../../../../data/hardware/chair3-preflight-tyl8ah2f/approach/onboard.log)。已将确认移到执行器外，并修正 ROS 2 订阅参数。一次自动审批曾将工具调用次数计为可能已取景，现场重新明确授权后才继续。另一执行端的[独立归档](../../../../data/hardware/chair3-preflight-iso-sbm6e2i0/operator-reconciliation.json)仅涉及操作员明确确认的那一轮，保留其末笔送达未知的原始事实。
