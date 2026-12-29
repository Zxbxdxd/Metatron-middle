# 现场准备与 S 待命 · 2026 年 12 月 28 日

[当前真机进度](../CURRENT_PROGRESS.zh-CN.md) · [现场入口](FULL_GRIP.zh-CN.md)

## 现场中断与修改

- [_h_9a3nc](../../../../data/hardware/chair3-preflight-s0-_h_9a3nc/receipt.json) 在手部恢复后的第一窗结束。左、右手已绑定，反馈为 574 / 572 条。左手源间隔最大约 22.37 毫秒，本机一次出队间隔为 40.46 毫秒，触发 hands_not_verified。原逻辑只在仍然缺失服务时复查，已经有数据的过渡状态未覆盖。本轮没有进入 VIO 恢复或 S。
- [7rkxuzdp](../../../../data/hardware/chair3-preflight-s0-7rkxuzdp/receipt.json) 的[初检](../../../../data/hardware/chair3-preflight-s0-7rkxuzdp/before.json)显示相同手服务进程、USB 和绑定，左右手均正常。现场随后恢复了 VIO，[复查](../../../../data/hardware/chair3-preflight-s0-7rkxuzdp/after_vio/summary.json)通过。原生宿主显示 S 后等待约 87.5 秒。上层从启动宿主起约 90.1 秒未收到初始化完成消息，因 TimeoutError 关闭通道。宿主检测到通道关闭，在有效 S 前停止。按键、身体提交、手指写入、阻尼和曝光记录均为零。未出现未知提交。
- 新版在已恢复发布且仅剩可复核的手部时间问题时，允许一次只读复查。保留原窗口，检查同一服务进程、绑定和现场状态。不能由这一分支授权再次重启、忽略持续异常或取得控制权。普通恢复分支仍使用已有的只读复查。
- 在原生宿主已提示且尚未接管时，每 10 秒向同一前台父进程的私有通道发送短状态，包含提示时间、本体序号和时间戳。父进程校验顺序、时效、前台终端、执行进程和持有关系。状态不能授权 S 或任何动作，不进入策略历史。90 秒无有效响应、通道关闭或控制权丢失仍会停止。
- 保持 A4 GPU3 的 SAM3 和 WAPR 常驻。16:33 版曾在每次 V 提示前建立会话。后续按现场对照要求把首次会话恢复为 S 前建立，V2 和 V3 的建立时机不变。等待 S 的状态通知与 X 退出机制均保留。参见[当前测试流程及空闲时限](FULL_GRIP.zh-CN.md)。

## 本机验证

[两轮独立反馈窗口的模拟衔接](../evidence/r1-handoff-20261228-bl0FfxVp/reboot_path.log)使用两次不同启动的数据模拟第二次只读复查。没有重启真实设备，也未改判第一轮。[原生消息测试](../evidence/r1-handoff-20261228-bl0FfxVp/handshake.log)用虚拟时钟等待 120 秒，再给出合成初始化回执。过期状态、重放、失去控制权和断开通道均不能授权动作。[单帧会话边界](../evidence/r1-handoff-20261228-bl0FfxVp/production_boundary.log)以模拟服务验证预热、V1/V2/V3 和重复取景拒绝。[握椅软件分支](../evidence/r1-handoff-20261228-bl0FfxVp/full_grip.log)只使用模型和内存回读，不能证明实物接触或握稳。
