# Mid-360 速度刷新与任务后保持使能设计

日期：2026-08-30
状态：用户授权自行审核和完成

## 根因

- 网页 Go to 已被服务器接受，但立即以 `CHASSIS_DISABLED` 退出。
- Supervisor 重构后 heartbeat 和 manual velocity 刷新都是0.25 s，机器人端速度 `valid_for_s` 也是0.25 s，任何调度抖动都可让watchdog先过期并执行零速+disable。
- 正式进程已到generation9/reconnect8，说明heartbeat余量也不足。
- 旧stdin关闭时`write/flush` 可抛 `ValueError`，当前heartbeat线程未捕获。
- 原厂`auto_enable=true` 只在底盘节点启动后有限尝试使能，不会在每个任务后自动失能。
- 我们的 ARRIVED 路径本来只发零速，不发disable；当前任务后失能是watchdog/重连失效保护触发，不是产品设计。

## 设计

1. `SshRobotBridgeConfig.heartbeat_s` 从0.25 s改为0.10 s。
2. heartbeat和期望速度均每0.10 s刷新；实测ROS 2发布最大间隔0.308 s，因此manual velocity `valid_for_s` 调整为0.50 s，仍保持有界命令且不再被正常调度抖动误杀。
3. 机器人端bridge heartbeat timeout保持0.75 s；首次真实运动证明1.50 s仍会被LiDAR计算相位误判，本地遥测陈旧阈值最终调为5.0 s。真实断线仍由更短的远端速度TTL/heartbeat timeout先零速失能。
4. heartbeat worker将`ValueError`和BrokenPipe/OSError/RuntimeError一样转换为`PIPE_BROKEN`，不输出未捕获线程异常。
5. 正常 ARRIVED 保持底盘 enabled，只清零manual velocity；不自动disable。
6. 只有手动停止、围栏报警、身份丢失、VCU故障、bridge真实掉线或其他fail-closed路径才disable。
7. 不恢复掉线前旧速度，不放宽supervisor安全门。
8. heartbeat和manual velocity成功帧不再逐帧回ACK；错误仍返回，enable/disable/goto等低频命令仍回ACK，减少高频stdout对遥测读取的竞争。
9. 页面`can_goto`必须同时满足底盘已使能、VCU安全和二维码已初始化，避免按钮显示可用但服务端返回`CHASSIS_NOT_READY`。

## 验收

- 单元测试证明0.36 s内至少有3个heartbeat和3个manual velocity刷新。
- closed stdin只触发受控重连，无thread traceback。
- ARRIVED命令只有manual_velocity_stop，无disable，chassis_enabled保持true。
- 8876真实 Go to QR12 或其他安全目标，需要观测非零cmd/odom、实际位移和无中途`CHASSIS_DISABLED`。
- 到达/验收结束后底盘保持enabled和零速；最终交付前人工Stop并失能。
- 高频heartbeat/manual velocity无成功ACK，低频enable仍有成功ACK。
- 候选通过后合并main、重启正式8766，重复一条有界Go to。
