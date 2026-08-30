# Mid-360 机器人控制桥自动重连 Supervisor 设计

日期：2026-08-30
状态：用户已确认方案 2，并授权自我审核后直接进入 TDD 实施
目标分支：`codex/bridge-reconnect-supervisor`

## 1. 问题和目标

正式 8766 的 Mid-360 感知、围栏、`/location` prior 和网页仍在运行，但独立的机器人控制 SSH 桥已断开。现有 `SshRobotBridgeClient` 只在服务启动时创建一次 SSH 子进程；reader 或 heartbeat 线程退出后没有重建机制。因此页面正确进入 `OFFLINE`，但需要重启整个 8766 才能恢复控制链。

本阶段实现独立的、fail-closed 的 SSH 控制桥 supervisor，使控制桥断开后可以在不重启 LiDAR、跟踪、围栏、WebSocket 或 8766 的情况下自动重连。

这不是“自动恢复任务”。重连后必须保持底盘失能，不恢复旧速度、旧 goto 或旧 QR 搜索阶段。

## 2. 选择的架构

### 2.1 方案比较

1. 在 `LiveMonitoringEngine` 中同步 `stop/start` SSH 桥：实现少，但重连可阻塔 LiDAR 帧处理和 TRACKING。
2. 由 `SshRobotBridgeClient` 自己拥有 supervisor：重连不阻塔感知，连接代际和速度所有权都在单一组件内。
3. 外部守护程序重启整个 8766：会中断页面、WebSocket、感知和围栏，粒度过大。

采用方案 2。Supervisor 属于传输层，`RobotRecoveryCoordinator` 仍属于控制策略层。

### 2.2 组件边界

`SshRobotBridgeClient` 负责：

- 严格 SSH 命令和主机指纹约束；
- 只拥有一个当前 SSH 子进程；
- 管理连接代际、reader、heartbeat、退避和关闭；
- 断开时原子清除期望速度；
- 重连后只收敛到失能零速；
- 输出有界诊断快照。

`RobotRecoveryCoordinator` 负责：

- 桥超时时锁存 `BRIDGE_TIMEOUT / STOP_FAILED`；
- 拒绝 Go to、Enable 和所有活动控制；
- 只在 fresh 遥测确认 `disabled + zero + VCU safe` 后返回 `STOPPED_DISABLED`；
- 始终要求用户显式“解除停止”，不自动 enable。

`LiveMonitoringEngine` 只读 supervisor 诊断并写入 snapshot，不参与 SSH 重连循环，避免阻塔 LiDAR 帧线程。

## 3. Supervisor 状态机

新增 `BridgeSupervisorState`：

```text
STOPPED
CONNECTING
WAITING_TELEMETRY
WAITING_SAFE_TELEMETRY
ONLINE
BACKOFF
```

转移规则：

```text
start
  STOPPED -> CONNECTING

SSH process created
  CONNECTING -> WAITING_TELEMETRY

first valid telemetry on initial generation
  WAITING_TELEMETRY -> ONLINE

first valid telemetry after a prior ONLINE generation
  WAITING_TELEMETRY -> WAITING_SAFE_TELEMETRY

3 consecutive disabled/zero/VCU-safe samples
  WAITING_SAFE_TELEMETRY -> ONLINE

process exit / pipe failure / telemetry stale / connect grace timeout
  any running state -> BACKOFF

backoff elapsed
  BACKOFF -> CONNECTING

stop requested
  any state -> STOPPED
```

初次启动与断线重连必须区分：

- 初次启动只忠实反映当前机器人状态，不主动 disable。
- 只要已经有过一次 `ONLINE`，后续代际都视为 reconnect generation，必须经过安全遥测门。

## 4. 连接代际和线程所有权

每次创建 SSH 进程时递增 `generation_id`。该代际的 reader 和 heartbeat 线程必须显式持有：

```text
(generation_id, process)
```

所有读写之前必须核对自己仍是当前代际。旧 reader 晚到的 telemetry、旧 heartbeat 或旧 process 的错误不得：

- 覆盖新代际遥测；
- 向新进程写入数据；
- 改变新代际状态；
- 触发第二个并行 reconnect worker。

只有 supervisor 线程可以创建、替换和销毁 SSH 子进程。`start()` 启动 supervisor，`stop()` 请求 supervisor 退出并等待完成；其他线程不直接替换 `_process`。

## 5. 存活性和退避

默认参数：

```text
heartbeat period             0.25 s
telemetry stale timeout      0.75 s
initial/connect grace        6.0 s
supervisor poll              0.10 s
backoff sequence             0.5, 1.0, 2.0, 5.0 s
maximum backoff              5.0 s
safe telemetry samples       3 consecutive samples
safe linear/angular speed    <= 0.01
```

`initial/connect grace=6.0 s` 覆盖 SSH `ConnectTimeout=5 s` 和正常 ROS 2 discovery 启动时间。只要收到第一条合法 telemetry，后续使用严格 0.75 s stale timeout。

退避不使用随机抖动：当前每台机器人只允许一个正式控制桥，没有大规模同时重连问题。成功进入 `ONLINE` 后将退避索引重置到0.5 s。

## 6. 断线时的 Fail-Closed 动作

任何断线原因都必须首先在 `_data_lock` 下执行：

```text
desired_velocity = None
```

然后才允许清理进程或启动下一代。

若旧管道仍可写，supervisor 对旧代际 best-effort 发送：

```text
manual_velocity_stop
disable
```

这两条命令失败不会阻塔重连。机器人端 heartbeat timeout 是最终失效保护。

新代际必须从新的 velocity sequence 起点开始，不继承上一代的序号或期望速度。`set_manual_velocity()` 只能在 supervisor `ONLINE` 且 fresh telemetry 时成功；其他状态拒绝并不缓存命令。

## 7. Reconnect 安全遥测门

Reconnect generation 收到的 telemetry 必须满足：

```text
connected == true
chassis_enabled == false
abs(cmd linear/angular) <= 0.01
abs(odom linear/angular) <= 0.01
vcu_safe == true
```

连续 3 个样本通过后才进入 `ONLINE`。

如果 reconnect telemetry 显示 `chassis_enabled=true` 或任一速度超限，supervisor 不传递可控状态，只 best-effort 发送 zero/disable 并继续等待。如果 VCU 不安全，不发 enable，不绕过故障，保持 `WAITING_SAFE_TELEMETRY`。

Supervisor 永远不发 `enable`、`goto`、`external_pose` 或非零 velocity。

## 8. 机器人端孤儿进程收敛

现有机器人端 `run_bridge()` 只在 `adapter.active=true` 时对 heartbeat 超时做退出。这会使空闲状态下的半开 SSH 连接长时间保留 ROS 2 bridge 进程。

修改为：无论 `adapter.active` 为何，超过 0.75 s 没有 heartbeat 都退出 `run_bridge()`。

退出清理：

- 若手动速度曾激活：零速并 disable；
- 否则不主动改变底盘状态，只关闭 ROS 2 executor/node 并退出进程；
- stdin EOF、heartbeat timeout、shutdown 命令和本地主动 stop 都汇入同一清理路径。

Supervisor 实机验收必须确认远端桥进程数在每次重连后收敛为 1，不通过宽泛 `pkill`来掩盖孤儿。

## 9. 诊断合同和网页

`SshRobotBridgeClient.supervisor_snapshot()` 输出不可变快照：

```json
{
  "state": "ONLINE",
  "generation": 3,
  "reconnect_count": 2,
  "consecutive_safe_samples": 3,
  "retry_in_s": 0.0,
  "last_disconnect_reason": "TELEMETRY_STALE",
  "last_connected_at": 12345.6,
  "last_telemetry_age_s": 0.02
}
```

这些字段加入 `robot_control.bridge_supervisor`，不改变现有顶层 snapshot schema 版本。时间值使用本机 monotonic 计算 age，网页不显示原始 monotonic 绝对值。

网页机器人控制诊断区增加：

- 桥状态；
- 连接代际；
- 重连次数；
- 下次重试剩余秒数；
- 最后断开原因。

`CONNECTING/BACKOFF/WAITING_SAFE_TELEMETRY` 均禁用 Go to、Enable 和 Stop 按钮。只有 `ONLINE + STOPPED_DISABLED + fresh disabled/zero telemetry` 时开放“解除停止”。

## 10. 关闭和程序退出

`stop()` 必须：

1. 设置永久 stop requested；
2. 清除期望速度；
3. 取消 BACKOFF 等待；
4. 对当前代际发 shutdown/EOF；
5. 有界等待 reader、heartbeat、supervisor 和 SSH 子进程；
6. 设置 `STOPPED`；
7. 永不因为 reader 晚到退出而重新 spawn。

正常应用关闭不记为 reconnect failure，不增加 `reconnect_count`。

## 11. 错误处理

`last_disconnect_reason` 只能为受控枚举值：

```text
PROCESS_EXITED
PIPE_BROKEN
TELEMETRY_STALE
CONNECT_TIMEOUT
PROTOCOL_EOF
APPLICATION_STOP
```

原始 stderr 不直接进入网页或 JSON snapshot，避免无界日志和意外暴露远端内容。Supervisor 最多保留最后一个受控错误码。

单次 SSH spawn 失败不让 8766 退出；感知、围栏和页面继续运行，控制按钮 fail-closed。

## 12. TDD 和离线验收

必须先写 RED 测试，覆盖：

1. 初次连接成功，不改变机器人当前 enable 状态；
2. spawn 失败按0.5/1/2/5 s有界退避；
3. telemetry stale 触发新 generation；
4. 断线先清空 `_desired_velocity`；
5. 新 generation 不重发旧速度或旧 sequence；
6. 旧 reader/heartbeat 的晚到数据不污染新 generation；
7. reconnect 后 enabled=true 时只发 zero/disable；
8. 连续3个 disabled/zero/VCU-safe 样本后才 ONLINE；
9. VCU unsafe 不会绕过安全门；
10. `set_manual_velocity()` 在非 ONLINE 时拒绝且不缓存；
11. `stop()` 取消 backoff 且不再 spawn；
12. 正常 application stop 不计为 reconnect；
13. 机器人端 inactive 桥也在 heartbeat timeout 后退出；
14. 机器人端 active 桥超时仍零速并 disable；
15. snapshot/API/UI 诊断字段和按钮门正确；
16. 完整现有250项回归不退化。

测试使用可控 fake clock、fake process 和 fake telemetry，不使用真实 sleep 等待退避。

## 13. 候选 8876 现场验收

正式 8766 在本阶段保持不变。机器人保持失能零速。

1. 候选 8876 启动后确认 supervisor `ONLINE`。
2. 只终止 8876 拥有的控制 SSH 子进程，不终止 prior SSH 或正式 8766。
3. 页面必须观测到 `BACKOFF -> CONNECTING -> WAITING_SAFE_TELEMETRY -> ONLINE`。
4. 机器人全程保持 `enabled=false`、cmd/odom 线角速度全0、VCU safe。
5. 远端 `mid360_ros2_bridge.py` 数量在每次重连后收敛为1。
6. 连续重复3次，generation 和 reconnect_count 每次只增加1。
7. 使用只影响候选 SSH 进程的有界中断验证退避；不修改 Windows 路由、WLAN 或机器人网络配置。
8. 候选浏览器 desktop/390x844、WebSocket重连和console零error/warn。

任一步出现非零速度、自动 enable、重发旧速度、两个长时间远端桥或无法关闭的 supervisor，当次验收失败，不合并 main。

## 14. 正式合并和部署

候选通过后：

1. 备份并保留用户运行时围栏、audit 和 evidence，不纳入功能提交。
2. 本地 fast-forward 合并到 `main`。
3. 在合并结果上重跑完整测试、compileall、JS 语法和diff check。
4. 确认机器人底层已失能零速后替换正式 8766。
5. 正式 supervisor 只恢复到 `STOPPED_DISABLED`，不自动 enable。
6. 手动执行一次“解除停止 -> READY/零速 -> 立即停止 -> STOPPED_DISABLED”，不发 Go to。
7. 保留最终 supervisor snapshot、底盘/VCU、进程数和服务 PID 证据。

## 15. 不在本阶段的范围

- 不自动恢复 goto 或 QR score search。
- 不自动 enable。
- 不更改 SSH 密钥、known_hosts、机器人 IP 或网络路由。
- 不修改机器人底盘的 `auto_enable` 参数。
- 不恢复掉线前任何速度、方向或任务状态。
- 不重启 LiDAR ROS 1 主机、SLAM 或底盘服务。
- 不扩展人员负样本、多机器人或多雷达范围。

## 16. 完成标准

全部满足才可声明 Phase 15 完成：

- 所有 supervisor 生产行为都有先 RED 后 GREEN 测试；
- 完整回归0 failure；
- 候选3次断线重连不阻塔 LiDAR/TRACKING；
- 三次断线和重连期间机器人始终失能零速；
- 旧速度和旧任务重放计数为0；
- 远端桥进程数收敛为1；
- 页面正确显示重连状态且按钮 fail-closed；
- 正式8766最终 `ONLINE + STOPPED_DISABLED`；
- 机器人最终 `enabled=false`、cmd/odom线角速度全0、VCU safe；
- 用户运行时围栏和审计文件未被覆盖或误提交。
