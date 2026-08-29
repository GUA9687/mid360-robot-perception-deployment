# Mid-360 底盘停止与二维码归位引导设计

## 1. 目标

在现有固定式 Mid-360 单机器人监控、虚拟围栏、网页报警和真实场景底图之上，增加两个闭环：

1. 网页手动停止或围栏进入 `ALARM` 时，终止导航并调用机器人底盘层 `/disable`，确认机器人实际静止；
2. 对已经在地面二维码上完成全局初始化、之后驶出二维码覆盖或产生位置漂移的机器人，利用固定 Mid-360 临时提供外部绝对位置，把机器人引导回已知二维码附近；机器人重新识别任意已知二维码后，自动停止外部位置注入，由机器人自身二维码定位完成剩余精确导航。

本设计是研发阶段单机器人方案，不承担安全认证，也不替代物理急停。

## 2. 已确认的机器人运行事实

### 2.1 运动链

当前机器人使用两轮差速底盘。在线控制链为：

```text
move_base / manual source
        ↓ /cmd_vel
robot_base_node command arbitration
        ↓ /middleware/cmd_vel
juxie_chassis (diff2)
        ↓ CANopen
left/right wheel drives
```

`/juxie_chassis` 当前运行文件为 `/opt/t4b_ros2/nodes/diff_chassis_node.py`。其 `/disable` 服务先写左右轮目标速度为零，再通过 CANopen 对象 `0x6040` 写入 `0x06`，使左右轮驱动器失能。它不是网页停止或导航取消。

正常调用 `/disable` 不重启底盘节点、ROS 2 或机器人。当前 `auto_enable=true` 只在底盘节点启动时执行一次；正常停止后不会再次触发。因此本增量保留 `auto_enable=true`，不修改机器人启动习惯。若底盘节点或机器人意外重启，自动使能仍是已知研发边界。

### 2.2 定位链

当前全局位置由 `ekf_2d_node` 输出：

```text
floor QR reader → /agv/result ┐
wheel odometry → /odom        ├→ ekf_2d_node → /location
IMU → /imu/data               │
external pose → /livox_location (reserved, no publisher today)
```

二维码提供绝对位置校正；二维码之间使用轮速里程计和 IMU 航位推算。`init_without_qr=false`，因此本设计不支持机器人在二维码外重启后的冷启动定位。

机器人虽注册了机载 Vanjee 点云和局部规划组件，但现场有界订阅没有收到 `/livox/lidar`、`/livox/lidar/trans`、`/grid_map` 或 `/scan_obstacle` 样本，生产启动文件也没有启动点云全局定位器。因此本设计不得假定机器人当前拥有可用的激光 SLAM 全局返航能力。

### 2.3 现有导航限制

`move_base` 接收 `/location` 的 `x/y/theta`，但不读取 `Location.score`；它只在 `/location` 消息停止超过 0.5 秒后停止速度，并在 60 秒后报告定位丢失。EKF 在没有二维码时仍会连续输出低置信位置，因此低 `score` 不能自动阻止机器人按漂移位置导航。

上层 `/pose_nav` 会把 `(0, 0, 0)` 判定为空目标，而 QR13 正好是 `(0, 0, 0)`。为让所有二维码使用同一合同，本设计统一调用已经现场使用过的 `/slam/move_base/move_control`，不为 QR13 伪造角度。

## 3. 范围

### 3.1 包含

- 网页手动停止；
- 围栏 `ALARM` 自动停止；
- 底盘 `/disable` 和显式 `/enable`；
- 已初始化机器人在二维码覆盖外的位置恢复；
- Mid-360 外部位置注入 `/livox_location`；
- 必要时在运动开始前进行一次受控 `region_reloc`，用于消除 EKF 对大位置偏差的卡方拒绝；
- 7 个已知二维码的地图显示、点击选择、右侧下拉联动和 `Go to`；
- 任意已知二维码重新识别后的自动交接；
- 机器人、雷达、二维码、目标、轨迹和控制状态的网页显示；
- 命令、状态、故障和停止原因记录。

### 3.2 不包含

- 二维码外开机或重启后的冷启动重定位；
- 纯 Mid-360 绝对朝向初始化；
- 地图任意坐标导航；
- 外部系统直接生成线速度或角速度；
- 多机器人；
- 物理急停继电器；
- 修改机器人 `auto_enable`；
- 依赖机器人 8060/8090 网页、配置工具网页或 `_backend.exe` 执行停止。

## 4. 总体架构

```text
Mid-360 monitor engine
  ├─ tracking / training_map position
  ├─ geofence / ALARM
  └─ WebSocket snapshots
             │
             ▼
robot control coordinator (Windows web backend)
  ├─ recovery state machine
  ├─ QR target registry
  ├─ command validation
  └─ UI/API contract
             │ persistent SSH stdio + heartbeat
             ▼
robot-side ROS 2 bridge
  ├─ publish /livox_location at most 5 Hz
  ├─ optional one-shot /region_reloc
  ├─ call /slam/move_base/move_control
  ├─ call /disable and /enable
  └─ read /location, /agv/result, /move_state,
          /t4b/state and /vcu_safety
             │
             ▼
existing EKF → existing move_base → existing chassis/CANopen
```

机器人侧桥只适配现有 ROS 2 接口，不重新实现导航或底盘停止。网页服务负责状态机和展示；底盘停止的实际执行者始终是现有 `/juxie_chassis` 节点提供的全局 ROS 2 服务 `/disable`。

首版由网页后端通过项目专用 SSH 公钥启动一个长连接桥。桥按 JSONL 读写标准输入/输出。连接 EOF、心跳超时或桥异常退出时，如果正在导航或外部引导，桥必须先请求导航停止并调用 `/disable`。桥不开放新的机器人 TCP 监听端口。

## 5. 二维码目标合同

唯一数据源使用已经审计的二维码表，坐标系为 `training_map`：

| UI 名称 | 完整 ID | X (m) | Y (m) | Yaw (rad) |
|---|---|---:|---:|---:|
| QR13 | `00000013` | 0.0 | 0.0 | 0.0 |
| QR12 | `00000012` | 0.0 | -1.0 | 0.0 |
| QR11 | `00000011` | 0.0 | -2.0 | 0.0 |
| QR14 | `00000014` | -1.0 | -2.0 | 0.0 |
| QR17 | `00000017` | -2.0 | -2.0 | 0.0 |
| QR18 | `00000018` | -2.0 | -1.0 | 0.0 |
| QR21 | `00000021` | 0.0 | 1.0 | 0.0 |

前端只能提交二维码 ID；后端根据服务器端表解析坐标，不接受前端直接提交任意 `x/y/yaw`。场景底图上的视觉位置允许近似，但控制命令始终使用表中精确坐标。

## 6. 控制状态机

```text
DISCONNECTED
     ↓ bridge ready
IDLE / READY
     ↓ Go to
PRECHECK
     ↓
EXTERNAL_GUIDANCE
     ↓ valid known QR detected and consistent
QR_HANDOFF
     ↓ external injection stopped
QR_FINE_NAV
     ↓ completion confirmed
ARRIVED

Any active state ── failure/manual stop/ALARM ──→ STOPPING
STOPPING ── disabled and stationary ──→ STOPPED_DISABLED
STOPPING ── confirmation timeout ──→ STOP_FAILED
```

状态机是单命令的：任一时刻最多存在一个活动导航目标。选择另一个二维码不会改变正在执行的目标；必须先完成或停止当前任务。

## 7. Go to 前置条件

`Go to` 只在以下条件全部满足时接受：

- 二维码 ID 存在于服务器端表；
- 目标中心位于当前有效围栏内；
- Mid-360 数据在线；
- 跟踪连续处于 `TRACKING` 至少 0.5 秒；
- 当前只有一台机器人且身份没有冲突；
- 机器人桥连接正常，状态回读新鲜；
- `/vcu_safety` 的急停、前后碰撞条均未触发；
- 没有围栏 `ALARM`；
- 机器人已经通过二维码完成过 EKF 初始化；
- 机器人内部航向可用；
- 当前没有活动导航和 `STOPPING`；
- 底盘已使能；如果此前 `STOPPED_DISABLED`，操作员必须先显式执行“解除停止”并通过零命令检查。

请求接受只表示状态进入 `PRECHECK`，不表示已经到达。完成与失败由异步状态回读决定。

## 8. 外部位置恢复

### 8.1 测量组成

- `x/y`：Mid-360 tracker 的 `training_map` 坐标；
- `theta`：机器人 fresh `/location.pose.theta`，本阶段假定机器人已通过二维码初始化且 IMU 航向仍连续；
- 时间戳：机器人桥接收时使用 ROS 时钟生成，不转发 Windows 壁钟；
- 发布频率：最多 5 Hz，与 EKF `laser_update_period=0.2 s` 一致；
- 测量 `score`：默认 0.95，仅在上述跟踪门满足时发送，以通过机器人 `laser_min_score=0.9`；它表示本项目外部测量合同，不复用机器人内部 `/location.score`。

跟踪一旦进入 `COASTING`、`LOST`、`IDENTITY_UNCERTAIN` 或雷达断流，立即停止发布 `/livox_location`。若 0.5 秒内不能恢复稳定 `TRACKING`，取消导航并进入底盘停止链。

### 8.2 小偏差与大偏差

先比较内部 `/location` 和 Mid-360 外部位置：

- 平面差不超过 0.50 m：直接开始 5 Hz `/livox_location` 修正；
- 平面差超过 0.50 m：先要求外部轨迹稳定 1.0 秒，机器人速度为零，再使用外部 `x/y` 与内部 `theta` 发出一次 `region_reloc`；
- 重定位后 1.0 秒内内部位置必须收敛到外部位置 0.30 m 内，否则拒绝运动并保持停止；
- 不使用 `region_reloc` 处理冷启动，因为本阶段没有独立的绝对朝向来源。

这一区分避免大漂移测量被 EKF 卡方门拒绝，同时保留小漂移下的平滑融合。

## 9. 二维码自动接管

不能仅用 `/location.score` 判断二维码重新识别，因为 Mid-360 外部测量同样会降低 EKF 协方差并提高该分数。接管以 fresh `/agv/result` 为主证据。

任意已知二维码都可以触发接管，不要求必须是当前目标二维码。条件为：

- `is_detected=true`；
- ID 在服务器端二维码表中；
- 1 秒内至少两条有效检测；
- QR 计算的机器人位置与同一时刻 Mid-360 位置差不超过 0.30 m；
- QR 航向与内部航向差不超过 20°；
- `/location` 持续输出且无时间戳异常。

满足后进入 `QR_HANDOFF`：

1. 停止发布 `/livox_location`；
2. 不取消当前 `move_control`；
3. 持续监视内部 `/location`、二维码和 Mid-360；
4. 由二维码、轮速和 IMU 完成剩余精确导航。

若 QR 和 Mid-360 位置不一致，系统不得猜测真值，必须取消导航、调用 `/disable`，并记录 `QR_LIDAR_CONFLICT`。

## 10. 到达合同

`ARRIVED` 同时要求：

- `/move_state=finish` 是本次目标发送之后的新状态；
- Mid-360 平面中心距目标不超过 0.25 m；
- 底盘回读速度接近零；
- 已发生有效二维码接管，或目标二维码在最近 2 秒内被识别；
- 条件连续保持 0.5 秒。

正常到达后不调用 `/disable`，底盘保持使能，等待下一次明确命令。

## 11. 停止与恢复合同

### 11.1 触发源

- 网页“立即停止”；
- 围栏进入 `ALARM`；
- 活动导航或外部引导期间，雷达/跟踪超过 0.5 秒不可信；
- 活动导航或外部引导期间，SSH 桥心跳超时；
- 二维码与 Mid-360 冲突；
- 导航失败或超时；
- 底盘/VCU 状态异常。

### 11.2 停止顺序

```text
1. /slam/move_base/move_control ctrl_type=0
2. /disable（服务提供者为 /juxie_chassis）
3. wait /t4b/state enabled=false
4. wait chassis odometry and Mid-360 speed approximately zero
5. enter STOPPED_DISABLED
```

导航终止清理上层命令；真正停车和防止后续速度执行的是底盘 `/disable`。重复停止请求必须幂等。

停止成功至少要求：

- `/disable` 返回成功；
- `/t4b/state.enabled=false`；
- 底盘速度与 Mid-360 速度都进入静止阈值；
- 2 秒内不能确认则进入 `STOP_FAILED`，网页显示“底层停止未确认，请人工断电”。

### 11.3 显式恢复

解除停止时必须：

- 当前没有 `ALARM`；
- 没有活动导航；
- 上游速度命令为零或超过 0.5 秒没有新命令；
- VCU安全输入正常；
- 调用 `/enable` 并确认底盘 `enabled=true`；
- 保持静止，等待新的 `Go to`。

报警恢复不得自动调用 `/enable`。

## 12. Web API

新增同源研发接口：

```text
GET  /api/qr-points
GET  /api/robot/status
POST /api/robot/goto       {"code_id":"00000013"}
POST /api/robot/stop       {"reason":"MANUAL"}
POST /api/robot/enable
```

`goto` 只接受 `code_id`。`stop` 的 reason 由后端枚举校验；自动围栏停止由监控引擎内部直接调用同一协调器，不通过浏览器伪造请求。

现有 `/ws/monitor` 快照增加独立的 `robot_control` 区域，但不修改已有 `tracking` 合同：

```json
{
  "robot_control": {
    "connection": "ONLINE",
    "state": "EXTERNAL_GUIDANCE",
    "selected_target": "00000013",
    "active_target": "00000013",
    "localization_source": "MID360_EXTERNAL",
    "chassis_enabled": true,
    "qr_detected": null,
    "distance_to_target_m": 0.83,
    "last_stop_reason": null,
    "error": null
  }
}
```

## 13. 网页交互

### 13.1 地图二维码

- 7 个二维码使用独立菱形标记和 `QRxx` 标签；
- 点击二维码只更新选择，不发送命令；
- 选中目标显示高亮圈；
- 活动目标与仅选中目标使用不同视觉状态；
- 导航时显示机器人到目标的连接线和剩余距离；
- `EXTERNAL_GUIDANCE`、`QR_FINE_NAV` 和 `ARRIVED` 使用不同线型或颜色；
- 围栏编辑期间二维码保持可见，但不接受点击；
- 空白地图点击不生成目标。

### 13.2 右侧控制面板

在现有机器人读数区域下增加：

```text
目标二维码
[ QR13 · 原点 (0.00, 0.00) ▼ ]

定位来源  Mid-360外部引导 / 二维码 / 轮速IMU
控制状态  READY / EXTERNAL_GUIDANCE / QR_FINE_NAV / ARRIVED / STOPPED_DISABLED / FAILED

[ Go to ]
[ 立即停止 ]
[ 解除停止 ]
```

地图点击与下拉双向联动：地图选择 QR18 时下拉切换到 QR18；下拉选择 QR21 时地图高亮 QR21。选择动作永不触发运动，只有 `Go to` 发送命令。

“立即停止”始终可用；`Go to` 和“解除停止”依据后端状态禁用。前端按钮收到 HTTP 成功只显示“请求已接受”，最终结果以异步状态回读为准。

## 14. 失败处理

| 故障 | 行为 |
|---|---|
| 雷达断流/跟踪不可信 | 停止外部位置；0.5 秒未恢复则导航终止和底盘失能 |
| 机器人桥断开/心跳超时 | 机器人侧桥主动终止导航并 `/disable` |
| `/livox_location` 未使内部位置收敛 | 不启动运动，显示外部修正被拒绝 |
| QR 与 Mid-360 冲突 | 立即停止，记录 `QR_LIDAR_CONFLICT` |
| 目标位于有效围栏外 | 拒绝 `Go to` |
| 围栏进入 `ALARM` | 立即走统一停止链 |
| `/disable` 无确认 | `STOP_FAILED`，提示人工断电 |
| 导航完成但雷达未到目标 | 不报到达，停止并报告 `ARRIVAL_MISMATCH` |
| 机器人在二维码外重启 | 报告 `COLD_START_UNSUPPORTED`，不运动 |

## 15. 测试与验收

### 15.1 离线和模拟测试

- 二维码表和 QR13 全零目标不经过 `/pose_nav`；
- 地图点击、下拉选择和活动目标状态分离；
- API拒绝未知 ID、任意坐标和重复活动导航；
- 控制状态机每个合法/非法转移；
- `/livox_location` 5 Hz节流、TRACKING门和停止发布；
- 小偏差融合和大偏差一次性重定位；
- 任意已知二维码自动接管；
- QR/Mid-360 冲突；
- 手动/ALARM/失联停止幂等；
- SSH EOF和心跳超时失效路径；
- 到达合同使用本次目标后的 fresh `move_state`，不接受旧 `finish`。

### 15.2 现场递增验证

1. 机器人静止，只读启动桥和网页，确认无运动；
2. 静止状态点击“立即停止”，验证 `/disable`、`enabled=false` 和速度为零；
3. 显式解除停止，确认机器人仍保持静止；
4. 在二维码附近低速执行短距离 `Go to`，验证目标选择和正常完成；
5. 启用外部位置但不运动，验证 EKF位置收敛和无突跳；
6. 在已初始化状态下进行短距离二维码覆盖外恢复，验证 `EXTERNAL_GUIDANCE`；
7. 重新识别任意已知二维码，验证自动进入 `QR_FINE_NAV`；
8. 验证目标二维码到达合同；
9. 通过静止机器人和临时测试围栏触发 `ALARM`，验证统一 `/disable`；
10. 在低速运动中断开桥，验证心跳超时停止。

现场运动保持现有低速参数。任何一步出现未确认停止、定位冲突或轨迹异常，后续运动验收停止。

## 16. 完成标准

- 地图和右侧下拉可双向选择全部 7 个二维码；
- 选择不会运动，`Go to` 才会启动；
- QR13 `(0,0,0)` 能通过统一 `move_control` 合同导航；
- 已初始化机器人能够在 Mid-360 外部位置辅助下返回二维码识别范围；
- 任意已知二维码的 fresh、连续且一致检测会自动结束外部位置注入；
- 正常到达由机器人状态、Mid-360距离和静止共同确认；
- 手动停止和 `ALARM` 都调用底盘 `/disable` 并确认静止；
- 报警恢复不会自动重新使能；
- 冷启动、定位冲突、跟踪丢失和桥断开均不会继续运动；
- 现有跟踪、围栏、底图和网页只读状态合同保持兼容。
