# Mid-360 外部低速速度闭环设计

## 1. 背景与目标

现有功能分支已经完成固定 Mid-360 跟踪、虚拟围栏、底盘 `/disable`、机器人桥、二维码目标、控制 API 和网页控件，但现场验证证明机器人当前原生导航链不可用于归位：直接 `MoveCtrl` 不进入原生状态机仲裁，`/pose_nav` 不返回或不能产生 fresh 活动导航状态，机载 `/livox/lidar`、`/grid_map`、`/planner_state` 和 `/obstacle_dist` 均没有样本。

本增量改为由固定 Mid-360 直接闭环生成极低速差速底盘指令，把已经完成二维码初始化、之后驶出二维码覆盖或发生位置漂移的单台机器人带回选定二维码中心附近并完成最终朝向对准。

本增量不提供通用路径规划、通用避障、多机器人控制或二维码外冷启动。

## 2. 控制边界

外部控制器直接使用当前底盘已订阅的 `/middleware/manual_control_cmd_vel`：

```text
Mid-360 tracking in training_map
        + robot internal theta
                ↓
external velocity controller on Windows
                ↓ strict SSH JSONL, 10 Hz
robot-side ROS 2 bridge
                ↓ /middleware/manual_control_cmd_vel
juxie_chassis cmd timeout / VCU enforcement
                ↓ CANopen
left/right wheel drives
```

网页只提交二维码 ID，不提交速度。Windows 控制器计算速度；机器人桥再次校验和限幅；`juxie_chassis` 执行自身限幅、斜坡、0.5 秒命令超时和 VCU约束。异常最终调用现有 `/disable`。

## 3. 前置条件

`Go to` 只在以下条件同时满足时进入外部控制：

- 机器人已经通过地面二维码初始化；
- Mid-360 连续 `TRACKING` 至少 0.5 秒；
- 外部位置、内部航向和机器人桥遥测均 fresh；
- 底盘已显式使能；
- VCU急停和前后碰撞条均未触发；
- 当前安全状态不是 `ALARM`；
- 目标二维码位于当前有效围栏内；
- 没有另一个活动控制任务；
- 当前控制器、桥和底盘均为零速度；
- 当前只有一台已确认身份的机器人。

不满足任一条件时拒绝运动，不自动放宽门槛。

## 4. 状态机

```text
READY
  ↓ Go to
EXTERNAL_TURN
  ↓ heading error ≤ 12°
EXTERNAL_APPROACH
  ↓ target QR detected or distance ≤ 0.35 m
QR_CREEP
  ↓ fresh target QR + QR pose error ≤ 0.12 m + QR/LiDAR discrepancy ≤ 0.30 m
FINAL_ALIGN
  ↓ chassis command/odometry linear and angular speeds zero for 0.5 s
ARRIVED

Any active state ── failure/manual stop/ALARM ──→ STOPPING
STOPPING ── zero confirmed + /disable confirmed ──→ STOPPED_DISABLED
```

### 4.1 EXTERNAL_TURN

- `linear.x = 0`；
- 仅根据目标方向误差产生 `angular.z`；
- 最大角速度 `0.12 rad/s`；
- 航向误差不超过 12° 才进入前进阶段；
- 旋转期间若出现明显平移，停止并记录 `UNEXPECTED_TRANSLATION`。

### 4.2 EXTERNAL_APPROACH

- 最大线速度 `0.08 m/s`；
- 最小有效线速度 `0.03 m/s`；
- 最大角速度 `0.10 rad/s`；
- 航向误差超过 25° 时线速度立即为零并回到 `EXTERNAL_TURN`；
- 距目标不超过 0.35 m 或 fresh 检测到目标二维码后进入 `QR_CREEP`。

### 4.3 QR_CREEP

用户确认爬行最大线速度为 `0.05 m/s`。这一阶段：

- 最大线速度 `0.05 m/s`；
- 最大角速度 `0.06 rad/s`；
- 速度随目标距离按比例下降，不以固定 0.05 m/s冲到终点；
- fresh `/agv/result` 用于确认二维码 ID 和机器人二维码定位位置；
- 运动位置主反馈仍为固定 Mid-360；
- 目标二维码 fresh、二维码计算的机器人位置距目标不超过0.12 m，且该位置与Mid-360
  跟踪位置相差不超过0.30 m时，立即输出零速度并进入 `FINAL_ALIGN`；
- 距离已满足但目标二维码仍未识别时保持零速度，不能宣告到达。

### 4.4 FINAL_ALIGN（二维码到达确认）

`FINAL_ALIGN` 保留为内部/API兼容状态名，网页显示为“二维码确认”。二维码地图中的
`yaw` 是地图元数据，不是机器人必须达到的固定车身朝向。同一个二维码允许机器人以
不同朝向完成定位；下一条运动指令根据当时的真实 `robot_theta` 和新目标位置重新计算
行驶方向。

- `linear.x = 0`；
- `angular.z = 0`，不得为了匹配二维码地图 `yaw` 继续旋转；
- 目标二维码必须已经 fresh 识别；
- 二维码计算的机器人位置距离目标中心不超过0.12 m；
- Mid-360位置只作同一目标一致性检查，与二维码位置差不得超过0.30 m；
- 机器人内部连续 `theta` 仅作为当前真实姿态保留给下一条指令，不参与本次到达判定；
- 底盘实际/指令线速度均不超过0.01 m/s，实际/指令角速度均不超过0.01 rad/s，
  并保持0.5秒后进入 `ARRIVED`；
- 静止判定不使用Mid-360瞬时速度，避免固定机器人因点云中心抖动无法到达。

### 4.5 ARRIVED

- 连续发送至少 5 帧零速度；
- 停止活动速度流；
- 正常到达不调用 `/disable`，底盘保持使能；
- 网页显示目标、最终距离、二维码 ID、当前机器人朝向和到达状态；
- 新任务必须再次明确点击 `Go to`。

## 5. 控制律

```text
dx = target_x - robot_x
dy = target_y - robot_y
distance = hypot(dx, dy)
desired_heading = atan2(dy, dx)
heading_error = wrap(desired_heading - robot_theta)

angular_z = clamp(k_heading * heading_error,
                  -angular_limit,
                  +angular_limit)

linear_x = clamp(k_distance * (distance - final_distance),
                 minimum_speed,
                 maximum_speed)
```

初始参数：

| 参数 | 值 |
|---|---:|
| `k_heading` | 0.8 |
| `k_distance` | 0.35 |
| approach 最大线速度 | 0.08 m/s |
| QR creep 最大线速度 | 0.05 m/s |
| 最终距离 | 0.12 m |
| 转向进入容差 | 12° |
| 重新转向阈值 | 25° |
| 到达静止保持 | 0.5 s |
| 控制频率 | 10 Hz |

所有值存入 `work/config/mount_v2_external_guidance.json`，后端启动时严格验证有限值、正范围和相互关系。

## 6. 速度命令合同

Windows 到机器人桥的命令：

```json
{
  "kind": "manual_velocity",
  "sequence": 123,
  "linear_x_mps": 0.05,
  "angular_z_radps": 0.03,
  "valid_for_s": 0.20
}
```

桥必须验证：

- `sequence` 是严格递增的非布尔整数；
- 所有数值有限；
- `|linear_x_mps| ≤ 0.08`；
- `|angular_z_radps| ≤ 0.12`；
- 不接受横移；
- `0 < valid_for_s ≤ 0.25`；
- 当前存在同一活动任务；
- VCU安全输入正常；
- 命令超时立即发布零速度；
- 非法或过期帧不执行并进入停止链。

机器人桥以 10 Hz 发布 `/middleware/manual_control_cmd_vel`。桥 EOF、心跳超过 0.75 秒或活动控制异常时，先发布零速度，再调用 `/disable`。

## 7. 运动合理性监控

- 发出正线速度后 1.0 秒内，Mid-360平面位移至少 0.02 m，否则 `COMMAND_NOT_EXECUTED`；
- 实际速度不得显著超过当前命令限幅；
- 机器人不能持续向目标反方向运动；
- 距目标连续增加超过 1.0 秒则停止；
- 原地转向阶段平移超过 0.03 m则停止；
- 单帧位置跳变或身份冲突立即停止；
- 控制计算出现 NaN/Inf立即停止。

## 8. 围栏和预测

每周期计算 0.5 秒预测位置：

```text
predicted_xy = current_xy + velocity_xy * 0.5
```

当前中心或预测中心不在有效围栏时：

1. 下一帧线速度和角速度均为零；
2. 进入 `STOPPING`；
3. 调用 `/disable`；
4. 记录 `PREDICTED_GEOFENCE_EXIT` 或 `GEOFENCE_ALARM`。

外部引导不得为了返回二维码穿越有效围栏。

## 9. 二维码处理

- 目标二维码 fresh 但二维码位置尚未进入0.12 m时仍处于 `QR_CREEP`；
- 目标二维码 fresh 且二维码位置进入0.12 m后立即停止外部引导并进入二维码确认；
- 识别到其他已知二维码只用于校验/修正，不改变活动目标；
- QR位置与Mid-360位置差超过 0.30 m时停止，记录 `QR_LIDAR_CONFLICT`；
- `/location.score` 只作诊断，不替代 `/agv/result` fresh证据；
- 目标二维码未被识别时可以接近到0.12 m，但不能宣告 `ARRIVED`，应零速度等待或超时停止。
- 二维码表中的 `yaw` 不作为外部引导的终点航向；fresh二维码读取提供的实时
  `robot_theta` 才是下一条运动指令的初始朝向。

## 10. 网页增量

右侧控制区增加：

- 控制模式：`MID360_DIRECT`；
- 阶段：转向/接近/二维码爬行/二维码确认；
- 当前目标距离；
- 航向误差；
- 当前线速度/角速度命令；
- fresh二维码 ID；
- 停止原因。

地图增加当前期望航向短箭头。选择二维码仍不触发运动，只有 `Go to` 才启动。

## 11. 停止条件

以下任一情况立即零速度，随后 `/disable`：

- 用户点击停止；
- 围栏 `ALARM`；
- 预测越界；
- Mid-360不是 `TRACKING`；
- 跟踪不可信持续超过 0.5 秒；
- 雷达或桥遥测过期；
- VCU安全异常；
- QR/Mid-360冲突；
- 航向不可用；
- 控制命令非法或过期；
- 命令未被执行；
- 实际运动方向错误；
- 控制任务超时；
- SSH桥断开。

## 12. 递增现场验证

1. 纯单元测试和合成轨迹，不访问机器人；
2. 机器人保持失能，只计算并显示速度；
3. 机器人使能但只发布零速度；
4. 原地旋转最多 10–15°；
5. 直行约 0.10 m；
6. 返回起点；
7. QR13附近到QR21短路线；
8. 目标二维码重新识别与0.05 m/s爬行；
9. 最终位置/航向到达；
10. 网页手动停止；
11. 静止临时围栏 `ALARM → zero → /disable`。

每级必须保存命令、实际位置、速度、航向、安全状态和停止结果。任一级失败，不进入下一级。

## 13. 完成标准

- 外部控制不调用 `/pose_nav` 或导航 `MoveCtrl`；
- 所有非零命令均来自通过验证的活动状态机；
- 线速度从不超过 0.08 m/s，QR爬行从不超过 0.05 m/s；
- 桥端再次限幅且具备0.25秒命令有效期；
- 心跳/跟踪/围栏/VCU故障均能零速度并底盘失能；
- 机器人可从QR13附近受控到达QR21；
- 目标二维码重新识别但二维码位置误差仍大于0.12 m时继续低速靠近；
- fresh识别目标二维码、二维码位置≤0.12 m、QR/LiDAR差异≤0.30 m、底盘cmd/odom
  线速度≤0.01 m/s且角速度≤0.01 rad/s保持0.5秒；
- 到达时不强制改变车身朝向，当前真实yaw由下一条运动指令继续使用；
- 正常到达保持使能，异常停止保持失能；
- 现有180项测试不退化，并新增控制律、协议、状态机、API、网页和现场证据测试；
- 功能在现场验收前不合并到 `main`，不替换正式8766服务。
