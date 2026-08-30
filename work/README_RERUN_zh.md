# Mid-360 Rerun 查看器（只读）

该原型只读取本地离线文件，或通过 ROS `lookupNode` / `requestTopic` 建立 TCPROS 点云读取连接。它不会发布 ROS 消息、调用服务或控制机器人。默认时间窗为 500 ms，默认每 5 帧更新一次稠密层。

先在工作区根目录使用已准备的 Rerun 虚拟环境。以下命令中的 `--max-frames 0` 表示离线文件播放全部帧；实时 native/web 模式则持续读取。为了避免无限增长的 RRD，**实时 RRD 必须显式给出正数 `--max-frames`**；离线 RRD 可以使用默认的 `0` 播放归档全部帧。

## 离线 RRD（推荐复现）

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode rrd `
  --output-rrd outputs\pointcloud\mid360_rerun_playback.rrd
```

此模式只写出 RRD；可由控制端随后用 Rerun 打开检查。

程序的最终 JSON 会输出 `frame_limit` 与 `source_bound`：归档全部播放时为 `null` / `all_saved_frames`，显式限制时为该正整数 / `max_frames`。

## 本机 Rerun Viewer

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode native --max-frames 0
```

原生和 Web 模式使用受程序拥有、任务结束后自动终止的 Rerun CLI 子进程。默认可执行文件是已验证的 `work\tools\rerun-0.36.3\rerun.exe`；可用 `--rerun-exe PATH` 显式替换，但路径必须指向已有文件。

有限播放结束、异常或 Ctrl+C 清理时，程序按固定顺序关闭：先关闭点云 source，再执行 Rerun SDK 的 `rr.disconnect()` 以冲刷/关闭 gRPC 连接，最后终止其拥有的 Rerun CLI 子进程。即使 `disconnect()` 本身报错，子进程清理仍会继续。

如果子进程已经通过 loopback 就绪检查、但 SDK 的 `connect_grpc()` 随后失败，程序会在该启动函数内立即终止该子进程后再上抛错误；不会把尚未返回给主循环的监听进程遗留在后台。

该原型固定将 Rerun gRPC 和 Web 服务绑定到 `127.0.0.1`，不提供公网/局域网 bind 选项，因此不应出现 Windows Firewall 的公网监听提示。默认 gRPC 端口是 `9876`（可用 `--grpc-port` 调整）；native 命令会包含受控的端口、内存、`--hide-welcome-screen` 与 Rerun 0.36.3 对应的 `--expect-data-soon` 参数。

## Web Viewer

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode web --web-port 9090 --hold-seconds 60
```

加入 `--no-open-browser` 可避免自动打开浏览器。有限离线播放结束后，`--hold-seconds` 用于保留 Web 服务；实时读取期间程序自然保持运行。

Web 模式会在 CLI 中使用 `--web-viewer`；加入 `--no-open-browser` 时改用 `--serve-web`，并把应用端 `--web-port` 映射为 Rerun 0.36.3 的 `--web-viewer-port`，仍只绑定到回环地址。程序以条件式 TCP 轮询确认 gRPC 端口已就绪后，才通过 `rerun+http://127.0.0.1:<grpc_port>/proxy` 连接 SDK；这不是固定延时。

最终 JSON 会给出 `bind`、`rerun_exe`、`grpc_uri`（Rerun gRPC 连接 URI）、`web_url`（本地 `http://127.0.0.1:<web_port>`）和 `web_port`。不要将 `grpc_uri` 当作浏览器地址；RRD 模式的服务字段为 `null`，native 模式没有 Web URL/port。

## 实时只读模式

不提供 `--sequence` 即进入实时模式；下例仍只读 `/livox/lidar`：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --mode native `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

若需采集有限的实时 RRD，必须明确设置帧上限，例如：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --mode rrd --output-rrd outputs\pointcloud\mid360_live_60frames.rrd `
  --max-frames 60
```

常用校准文件均有默认值；如激光雷达支架移动，显式传入重新标定的 `--transform`，并同时提供匹配的 `--background`。可以使用 `--motion-json PATH` 覆盖动作确认标注；若该文件路径不存在，程序不记录该静态标注。

## 单机器人逐帧跟踪

跟踪默认启用，并从 `--motion-json` 的 `after_move.center_median_xyz_m` 读取初始 XY。也可以显式指定：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode rrd --output-rrd outputs\pointcloud\tracking.rrd `
  --initial-robot-x -1.4341 --initial-robot-y -1.5858
```

常用参数：

- `--robot-gate-m`：预测位置到候选的最大平面关联距离，默认 0.50 m。
- `--robot-max-missed`：允许短时预测而没有测量的最大帧数，默认 5。
- `--robot-grid-m`：候选的 XY 连通网格大小，默认 0.15 m。
- `--disable-robot-tracking`：完全保留旧的背景/raw/dense/foreground 行为，不要求初始位置。

状态码：`0=UNINITIALIZED`、`1=TRACKING`、`2=COASTING`、`3=LOST`、`4=IDENTITY_UNCERTAIN`。COASTING 只显示预测中心，不沿用旧机器人点；LOST 不输出中心、包围盒或补偿点；IDENTITY_UNCERTAIN 表示检测到身份冲突，不能把该位置用于安全结论。

新增图层：

- `world/robot/current_points`：当前有效机器人候选点，橙红色。
- `world/robot/box`：平滑包围盒。
- `world/robot/center`：滤波中心。
- `world/robot/trajectory`：有长度上限的中心轨迹。
- `world/robot/compensated_500ms`：绿色机器人补偿点。

绿色层只平移已关联的机器人点，绝不平移墙、地面、围栏或蓝色全场密集层。第一版只补偿平移，不估计偏航旋转。

## Stone Soup v2 与虚拟围栏

旧 α-β 跟踪器继续作为默认回归基准。显式加入 `--tracker stonesoup-v2` 才启用 Stone Soup Kalman、Mahalanobis 门控和身份冲突状态。虚拟围栏必须同时显式给出配置文件，因此不会在旧命令中被意外开启：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --mode native `
  --tracker stonesoup-v2 `
  --initial-robot-x 1.03 --initial-robot-y 1.61 `
  --transform outputs\pointcloud\mount_v2_ground_frame_transform.json `
  --background outputs\pointcloud\mount_v2_empty_background_10cm_p50.npz `
  --map-transform outputs\pointcloud\mount_v2_ground_to_training_map_transform.json `
  --geofence-config work\config\mount_v2_geofence.json `
  --alarm-events outputs\pointcloud\mount_v2_alarm_events.jsonl
```

安全图层位于 `training_map/safety/*`，单位为米；原始围栏和扣除机器人包络/标定余量后的有效围栏同时显示。报警事件以 JSONL 追加写入。确认或消音不会修改几何状态，首版也不会自动发送急停或 goto。

## 局域网监控网页

网页与 Rerun 并行使用。网页负责二维俯视、实时状态、围栏编辑、报警和机器人控制；Rerun 负责完整三维诊断和 RRD 回放。

无需雷达/机器人即可启动演示：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_web_server.py --demo
```

默认监听 `0.0.0.0:8766`，启动时打印本机和局域网访问地址。页面已经接入停止、解除停止、二维码选择和 Go to 控制。

实时模式使用现有 mount-v2 工件和严格 SSH prior：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_web_server.py --live
```

如果项目路径、雷达地址或机器人 SSH 文件不同，使用 `--help` 查看相应覆盖参数。网页围栏保存会在正式 JSON 同目录创建备份和审计 JSONL；拖动中的预览不会修改正式围栏。

### 固定背景真实场景底图

网页 live 模式会从 mount-v2 空场稳定背景生成 10 cm 二维占据格，过滤地面/天花板，并按 LOW/MEDIUM/HIGH 三种高度显示固定结构。底图通过 `GET /api/site-map` 单独读取，WebSocket 每帧只发送版本，不重复发送 cells。

雷达位置来自 `ground_to_training_map` 变换的平移，页面显示“雷达”图标和坐标；右侧机器人面板和当前圆点使用固定 UI 名称“机器人”，tracking JSON 不增加 display_name。雷达或固定场景长期变化后，需要重新采集/生成背景并重启 live 服务；系统不会在线把静止机器人学习进底图。
