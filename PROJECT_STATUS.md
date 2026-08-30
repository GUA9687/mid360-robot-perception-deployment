# Mid-360 项目状态

更新时间：2026-08-30

## 已完成

### Phase 17 二维码参考点联合标定与多轮路线回归（已合并运行）

- 7个稳定窗口覆盖QR12/13/21/18、4个非共线二维码和178.4° yaw跨度；raw中心RMSE12.33 cm，联合校正RMSE2.37 cm、P95 3.78 cm、最大4.05 cm。
- 逐窗口留出RMSE3.54 cm、最大5.45 cm，通过5/8 cm部署门；生产版本`mount-v2-reference-v1`，不修改QR注册表、固定底图或用户围栏。
- live快照同时保留raw centroid和`CALIBRATED_BASE`；QR18现场从raw约`(-1.97,-0.92)`校正到约`(-1.99,-1.00)`，与内部底盘厘米级一致。
- 去掉重复高CPU SSH `/location` prior，复用control bridge telemetry；机器人端少一个约28% CPU的ROS2 Python进程。
- 新增1.0 s有界速度租约、watchdog gap诊断、direct-stop缓存清理、4 s QR_ACQUIRE、bottom停止确认、odom增量yaw和yaw相位回退。
- 候选回归：QR13原地ARRIVED、QR13→QR12完整ARRIVED；QR12→QR21在约14 cm处因远距离TRACKING_LOST正确失能停止。困难QR11/14/17按条件门未强行运行。
- 现场累计发现并TDD修复9类时序/控制问题；完整299项、compileall、JS和diff通过。
- 机器人高负载连接恢复风暴最终通过受控重启清理；启动期`auto_enable`曾短暂使能，已立即底层disable。正式8766 PID5536在现有浏览器WebSocket下ONLINE/generation1/reconnect0；最终机器人QR21、score约0.999、QR_STRONG/TRACKING/INSIDE，enabled=false、cmd/odom线角速度0、VCU安全。

### Phase 16 Go to刷新与任务后保持使能（已合并运行）

- 网页点击确实会发送Go to；旧故障是0.25 s刷新与0.25 s速度TTL无调度余量，远端watchdog会零速并disable。
- 控制刷新改为0.10 s，速度TTL为0.50 s；远端桥进程回收阈值为5.0 s，失联时仍先在0.50 s零速失能，不重放旧速度、不自动重新使能。
- 高频heartbeat/manual velocity不再逐帧回成功ACK，低频命令和错误仍回传；本地遥测阈值调为5.0 s以容纳LiDAR计算相位，远端物理失效保护不变。
- `can_goto`现在同时要求底盘enabled、VCU safe和二维码已初始化；解除停止回执期间按钮保持不可用，不再出现按钮可点但服务端`CHASSIS_NOT_READY`。
- 8876从QR13到QR12完整运行：桥始终generation1/reconnect0，经过转向、接近、二维码搜索和score hold后ARRIVED，score约0.9975。
- ARRIVED后连续5秒保持enabled=true且cmd/odom线角速度全0；随后手动停止正确变为STOPPED_DISABLED、enabled=false、VCU无故障。
- 完整280项测试、compileall、JS和diff检查通过；机器人端脚本已加入WebSocket计算抖动回归。
- main已到`bc64620`，正式8766在现有浏览器WebSocket负载下连续30秒保持ONLINE/generation1/reconnect0；正式QR12 Go to进入ARRIVED并保持使能零速，最终人工Stop后失能零速。

### Phase 15 控制桥自动重连 Supervisor（已合并运行）

- `SshRobotBridgeClient` 已改为单supervisor所有的generation-safe SSH生命周期，采用0.5/1/2/5 s退避。
- 断线先原子清除期望速度，新generation不继承旧速度、sequence、goto、QR搜索或enable。
- Reconnect generation必须连续3帧`disabled + cmd/odom zero + VCU safe`才ONLINE；enabled/motion只zero+disable，永不自动enable。
- 机器人端bridge无论active/idle都在0.75 s heartbeat超时后退出，防止空闲半开SSH孤儿。
- 网页/API已增加bridge状态、generation、reconnect count、retry和last disconnect诊断，非ONLINE按钮fail-closed。
- 269项完整回归、连续线程测试、四项安全变异、compileall、JS和diff check通过。
- 8876已完成3次真实control SSH中断：generation1→4、reconnect0→3，每轮经BACKOFF/WAITING_TELEMETRY/WAITING_SAFE_TELEMETRY回到ONLINE，底盘始终失能零速。
- 远端bridge每轮收敛为1，8876关闭后自动收敛为0；无孤儿、无旧速度重放、无自动enable。
- desktop/390x844/WebSocket/console验收通过，ignored证据为`phase15_bridge_reconnect_acceptance.json`。
- main已fast-forward到`a3b7f1a`，正式8766 PID40788运行supervisor ONLINE/generation1/reconnect0。
- 首轮正式Stop从READY经无必要的`stop_navigation`串行等待者超过3 s，虽最终安全失能但不满2 s门。TDD修复READY/ARRIVED直接底层disable后，复验1.107 s回到STOPPED_DISABLED。
- 正式页面曾因LiDAR与bridge异步相位出现50样本中26次误报OFFLINE；改用supervisor ONLINE+bridge.healthy权威新鲜度后，50/50 connection ONLINE、can_enable 50/50可用。
- 正式不带Go to的Enable/Stop验收通过，全程cmd/odom线角速度0，最终enabled=false、VCU safe、远端bridge数为1。
- 合并后完整272项、compileall、JS、diff、evidence和生产代码敏感信息扫描通过。

### Phase 14 身份拒绝与二维码局部精定位（已合并运行）

- 新增 `QR_STRONG / PRIOR_STRONG / PRIOR_WEAK / NONE` 身份锚点；无锚和弱锚在 LOST 后不得重建机器人 ID，人形外形候选只作软相容性成本。
- 930 帧无锚动态回放为 0 TRACKING；QR 强锚正样本在 QR21/13/12/18 为 99% TRACKING，碎裂点保守拒识而不接管其他候选。
- 网页已显示内部 x/y/yaw/score、定位年龄、QR fresh、身份锚点/原因和搜索阶段。
- QR score 合格线为 `>=0.90`，用固定入口0.50 s验收窗口；真实 QR21 用6个约10 Hz样本进入 ARRIVED，没有非零速度命令。
- 差速纵向 `+3/-3/+6/-6/+9/-9 cm` 实机验收全部通过；最大目标误差约6.84 mm，最大回原点误差约9.91 mm，全程 `linear.y=0` 且 `angular.z=0`。
- 横向残差证据中位数约1.15 cm，低于3 cm门限，所以实机横向旋转正确标记为 `NOT_APPLICABLE`，未发送旋转命令。
- 现场发现并修复了3个时序/失效问题：10 Hz窗口边界丢入口样本、使能回执前旧遥测竞态、SSH桥超时后网页继续显示旧在线状态。桥超时现在锁存 `BRIDGE_TIMEOUT / STOP_FAILED`，恢复后只有确认失能零速才转回 `STOPPED_DISABLED`。
- 纵向单点超时由5 s调整为7 s：±9 cm两端扣除1.5 cm容差后仍需15 cm运动，在3 cm/s下理论最短即5 s，新配置强制额外至少1 s加速/调度余量。
- 完整验证为249项测试、Python编译、JS语法、desktop/390x844真实浏览器和WebSocket重连全通过；控制台无 warning/error。
- 人员负样本按用户指令延后到最后单独采集，不阻塞本次合并；当前不宣称已完成人员分类数据集验收。

### Phase 13 底盘停止与二维码归位（已合并运行）

- main `c806d26` 已实现底盘停止、二维码注册表、机器人ROS桥、严格SSH、控制状态机、受限API、地图二维码和右侧Go to/停止/解除停止UI。
- 离线/模拟/浏览器验证为201项测试全通过；机器人静止stop/disable/enable闭环通过。
- 原生MoveCtrl/`/pose_nav`路线不可用后，方案2固定Mid-360直接低速速度闭环已完成分级运动验证。
- 功能已fast-forward到main并重启正式8766；机器人最终底盘失能、线角速度均为0。
- QR21人工重新对准后fresh识别成功：二维码位置误差7.7 mm、score 0.99976、当前yaw约1.4974 rad；二维码地图yaw不再作为固定终点朝向。
- 无运动ARRIVED验收通过：30帧Mid-360中29帧TRACKING，QR/LiDAR差异0.119 m；0.51秒内两次决策均为零速度并从二维码确认进入ARRIVED，发布命令0。
- 机器人IP切换后的prior HostKeyAlias已贯通；正式8766为LiDAR ONLINE、prior FRESH、TRACKING，运行用户最新 `mount-v2-web-0002` 围栏且当前INSIDE/alarm=false。

- 确认外部 ROS 1 主机稳定发布 `/livox/lidar`，约 10 Hz、约 2 万点/帧。
- 保存首帧点云和第一份 rosbag，并验证离线回放和 NPZ 往返。
- 采集 300 帧空场数据，共约 600 万点。
- 建立 5 cm/70% 和 10 cm/50% 两套体素背景；10 cm/50% 作为当前研发基线。
- 完成单帧背景差分、100 帧持续占据差分和候选聚类。
- 根据机器人换位前后约 1.423 m 的随动性，确认机器人候选身份。
- 拟合地面并建立右手 Z-up 的 `mid360_ground` 坐标系，雷达高度约 1.791 m。
- 实现 Rerun 原生/Web/RRD 管线：单帧、500 ms 密集层、背景、前景、换位标注和诊断曲线。
- 生成并验证完整 100 帧 RRD；最终版查看器测试和有限实时运行均已通过。
- 将正式项目迁移到 `C:\CODE\mid360雷达`，并重建项目 Python 环境。
- 初始化本地 Git `main`，基线提交为 `537e558`；大型工件由 `.gitignore` 和 manifest 管理。
- 已从新项目根启动持续 Rerun；Python 与 Rerun 命令行均使用新路径，旧项目根进程为零。
- 实现二维候选、显式种子、α-β 单目标跟踪、COASTING/LOST 状态机、机器人轨迹和包围盒。
- 实现只针对已关联机器人点的 500 ms 平移补偿层，原始全场点云保持不变。
- 两段静止 100 帧序列均达到 99% 跟踪覆盖率；换位前中心跨度改善约 40.67%，换位后改善约 48.68%。
- 生成两个带 28 个实体路径的跟踪 RRD，并通过完整性和离线视觉检查。
- 只读核验机器人二维码地图：活动 `agv_code_reader_node` 加载 7 个世界坐标，原点为 `00000013=(0,0)`；配置、ROS 参数、源码和启动日志一致。
- 配置工具从 `172.20.0.47` 导出的地图/二维码与 SSH 直接读取文件哈希及内容完全一致：5 站点、8 路径、7 二维码。
- 安装受来源 IP 和 restrict 限制的专用 root SSH key，免密码 BatchMode 验证通过；密码和私钥内容未进入项目或 Git。
- 接入 Stone Soup 1.9.1 Kalman/Mahalanobis 跟踪、身份冲突状态和严格 SSH `/location` 弱先验；QR18→QR21 同步现场验收为 499/500 TRACKING。
- 实现 Shapely 虚拟围栏、机器人包络、标定余量、预警/报警/恢复迟滞、JSONL 事件和 Rerun safety 图层。
- 实现局域网 FastAPI/Canvas 操作网页：demo/live、实时点云关键点、机器人/轨迹、围栏编辑和一次性页面报警通知。
- 实现 mount-v2 固定背景真实场景底图：405 个三高度占据格、独立 `/api/site-map`、雷达位置和机器人 UI 标签。

## 当前基线

| 项目 | 当前值 |
|---|---|
| 雷达数据源 | `http://192.168.61.20:11311/` 的 `/livox/lidar` |
| ROS 发布节点 | `/livox_lidar_publisher2` |
| 单帧频率 | 约 10 Hz |
| 单帧有效点数 | 约 1.8 万 |
| 密集窗口 | 500 ms，约 9 万到 11 万点 |
| 世界坐标 | 右手系、Z 轴向上、单位米 |
| Rerun | CLI/SDK 0.36.3，绑定 `127.0.0.1` |
| 当前模式 | 外部监控与报警；报警不会自动控制机器人 |
| 当前分支 | `main`，Phase 14已本地fast-forward合并 |
| 完整测试 | 250/250，加Python/JS/diff/browser验证 |
| 正式项目根 | `C:\CODE\mid360雷达` |
| 跟踪状态码 | `0 UNINITIALIZED / 1 TRACKING / 2 COASTING / 3 LOST / 4 IDENTITY_UNCERTAIN` |
| 跟踪 v2 验收 | QR18→QR21 为 499/500 TRACKING，跨度 2.761 m，最大跳变 9.71 cm |
| 围栏报警验收 | 临时测试围栏触发一次报警；生产围栏恢复后 NEAR_BOUNDARY、alarm=false |
| 监控网页 | 默认 `0.0.0.0:8766`，本机/LAN 和 demo/live 验收通过，无机器人控制路由 |
| 固定场景底图 | 405 格：LOW 58 / MEDIUM 212 / HIGH 135；雷达 `(1.458,-1.078) m` |

## 当前唯一下一步

Phase 14已合并到`main`，合并后250项完整测试通过，正式8766已重启且机器人失能零速。后续非阻塞任务是在现场有人配合时采集人员负样本，用于软相容性权重标定；无/弱锚不重建ID的保守安全合同不变。

完成标准：

- 正式运动序列为 300 帧、29.90 秒、600 万点、约 10.000 Hz。
- 299/300 帧 TRACKING，覆盖率 99.67%，无 COASTING/LOST。
- 平面轨迹跨度约 2.48 m，补偿中心误差 P95 约 1.87 cm。
- 默认 0.5 s 窗口改善中位数约 1.35%，78.69% 窗口为正改善。
- 同一数据在 1.0 s/1.5 s 窗口中位改善约 5.01%/10.59%，证明低速情况下窗口长度决定可见拖影幅度。
- 本地功能分支已 fast-forward 合并到 `main`，合并后全套 84/84、定向 50/50 和正式运动 RRD 校验通过。
- Stone Soup v2 同步现场路线 QR18→QR21 为 499/500 TRACKING、0 COASTING/LOST、跨度 2.761 m、最大跳变 9.71 cm，验收通过。
- 虚拟围栏的 INSIDE/NEAR_BOUNDARY/OUTSIDE_PENDING/ALARM/TRACK_UNCERTAIN、0.30 s 报警迟滞和 1.00 s 恢复迟滞均已实现。
- 真实报警用静止机器人加临时测试围栏触发，未让机器人驶出物理围栏；生产围栏恢复后为 NEAR_BOUNDARY、alarm=false。

## 已知限制和注意点

- 当前前景仍含围栏、墙面和非重复扫描残留；显式位置门控用于防止跳到远处残留簇。
- 机器人平移补偿已完成 300 帧连续运动验收；默认 0.5 s 低延迟层改善较小，1.0～1.5 s 对低速运动更明显。
- 2026-08-28 的 50 帧实时 smoke 在旧种子附近没有找到机器人，状态保持 UNINITIALIZED；说明机器人当前不在该已确认位置或当前场景已变化，不能自动猜测新身份。
- `mount_v2_ground → training_map` 已建立，但首版 XY RMSE 约 6.52 cm，紧边界判断必须保留至少 15 cm 标定余量。
- 同型多机器人遮挡后的 ID 保持不属于当前阶段。
- Rerun Web Viewer 受浏览器/Wasm 内存限制，不应无限保留历史。
- 任何机器人停止、归位或速度控制都需要新的明确授权和独立接口验证。

## 关键交付物

- `outputs/pointcloud/mid360_empty_30s_frames.npz`
- `outputs/pointcloud/mid360_empty_background_10cm_p50.npz`
- `outputs/pointcloud/mid360_ground_frame_transform.json`
- `outputs/pointcloud/mid360_robot_motion_confirmation_world.json`
- `outputs/pointcloud/mid360_rerun_robot_moved_100frames.rrd`
- `outputs/pointcloud/mid360_robot_tracking_before_100frames.rrd`
- `outputs/pointcloud/mid360_robot_tracking_after_100frames.rrd`
- `outputs/pointcloud/mid360_robot_tracking_static_metrics.json`
- `outputs/pointcloud/mid360_robot_continuous_motion_retake_30s_frames.npz`
- `outputs/pointcloud/mid360_robot_continuous_motion_retake_30s_tracking.rrd`
- `outputs/pointcloud/mid360_robot_motion_compensation_metrics.json`
- `outputs/robot_qr_map_coordinates.json`
- `outputs/robot_ssh_access_setup.json`
- `outputs/robot_export_172.20.0.47/export_summary.json`
- `outputs/robot_export_172.20.0.47/comparison.json`
- `outputs/Mid360_Rerun_使用说明.md`
- `outputs/pointcloud/mount_v2_tracker_v2_regression.json`
- `outputs/pointcloud/mount_v2_tracker_v2_live_validation.json`
- `outputs/pointcloud/mount_v2_geofence_live_validation.json`
- `work/config/mount_v2_geofence.json`
- `outputs/pointcloud/mount_v2_web_dashboard_validation.json`
- `work/mid360_web_server.py`
- `work/web/index.html`
- `outputs/pointcloud/mount_v2_static_site_map_validation.json`
- `work/mid360_static_site_map.py`
