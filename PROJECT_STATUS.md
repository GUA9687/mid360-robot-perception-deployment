# Mid-360 项目状态

更新时间：2026-08-29

## 已完成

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
| 当前分支 | `main`，tracker/geofence/alarm 已本地合并 |
| 正式项目根 | `C:\CODE\mid360雷达` |
| 跟踪状态码 | `0 UNINITIALIZED / 1 TRACKING / 2 COASTING / 3 LOST / 4 IDENTITY_UNCERTAIN` |
| 跟踪 v2 验收 | QR18→QR21 为 499/500 TRACKING，跨度 2.761 m，最大跳变 9.71 cm |
| 围栏报警验收 | 临时测试围栏触发一次报警；生产围栏恢复后 NEAR_BOUNDARY、alarm=false |
| 监控网页 | 默认 `0.0.0.0:8766`，本机/LAN 和 demo/live 验收通过，无机器人控制路由 |
| 固定场景底图 | 405 格：LOW 58 / MEDIUM 212 / HIGH 135；雷达 `(1.458,-1.078) m` |

## 当前唯一下一步

跟踪、围栏、页面报警、局域网网页和固定背景真实场景底图已完成。合并后正式 live 服务的机器人定位 score 已恢复到约 0.999，页面在 QR13 附近显示 TRACKING/NEAR_BOUNDARY；后续由现场需求决定继续调整底图、报警形式或控制适配器。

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
