# Mid-360 项目状态

更新时间：2026-08-27

## 已完成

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
| 当前模式 | 只读感知，不控制机器人 |
| Git 基线 | `537e558 chore: establish canonical Mid-360 project baseline` |
| 正式项目根 | `C:\CODE\mid360雷达` |

## 当前唯一下一步

将已确认的机器人持续聚类接入每帧 Rerun 输出，并根据机器人轨迹对 500 ms 点云进行第一版平移补偿。

完成标准：

- 每帧输出一个稳定的机器人候选中心、包围盒、置信状态和点数。
- 机器人静止时中心抖动可量化。
- 机器人移动时，补偿后的 500 ms 点云拖影明显小于未补偿层。
- 原始层和未补偿密集层继续保留，便于对照。
- 不引入机器人控制、神经网络或多目标 ID。

## 已知限制和注意点

- 当前前景仍含围栏、墙面和非重复扫描残留；持续聚类尚未接入实时输出。
- 当前 500 ms 密集层未做运动补偿，移动目标会拖影。
- 世界 Z 已与地面对齐，但 X/Y 尚未与二维码地图航向对齐。
- 同型多机器人遮挡后的 ID 保持不属于当前阶段。
- Rerun Web Viewer 受浏览器/Wasm 内存限制，不应无限保留历史。
- 任何机器人停止、归位或速度控制都需要新的明确授权和独立接口验证。

## 关键交付物

- `outputs/pointcloud/mid360_empty_30s_frames.npz`
- `outputs/pointcloud/mid360_empty_background_10cm_p50.npz`
- `outputs/pointcloud/mid360_ground_frame_transform.json`
- `outputs/pointcloud/mid360_robot_motion_confirmation_world.json`
- `outputs/pointcloud/mid360_rerun_robot_moved_100frames.rrd`
- `outputs/Mid360_Rerun_使用说明.md`
