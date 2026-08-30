# Mid-360 Rerun 使用说明

Rerun 用于查看三维点云、机器人候选、轨迹、补偿结果和虚拟围栏。Viewer 本身只读取点云和本地工件，不向 ROS 发布控制消息。

完整说明见 [work/README_RERUN_zh.md](../work/README_RERUN_zh.md)。

## 打开已有 RRD

```powershell
work\tools\rerun-0.36.3\rerun.exe `
  outputs\pointcloud\mid360_rerun_robot_moved_100frames.rrd `
  --bind 127.0.0.1 --memory-limit 2GB
```

## 实时原生 Viewer

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --mode native `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

## 有限实时 RRD

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --mode rrd `
  --max-frames 300 `
  --output-rrd outputs\pointcloud\mid360_live_300frames.rrd
```

实时 RRD 必须设置正数 `--max-frames`，避免文件持续增长。

## 当前图层

- `world/lidar/raw_100ms`：当前单帧点云。
- `world/lidar/dense_500ms`：最近 500 ms 全场点云。
- `world/lidar/foreground`：背景差分前景。
- `world/robot/current_points`：已关联机器人点。
- `world/robot/box`：机器人稳健包围盒。
- `world/robot/center`：机器人滤波中心。
- `world/robot/trajectory`：机器人轨迹。
- `world/robot/compensated_500ms`：只对已关联机器人点平移补偿后的时间窗。
- `training_map/safety/*`：训练场围栏、有效围栏、最近边界点和报警状态。
- `diagnostics/*`：点数、状态和处理耗时。

状态码：

```text
0 UNINITIALIZED
1 TRACKING
2 COASTING
3 LOST
4 IDENTITY_UNCERTAIN
```

Rerun gRPC 和本地 Web 服务固定绑定回环地址。Viewer 子进程由 Python 程序启动和回收，正常结束、异常和 Ctrl+C 都执行 source 关闭、SDK disconnect 和子进程终止。
