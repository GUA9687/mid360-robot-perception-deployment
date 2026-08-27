# Mid-360 Rerun 实时查看器

## 当前状态

- Rerun Viewer/SDK：0.36.3
- 雷达数据源：`192.168.61.20` 的 ROS 1 `/livox/lidar`
- 显示坐标：`mid360_ground`，单位为米，Z 轴垂直地面向上
- 默认密集窗口：500 ms
- 默认密集层更新：每 5 帧一次
- 全程只读点云，不发布 ROS、不调用机器人服务

## 文件位置

- 项目 Viewer：`work\tools\rerun-0.36.3\rerun.exe`
- 项目 Python：`work\.venv-rerun\Scripts\python.exe`
- 实时程序：`work\mid360_rerun_viewer.py`
- 数据管线：`work\mid360_rerun_pipeline.py`

## 打开完整离线回放

在工作区根目录运行：

```powershell
work\tools\rerun-0.36.3\rerun.exe `
  outputs\pointcloud\mid360_rerun_robot_moved_100frames.rrd `
  --bind 127.0.0.1 --memory-limit 2GB
```

## 启动持续实时原生 Viewer

```powershell
work\.venv-rerun\Scripts\python.exe `
  work\mid360_rerun_viewer.py `
  --mode native `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

该命令会持续运行，直到终端 Ctrl+C 或由 Codex 停止。仅关闭 Viewer 窗口后，如终端进程仍在，应同时停止终端程序。

当前已按此命令启动一个持续只读 Viewer。现场核验结果：Rerun 窗口正在响应，gRPC 端口 `9876` 的监听地址严格为 `127.0.0.1`，不是 `0.0.0.0`。

## 启动持续实时 Web Viewer

```powershell
work\.venv-rerun\Scripts\python.exe `
  work\mid360_rerun_viewer.py `
  --mode web `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar `
  --web-port 9090
```

本机浏览器地址：`http://127.0.0.1:9090`。当前原型只建议本机访问；没有配置公网暴露、账号或 TLS。

## 生成有限实时 RRD

实时 RRD 必须明确给出正数帧上限：

```powershell
work\.venv-rerun\Scripts\python.exe `
  work\mid360_rerun_viewer.py `
  --mode rrd `
  --max-frames 300 `
  --output-rrd outputs\pointcloud\mid360_live_300frames.rrd
```

程序拒绝没有 `--max-frames` 的无限实时 RRD，避免磁盘无限增长。

## 图层

- `world/background`：灰色空场背景，静态
- `world/lidar/raw_100ms`：白色单帧点云
- `world/lidar/dense_500ms`：蓝色 500 ms 累积点云
- `world/lidar/foreground`：红色背景差分前景
- `world/motion/displacement`：黄色机器人换位轨迹
- `world/motion/before_after_boxes`：换位前后粗包围盒
- `diagnostics/*`：输入、raw、dense、foreground 点数和处理耗时

实测当前单帧通常约 1.8 万个有效点；500 ms 密集层约 9 万到 11 万点。密集层是最近 500 ms 的时间窗累积，不是插值造点，因此比例和坐标不变，但移动物体可能出现短拖影。

## Rerun 匿名统计

当前用户配置显示 `analytics_enabled: true`。Rerun 声明不会上传点云本身，但可能发送 Viewer 功能使用事件。查看状态：

```powershell
work\tools\rerun-0.36.3\rerun.exe analytics config
```

如用户决定关闭：

```powershell
work\tools\rerun-0.36.3\rerun.exe analytics disable
```

该偏好应由用户自行决定，本项目未自动修改。

## 已知限制

- 前景层当前是单帧体素差分，仍包含围栏/墙面采样残留；已确认机器人身份的持续聚类尚未接入每帧实时输出。
- 500 ms 密集层未做运动补偿，机器人移动时可能有拖影。
- 世界 Z 已与地面对齐，但世界 X/Y 尚未与二维码地图的航向对齐。
- Rerun 原生 Viewer 使用本地 gRPC；启动时固定绑定 127.0.0.1 可避免申请 Windows 公网入站权限。
- 原生/Web 进程由读取程序负责启动和回收；正常结束、异常或 Ctrl+C 时，先关闭点云源并让 Rerun SDK flush/disconnect，再终止本地 Viewer 子进程。
- 已用 150 帧最终版现场回归确认约 10.001 Hz，退出无 gRPC/flush 错误，端口与子进程均自动清理。
