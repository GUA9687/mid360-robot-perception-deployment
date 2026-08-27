# Mid-360 点云游乐场设计

日期：2026-08-26

## 目标

在现有 192.168.61.20 ROS 1/Livox 运行环境之上，建立一个独立的学习型点云项目。第一版让使用者能够查看、记录、回放、解析、裁剪、降采样、去地面和聚类真实 Mid-360 点云。

## 已确认输入

- ROS Master：http://192.168.61.20:11311/
- 点云话题：/livox/lidar
- IMU 话题：/livox/imu
- 点云频率：约 10 Hz
- 点数：约 2 万点/帧
- frame_id：livox_frame
- 字段：x、y、z、intensity、tag、line、timestamp
- point_step：26

## 范围

第一版包含：

- RViz 实时查看；
- rosbag 记录和回放；
- PointCloud2 到 NumPy 的转换；
- NPZ、PCD 或 PLY 快照；
- 点云统计；
- ROI 裁剪；
- 体素降采样；
- 地面分离；
- DBSCAN 或欧式聚类；
- 静态背景差分；
- 100–500 ms 时间窗口比较。

第一版不包含：

- 机器人控制；
- 急停、导航或归位调用；
- 多机器人；
- 多雷达；
- 神经网络；
- 生产级服务化；
- 修改 /opt/livox-dev-runtime。

## 架构

数据流：

~~~
/livox/lidar
      |
      +--> RViz 实时观察
      |
      +--> snapshot_recorder --> NPZ / PCD / PLY
      |
      +--> pointcloud_stats --> stats.json
      |
      +--> playground_node
             |
             +--> ROI
             +--> voxel
             +--> nonground
             +--> clusters
             +--> foreground
~~~

现有驱动运行时只负责发布点云。所有学习代码放在：

~~~
/home/comstar/lidar_playground
~~~

## 技术选择

主要实现：

- ROS 1 Noetic；
- Python 3；
- rospy；
- NumPy；
- sensor_msgs/PointCloud2；
- pytest。

显示优先级：

1. 已安装的 RViz 用于实时图层；
2. Python 离线查看器用于颜色模式和保存截图；
3. Open3D 仅在 ARM64 环境已有可用版本时启用，不把安装 Open3D 设为第一项阻塞条件；
4. 性能不足的算法以后再迁移到 C++/PCL。

## 模块边界

- pointcloud_io.py：PointCloud2、NumPy 和文件格式转换。
- stats.py：字段和分布统计。
- filters.py：ROI 和体素处理。
- ground.py：高度阈值与 RANSAC 地面分离。
- clustering.py：聚类与包围盒。
- background.py：静态体素背景与前景差分。
- live_node.py：ROS 订阅和调试话题发布。
- cli.py：保存、统计、处理和查看命令入口。

## 交互

第一版采用命令行加 RViz，不先制作复杂 GUI。

典型操作：

~~~
mid360-playground snapshot
mid360-playground stats snapshots/scene.npz
mid360-playground view snapshots/scene.npz --color intensity
mid360-playground filter snapshots/scene.npz --config config/playground.yaml
mid360-playground cluster snapshots/scene.npz --config config/playground.yaml
~~~

## 错误处理

- 没有 ROS Master：清楚提示当前 URI和检查命令。
- 话题没有消息：5 秒超时并显示当前发布者数量。
- PointCloud2 字段变化：拒绝静默解析，打印实际字段。
- 文件损坏：返回非零状态，不覆盖已有文件。
- ROI 无点：输出空结果和原因，不崩溃。
- 聚类无结果：保存合法空 clusters.json。

## 测试

- 使用合成 PointCloud2/结构化数组测试字段解析。
- 使用固定随机种子测试 ROI、体素和聚类。
- 使用小型录制样本做回归测试。
- 每个步骤同时报告点数、耗时和输出文件。
- 实时测试只订阅点云，不发布到机器人控制话题。

## 第一版完成定义

满足以下条件即完成点云游乐场 v0.1：

- 能看实时点云；
- 能记录和回放；
- 能保存并重新读取快照；
- 能输出统计；
- 能显示 ROI、降采样、地面和聚类结果；
- README_zh.md 可由新手逐步操作；
- outputs/todolist.md 中 A–H 阶段完成。
