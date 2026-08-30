# Livox Mid-360 外部监控研发项目

本目录是项目唯一正式根目录：

```text
C:\CODE\mid360雷达
```

当前阶段使用一台固定安装的 Livox Mid-360，对围栏训练区中的单台机器人进行外部观察。现有程序只订阅 ROS 1 点云，不发布控制消息、不调用机器人运动服务，也不修改已经工作的 Livox 驱动。

## 从这里开始

1. 查看 [PROJECT_STATUS.md](PROJECT_STATUS.md)，了解已经完成的工作和已知限制。
2. 查看 [task_plan.md](task_plan.md)，只执行其中的 `Next Step`。
3. 技术结论和注意点写入 [findings.md](findings.md)。
4. 每次实验和验证追加到 [progress.md](progress.md)。

## 新场地部署：步骤 1，确认实时点云

在建立空场背景之前，先运行统一预检：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py preflight `
  --site my_site `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

该命令自动从 ROS Master 查找 publisher，读取 30 帧 PointCloud2，检查 `x/y/z`、点数和频率，并生成：

```text
outputs/sites/my_site/site.json
outputs/sites/my_site/preflight_snapshot.npz
outputs/sites/my_site/preflight_report.json
```

终端显示 `[PASS] Mid-360 point cloud is ready` 后，才进入空场背景采集。

## 新场地部署：步骤 2，建立空场背景

确认场地内没有机器人和人员后执行：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py `
  capture-background --site my_site
```

命令自动读取步骤1的`site.json`，按两批各150帧采集并合并为300帧，使用10 cm体素和50%帧出现率生成：

```text
outputs/sites/my_site/empty_sequence.npz
outputs/sites/my_site/background.npz
outputs/sites/my_site/background_report.json
```

终端显示 `[PASS] Empty-scene background created` 后，进入地面坐标拟合。

## 新场地部署：步骤 3，拟合地面坐标

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py `
  calibrate-ground --site my_site
```

命令读取空场序列和背景，自动执行确定性RANSAC与原始点精化，生成：

```text
outputs/sites/my_site/ground_transform.json
outputs/sites/my_site/ground_report.json
outputs/sites/my_site/ground_preview.png
```

终端显示 `[PASS] Ground coordinate frame calibrated` 后，进入训练场坐标标定。

## 新场地部署：步骤 4，标定训练场坐标

准备三个不共线的已知场地点，然后执行：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py calibrate-map `
  --site my_site `
  --reference origin 0 0 `
  --reference x_axis 1 0 `
  --reference y_axis 0 1
```

程序逐点提示放置标定目标，各采集100帧，自动提取稳定前景并拟合`mid360_ground → training_map`，生成：

```text
outputs/sites/my_site/map_reference_samples.json
outputs/sites/my_site/map_transform.json
outputs/sites/my_site/map_report.json
outputs/sites/my_site/map_preview.png
```

已有三点原始序列时，可以为每个参考点增加`--sequence ID NPZ`进行完全离线重放。必须全部参考点都提供序列，重放不会连接ROS：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py calibrate-map `
  --site my_site `
  --reference origin 0 0 --sequence origin path\origin.npz `
  --reference x_axis 1 0 --sequence x_axis path\x_axis.npz `
  --reference y_axis 0 1 --sequence y_axis path\y_axis.npz
```

终端显示 `[PASS] Training-map calibration completed` 后，进入场地覆盖验证。

## 新场地部署：步骤 5，验证机器人覆盖

将机器人依次放在训练区中心、边缘和角点，每个位置保持静止，然后执行：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py verify-coverage `
  --site my_site `
  --point center 0 0 `
  --point left_front -2 2 `
  --point right_front 2 2 `
  --point left_rear -2 -2 `
  --point right_rear 2 -2
```

程序逐点采集100帧，通过多位置体素出现概率差提取机器人回波，并检查检测帧数、每帧点数和地图位置误差，生成：

```text
outputs/sites/my_site/coverage_<id>.npz
outputs/sites/my_site/coverage_report.json
outputs/sites/my_site/coverage_preview.png
```

历史序列重放时，为每个`--point`增加对应的`--sequence ID NPZ`；重放使用同一套分析算法，不连接实时ROS。

终端显示 `[PASS] Robot coverage verified` 后，进入机器人多角度样本采集和跟踪配置生成。

## 新场地部署：步骤 6，采集机器人多视角样本

从步骤5已经通过的点中选择近、中、远和侧向四个位置：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py capture-robot-samples `
  --site my_site `
  --point center `
  --point left_front `
  --point right_front `
  --point right_rear
```

程序在每个位置依次要求8个相对雷达视角。按提示对准机器人后，输入机器人显示的实际yaw；程序每个视角采集60帧。总计4个位置、32个窗口，生成：

```text
outputs/sites/my_site/robot_samples/<window_id>.npz
outputs/sites/my_site/robot_samples_manifest.json
outputs/sites/my_site/robot_identity_model.json
outputs/sites/my_site/tracking_config.json
outputs/sites/my_site/robot_samples_report.json
outputs/sites/my_site/robot_samples_preview.png
```

重新计算已有样本时执行：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py capture-robot-samples `
  --site my_site `
  --replay-manifest outputs\sites\my_site\robot_samples_manifest.json
```

重放读取manifest中的实测yaw和NPZ，不连接ROS。只有32个窗口全部存在、每个窗口至少57/60帧提取到机器人候选时，`production_ready`才为`true`。

## 目录

```text
docs/       设计、实施计划和迁移前历史
work/       Python 源码、测试、requirements、项目工具
outputs/    点云、模型、RRD、截图、manifest 和操作说明
```

`work/mid360_deploy.py`是统一部署工具。现场部署和历史重放都通过这个入口执行，不维护第二套分析脚本。

大型 NPZ、RRD、PNG、Rerun EXE 和 Python venv 保存在本机项目目录，但不进入普通 Git。它们由 `outputs/pointcloud/*manifest.json` 和 `docs/history/pre-migration-file-manifest.json` 中的大小、相对路径和 SHA-256 管理。

## Python 环境

```powershell
cd "C:\CODE\mid360雷达"
python -m venv work\.venv-rerun
work\.venv-rerun\Scripts\python.exe -m pip install -r work\rerun_requirements.txt
```

当前锁定的 Rerun SDK 为 0.36.3。

## 启动实时原生 Viewer

```powershell
cd "C:\CODE\mid360雷达"
work\.venv-rerun\Scripts\python.exe `
  work\mid360_rerun_viewer.py `
  --mode native `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

Rerun CLI 由程序作为受控子进程启动，并固定绑定 `127.0.0.1:9876`。不要把它改成 `0.0.0.0`。

## 打开完整离线回放

```powershell
work\tools\rerun-0.36.3\rerun.exe `
  outputs\pointcloud\mid360_rerun_robot_moved_100frames.rrd `
  --bind 127.0.0.1 --memory-limit 2GB
```

## 单机器人跟踪与补偿

跟踪默认启用，并从 `outputs\pointcloud\mid360_robot_motion_confirmation_world.json` 读取最近确认位置。显式指定初始位置的离线示例：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode rrd `
  --output-rrd outputs\pointcloud\mid360_robot_tracking_after_100frames.rrd `
  --initial-robot-x -1.4341 `
  --initial-robot-y -1.5858
```

跟踪状态码为 `0=UNINITIALIZED`、`1=TRACKING`、`2=COASTING`、`3=LOST`。绿色 `world/robot/compensated_500ms` 只平移已关联的机器人点；蓝色全场密集层、墙、地面和围栏不参与补偿。第一版只补偿平移，不估计机器人偏航。

完整静止评估：

```powershell
python work\mid360_robot_tracking_eval.py
```

指标写入 `outputs\pointcloud\mid360_robot_tracking_static_metrics.json`。

正式连续运动验收见 `outputs\pointcloud\mid360_robot_motion_compensation_metrics.json`。默认 500 ms 保持较低延迟；对低速机器人，同一录制在 1.0～1.5 s 诊断窗口会显示更明显的拖影收紧。当前补偿只处理平移，不处理偏航旋转。

## 测试

```powershell
python -m unittest discover -s work -p "test_*.py" -v
work\.venv-rerun\Scripts\python.exe -m unittest `
  work/test_mid360_rerun_pipeline.py `
  work/test_mid360_rerun_viewer.py -v
```

## 数据和隐私

- 不在 Markdown、Git 或脚本中记录 SSH 密码、令牌或私钥。
- Rerun 匿名统计是用户级偏好，本项目不会自动修改。状态和关闭命令见 [outputs/Mid360_Rerun_使用说明.md](outputs/Mid360_Rerun_使用说明.md)。
- 旧 Codex 工作目录是迁移备份，不再作为项目运行入口；清理它必须由用户另行明确授权。

## Git 记录

本地仓库使用 `main` 分支。迁移基线提交：

```text
537e558 chore: establish canonical Mid-360 project baseline
```

本机尚未配置用户自己的 Git 作者身份。自动移交提交仅临时使用 `Codex <codex@localhost>`，没有写入全局或仓库配置；用户后续正式提交前应配置自己的 `user.name` 和 `user.email`。
