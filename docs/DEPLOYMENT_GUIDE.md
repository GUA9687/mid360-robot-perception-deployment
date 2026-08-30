# 新场地部署指南

适用条件：电脑已经安装项目运行环境，Mid-360 已接入 ROS 1，并能发布 `sensor_msgs/PointCloud2`。

以下命令均在项目根目录执行。示例场地名为 `my_site`，输出统一写入 `outputs/sites/my_site/`。

## 1. 确认实时点云

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py preflight `
  --site my_site `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

程序从 ROS Master 查找发布者，读取 30 帧并检查：

- 话题类型是 `sensor_msgs/PointCloud2`；
- 字段包含 `x/y/z`；
- 每帧点数大于零；
- 实测频率不低于 8 Hz。

通过标志：

```text
[PASS] Mid-360 point cloud is ready
```

输出：

```text
site.json
preflight_snapshot.npz
preflight_report.json
```

`site.json` 保存 ROS 地址和话题。后续命令只需要 `--site my_site`。

## 2. 建立空场背景

清空监控区域并保持雷达固定，然后执行：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py `
  capture-background --site my_site
```

程序连续采集两批，每批 150 帧；合并后使用 10 cm 体素和 50% 帧出现率建立背景。

通过标志：

```text
[PASS] Empty-scene background created
```

输出：

```text
empty_sequence.npz
background.npz
background_report.json
```

报告中的 `stable_voxels` 是空场中稳定出现的体素数量。它不是机器人点数。

## 3. 拟合地面坐标

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py `
  calibrate-ground --site my_site
```

程序对空场背景执行确定性 RANSAC，再用原始点精化地面。结果坐标系为右手、米制、Z 轴向上。

通过标志：

```text
[PASS] Ground coordinate frame calibrated
```

输出：

```text
ground_transform.json
ground_report.json
ground_preview.png
```

检查 `ground_preview.png`：地面应集中在 Z=0 附近，墙和设备位于地面上方。

## 4. 标定训练场坐标

准备三个以上不共线的已知场地点。每次只在指定点放置一个稳定、可被雷达看到的目标。

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py calibrate-map `
  --site my_site `
  --reference origin 0 0 `
  --reference x_axis 1 0 `
  --reference y_axis 0 1
```

程序逐点采集 100 帧，用跨位置体素出现次数差消除静态场景，再拟合二维刚体变换。

通过条件：

```text
RMSE <= 0.05 m
最大误差 <= 0.08 m
```

通过标志：

```text
[PASS] Training-map calibration completed
```

输出：

```text
map_reference_<id>.npz
map_reference_samples.json
map_transform.json
map_report.json
map_preview.png
```

已有原始序列时可完全离线重放：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py calibrate-map `
  --site my_site `
  --reference origin 0 0 --sequence origin path\origin.npz `
  --reference x_axis 1 0 --sequence x_axis path\x_axis.npz `
  --reference y_axis 0 1 --sequence y_axis path\y_axis.npz
```

每个参考点都必须提供序列。重放模式不连接 ROS。

## 5. 验证机器人覆盖

把机器人依次放在训练区中心、边缘和角点，每个位置保持静止：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py verify-coverage `
  --site my_site `
  --point center 0 0 `
  --point left_front -2 2 `
  --point right_front 2 2 `
  --point left_rear -2 -2 `
  --point right_rear 2 -2
```

程序每点采集 100 帧，比较各位置的体素出现次数，提取随机器人位置变化的组件。

每个位置必须满足：

```text
检测帧数 >= 95 / 100
每帧机器人点数中位数 >= 50
测量位置误差 <= 0.20 m
```

通过标志：

```text
[PASS] Robot coverage verified
```

输出：

```text
coverage_<id>.npz
coverage_report.json
coverage_preview.png
```

离线重放时，为每个点增加对应序列：

```powershell
--point qr13 0 0 --sequence qr13 path\qr13.npz
```

所有点必须同时使用现场模式或重放模式。

## 6. 生成机器人多视角模板

从覆盖报告中选择四个已通过的位置，覆盖近、中、远距离和侧向观察：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py capture-robot-samples `
  --site my_site `
  --point center `
  --point left_front `
  --point right_front `
  --point right_rear
```

每个位置采集 8 个相对雷达视角，每个视角 60 帧，共 32 个窗口。程序会显示目标 yaw；对准后输入机器人显示的实际 yaw。

有效条件：

```text
4 个位置
每个位置 8 个视角
每个窗口 60 帧
每个窗口至少 57 帧提取到机器人候选
```

通过标志：

```text
[PASS] Multi-view robot samples completed
Production ready: True
```

输出：

```text
robot_samples/<window_id>.npz
robot_samples_manifest.json
robot_identity_model.json
tracking_config.json
robot_samples_report.json
robot_samples_preview.png
```

样本重放命令：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py capture-robot-samples `
  --site my_site `
  --replay-manifest outputs\sites\my_site\robot_samples_manifest.json
```

重放读取 manifest 中的实际 yaw、NPZ 路径和 SHA-256，不连接 ROS。

如果窗口不完整，程序保存原始 NPZ、manifest、报告和预览，但不生成新的生产模型。

## 查看命令帮助

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py --help
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py <command> --help
```

所有命令失败时均以 `[FAIL] <错误码>` 开头，并返回非零退出码。已经通过的报告只会在新结果完整通过后被替换。
