# 输出文件说明

每个场地使用独立目录：

```text
outputs/sites/<site_id>/
```

## 场地配置

| 文件 | 内容 |
|---|---|
| `site.json` | 场地 ID、ROS 点云来源和已经生成的工件索引 |
| `preflight_snapshot.npz` | 预检保存的一帧原始 PointCloud2 点 |
| `preflight_report.json` | 话题类型、字段、频率和点数统计 |

## 空场与地面

| 文件 | 内容 |
|---|---|
| `empty_sequence.npz` | 300 帧空场原始点云和帧边界 |
| `background.npz` | 10 cm / 50% 稳定体素背景 |
| `background_report.json` | 帧数、有效点、体素数量、时间顺序和 SHA-256 |
| `ground_transform.json` | `livox_frame → mid360_ground` 旋转与原点 |
| `ground_report.json` | 雷达高度、地面内点和残差统计 |
| `ground_preview.png` | 地面俯视和高度分布 |

## 训练场坐标

| 文件 | 内容 |
|---|---|
| `map_reference_<id>.npz` | 每个标定参考点的 100 帧原始点云 |
| `map_reference_samples.json` | 参考点目标坐标、测量中心和组件统计 |
| `map_transform.json` | `mid360_ground → training_map` 二维刚体变换 |
| `map_report.json` | RMSE、最大误差和逐参考点误差 |
| `map_preview.png` | 测量点、目标点和拟合残差 |

## 覆盖验证

| 文件 | 内容 |
|---|---|
| `coverage_<id>.npz` | 机器人在该位置静止时的 100 帧原始点云 |
| `coverage_report.json` | 检测帧数、点数、位置误差和逐点判定 |
| `coverage_preview.png` | 期望位置与测量位置对比 |

`frames_with_robot` 是 100 帧中组件包含有效点的帧数。`points_per_frame_median` 是目标组件每帧点数的中位数。`position_error_m` 是测量中心和指定训练场坐标之间的距离。

## 多视角机器人样本

| 文件 | 内容 |
|---|---|
| `robot_samples/<window_id>.npz` | 一个位置和视角的 60 帧原始点云 |
| `robot_samples_manifest.json` | 窗口 ID、位置、实际 yaw、路径、帧数和 SHA-256 |
| `robot_samples_report.json` | 32 窗口完整性、候选召回、训练/留出分配 |
| `robot_identity_model.json` | NEAR/MID/FAR × 8 视角的特征中位数和 MAD |
| `tracking_config.json` | 候选提供器、模型路径和禁止在线更新设置 |
| `robot_samples_preview.png` | 样本视角和距离分布 |

`production_ready=true` 表示四个位置各有八个视角，而且每个窗口至少 57/60 帧提取到机器人候选。

## NPZ 格式

多帧原始序列使用三个字段：

```text
points          连续保存的结构化点数组
frame_offsets   每帧在 points 中的起止偏移
metadata_json   JSON 编码的逐帧元数据
```

读取时使用 `allow_pickle=False`。这种格式保留帧边界和 Livox 原始字段，不执行任意 Python 对象反序列化。

## 大文件管理

NPZ、RRD、PNG 和 JSONL 运行工件默认不进入普通 Git。受版本控制的报告保存相对路径、文件大小和 SHA-256，用于确认本地工件与生成报告一致。
