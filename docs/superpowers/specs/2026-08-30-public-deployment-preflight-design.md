# Public Deployment Step 1: Point-Cloud Preflight Design

日期：2026-08-30

## 目标

为完全陌生的使用者提供一条可直接执行的命令，自动发现 ROS1 点云发布节点，读取固定数量的 Mid-360 `sensor_msgs/PointCloud2`，保存快照、预检报告和后续步骤复用的场地数据源配置。

## 用户命令

```powershell
python work\mid360_deploy.py preflight `
  --site my_site `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

可选参数只保留：

```text
--samples       默认30
--output-root   默认outputs/sites
```

## 处理流程

1. 验证 `site` 为可用于目录名的短标识；
2. 连接 ROS Master；
3. 验证 topic 类型为 `sensor_msgs/PointCloud2`；
4. 使用 `lookupNode` 自动取得 publisher node URI；
5. 复用当前 TCPROS 解码器连续读取指定帧数；
6. 检查必需字段 `x/y/z`、非零点数、时间推进和最低8 Hz接收率；
7. 保存第一帧结构化点云；
8. 原子写入报告和场地数据源配置；
9. 打印下一条 `capture-background` 命令。

## 输出

```text
outputs/sites/<site>/site.json
outputs/sites/<site>/preflight_snapshot.npz
outputs/sites/<site>/preflight_report.json
```

`site.json`保存 `master_uri/publisher_node/topic/message_type`，后续命令只需要 `--site`。

`preflight_report.json`至少包含：

```text
schema/result/site_id/topic/message_type
frames_requested/frames_received
observed_rate_hz/min_interval_s/max_interval_s
points_per_frame_min/median/max
frame_id/fields/point_step/snapshot
```

## 失败合同

失败时退出码非零，终端输出稳定错误码；不写入 `site.json` 和正式报告：

```text
ROS_MASTER_UNREACHABLE
PUBLISHER_NOT_FOUND
TOPIC_NOT_FOUND
TOPIC_TYPE_MISMATCH
POINTCLOUD_TIMEOUT
REQUIRED_FIELDS_MISSING
EMPTY_POINTCLOUD
POINTCLOUD_RATE_LOW
```

## 兼容边界

- 保留 `work/ros1_topic_probe.py` 的既有低层调用方式；
- 将可测试的 TCPROS 探针逻辑提取为函数供新入口复用；
- 不引入 ROS Python 包依赖；
- NPZ继续使用 `allow_pickle=False`；
- 输出路径和 JSON 中不写死当前实验室绝对路径；
- 此步骤不建立背景、地面、坐标、跟踪或围栏。

## 验收

- 单元测试覆盖节点发现、topic类型、成功报告、失败不留部分文件、字段缺失、空点云和低频；
- 旧探针测试与完整项目测试不得退化；
- 在已有点云环境运行真实命令，生成三份文件并能用 `allow_pickle=False` 重新加载快照。
