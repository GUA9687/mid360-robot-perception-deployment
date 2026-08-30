# 项目状态

更新时间：2026-08-31

## 部署链

统一命令 `work/mid360_deploy.py` 已实现六个步骤：

1. `preflight`：确认实时 Mid-360 点云。
2. `capture-background`：采集空场并建立体素背景。
3. `calibrate-ground`：拟合地面坐标系。
4. `calibrate-map`：标定训练场坐标，支持现场采集和 NPZ 重放。
5. `verify-coverage`：验证机器人在多个场地点的持续回波，支持现场采集和 NPZ 重放。
6. `capture-robot-samples`：采集或重放四位置、八视角样本，生成机器人软模板和跟踪配置。

## 监控与跟踪

- ROS 1 `/livox/lidar` PointCloud2 解码、有限采集和无 pickle NPZ 存档。
- 固定背景差分、地面变换、训练场变换和 500 ms 点云时间窗。
- GRID 候选与可选 Open3D DBSCAN 候选接口。
- Stone Soup Kalman Filter、Mahalanobis 门控和 `TRACKING/COASTING/LOST/IDENTITY_UNCERTAIN` 状态。
- 二维虚拟围栏、机器人包络、预警、越界、恢复迟滞和 JSONL 事件。
- 固定场景底图、雷达位置、机器人位置、轨迹和二维码显示。

## 网页和机器人控制

- FastAPI、WebSocket 和原生 Canvas 监控页运行在 8766 端口。
- 网页支持围栏框选、状态显示、一次性报警通知、二维码选择、Go to、停止和解除停止。
- SSH 控制桥包含自动重连 supervisor、generation 隔离、速度租约和失联零速失能。
- 外部引导使用差速底盘允许的前进、后退和旋转，不发送横向速度。
- 二维码恢复以 fresh QR 结果交接；定位 score、x、y 和 yaw 可在网页查看。

## 已验证数据

- Mid-360 实时点云约 10 Hz，单帧约 2 万点。
- mount-v2 七个二维码位置均为 100/100 帧检测到机器人回波。
- 七点每帧点数中位数为 73～452.5，地图位置误差为 0.010～0.094 m。
- 三点训练场坐标严格重放 RMSE 为 0.0267 m，最大误差为 0.0337 m。
- 机器人参考点联合校正 RMSE 为 0.0237 m，P95 为 0.0378 m。
- 动态路线有效记录达到 1498/1500 帧 TRACKING。
- 完整自动化测试为 340 项，全部通过。

## 代码版本

```text
342ed5d  多位置、多视角机器人样本部署工具
c2a9b95  训练场坐标严格历史重放
72240a3  机器人覆盖部署步骤
705e0f9  覆盖验证现场/重放命令
5ff1549  多位置机器人覆盖分析
```
