# Mid-360 局域网监控网页设计

日期：2026-08-29

## 1. 目标

为现有 Mid-360 tracker v2、虚拟围栏和报警状态提供一个局域网可访问的研发操作网页。首版重点是实时观察、围栏编辑和一次性报警通知，不接入机器人急停或 goto。

完成后，Windows 本机以及同一局域网中的手机、平板和其他电脑都能通过浏览器查看同一套实时状态。

## 2. 明确范围

首版实现：

- FastAPI 后端和原生 HTML/CSS/JavaScript 前端；
- 默认监听 `0.0.0.0:8766`；
- 不做账号、密码或登录鉴权；
- 二维 `training_map` 俯视图；
- 实时机器人位置、速度、轨迹和跟踪状态；
- 经过抽样的点云和前景关键点；
- 原始围栏、有效中心区域和最近边界点；
- 围栏草稿编辑、后端预览验证和正式保存；
- 当前雷达、prior、事件日志和 WebSocket 健康状态；
- 进入 `ALARM` 时显示一次页面报警通知；
- 继续追加现有 JSONL 报警事件。

首版不实现：

- 报警提示音；
- 浏览器操作系统通知；
- 报警确认或消音；
- 短信、邮件、Webhook 等外部通知；
- 用户、角色或权限系统；
- 急停、goto、速度控制或其他机器人命令；
- 完整三维点云网页渲染；
- 多机器人操作。

## 3. 技术路线

采用 FastAPI、Uvicorn、原生 HTML/CSS/JavaScript 和 Canvas 2D。

不采用 Rerun 作为主操作页面，因为 Rerun 更适合三维工程诊断和 RRD 回放，不适合围栏编辑与后续控制操作。Rerun 保留，网页与 Rerun 并行使用。

不采用 React/Vite/Three.js 作为首版主框架，避免引入 Node.js、npm 和独立前端构建流程。以后确实需要复杂三维显示时，可以替换前端而保持后端状态合同不变。

## 4. 进程和模块边界

```text
Mid-360 ROS1 ───────┐
                    ├── MonitoringEngine ── SnapshotStore ── FastAPI/WebSocket
机器人 SSH prior ──┘        │                         │
                             ├── tracker v2            ├── Chrome
                             ├── geofence              ├── 手机
                             ├── AlarmManager          └── 平板
                             └── JSONL events
```

新增模块职责：

- `mid360_monitoring_engine.py`：从点云和可选 prior 生成统一监控快照；不包含 HTTP 逻辑。
- `mid360_web_api.py`：FastAPI 路由、WebSocket 广播、围栏预览和保存；不实现跟踪算法。
- `mid360_web_server.py`：命令行和生命周期管理。
- `work/web/index.html`：页面结构。
- `work/web/app.js`：Canvas 绘制、WebSocket 和围栏编辑。
- `work/web/styles.css`：布局和状态颜色。

现有 `mid360_rerun_viewer.py` 的行为保持不变。共享处理逻辑放入 MonitoringEngine 后，Viewer 和网页都调用同一监控核心，不能复制一套不同的安全判定。

## 5. 统一监控快照

MonitoringEngine 每帧生成不可变、JSON 安全的快照，至少包含：

```json
{
  "schema": "mid360-monitor-snapshot-v1",
  "sequence": 123,
  "timestamp": 12345.67,
  "source": "live",
  "health": {
    "lidar": "ONLINE",
    "robot_prior": "FRESH",
    "event_log": "HEALTHY"
  },
  "tracking": {
    "state": "TRACKING",
    "training_xy": [-0.1, 0.9],
    "velocity_xy": [0.0, 0.0],
    "speed_mps": 0.0,
    "prior_score": 0.99,
    "prior_age_s": 0.04
  },
  "safety": {
    "state": "NEAR_BOUNDARY",
    "signed_clearance_m": 0.08,
    "nearest_boundary_xy": [-0.1, 1.15],
    "alarm_active": false,
    "alarm_id": null
  },
  "geofence": {
    "version": "mount-v2-default-v1",
    "raw_polygon": [],
    "effective_polygon": []
  },
  "visual": {
    "points_xy": [],
    "foreground_xy": [],
    "trajectory_xy": []
  }
}
```

状态更新频率：

- tracker、safety、health：随雷达帧更新，目标约 10 Hz；
- 浏览器 WebSocket：最大 10 Hz；
- 点云抽样：最大 5 Hz；
- 每次最多发送 2,000 个场地点和 1,000 个前景点；
- 轨迹最多保留 500 个位置。

点云传输只包含俯视 XY 和必要类别，不发送完整结构化 PointCloud2 字段。

## 6. 页面布局

页面分为四个区域：

1. 顶部状态条：雷达、tracker、prior、安全状态和当前坐标。
2. 左侧主画布：场地、点云、轨迹、机器人、围栏和最近边界点。
3. 右侧信息/编辑栏：坐标、速度、边界距离、围栏版本和编辑操作。
4. 底部报警条：只在当前 `ALARM` 激活时显示红色通知。

颜色约定：

- `INSIDE`：绿色；
- `NEAR_BOUNDARY`：黄色；
- `OUTSIDE_PENDING`：橙色；
- `ALARM`：红色；
- `TRACK_UNCERTAIN`：紫色；
- 点云：低对比度灰蓝；
- 前景：红橙色；
- 轨迹：亮蓝色；
- 原始围栏：黄色实线；
- 有效围栏：青色虚线。

Canvas 必须保持米制等比例缩放，X/Y 不能分别拉伸。页面显示网格、坐标轴、米制刻度和当前缩放比例。

## 7. 一次性报警通知

首版只实现页面内通知，不实现其他报警形式。

当 WebSocket 快照中的 `alarm_active` 从 false 变为 true，或者浏览器首次看到一个新的非空 `alarm_id` 时：

- 顶部状态条和底部报警条变红；
- 显示一个页面内通知卡片；
- 内容包括报警 ID、时间、机器人坐标和有符号越界距离；
- 同一个 `alarm_id` 在当前浏览器中只弹出一次；
- 刷新页面后，如果报警仍然激活，显示当前红色状态，但不重复制造新的后端报警事件；
- 后端继续只写一次 `triggered` JSONL 事件。

页面不提供确认、消音或声音按钮。AlarmManager 已有的相关能力保留但不暴露到首版网页。

网页 MonitoringEngine 实例化 AlarmManager 时显式使用 no-op sound callback，确保首版网页服务不会播放声音；现有 Rerun/CLI 路径的行为不在本网页增量中改变。

## 8. 围栏编辑流程

网页对正式围栏采用草稿—预览—保存三步，避免拖动过程中直接改变实时安全状态。

编辑能力：

- 拖动顶点；
- 点击边增加顶点；
- 选中顶点后删除；
- 整体移动多边形；
- 放弃草稿；
- 恢复当前正式围栏。

预览：

1. 浏览器把草稿顶点发给 `POST /api/geofence/preview`。
2. 后端使用 `GeofenceConfig` 和 Shapely 校验数值、顶点数、自交、面积和内缩后的有效区域。
3. 后端返回草稿原始多边形、有效多边形以及当前机器人在草稿中的预览状态。
4. 预览不修改 MonitoringEngine 当前配置。

保存：

1. `PUT /api/geofence` 再次执行相同校验。
2. 保存前在同目录创建带版本和时间的备份。
3. 使用临时文件加 `os.replace` 原子替换正式 JSON。
4. 新版本格式为 `mount-v2-web-<递增序号>`。
5. MonitoringEngine 只在写入和重新加载均成功后切换配置。
6. 保存失败时继续使用旧围栏，并把错误返回页面。

## 9. HTTP 和 WebSocket 接口

首版接口：

```text
GET  /api/health
GET  /api/state
GET  /api/geofence
POST /api/geofence/preview
PUT  /api/geofence
GET  /api/events?limit=50
WS   /ws/monitor
GET  /
GET  /static/*
```

不注册任何 `/api/robot/*` 路由。

WebSocket 客户端连接后立即收到当前完整快照，然后接收后续快照。慢客户端只保留最新一帧，不积压无限队列。

## 10. 运行模式

实时模式：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_web_server.py `
  --host 0.0.0.0 `
  --port 8766 `
  --live
```

演示模式：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_web_server.py `
  --host 0.0.0.0 `
  --port 8766 `
  --demo
```

演示模式不连接雷达和机器人，生成确定性的移动轨迹、边界状态和报警过程，用于页面调试、手机访问和自动化测试。

服务启动后打印本机和可用 IPv4 访问地址。`--host` 可改为具体网卡 IP 或 `127.0.0.1`，但研发默认是 `0.0.0.0`。

## 11. 局域网和权限边界

研发阶段不做登录鉴权，也不限制浏览器客户端数量。前端和 API 同源，不开放任意 CORS。

因为首版没有机器人控制路由，局域网客户端只能查看状态和编辑围栏。围栏保存会改变监控配置，因此所有修改都记录版本、来源 IP、旧/新配置摘要和时间。

正式部署前再单独设计鉴权、TLS、网卡绑定和机器人控制权限；不在本增量提前实现。

## 12. 故障处理

- 雷达断流：health 显示 OFFLINE，安全状态变为 TRACK_UNCERTAIN。
- prior 过期或 score 低：显示 STALE/LOW_SCORE，雷达跟踪继续运行。
- tracker 不可信：不显示伪造机器人点，不给出 INSIDE/OUTSIDE 结论。
- WebSocket 断开：页面显示连接中断并自动重连。
- 围栏草稿非法：页面显示具体错误，正式配置不变。
- 正式配置写入失败：保留旧配置。
- 单个浏览器过慢：丢弃旧快照，只发最新状态。
- JSONL 读取失败：事件面板显示不可用，不影响 tracker/geofence。

## 13. 测试和验收

所有生产行为使用 RED→GREEN→REFACTOR。

后端测试：

- 监控快照字段和有限点数；
- 米制坐标变换；
- demo 状态序列；
- WebSocket 首帧和最新帧行为；
- API 状态码和 JSON schema；
- 围栏预览不修改正式配置；
- 原子保存、备份和失败回滚；
- 不存在机器人控制路由；
- 多客户端得到一致状态；
- 同一个 alarm ID 只产生一次后端事件。

前端测试：

- 正确等比例绘制；
- 五种安全状态颜色；
- 新 alarm ID 只出现一次页面通知；
- 围栏顶点拖动、增加、删除和放弃；
- 非法预览显示错误；
- WebSocket 断线重连。

现场验收：

- Windows 本机 Chrome 打开；
- 至少一台同局域网设备打开；
- 两个客户端看到一致坐标和状态；
- 机器人静止时轨迹稳定；
- 在安全 QR 点间移动时页面连续更新；
- 用临时验证围栏触发一次页面报警通知，不让机器人驶出物理围栏；
- 恢复生产围栏后页面显示 NEAR_BOUNDARY 或 INSIDE，alarm=false；
- 现有 Python 全套 117 项测试不退化。

## 14. 后续增量

网页 MVP 验收后，再按独立规格增加：

1. 页面提示音、确认、消音或外部通知；
2. 急停命令、回读和失败处理；
3. goto 二维码/指定区域；
4. 完整三维点云；
5. 多机器人和多雷达。
