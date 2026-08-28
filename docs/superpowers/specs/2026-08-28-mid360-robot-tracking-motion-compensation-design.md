# Mid-360 单机器人逐帧跟踪与运动补偿设计

## 目标

在现有只读 Mid-360 Rerun 管线中，增加单机器人逐帧候选生成、时序关联、状态估计、包围盒和轨迹输出，并新增只针对机器人点的 500 ms 平移补偿层。第一阶段先用两段现有静止序列验证跟踪，再在用户明确通知后采集一段约 10 秒的低速连续运动序列验证补偿。

## 范围和边界

- 输入只来自本地离线 NPZ，或只读订阅 ROS 1 `/livox/lidar`。
- 不发布 ROS 消息，不调用服务，不控制机器人，不修改 Livox 驱动或雷达配置。
- 单雷达、单机器人、固定场地；不解决多机器人 ID、完全遮挡重识别或类别神经网络。
- 世界坐标继续使用 `mid360_ground`，右手系、Z-up、单位米。
- 保留现有原始、背景、前景和未补偿 500 ms 图层，新增跟踪和补偿图层，不改变原有语义。

## 已有证据

- 换位前后机器人中心分别约为 `[-2.8409,-1.3710,0.9614] m` 和 `[-1.4341,-1.5858,0.8249] m`，平面位移约 1.4231 m。
- 两段 100 帧序列均是机器人静止记录，不包含连续运动过程。
- 每 5 帧抽样一次，在已确认包围盒外扩 ROI 内：换位前点数中位数约 107、平面中心 P95-P05 跨度约 0.255 m；换位后点数中位数约 329.5、跨度约 0.018 m。
- 因稀疏视角中心抖动明显，不能直接把单帧点云中位数当作稳定轨迹。

## 模块边界

新增纯数据模块 `work/mid360_robot_tracking.py`，不导入 Rerun、不访问网络、不读写设备。它负责候选、跟踪和机器人点时间窗。现有 `mid360_rerun_pipeline.py` 继续负责背景差分、坐标变换和原始密集窗口；`mid360_rerun_viewer.py` 只负责参数解析、数据编排和 Rerun 日志。

### 数据类型

`RobotCandidate`：

- `points_xyz: ndarray[N,3]`，世界坐标中的候选原始点。
- `center_xyz: ndarray[3]`，候选点的稳健中心。
- `min_xyz/max_xyz/extent_xyz: ndarray[3]`。
- `point_count: int`。
- `score: float`，由门控后再计算，越小越优。

`RobotTrack`：

- `state`：`UNINITIALIZED`、`TRACKING`、`COASTING` 或 `LOST`。
- `position_xyz`、`velocity_xy`、`extent_xyz`。
- `hit_count`、`missed_frames`、`last_time`。
- `current_points_xyz`：最近一次有效测量的候选点；`COASTING` 时为空，防止把旧点伪装成当前观测。

`TrackedRobotFrame`：每帧对外结果，包含预测/滤波位置、当前测量、速度、状态、候选数量、关联距离、机器人点、包围盒和诊断字段。

## 候选生成

输入为 `prepare_frame_layers()` 输出的世界坐标前景点。

1. 拒绝非有限坐标和错误形状。
2. 先按可配置高度范围裁剪，研发默认 `0.10 <= z <= 1.70 m`。
3. 将点投影到 XY，按可配置网格尺寸量化；默认 0.15 m。
4. 对占用 XY 网格做 8 邻域连通分量。
5. 将每个二维分量对应的全部三维点恢复成候选。
6. 候选必须满足可配置点数、水平尺寸和高度范围。默认允许几十点的稀疏候选，拒绝单点噪声和明显大于机器人的残留结构。
7. 候选中心使用坐标中位数；包围范围使用分位数边界而不是绝对 min/max，降低少量飞点对尺寸的影响。

候选参数必须集中在不可变配置对象 `RobotTrackingConfig` 中，CLI 可以覆盖，但算法函数不依赖全局变量。

## 初始化和关联

第一版不承诺从完全未知位置自动识别机器人。初始化使用一个世界坐标 XY 提示：

- 离线换位前序列使用确认 JSON 的 `before_move.center_median_xyz_m`。
- 离线换位后和当前实时场景默认使用 `after_move.center_median_xyz_m`。
- CLI 支持显式覆盖初始 X/Y。

初始化时，只接受初始提示门控范围内的候选。跟踪建立后，采用恒速度预测：

```text
predicted_xy = position_xy + velocity_xy * dt
```

候选必须先通过距离门控，再按以下信息评分：

- 到预测位置的平面距离；
- 与当前平滑包围盒尺寸的差异；
- 点数相对近期有效观测的变化；
- 候选高度是否落在允许范围。

距离是主要项，几何和点数是辅助项。若没有候选通过门控，不能为了维持输出而选择全场最近残留。

## α-β 状态估计

使用不依赖 SciPy 的恒速度 α-β 滤波器：

```text
prediction = position + velocity * dt
residual = measurement - prediction
position = prediction + alpha * residual
velocity = velocity + beta / dt * residual
```

X/Y 使用位置和速度状态；Z 和包围盒尺寸使用独立指数平滑。所有时间戳必须有限且单调，`dt <= 0` 直接拒绝。

状态转换：

- `UNINITIALIZED → TRACKING`：初始门控内连续获得规定次数的候选。
- `TRACKING → COASTING`：当前帧无有效候选。
- `COASTING → TRACKING`：在丢失上限内重新关联成功。
- `COASTING → LOST`：连续丢失超过默认 5 帧。
- `LOST → TRACKING`：只允许重新使用显式初始提示附近的连续候选，不能自动跳到远处残留簇。

`COASTING` 可以输出预测中心和状态，但不输出当前机器人点，也不向补偿窗口加入伪点。

## 机器人点时间窗和运动补偿

新增 `RobotPointWindow`，保存窗口内每次有效测量的：

```text
(receive_time, measured_points_xyz, filtered_center_xyz)
```

窗口长度默认 500 ms，按实际时间裁剪。计算当前补偿层时，对每个历史帧使用：

```text
shift = current_filtered_center - historical_filtered_center
compensated_points = historical_points + shift
```

只对已关联机器人的点做平移，绝不平移原始全场点云、背景、墙面或围栏。当前状态不是 `TRACKING`，或当前帧没有有效机器人测量时，补偿层为空。

第一版只做平移补偿，不估计机器人偏航，不补偿旋转。这个限制必须写入 Rerun 图层说明和最终摘要。

## Rerun 输出

新增实体：

- `world/robot/current_points`：当前有效机器人候选点，红橙色。
- `world/robot/box`：当前平滑包围盒。
- `world/robot/center`：当前滤波中心。
- `world/robot/trajectory`：本次运行内的滤波中心轨迹，设定最大保留长度。
- `world/robot/compensated_500ms`：绿色补偿机器人点。

新增诊断：

- `diagnostics/robot_candidate_count`
- `diagnostics/robot_point_count`
- `diagnostics/robot_track_state_code`
- `diagnostics/robot_speed_mps`
- `diagnostics/robot_center_x/y/z`
- `diagnostics/robot_missed_frames`
- `diagnostics/robot_association_distance_m`
- `diagnostics/robot_compensated_points`

Rerun 标量使用有限数值；状态用稳定整数编码并在 README 中给出映射。没有有效中心时不写伪造的零坐标。

## CLI

在现有 Viewer CLI 中增加：

- `--initial-robot-x` / `--initial-robot-y`：必须成对提供；缺省从 motion JSON 的 `after_move` 读取。
- `--robot-gate-m`、`--robot-max-missed`、`--robot-grid-m`。
- `--disable-robot-tracking`：保留旧行为，便于回归和定位问题。

参数必须验证为有限、正值或规定范围内整数。motion JSON 缺失且未提供初始位置时，跟踪模式应明确失败；禁用跟踪时不要求 motion JSON。

## 错误和降级

- 输入点或配置非法：在开始日志前明确失败。
- 当前帧没有候选：进入 `COASTING`，不输出旧机器人点。
- 连续丢失：进入 `LOST`，补偿层为空。
- 机器人点时间窗无有效数据：返回形状为 `(0,3)` 的数组。
- 候选数量过多：仍按门控处理，同时记录数量；不自动放宽门控。
- 跟踪模块异常不得发送任何 ROS 或设备动作；Viewer 按现有清理合同关闭 source、SDK 和 owned Rerun 子进程。

## 测试和验收

### 纯单元测试

- 二维连通聚类能合并机器人上下层点，并拆分相离目标。
- 非有限点、错误形状、非法阈值和非单调时间被拒绝。
- 初始化只接受提示门内候选。
- 预测门控不会跳到远处更大残留簇。
- α-β 跟踪在恒速度合成轨迹上收敛。
- 1～5 帧丢失进入 `COASTING` 并可恢复；超过上限进入 `LOST`。
- `COASTING/LOST` 不输出当前点、不加入补偿窗。
- 机器人点窗口严格按 500 ms 裁剪并复制输入。
- 纯平移合成数据补偿后点云中心与当前中心一致。
- 全场静态点不进入机器人补偿函数。

### 两段现有静止序列

- 每段 100 帧的跟踪覆盖率不低于 90%。
- 不关联到远处静态大簇，不出现大于门控阈值的瞬时跳变。
- 换位后滤波中心保持厘米级稳定。
- 换位前滤波后的平面中心 P95-P05 跨度应明显小于原始约 0.255 m，并在报告中给出实际改善比例。
- 静止时估计速度中位数接近零，补偿层不得制造系统性偏移。

### 后续连续运动序列

- 用户明确收到“现在开始移动”的通知后，低速连续移动约 10 秒；采集仍只读。
- 同时记录未补偿 500 ms 全场层和补偿机器人层。
- 沿跟踪运动方向比较 P95-P05 长度；补偿后必须可量化缩短，并报告实际比例。
- 当前帧中心与补偿点云中心不得产生超过 5 cm 的系统性偏差。
- 处理吞吐保持约 10 Hz，不因补偿窗口无限增长。

## 交付物

- `work/mid360_robot_tracking.py`
- `work/test_mid360_robot_tracking.py`
- 更新后的 pipeline、viewer 和相应测试。
- 两段静止序列的跟踪指标 JSON 和 RRD。
- 后续运动序列、补偿指标 JSON、RRD 和对比截图。
- README、PROJECT_STATUS、task_plan、findings、progress 与 Git 提交记录。
