# Mid-360 二维码参考点联合标定与随机路线回归设计

日期：2026-08-30
状态：用户已批准方案 C；本文把已批准设计固化为实现合同

## 1. 目标

在不修改二维码地图合同、不移动现有围栏顶点的前提下，把 Mid-360 当前输出的“机器人可见点云中位中心”校正为“机器人底盘参考中心”，降低二维码终点残差，并用可复现的随机多轮路线验证到达、桥接、围栏、二维码接管和任务后使能行为。

## 2. 已验证根因

- QR12 内部二维码地图中心为 `(0,-1)`，60个稳定样本的 Mid-360 跟踪中位为 `(0.01094,-0.85851)`，稳定残差14.19 cm。
- 同期内部位置中位为 `(-0.00870,-0.98282)`，yaw为`-95.50°`，score中位0.999689，60/60为QR12/QR_STRONG，排除低分、错码和单帧噪声。
- 候选位置由可见前景连通分量的逐轴中位数生成；不同朝向暴露不同机器人表面，因此该中心不等于底盘旋转中心。
- 旧七点刚体拟合自身记录的RMSE为6.52 cm、最大8.84 cm，并明确警告可见面会移动几何中心。

## 3. 不采用的方案

### 3.1 只重拟合全局二维刚体变换

它只能修正统一旋转和平移，无法解释随机器人yaw旋转的可见中心偏置。

### 3.2 为每个二维码硬编码一个偏移

它会把 Mid-360 外部引导位置与机器人内部 `/location`、`/agv/result` 地图位置混为一个字段，破坏QR确认、QR/LiDAR冲突检查和局部搜索，并且不能泛化到二维码之间的位置。

## 4. 坐标与模型

现有 `training_map`、二维码合同、场景底图和围栏保持不变。新增机器人参考点模型：

```text
base_training_xy
  = R_delta * centroid_training_xy
  + t_delta
  - R(robot_yaw) * body_centroid_offset
```

其中：

- `centroid_training_xy`：现有 Mid-360 跟踪输出；
- `R_delta/t_delta`：只作用于机器人参考点的小幅全局残差修正，不重投影固定场景底图；
- `body_centroid_offset`：机器人机体系中“底盘中心→可见点云中心”的二维偏置；
- `robot_yaw`：同步 `/location` 样本中的 map yaw；
- `base_training_xy`：供围栏、网页机器人位置、轨迹和外部 Go to 使用的位置。

若已配置参考点标定但没有新鲜yaw，则不允许把未修正点当作精确底盘中心：tracking保留原始中心诊断，但供控制/围栏的位置置空并进入`TRACK_UNCERTAIN`。当前项目以已二维码初始化的机器人为前提，因此正常训练和归位期间应持续有yaw。

## 5. 数据合同

新增 `work/mid360_robot_reference_calibration.py`：

```python
@dataclass(frozen=True)
class ReferenceCalibrationSample:
    qr_id: str
    centroid_training_xy: tuple[float, float]
    robot_training_xy: tuple[float, float]
    robot_yaw_rad: float
    score: float
    timestamp: float

@dataclass(frozen=True)
class RobotReferenceCalibration:
    version: str
    rotation_rows: tuple[tuple[float, float], tuple[float, float]]
    translation_m: tuple[float, float]
    body_centroid_offset_m: tuple[float, float]
    fit: dict

    def apply(self, centroid_training_xy, robot_yaw_rad) -> np.ndarray: ...

def fit_robot_reference_calibration(samples) -> tuple[RobotReferenceCalibration, dict]: ...
def evaluate_robot_reference_calibration(calibration, samples) -> dict: ...
def load_robot_reference_calibration(path) -> RobotReferenceCalibration: ...
```

原始现场窗口样本写入被Git忽略的 `outputs/pointcloud/phase17_qr_reference_samples.json`。生产参数写入受版本控制的 `work/config/mount_v2_robot_reference_calibration.json`，包含：

- schema/version；
- 模型三个参数块；
- 标定QR与验证QR；
- 原始样本SHA-256；
- 每点、整体RMSE/P95/max；
- 创建时间和mount ID。

## 6. yaw 数据流

`parse_location_csv_line()`已经解析theta，但 `RobotPriorBuffer`当前丢弃该字段。`RobotLocationPrior`增加可选`theta`字段并验证有限值；旧三参数构造保持兼容。`RobotPriorBuffer`把CSV theta原样保存为training_map yaw。

`LiveMonitoringEngine`在跟踪成功后：

生产live不再额外启动高CPU的`ros2 topic echo /location --csv`进程；`BridgeRobotPriorSource`复用控制桥已经订阅的location遥测，转换到tracking frame，并缓存不晚于当前LiDAR帧的最近样本。旧SSH prior实现保留用于独立诊断和兼容测试，但正式web路径不启动它。

外部引导每次任务开始时用`/location.theta`建立map yaw锚，运动期间用底盘odom yaw增量更新控制方向，避免原地旋转时EKF map yaw漂移造成无限转向。网页仍显示原始定位yaw；新任务或二维码重新定位后重新定锚。

1. 计算并保留`raw_centroid_training_xy`；
2. 若参考点标定未配置，行为与当前完全一致；
3. 若已配置且同步prior含新鲜theta，计算`training_xy=base_training_xy`；
4. 围栏、轨迹和 `MonitoringObservation` 使用修正位置；
5. snapshot增加：
   - `raw_centroid_training_xy`；
   - `reference_mode`：`RAW_CENTROID`、`CALIBRATED_BASE`或`YAW_UNAVAILABLE`；
   - `reference_calibration_version`。

## 7. 现场采样

首选标定集合：QR12、QR13、QR21、QR18；QR17作为困难验证点，QR14/QR11作为扩展验证点。该集合包含非共线位置。

每个主要二维码至少两个相差45°以上的yaw窗口，每个窗口：

- 60帧；
- 正确QR ID；
- QR fresh；
- score ≥ 0.95；
- QR_STRONG；
- TRACKING；
- bridge ONLINE且generation/reconnect不变化；
- 底盘静止、cmd/odom线角速度≤0.01；
- INSIDE、alarm=false。

单个窗口只保存稳态中位数作为拟合样本，避免某个窗口因帧数更多而获得更大权重。拟合必须至少6个窗口、3个非共线二维码，yaw总跨度至少45°。

## 8. 拟合与部署门

拟合对旋转角做有界一维优化；每个候选角度下用线性最小二乘求`translation`和`body offset`。不增加SciPy依赖。

部署必须同时满足：

- 标定集RMSE ≤ 0.05 m；
- 留出二维码RMSE ≤ 0.05 m；
- 留出集最大误差 ≤ 0.08 m；
- QR12的14.19 cm残差明显下降；
- 任一原本≤8 cm的稳定点不得退化超过3 cm；
- `R_delta`正交误差≤1e-6、行列式接近1；
- 所有参数有限；
- 旧配置有时间戳备份且可回滚。

达不到门限时不部署，不通过手工删样本制造合格报告；记录失败点和原因，回到模型或观测质量分析。

## 9. 随机路线回归

使用保存的确定随机种子，先在核心集合`QR12/QR13/QR21/QR18`运行6个非重复相邻目标，至少覆盖长距离、方向反转、重访二维码和雷达远近变化。

核心6轮通过后，只有当目标点启动前保持TRACKING/身份可信/INSIDE时，才条件性加入QR11/QR14/QR17共最多3轮。每轮记录：

- seed、起点、目标、开始/结束时间；
- 状态序列与轨迹；
- 原始中心、修正底盘中心、内部位置；
- QR、score、yaw、最终误差；
- bridge state/generation/reconnect；
- enabled、cmd/odom速度；
- safety/alarm；
- ARRIVED或停止原因。

任何一轮异常都先停止、确认底层失能零速，再分析根因。不得在身份不可信、围栏报警、桥非ONLINE或上一轮仍活动时发下一条命令。

校正后的首轮QR18→QR12把外部底盘中心送到目标约2.6 cm，但目标QR尚未检测就被旧3 cm阈值立即停止；现场再向前约5 cm即可检测QR12并恢复score>0.99。为覆盖标定残差和QR传感器足迹，进入3 cm区域后允许最多4.0 s的`QR_ACQUIRE`有界低速纵向穿越；检测到QR立即交给既有score搜索，超时仍清缓存速度并失能。

## 10. 验收与最终状态

- 现场watchdog诊断确认0.50 s租约在LiDAR计算负载下出现0.683 s接收间隔并误失能；速度租约调整为1.00 s。最高0.08 m/s时理论最大租约内行程为8 cm，仍小于现有0.50 m机器人包络与标定余量；异常停止必须先清缓存速度，进程heartbeat回收仍为5.0 s。
- 纯数学、序列化、prior兼容、engine应用和yaw缺失路径均有RED→GREEN测试；
- 完整测试、compileall、JS和diff检查通过；
- 候选8876先验证，再合并main和重启正式8766；
- 正式浏览器负载下桥保持ONLINE，无旧速度重放；
- ARRIVED保持enabled+zero；
- 整轮结束人工Stop，最终`STOPPED_DISABLED`、enabled=false、cmd/odom线角速度0、VCU安全；
- 围栏运行时文件、审计、备份和历史证据不被覆盖或提交。

## 11. 自审

- 无占位内容；坐标语义、yaw缺失行为和部署门均明确。
- 不修改二维码注册表、固定场景底图或用户围栏。
- 标定、控制、围栏和随机验收的输入输出边界分离。
- 物理运动只在现有控制门下执行，异常先停止再诊断。
