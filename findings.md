# Mid-360 技术记忆

## 当前迁移事实

- 正式项目根：`C:\CODE\mid360雷达`。
- 迁移源目录仅作为备份保留；迁移完成后不再从源目录启动程序。
- 旧项目总量约 917 MB：虚拟环境约 522 MB、Rerun 工具约 194 MB、实验输出约 200 MB。
- 旧 Python 虚拟环境不能直接作为新项目环境使用，必须根据 `work/rerun_requirements.txt` 在新路径重建。
- 大型点云和可视化工件要物理保留在新项目，但用 manifest 和 SHA-256 管理，不进入普通 Git。

## 已确认的系统边界

- Mid-360 数据源为外部 ROS 1 主机的 `/livox/lidar`，当前开发程序只读订阅。
- 当前阶段不发布机器人控制消息、不调用运动服务、不修改 Livox 驱动运行时。
- Rerun 本地服务必须显式绑定 `127.0.0.1`，不能使用默认的 `0.0.0.0`。
- Rerun 0.36.3 正确参数为 `--expect-data-soon` 和 `--web-viewer-port`。

## 当前数据和模型基线

- 实时点云约 10 Hz，原始 PointCloud2 约 2 万点/帧，字段为 `x,y,z,intensity,tag,line,timestamp`。
- 300 帧空场序列包含 5,999,904 个点；当前推荐背景是 10 cm 体素、50% 帧出现率，共 5,838 个体素。
- 地面拟合得到雷达离地约 1.79065 m，`mid360_ground` 为右手 Z-up 世界坐标。
- 机器人候选换位前中心约 `[-2.8409,-1.3710,0.9614] m`，换位后约 `[-1.4341,-1.5858,0.8249] m`，平面位移约 1.4231 m。
- Rerun 当前显示单帧、500 ms 密集层、背景、前景、换位标注和诊断；500 ms 层约 9 万到 11 万点，尚未运动补偿。
- 完整迁移前技术记录保存在 `docs/history/pre-migration-findings.md`，当前状态摘要见 `PROJECT_STATUS.md`。

## 当前研发判断

- 下一步不是训练点云神经网络，而是将已确认机器人的持续聚类接入逐帧输出。
- 同时保留原始 100 ms 层和未补偿 500 ms 层，再添加补偿层，才能客观比较拖影改善。
- 世界 X/Y 尚未与二维码地图航向对齐；在接归位导航之前需要单独完成坐标对齐。
- Git 只保存可再生的源码和知识；大数据是否需要远程版本化以后再评估 Git LFS/DVC，不在本次迁移中扩大范围。

## 2026-08-28 持续跟踪设计盘点

- 当前 `prepare_frame_layers()` 每帧只返回 `raw_world`、未补偿 `dense_world` 和 `foreground_world`，还没有聚类、轨迹状态或补偿层。
- `SlidingPointWindow` 只保留 `(receive_time, xyz)`，可以作为运动补偿的原始时间窗，但需要新增按帧访问或基于估计位置重投影的接口，不能只使用当前拼接结果。
- 背景差分在雷达坐标完成，再把前景转换到 `mid360_ground`；聚类和运动约束应继续在世界坐标执行。
- 2026-08-28 恢复时 Git `main` 为 clean，HEAD `4460769`；先前持续 Viewer 已结束，端口 9876 未监听，因此设计阶段没有后台 Viewer 干扰。
- 现有两段 100 帧序列分别是机器人换位前、换位后的静止记录，不包含机器人在 500 ms 时间窗内持续运动的过程；它们足以验证静止跟踪抖动，但不能证明运动补偿有效。
- 每 5 帧抽样一次并在已确认机器人包围盒外扩 ROI 内统计：换位前 20 个样本的机器人前景点数中位数约 107，平面中心 P95-P05 跨度约 0.255 m；换位后中位数约 329.5 点，平面中心跨度约 0.018 m。第一版跟踪必须能处理近侧/稀疏视角的大幅中心抖动，不能直接把单帧中位数当作稳定轨迹。
- 完整 100 帧静止验收：换位前和换位后均有 99/100 帧 TRACKING，均无 COASTING/LOST；首帧用于连续命中确认。
- 换位前原始测量平面跨度约 0.2673 m，滤波后约 0.1586 m，改善约 40.67%；换位后从约 0.02383 m 降到 0.01223 m，改善约 48.68%。
- 两个新 RRD 各包含 28 个实体路径；离线视觉检查确认机器人黄色包围盒/轨迹、机器人诊断曲线与世界点云同时显示，Viewer 数据源未连接实时 ROS。
- 2026-08-28 50 帧实时只读 smoke 约 9.996 Hz、最终 raw/dense/foreground 为 18,038/90,764/3,670；旧 `after_move` 种子附近 0 帧 TRACKING，状态一直 UNINITIALIZED。不能把场景中的其他前景自动指定为机器人，需要现场把机器人放回已确认起点或提供新的身份确认。
- 独立代码审查要求静止验收显式覆盖速度、补偿中心偏差和确认种子偏移，并指出 live 指标样本无界。修复后阈值为：速度中位数 <=0.15 m/s、补偿中心误差 P95 <=0.05 m、跟踪中心到确认种子 <=0.10 m；before/after 六项均通过。
- 修复后的静止附加指标：before 速度中位数约 0.0947 m/s、补偿中心误差 P95 约 0.04844 m、种子偏移约 0.03573 m；after 分别约 0.00969 m/s、0.00339 m、0.01165 m。
- `RobotTrackingMetrics` 采用默认最多 10,000 个样本的环形缓冲；总帧数、状态计数和最大跳变继续在线累计，持续 live 内存不再随运行时间线性增长。
- 用户按现场门准备机器人后，旧 `after_move` 种子仍无法初始化。新的 30 帧持续候选分析定位机器人当前中心约 `[-2.9708,-1.4020,0.8972] m`，尺寸中位数约 `0.2403×0.4783×1.2088 m`、点数中位数约 95.5，30/30 帧出现；它更接近早期位置。
- 使用当前种子重放静止 30 帧，28 帧 TRACKING、1 帧 COASTING、无 LOST，覆盖率约 93.33%，证明当前候选身份和新种子可用于运动采集。
- 连续运动序列共 150 帧、约 14.90 s、300 万点、约 10.002 Hz；跟踪 149/150 帧、无 COASTING/LOST，轨迹平面跨度约 0.413 m。
- 500 ms 窗口实际位移中位数仅约 0.0685 m；沿窗口运动方向的未补偿/补偿 P95-P05 长度中位数约 0.4950/0.4825 m，中位改善仅约 2.68%。约 84.96% 窗口为正改善，最佳窗口约 17.91%，说明补偿方向正确，但运动幅度不足以形成强验收证据。
- 正式复采为 300 帧、29.90 s、600 万点、约 10.000 Hz；使用新起点 `[-2.7660,-1.4057] m` 后 299/300 帧 TRACKING、无 COASTING/LOST，平面轨迹跨度约 2.477 m。
- 正式复采默认 0.5 s 窗口位移中位数约 0.0492 m，补偿改善中位数约 1.35%，78.69% 窗口为正；运动更长但速度更低，因此单个 0.5 s 窗口的拖影仍小。
- 使用同一录制做窗口敏感性分析：1.0 s 窗口位移中位数约 0.0975 m、改善中位数约 5.01%、90.14% 窗口为正；1.5 s 窗口位移中位数约 0.1461 m、改善中位数约 10.59%、95.27% 窗口为正。
- 结论：无需第三次采集。默认 0.5 s 用于低延迟，1.0～1.5 s 可用于低速目标的更密/更明显视觉层；补偿只处理平移，不处理偏航。

## 2026-08-28 二维码地图只读核验

- `192.168.2.123` 当前 ping 和 TCP/22 可达，邻居 MAC 为 `9C-B7-93-11-E5-DD`、状态 Reachable。
- Paramiko 无认证握手得到当前 SSH ED25519 指纹 `SHA256:ssQYPqPTWUXQJIzZ+YZDukunDIy1K2PMg+P/I0N9F9E`，与迁移前项目记录完全一致；OpenSSH banner 为 Ubuntu OpenSSH 8.9p1。
- Windows `ssh-keyscan` 因与服务端首选 KEX `sntrup761x25519-sha512@openssh.com` 的兼容问题未返回公钥；改用 Paramiko 只读握手取得并核对主机密钥，没有请求密码。
- 活动 `/agv_code_reader_node` 运行参数明确指向 `/opt/tetraelc/applet/robot_base/TRobot_BASE/core/config/agvcode.csv`；该文件 SHA-256 为 `2c31b4bb...cac0d18`，启动日志逐条打印了全部 7 行坐标，没有文件打开失败。
- 二维码坐标表以米/弧度定义：`00000013=(0,0,0)`、`00000012=(0,-1,0)`、`00000011=(0,-2,0)`、`00000014=(-1,-2,0)`、`00000017=(-2,-2,0)`、`00000018=(-2,-1,0)`、`00000021=(0,1,0)`。
- 源码计算公式是 `T_world_base = T_world_qr * T_qr_camera_observation * T_camera_base`，相机到底盘参数为 `(x=0, y=-0.195 m, theta=-1.5708 rad)`；结果发布到 `/agv/result`，订阅者包含 EKF 和 HMI。
- 默认地图 JSON 的节点坐标与二维码表吻合：LM1 `(0,1)`、LM2 `(0,-2)`、LM3 `(-2,-2)`、LM4 `(-2,-1)`，另有 LM0 `(0,1.37)`；分辨率 0.05 m。
- `/map_node` 运行参数 `map_name=b66be...` 与磁盘默认 mapinfo 文件名 `d723...` 不同；只能确认两者坐标内容吻合，不能声称活动 map ID 等于默认文件名。
- 对 `/agv/result` 和 `/location` 各做 6 秒只读 `echo --once` 均无新消息；坐标定义及节点加载已确认，但当时没有观测到新的二维码检测/融合定位消息。

## 2026-08-28 专用 SSH 与导航前检查

- 用户授权持久专用 root SSH 公钥。生成独立 ED25519 key，公钥指纹 `SHA256:YoL18NKSN4Rh//F2NCXlN5YJUiV4BDpY/dX2MlF8tZM`；未覆盖已有 key。
- 远端先备份 `/root/.ssh/authorized_keys` 到 `authorized_keys.codex-backup-20260828-162750`，再追加 `from="192.168.2.125",restrict` 公钥；原有 1 行变 2 行，owner/mode 为 root:root/600。
- `BatchMode=yes`、禁用 password/keyboard-interactive、严格专用 known_hosts 的 root 登录验证成功；本机私钥仅当前用户和 SYSTEM 可读。
- 导航前只读检查不通过：`/waypoint_nav ground_verified=False`；`/move_state` 新鲜值为 `failed`；`/livox_location` 和 `/location_status` 无发布者，`/location` 在有 publisher 的情况下 6 秒无数据；只有 `/odom` 约 47 Hz。
- `/pose_nav` 是独立状态机接口，不经过 waypoint_nav，但源码要求机器人处于 Task、充电状态为 Standby、且不在 mapping。日志显示 16:32:36 充电状态机从 Standby 进入 Charging，因此没有发送 QR21 目标。

## 2026-08-28 后台工具导出交叉核验

- 本地 `robot_backend.exe` 运行，子进程监听 `0.0.0.0:8765` 和 `0.0.0.0:2333`；在不受信任网络中不建议长期保持运行。
- Chrome `file://` 页面因浏览器控制策略无法自动化，未点击页面；改用同一后端 WebSocket 的只读命令。后端已是目标 IP `172.20.0.47`，没有发送 SetRobotIp。
- 只发送 `GetRobotIp` 和 `ExportMapFromRobot`；明确未发送 ImportMapToRobot、ConfirmChargeStation、RobotBasePointNavCmd、RobotBaseChargeCmd。
- 导出得到 5 站点、8 条有向路径、7 个二维码。地图和二维码 SHA-256 与 SSH 直接读取结果完全一致，逐行二维码坐标也一致，overall_match=true。

## 2026-08-28 本次项目目录探查

- 正式项目根为 `C:\\CODE\\mid360雷达`，当前 `main` 工作区干净，最新提交为 `653ef71 docs: record robot QR map coordinates`；当前没有本地功能分支。
- 项目组织为：`work/` 放生产 Python、测试、依赖和操作说明；`outputs/` 放本地大体量点云、背景模型、RRD、PNG、指标和审计报告；`docs/` 放迁移历史、设计规格、实施计划和 SDD 审查材料；根目录放 `README.md`、`PROJECT_STATUS.md`、`task_plan.md`、`findings.md`、`progress.md`。
- 已跟踪 Git 文件 71 个；本地 `outputs/pointcloud/` 中有 22 个 NPZ、12 个 RRD 和 11 个 PNG，合计约 762 MB，依照 `.gitignore` 不进入普通 Git，并通过 manifest/指标中的路径、大小和 SHA-256 管理。
- 代码链路已确认由 `mid360_rerun_viewer.py` 编排：输入层通过离线 NPZ 或只读 TCPROS `/livox/lidar`，`mid360_rerun_pipeline.py` 做结构化点解码、背景差分、地面变换和 500 ms 全场时间窗，`mid360_robot_tracking.py` 做候选/关联/状态机/机器人点窗补偿，Viewer 负责 Rerun 图层和诊断，`mid360_robot_tracking_eval.py` 负责离线静止/运动指标。
- 二维码审计报告已经把 `training_map` 的原点、轴向和 7 个二维码坐标固定下来，但尚未生成 `mid360_ground → training_map` 的实测二维刚体变换 JSON，也尚未把围栏或越界状态接入查看器；当前仍是只读监控边界。
- 本次探查只读取源码、文档、Git 状态和本地工件元数据，没有启动 ROS/Rerun、没有读写设备、没有修改源码或运行态；后续需要在真实场地采集 QR13/QR21/QR17 三个参考点后才能进行坐标配准。
- 文档漂移：`outputs/Mid360_Rerun_使用说明.md` 第 102 行仍写着“持续聚类尚未接入每帧实时输出”，与当前 `mid360_rerun_viewer.py` 已接入的跟踪图层/诊断相矛盾；`outputs/todolist.md` 顶部仍保留旧 SSH 指纹 `SHA256:UufJ...`，而最新只读审计报告记录的当前指纹是 `SHA256:ssQY...`。这些文件需要在下一次文档整理时修正，不能作为当前实现状态的唯一依据。
