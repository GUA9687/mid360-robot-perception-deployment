# Mid-360 点云游乐场 Todo List

更新时间：2026-08-27

## 使用规则

- 这是当前唯一的学习与实施清单。
- 一次只做“当前任务”，不要同时展开后面的项目。
- 只有得到实际输出、文件或画面后才将 [ ] 改成 [x]。
- 每完成一项，记录一句“看到了什么、学到了什么”。
- 当前阶段只订阅和处理点云，不控制机器人，不修改已经工作的 Livox 驱动运行时。

## 当前任务

> [ ] 下一步：先解除充电并恢复 fresh `/location`；当前 move_state=failed、状态机为 Charging，未发送 QR21 导航目标。

完成标准：

- 当前 ED25519 指纹显示为：
  SHA256:UufJ6yWBrjMWcblc9bzGKWRCnVAWHRQYfR3CE1us6d4
- root 管理登录后，hostname 输出 cstipc。
- comstar 账户存在，开发操作通过 runuser 切换为 comstar。
- 不在聊天中发送密码，密码只在本地终端输入。

完成后记录：

- 登录是否成功：成功
- hostname：cstipc
- 当前管理登录用户：root
- 开发运行用户：comstar（uid 1000）
- 架构：aarch64
- 是否有图形桌面：有，comstar 登录在 DISPLAY :0

---

## 0. 已确认的起点

- [x] 0.1 确认长期研发主机为 192.168.61.20。
- [x] 0.2 确认 Mid-360 端点为 192.168.61.31。
- [x] 0.3 确认 ROS 1 Master 位于 192.168.61.20:11311。
- [x] 0.4 确认发布节点为 /livox_lidar_publisher2。
- [x] 0.5 确认实时话题为 /livox/lidar 和 /livox/imu。
- [x] 0.6 两次独立读取点云，频率约 10 Hz。
- [x] 0.7 确认一帧约 2 万点。
- [x] 0.8 确认 PointCloud2 字段为 x、y、z、intensity、tag、line、timestamp。
- [x] 0.9 确认每点 point_step 为 26 字节。
- [x] 0.10 确认近期目标是学习点云二次开发，不接机器人控制。

## A. 开发入口与现有能力

- [x] A1 通过 root 本地密码登录 .20，确认 cstipc/aarch64，并确认 comstar 开发账户存在。
- [x] A2 检查 ROS Noetic、Python、NumPy、RViz、PCL 和可选 Open3D 是否可用。
- [x] A3 确认 /opt/livox-dev-runtime 为 root 所有，只作为数据源，不在里面写学习代码。
- [x] A4 确认开发目录使用 /home/comstar/lidar_playground，开发文件归 comstar 所有。
- [x] A5 确认 .20 有图形桌面，comstar 会话运行于 DISPLAY :0。
- [x] A6 根据实测选择第一版显示方式：.20 负责 ROS 点云发布，Windows 使用 Python/NumPy/Matplotlib 查看。

能力检查结果：

- ROS：Noetic
- Python：3.8.10
- NumPy：1.17.4
- rostopic：可用
- rosbag：可用
- RViz：可用
- pcl_ros：可用
- pcl_viewer：未发现
- Open3D：未安装，不作为当前阻塞项
- /livox/lidar：sensor_msgs/PointCloud2，约 10 Hz
- RViz：程序已安装，但 ARM64 图形栈缺少可用的 Rockchip 桌面 OpenGL 驱动；OGRE 初始化崩溃，因此第一版不使用本机 RViz

阶段完成标准：

- 能以普通开发账户进入主机。
- 能读取 /livox/lidar。
- 知道 RViz、Open3D、PCL 哪些已经安装。
- 没有修改现有驱动服务。

## B. 第一次亲眼看点云

- [x] B1 从 Windows 订阅一帧 /livox/lidar 并保存 NPZ 快照。
- [x] B2 验证 NPZ 点数和 PointCloud2 原始点数一致。
- [x] B3 用 Matplotlib 打开交互式 3D 点云窗口。
- [x] B4 显示 X、Y、Z 坐标轴。
- [x] B5 按高度 Z 着色。
- [x] B6 按距离着色。
- [x] B7 按 intensity 着色。
- [x] B8 将点大小从 1 调整为 2，并使用 linewidths=0 改善显示。
- [x] B9 保存第一张亲手绘制的强度点云截图。
- [x] B10 观察约 100 ms 单帧的断续弧线、远近稀疏差异和非重复扫描特性。

阶段完成标准：

- 能稳定读取并查看真实点云快照。
- 能指出地面、墙体和至少一个现场物体。
- 能说明 X、Y、Z 三个方向。

## C. 保存和回放

- [x] C1 在 /home/comstar/lidar_playground 建立独立开发目录和 recordings 子目录，所有者为 comstar:comstar。
- [x] C2 记录 10 秒 /livox/lidar 和 /livox/imu rosbag，文件约 44 MB。
- [x] C3 使用 rosbag info 检查话题、消息数、时长和文件大小。
- [x] C4 将 bag 重映射到 /playback/livox/lidar 和 /playback/livox/imu 回放，点云约 10 Hz，日志正常结束。
- [x] C5 保存一帧空场点云：`outputs/pointcloud/mid360_empty_scene.npz`，19,968 点，7 个字段，全部 XYZ 有限；SHA-256 `5437098EC6742B12C193BE0A669C42D33A54DDB6BAAA5F043BA5B6DCE2CD56EE`。
- [x] C6 保存一帧有目标点云：首次 `mid360_robot_scene.npz` 含人员污染并保留作对照；重扫的干净文件为 `mid360_robot_scene_clean.npz`，19,968 点，SHA-256 `47C1B64E2CD7DFDDC9D536A202CA54DA0B2CD1868965050BBEE1532D03B25BD8`。
- [x] C7 将实时快照导出为 NPZ：outputs/pointcloud/mid360_first_snapshot.npz。
- [ ] C8 将快照导出为 PCD 或 PLY。
- [x] C9 验证 NPZ 保存与重新读取后的点数、字段和 metadata 一致。

阶段完成标准：

- 至少有一个可回放 rosbag。
- 至少有一份空场快照和一份有目标快照。
- 离线读取的字段与实时 PointCloud2 一致。

## D. 点云统计与坐标理解

- [ ] D1 打印每帧点数和消息频率。
- [ ] D2 打印 X、Y、Z 的最小值、最大值、中位数。
- [ ] D3 计算每个点到雷达的距离。
- [ ] D4 打印距离分布的 P50、P90、P99。
- [ ] D5 打印 intensity 的最小值、最大值、均值和分位数。
- [ ] D6 统计无效值、NaN 和 Inf。
- [ ] D7 统计 tag 和 line 的取值分布。
- [ ] D8 检查逐点 timestamp 是否单调以及一帧内跨度多大。
- [ ] D9 输出一份 stats.json。

阶段完成标准：

- 可以用数字描述一帧点云，而不只是“在 RViz 里看到了”。
- 能解释距离、反射强度和逐点时间戳的基本含义。

## E. Python 点云查看器

- [ ] E1 将 PointCloud2 转换成 NumPy 结构化数组。
- [ ] E2 为转换函数编写合成数据单元测试。
- [ ] E3 加载 NPZ、PCD、PLY 离线快照。
- [ ] E4 显示 XYZ 点云。
- [ ] E5 按高度 Z 着色。
- [ ] E6 按距离着色。
- [ ] E7 按 intensity 着色。
- [ ] E8 按逐点 timestamp 着色。
- [ ] E9 在窗口中显示坐标轴和点数。
- [ ] E10 保存查看器截图。

阶段完成标准：

- 同一份快照可以使用四种颜色模式显示。
- 关闭雷达后仍能通过离线文件复现实验。

## F. ROI 与降采样

- [ ] F1 增加 X 范围裁剪。
- [ ] F2 增加 Y 范围裁剪。
- [ ] F3 增加 Z 范围裁剪。
- [ ] F4 将 ROI 参数保存到 playground.yaml。
- [ ] F5 输出裁剪前后点数和保留比例。
- [ ] F6 实现 1 cm 体素降采样。
- [ ] F7 实现 2 cm 体素降采样。
- [ ] F8 实现 5 cm 体素降采样。
- [ ] F9 对比不同体素大小下的点数、耗时和轮廓。

阶段完成标准：

- 能只保留训练区域。
- 能解释体素越大为什么速度更快、细节更少。

## G. 地面分离

- [ ] G1 先用高度阈值粗分地面和非地面。
- [ ] G2 显示高度阈值分割结果。
- [x] G3 使用确定性 RANSAC 候选搜索加 SVD 精配准拟合地面平面，保存 `mid360_ground_frame_transform.json`。
- [x] G4 检查拟合平面法向量：约 `[-0.9808, 0.0149, 0.1944]`；旋转矩阵行列式 1、正交误差约 `1.1e-16`。
- [x] G5 输出平面方程和地面高度：雷达原点距地面约 `1.7907 m`，90% 拟合残差约 `4.8 cm`。
- [ ] G6 将地面显示为灰色，非地面显示为彩色。
- [ ] G7 保存去地面后的点云。

阶段完成标准：

- 固定设施和目标不会因为地面阈值设置错误而被大量删除。
- 能说明简单 Z 阈值和 RANSAC 平面的区别。

## H. 聚类和包围盒

- [ ] H1 对非地面点运行 DBSCAN 或欧式聚类。
- [ ] H2 为不同聚类分配不同颜色。
- [ ] H3 输出每个聚类的点数。
- [ ] H4 输出每个聚类的中心位置。
- [ ] H5 输出每个聚类的长、宽、高。
- [ ] H6 绘制轴对齐包围盒。
- [ ] H7 调整聚类半径并观察目标何时被拆分。
- [ ] H8 调整最小点数并观察噪点变化。
- [ ] H9 保存聚类结果和 clusters.json。

阶段完成标准：

- 场地中主要独立物体能够形成可解释的聚类。
- 能解释聚类合并和聚类碎裂的原因。

## I. 静态背景差分

- [x] I1 采集约 30 秒空场多帧点云序列：300 帧、约 10.00 Hz、5,999,904 点，保存为 `outputs/pointcloud/mid360_empty_30s_frames.npz`。
- [x] I2 将多帧空场点云转为体素占据背景；过滤后有效点 5,414,538，确认 Mid-360 非重复扫描下 5 cm/70% 阈值过严。
- [x] I3 保存背景模型：严格版 `mid360_empty_background_5cm.npz`（3,248 体素）和推荐研发版 `mid360_empty_background_10cm_p50.npz`（5,838 体素）。
- [x] I4 当前点云与背景进行体素邻域差分：单帧 clean 前景 3,508 点；追加 100 帧持续占据差分后压缩到 214 个持续新增体素。
- [x] I5 显示前景点：已保存单帧前景预览和 214 个持续新增体素预览。
- [ ] I6 人进入场地时观察前景。
- [x] I7 机器人进入场地时观察前景：机器人换位约 1.42 m 后，候选簇从 `[-2.84,-1.37]` 移到 `[-1.43,-1.59] m`，高度/尺寸保持一致，身份已通过随动确认。
- [ ] I8 调整背景阈值，减少墙面和地面残留。

阶段完成标准：

- 能稳定回答“场地中哪里出现了原来没有的东西”。
- 暂时不要求判断目标类别。

## J. 时间窗口与运动目标

- [x] J1 显示单个约 100 ms 点云：Rerun `world/lidar/raw_100ms` 已持续显示，现场单帧约 1.8 万有效点。
- [ ] J2 累积最近 200 ms 点云。
- [ ] J3 累积最近 300 ms 点云。
- [x] J4 累积最近 500 ms 点云：Rerun `world/lidar/dense_500ms` 使用按时间裁剪的 500 ms 滑窗，现场约 9 万到 11 万点。
- [ ] J5 按点龄给累积点云着色。
- [x] J6 让目标缓慢移动并观察拖影：已确认 500 ms 未补偿密集层存在短拖影，后续任务正是加入平移补偿。
- [ ] J7 比较不同窗口的目标点数和轮廓完整度。
- [x] J8 记录处理延迟：Rerun 已持续记录 `diagnostics/processing_ms`，并同步记录 raw/dense/foreground 点数。

阶段完成标准：

- 能亲眼看到非重复扫描中点数、延迟、拖影三者的权衡。

## K. 下一阶段入口

- [x] K1 使用尺寸、高度和点数规则筛选机器人候选聚类：世界坐标 XY 网格连通、三维恢复和分位数包围范围已实现。
- [x] K2 输出机器人候选中心和包围盒：Rerun `world/robot/center` 与 `world/robot/box` 已接入。
- [x] K3 在连续帧中保存候选中心轨迹：Rerun 有界轨迹和 JSON 指标已接入。
- [x] K4 实现最简单的最近邻或卡尔曼跟踪：采用显式种子、恒速度预测和 α-β 滤波，含 COASTING/LOST。
- [x] K5 再决定是否需要反光标记或学习型检测器：单机器人静止阶段不需要；多机器人身份阶段再评估反光标记。

## L. 单机器人点云运动补偿

- [x] L1 只保存已关联机器人点和对应滤波中心，不平移全场点云。
- [x] L2 实现严格 500 ms 机器人点时间窗和纯平移补偿。
- [x] L3 在 Rerun 同时显示蓝色未补偿全场层和绿色机器人补偿层。
- [x] L4 用合成恒速度和纯平移数据完成 RED→GREEN 单元测试。
- [x] L5 用两段静止 100 帧序列验证跟踪覆盖和中心抖动。
- [x] L6 采集机器人连续低速运动序列：正式复采为 300 帧、约 29.90 秒、600 万点。
- [x] L7 量化沿运动方向的未补偿/补偿 P95-P05 长度：0.5/1.0/1.5 s 三档窗口均完成。
- [x] L8 保存运动补偿指标和 RRD；默认 0.5 s 改善可测，1.5 s 诊断中位改善约 10.59%。

## M. 训练场坐标与虚拟围栏

- [x] M1 复用机器人二维码世界坐标：QR `00000013=(0,0)`，`00000021` 为 +Y 参考，负 X 侧为 `00000014/17/18`。
- [ ] M2 采集 QR13、QR21、QR17 三个场地参考点在 Mid-360 中的机器人中心。
- [ ] M2a 确认 Task + Charge Standby + fresh `/location` + 可取消导航链路全部通过。
- [ ] M3 求解并保存 `mid360_ground → training_map` 二维刚体变换。
- [ ] M4 实测并保存训练区围栏多边形。
- [ ] M5 加入机器人安全包络，不只判断中心点。
- [ ] M6 在 Rerun 显示地图坐标轴、围栏和机器人包围盒。
- [ ] M7 输出 INSIDE / NEAR_BOUNDARY / OUTSIDE 状态。
- [ ] M8 用离线位置完成围栏内外和边界测试。
- [ ] M9 保持只读监控，不发送停止或归位命令。

K 阶段开始前，先回顾 A–J 阶段的实验结论。

## 学习记录

每完成一个阶段，在这里增加一条：

- 日期：
- 完成项目：
- 最重要的发现：
- 遇到的问题：
- 下一项：

### 2026-08-26：开发入口确认

- 完成项目：A1–A6
- 最重要的发现：现有 ARM64/ROS Noetic 环境已经足够开始，Open3D 暂时不需要安装。
- 遇到的问题：comstar 不接受当前密码登录，改用 root 认证并用 runuser 以 comstar 身份执行开发命令。
- 图形结论：.20 的 Xorg 没有连接的 HDMI/DP 输出，缺少 rockchip_dri.so；软件渲染下 RViz 仍在 OGRE RenderSystem_GL 初始化时崩溃。
- 下一项：在 Windows 保存一帧 NPZ，并用 Matplotlib 交互查看。

### 2026-08-26：第一帧真实点云

- 完成项目：B1、B2
- 最重要的发现：实时一帧包含 20,064 点，NPZ 重读后的点数、字段、frame_id 和 point_step 与 PointCloud2 完全一致。
- 输出文件：outputs/pointcloud/mid360_first_snapshot.npz
- 静态预览：outputs/pointcloud/mid360_height_preview.png
- 下一项：确认交互式窗口可见并亲手旋转点云。

### 2026-08-26：亲手绘制第一张三维点云

- 完成项目：B3、B4、B5
- 最重要的发现：三维散点图的 X/Y/Z 分别来自 xyz_valid 的第 0/1/2 列，颜色 c 使用第 2 列即可按高度着色。
- 实际操作：创建 Figure、3D Axes、scatter、三轴标签、标题和颜色条，并执行 plt.show()。
- 下一项：把颜色值从 Z 高度换成三维距离 distance_valid。

### 2026-08-26：按距离着色

- 完成项目：B6
- 最重要的发现：保持 XYZ 坐标不变，只替换 scatter 的 c 参数，就能改变颜色表达的物理量。
- 实际操作：使用 distance_valid 作为颜色值，颜色条单位变为米。
- 下一项：提取原始 intensity，并只保留 valid_mask 对应的反射强度。

### 2026-08-26：按反射强度着色

- 完成项目：B7
- 最重要的发现：本帧 intensity 中位数为 11，95% 分位为 49，最大值为 152；用 99% 分位 109 限制颜色上限，可避免少数高反射点压缩大多数颜色。
- 实际操作：intensity_valid 与 xyz_valid 均为 13,840 项，使用 intensity_valid 作为 scatter 的颜色值。
- 下一项：调整点大小、固定观察角度并保存截图。

### 2026-08-26：保存第一张点云作品

- 完成项目：B8、B9
- 输出文件：outputs/pointcloud/my_first_intensity_cloud.png
- 文件大小：253,186 字节
- 实际视角：elev=90、azim=-90，接近鸟瞰图
- 最重要的发现：同一份 XYZ 可以通过点大小、视角和颜色范围获得完全不同的可读性。
- 下一项：解释单帧中的断续弧线和非重复扫描。

### 2026-08-26：完成第一次点云观察

- 完成项目：B10，B 阶段全部完成
- 最重要的发现：10 Hz 话题的一帧约对应 100 ms；Mid-360 单帧是扫描轨迹与物体表面的稀疏交点，多帧累积会变密但可能产生运动拖影。
- 下一项：在 Linux 录制 10 秒 /livox/lidar 和 /livox/imu rosbag。

### 2026-08-26：建立 Linux 学习目录

- 完成项目：C1
- 实际路径：/home/comstar/lidar_playground/recordings
- 所有者：comstar:comstar
- 最重要的发现：现有 /opt 运行时继续只负责发布，学习数据写入普通用户目录。
- 下一项：录制第一份 10 秒 rosbag。

### 2026-08-26：第一份 rosbag

- 完成项目：C2
- 文件：/home/comstar/lidar_playground/recordings/mid360_first_10s.bag
- 大小：约 44 MB
- 所有者：comstar:comstar
- 记录话题：/livox/lidar、/livox/imu
- 说明：timeout 返回 124 是 10 秒计时结束；最终 bag 已正常收尾且没有残留 .active 文件。
- 下一项：用 rosbag info 读取实际时长和消息数量。

### 2026-08-26：检查 rosbag 内容

- 完成项目：C3
- 有效时长：8.7 秒
- 文件大小：43.8 MB
- 总消息数：1,834
- /livox/lidar：87 条 PointCloud2，约 10 Hz
- /livox/imu：1,747 条 Imu，约 200 Hz
- compression：none，44/44 chunks
- 下一项：重映射到 /playback 命名空间回放，避免影响实时话题。

### 2026-08-26：第一次 rosbag 回放

- 完成项目：C4、C7、C9
- 回放话题：/playback/livox/lidar、/playback/livox/imu
- 回放点云频率：约 10 Hz
- 回放结束：日志显示 Done，进程自然退出
- 隔离效果：实时 /livox/lidar 未被同名回放发布者干扰
- NPZ：20,064 点，保存和重读一致
- 下一项：准备空场并保存空场快照。
