# Mid-360 外部监控系统实施计划

## Goal

在 `C:\CODE\mid360雷达` 持续构建固定式 Mid-360 外部监督系统：可靠跟踪机器人、判定虚拟围栏、报警，并逐步增加网页、急停和 goto，同时保留可回放证据、测试与 Git 记录。

## Next Step

步骤4严格历史重放和步骤6采样工具已经实现。下一步在真实场地完成4点×8视角采集，然后实现`validate-tracking --site <site>`。

## Current Phase

公开部署指导：逐步把现有研究工具收敛为陌生用户可直接运行的命令。

## Phases

### Public Deployment Step 1：实时点云预检

- [x] 定义陌生用户命令、输出和错误合同。
- [x] 保留旧 `ros1_topic_probe.py` CLI并提取可调用探针。
- [x] 新增 `mid360_deploy.py preflight`，自动发现publisher URI。
- [x] 生成 `site.json`、快照和预检报告。
- [x] 定向测试、完整基线和真实30帧点云验收。
- [x] README加入可直接执行的第一步。

**Status:** complete — 真实30/30帧、10.006 Hz、点数中位19968，三份输出均验证可读

### Public Deployment Step 2：空场背景

- [x] 设计`capture-background --site`和三份输出。
- [x] 提取可调用的150帧批采集函数并保持旧CLI兼容。
- [x] 实现两批采集、300帧合并和时间顺序检查。
- [x] 固定生成10 cm/50%背景并更新site工件索引。
- [x] 测试失败不覆盖已有正式背景。
- [x] 使用既有300帧空场重建，3191个voxel key和presence count与生产背景完全一致。

**Status:** complete — 定向21项通过，离线重建与生产背景逐项相等；真实新场地采集等待该场地空场时运行

### Public Deployment Step 3：地面坐标拟合

- [x] 分析背景平面候选并确认地面为最大单侧支持平面。
- [x] 实现确定性RANSAC、四轮原始点协方差精化和右手坐标变换。
- [x] 实现`calibrate-ground --site`、三份输出、site索引和失败不覆盖。
- [x] 合成倾斜地面、墙面干扰、确定性和runtime兼容测试。
- [x] 使用既有300帧空场验证，新旧高度差0.188 mm、法向差0.00399°、P95残差1.295 cm。

**Status:** complete — 新拟合与正式mount-v2 ground transform高度、法向、原点和旋转一致

### Public Deployment Step 4：训练场坐标标定

- [x] 实现2D Kabsch刚体拟合、非共线检查、残差和runtime transform合同。
- [x] 实现100帧稳定前景体素、唯一目标选择和ground中心精化。
- [x] 实现交互式`calibrate-map --reference ID X Y`及原始参考序列保存。
- [x] 实现samples/transform/report/preview、site索引和失败不覆盖。
- [x] 合成与定向35项通过；现有七点复现旧工程变换，但机器人可见中心未通过新5/8 cm严格门。
- [x] 增加`--sequence ID NPZ`历史重放入口，禁止重放时连接ROS。
- [x] 使用QR21、QR13、REF-A旧安装位三点原始序列重放严格5/8 cm标定。

**Status:** complete — 三点真实replay RMSE 0.0267 m、最大0.0337 m，通过严格5/8 cm门

### Public Deployment Step 5：机器人覆盖验证

- [x] 确认现场命令、输出、通过门槛和失败后的重做范围。
- [x] 先写覆盖分析失败测试并观察模块缺失的预期RED。
- [x] 实现多位置体素出现概率差、机器人组件和逐帧回波指标。
- [x] 实现`verify-coverage`现场采集及历史序列重放。
- [x] 使用mount-v2七点历史序列实际重放验收。
- [x] 完整回归、文档和独立提交。

**Status:** complete — live/replay共用同一分析路径；七点历史指标逐点复现，完整329项通过

### Public Deployment Step 6：机器人多位置多视角样本

- [x] 固化现场与历史重放命令、样本和模型合同。
- [x] 先写样本窗口、相对视角、距离分桶和部署命令失败测试。
- [x] 复用现有候选生成/身份特征，生成多视角软模板。
- [x] 实现`capture-robot-samples` live/replay及原始样本manifest。
- [x] 使用现有历史数据完成可重放部分验收，明确缺失视角。
- [x] 完整回归、文档和独立提交。

**Status:** complete — 软件与完整32窗口合成live/replay通过；真实场地只需按命令采集实际32窗口

### Public Deployment Tool：统一执行与重放

- [x] 步骤1至步骤4统一收敛到`mid360_deploy.py`。
- [x] 每一步保留原始输入或确定性中间工件，使结果可离线复算。
- [ ] 补齐统一的历史数据重放验收和场地状态检查。
- [ ] 全部部署步骤稳定后再封装PowerShell入口或独立EXE，避免过早固化CLI。

**Status:** in_progress — 当前优先完善可测试CLI；最终封装不另写一套算法

### Phase 18：多角度机器人聚类识别与完整采样

- [x] 复核当前 `CandidateIdentityReference`、GRID/Open3D候选、身份锚点和既有回归基线。
- [x] 比较硬阈值、软模板和神经网络三种路线，批准“多角度软模板＋距离分桶＋候选拆分/合并＋保守身份门”。
- [x] 写入、自审并提交正式设计规格 `e63564d`。
- [x] 用户批准书面规格并授权自行实施、采样和测试。
- [ ] 编写并自审TDD实施计划。
- [ ] 建立隔离worktree并跑完整基线。
- [ ] 实现只读视角/候选特征、采样合同和离线模板训练。
- [ ] 实现多角度软模板、MERGED/SPLIT候选和身份状态机集成。
- [ ] 完成32窗口正样本采样并冻结数据清单SHA-256。
- [ ] 完成留出方向、QR17、四段动态路线和930帧无锚回归。
- [ ] 完成候选8876现场路线和网页诊断验收。
- [ ] 全量验证、本地合并main、重启正式8766并复验。

**Status:** in_progress — 设计规格已批准；实施计划编写中，尚未开始机器人运动采样

### Phase 17：二维码联合标定与随机多轮路线回归

- [x] 读取当前全局变换、二维码合同、跟踪中心算法和正式live状态。
- [x] 确认当前QR12强识别时雷达跟踪点约`(0.016,-0.862)`，而二维码地图中心为`(0,-1)`，约14 cm残差。
- [x] 确认跟踪位置来自可见前景簇的三维中位中心，不等于底盘几何中心；旧变换文件也明确警告可见面会移动中心。
- [ ] 选择并批准标定模型与现场采样路线。
- [x] 采集至少3个非共线二维码、多个朝向的稳定QR_STRONG样本。
- [x] 求解并交叉验证标定；生产参考点配置已在分支，旧全局变换未改。
- [x] 使用确定随机种子运行多轮Go to，记录到达率、残差、score、桥重连、报警和停止原因。
- [x] 合并main、正式8766部署和最终失能零速验收。

**Status:** complete — 已合并main并部署正式8766；随机核心2轮ARRIVED、1轮TRACKING_LOST安全停止，最终QR21/QR_STRONG、底盘失能零速

### Phase 16：Go to 速度刷新与任务后保持使能

- [x] 诊断Go to已接受但立即CHASSIS_DISABLED。
- [x] 确认原厂auto_enable是启动期有限使能，任务后不自动disable。
- [x] 确认正常ARRIVED本应保持enabled+zero，当前disable是watchdog/桥重连失效保护。
- [x] TDD修复0.10 s刷新、0.50 s速度TTL、5.0 s本地遥测阈值、closed-stdin异常、高频ACK反压和Go to按钮就绪门。
- [x] 8876真实Go to及任务后enabled+zero验收。
- [x] 合并main、部署正式8766并复测。

**Status:** complete — main bc64620，正式8766 PID46088，bridge ONLINE/generation1/reconnect0，机器人失能零速

### Phase 15：机器人控制桥自动重连 Supervisor

- [x] 确认当前不能 Go to 的直接原因是控制 SSH 桥掉线，感知、prior、围栏和机器人底盘本体正常。
- [x] 对比 monitoring 同步重启、bridge 内嵌 supervisor 和整服务守护三种方案，选择 bridge 内嵌 supervisor。
- [x] 用户确认 fail-closed 方案：自动重连但不恢复速度、goto、QR搜索或enable。
- [x] 写入正式设计规格，覆盖 generation、退避、安全遥测门、孤儿进程收敛、诊断和验收。
- [x] 用户授权自行审核并批准书面规格。
- [x] 编写并自审 TDD 实施计划。
- [x] 在隔离 worktree 实现 supervisor、远端 heartbeat 收敛和页面诊断。
- [x] 完成全套回归、8876三次断线重连、浏览器和底盘零速验收。
- [x] 本地合并main，重启正式8766并验证一次解除停止/立即停止。

**Status:** complete — main a3b7f1a，正式8766 PID40788，272项通过，机器人失能零速

### Phase 14：远距离人体误关联与二维码局部精定位

- [x] 只读复核重启后的机器人身份、二维码、location score、底盘失能/零速和正式live状态。
- [x] 追踪候选生成、Stone Soup门控、identity association和LOST重建数据流，定位人体接管ID的条件。
- [x] 用现有七点/动态记录量化机器人正样本尺寸、高度、点数、距离和重建门；人员负样本明确延后。
- [x] 明确二维码局部搜索目标：读取 `x/y/yaw/score`，以score≥0.90为合格；纵向优先，横向残差有证据时允许旋转平移。
- [x] 比较2–3种感知拒绝和局部搜索方案，确认保守身份门＋软模板；局部搜索只做前后直线位移，人员负样本放最后。
- [x] 按TDD实现、离线回归、无运动验证、分级现场验证和真实浏览器验收。

**Status:** complete — 249项回归、QR21无运动、±3/±6/±9 cm和8876浏览器通过；人员负样本deferred/non-blocking

### Phase 13：底盘停止与二维码归位引导

- [x] 只读核对机器人当前底盘、运动、二维码、EKF、机载雷达和导航链。
- [x] 确认正常停止使用现有底盘 `/disable`，保留 `auto_enable=true`。
- [x] 确认第一版只恢复已经通过二维码初始化后的驶出/漂移，不支持二维码外冷启动。
- [x] 确认使用 Mid-360 `x/y` 临时修正 `/livox_location`，fresh `/agv/result` 一致后自动交接。
- [x] 确认地图二维码、右侧下拉双向联动，只有 Go to 才发送命令。
- [x] 写入并提交正式设计规格 `b30b055`，用户书面批准自动继续。
- [x] 编写并自审 TDD 实施计划，选择当前会话 Inline Execution，不派发子代理。
- [x] 在隔离 worktree 完成二维码、控制状态机、ROS桥、严格SSH、监控/API和网页的 TDD 实现与逐任务提交。
- [x] 完成 192 项完整测试、Python/JS检查、真实浏览器和机器人静止 Stop/Enable 门验证。
- [x] 在低速路线验证外部引导、统一停止链，并以当前QR21完成二维码接管/ARRIVED无运动验收。
- [x] 修复机器人IP切换后live prior未使用HostKeyAlias的问题；临时真实live连续5帧恢复FRESH/TRACKING。
- [ ] 可选增强验收：将机器人移离QR21后重跑一条完整自动短路线；当前无运动ARRIVED和分级运动证据已经保留。
- [x] 保存证据、更新文档、本地fast-forward到main并恢复正式live服务。

**Status:** complete — main已运行，完整自动短路线作为可选增强验收

### Phase 12：固定背景真实场景底图和地图标记

- [x] 核对 mount-v2 背景高度分布、地图变换和雷达训练场坐标。
- [x] 比较实时累积、固定背景投影和结构线拟合路线。
- [x] 用户批准方案 B：固定空场背景，不在线学习。
- [x] 明确雷达位置为 `(1.4579, -1.0781) m`，机器人显示名统一为“机器人”。
- [x] 写入并自审正式增量规格，等待用户书面审核。
- [x] 按批准规格编写并自审 TDD 实施计划。
- [x] 实现场景底图构建/API/Canvas、雷达标记和机器人标签。
- [x] 完成 demo/live 浏览器验收并恢复正式 live 服务。

**Status:** complete

### Phase 11：局域网监控网页 MVP

- [x] 盘点 tracker/geofence/alarm JSON 合同和现有 Rerun 边界。
- [x] 用户确认研发阶段局域网开放、不做登录鉴权。
- [x] 用户确认首版只显示一次页面报警通知，其他报警形式延后。
- [x] 比较 Rerun、原生 Canvas 和 React/Three.js 路线，选择 FastAPI + 原生 Canvas。
- [x] 写入并自审正式网页设计规格，等待用户书面审核。
- [x] 按批准规格编写并自审 TDD 实施计划。
- [x] 实现 demo/live MonitoringEngine、FastAPI/WebSocket 和 Canvas 页面。
- [x] 完成围栏编辑、一次性报警通知和局域网现场验收。
- [x] 网页不注册急停或 goto 控制路由。

**Status:** complete

### Phase 10：跟踪身份优化与虚拟围栏报警 MVP

- [x] 复核现有跟踪代码、mount_v2 地图变换和 Leg 4 静态身份锁定证据。
- [x] 确认首版报警采用红色可视提示、提示音、事件日志和确认/消音，不自动急停。
- [x] 比较并确认采用“成熟跟踪核心 + 场景适配层”，Open3D 仅作为非阻塞 A/B 插件。
- [x] 写入并自审正式设计规格，等待用户书面审核。
- [x] 按批准规格编写并自审 TDD 实施计划。
- [x] 四段历史 lidar-only 序列全部被正确识别为起点静态身份锁定，未伪报成功；新增同步 `/location` 现场路线完成最终验收。
- [x] 实现 training_map 中的安全多边形、机器人包络、预警/越界状态和事件记录。
- [x] 在 Rerun 中显示边界、机器人位置与报警状态；报警不自动控制机器人。

**Status:** complete

### Phase 1：设计、盘点和迁移前证据

- [x] 用户确认 `C:\CODE\mid360雷达` 为今后唯一正式项目目录。
- [x] 盘点旧项目约 917 MB，其中虚拟环境约 522 MB、Rerun 工具约 194 MB、outputs 约 200 MB。
- [x] 确认旧目录不是 Git 仓库，新目录为空且尚未初始化 Git。
- [x] 确定旧目录保留不删，迁移采用复制和校验。
- [x] 保存迁移前文件清单和关键哈希：84 个文件、413,296,569 字节。

**Status:** complete

### Phase 9：mount_v2 连续运动覆盖验收

- [x] 复核机器人定位、Task/Standby、安全输入、零速和雷达实时点云。
- [x] 使用 `mount_v2_empty_background_10cm_p50.npz` 和 `mount_v2_ground_frame_transform.json` 采集 30 帧静止序列，确认当前跟踪种子 `[1.02894,1.61143] m`。
- [x] 启动 900 帧有限 Rerun 总记录，并按路段启动有限原始 NPZ 采集。
- [x] 机器人完成 QR13→QR17→QR21→QR11→QR18 的四段边界/对角线路线，每段均保留原始数据和 Stop/位姿监控。
- [x] 统计有效连续跟踪 RRD 的 TRACKING/COASTING/LOST、跨度和补偿误差；单独记录 Leg 4 的起点静态身份锁定，不将其假高 TRACKING 并入结论。
- [x] 生成 mount_v2 动态覆盖报告和路线图，明确“传感器覆盖通过、Leg 4 跟踪身份关联需改进”。

**Status:** complete

### Phase 7：训练场坐标和虚拟围栏

- [x] 只读检查机器人已有二维码地图原点、轴方向和坐标文件。
- [x] 确认复用二维码世界坐标：`00000013=(0,0)`，`00000021` 指向 +Y，`00000014/17/18` 位于 -X 侧。
- [x] 采集三个有效非共线参考点：QR21、QR13、REF-A `(-0.5,0)`；QR14/QR17 另存为遮挡失败样本。
- [x] 求解 `mid360_ground → training_map` 的二维刚体变换并保存 JSON；三点 RMSE 约 1.77 cm。
- [x] 定义可编辑默认安全围栏多边形、0.35 m 机器人包络和 0.15 m 标定余量。
- [x] 在 Rerun 同时显示 training_map 围栏、有效围栏、机器人中心和最近边界点。
- [x] 用围栏内、边界、凹多边形、围栏外、迟滞和跟踪不可信状态完成单元测试。
- [x] 报警链只输出状态、声音和事件，不自动发送停止或归位命令。

**Status:** complete

### Phase 8：新雷达安装位多点覆盖验收

- [x] 验证机器人 `172.20.0.47` 身份、定位、安全输入、零速和底层 Stop 前置条件。
- [x] 验证雷达主机 `192.168.61.20`、ROS Master、`/livox/lidar` 类型/频率/点数和新安装位原始帧。
- [x] 将新数据独立标记为 `mount_v2`，禁止使用 `mount_v1` 背景、地面外参和地图变换做覆盖结论。
- [x] 依次导航并采集 QR21、QR13、QR14、QR17 的静止原始序列。
- [x] 为完整覆盖加测 QR18、QR11、QR12，使 7 个二维码位置全部有静止回波证据。
- [x] 使用新安装位的体素帧出现概率差和完整 XYZ 刚体一致性分析每个点位的机器人回波、点数和持续覆盖。
- [x] 生成七点静止覆盖报告；七点均 100/100 帧有回波，旧 QR14/QR17 盲区已解决。
- [x] 用户确认空场后采集 mount_v2 300 帧空场，生成 5 cm/70% 和 10 cm/50% 背景，重做地面外参和研发级地图标定。

**Status:** complete

### Phase 2：复制项目与重建环境

- [x] 检查只属于本项目、且命令行引用旧目录的进程；除检查命令自身外没有遗留项目进程，端口 9876 未监听。
- [x] 复制源码、测试、文档、outputs 和 Rerun 二进制，跳过旧虚拟环境与缓存。
- [x] 在新项目中重建 `.venv-rerun` 并安装锁定依赖。
- [x] 比对源/目标关键文件大小与 SHA-256：84/84 全部一致。

**Status:** complete

### Phase 3：路径迁移和项目文档

- [x] 将有效配置和工件元数据中的旧项目绝对路径改为项目相对路径或新根路径。
- [x] 扫描 Markdown、JSON、Python、PowerShell、NPZ 元数据中的旧路径残留，结果为零。
- [x] 创建 `README.md`、`PROJECT_STATUS.md`、`.gitignore` 和工件说明。
- [x] 将迁移前完整计划、发现和进度保存到 `docs/history/`，根目录保留当前有效版本。

**Status:** complete

### Phase 4：验证

- [x] 新环境运行全套系统测试与 Rerun 定向测试：58/58 和 24/24 通过。
- [x] 对两个生产模块运行 `py_compile`：system/venv 均通过。
- [x] 用 bundled Rerun 校验完整 100 帧 RRD：通过。
- [x] 从新根执行 150 帧有限实时只读点云验证：约 10.003 Hz，干净退出。
- [x] 确认运行时只监听 `127.0.0.1:9876`，退出后无端口、无旧根项目进程。

**Status:** complete

### Phase 5：Git 基线和正式切换

- [x] 初始化 `main` 分支 Git 仓库。
- [x] 审计 `.gitignore`、待提交文件、最大文件和潜在凭据。
- [x] 创建第一个基线提交：`537e558`。
- [x] 从新项目根启动持续 Rerun Viewer。
- [x] 验证 Viewer 窗口响应、唯一 loopback listener、新根命令行和旧根进程数为零。
- [x] 完成最终自审并更新状态、进度和下一步。

**Status:** complete

### Phase 6：逐帧机器人跟踪与运动补偿

- [x] 恢复项目记忆并确认 Git、数据、进程和现有管线状态。
- [x] 对两个静止序列抽样分析机器人 ROI 点数和单帧中心抖动。
- [x] 用户同意后续配合采集约 10 秒机器人持续低速运动序列。
- [x] 比较三条实现路线并确认采用“几何候选 + 单目标时序跟踪 + 只补偿机器人点”。
- [x] 写入正式设计规格并完成自审。
- [x] 用户审阅书面规格并授权自行完成和测试。
- [x] 编写可执行实施计划。
- [x] 按 TDD 实现候选、跟踪、Rerun 图层和补偿窗口。
- [x] 用两段静止序列完成离线验收：两段覆盖率均 99%，overall acceptance=true。
- [x] 在用户现场确认后采集两段运动序列；正式 30 秒序列 299/300 帧 TRACKING，运动补偿 overall acceptance=true。

**Status:** complete

## Decisions Made

| Decision | Rationale |
|---|---|
| 新目录成为唯一正式项目根 | 避免 Codex 临时工作目录长期承担项目地址 |
| 旧目录只读保留 | 迁移出现问题时可回滚和逐文件核对 |
| 不复制旧虚拟环境，改为重建 | Windows venv 的脚本和元数据包含创建时绝对路径 |
| NPZ、RRD、PNG、EXE 和 venv 不进入普通 Git | 防止仓库膨胀；通过 manifest、大小和 SHA-256 管理 |
| 保留 `work/` 与 `outputs/` 现有布局 | 减少迁移时无关重构和路径破坏 |
| 历史事实保存在 `docs/history/`，活跃文档使用新根或相对路径 | 同时满足可追溯性与未来命令可执行性 |
| `training_map` 直接复用机器人二维码世界坐标 | 活动节点从 CSV 读取世界位姿并发布 `/agv/result`，避免新建第五套坐标系 |
| 正常停止使用 `MoveCtrl stop + /disable` | `/disable` 直接将 diff2 左右轮目标速度归零并写 CANopen 失能；网页和导航取消不承担最终停车 |
| 保留 `auto_enable=true` | 正常 `/disable` 不重启底盘节点，也不会重触发启动期自动使能；异常重启作为研发边界 |
| 外部引导只覆盖已完成二维码初始化的机器人 | 当前 EKF `init_without_qr=false` 且 `/livox_location` 不允许冷启动，第一版使用内部连续航向和外部 `x/y` |
| 二维码接管看 fresh `/agv/result` 而非 score | 外部位置修正也会提高 EKF score，不能把 score 上升等同于二维码重新识别 |
| 全部二维码统一调用 `/slam/move_base/move_control` | `/pose_nav` 会拒绝 QR13 的 `(0,0,0)`，不能伪造角度绕过 |
| 无可信身份锚点时保持LOST/IDENTITY_UNCERTAIN | 用户接受“宁可暂时丢失，也不能把人认成机器人”；LOST重建必须由fresh QR、高score prior或后续物理标志授权 |
| 二维码局部搜索纵向优先 | 默认沿entry yaw前后轴平移且angular.z=0；不把旋转本身当score搜索点 |
| 人员负样本放在最后 | 先完成保守身份状态机、score合同、纯搜索器和无运动验收，最后用受控人员走动验证误关联拒绝 |
| 横向偏移有证据时允许旋转平移 | 默认纵向搜索不旋转；仅当fresh QR位置残差的横向分量稳定占主导，才用90°转向实现横向平移，并在评分前恢复entry yaw |
| 差速底盘永不发送横向速度 | 所谓横向搬移只能由angular.z原地转向、linear.x前后运动、angular.z转回组成；所有阶段linear.y/vy恒为0 |

## Errors Encountered

| Error | Attempt | Resolution |
|---|---:|---|
| 对旧 `ros1_topic_probe.py --help` 调用触发 `IndexError` | 1 | 确认旧脚本只有位置参数且要求动态publisher URI；保留兼容入口，新增带argparse和自动发现的 `mid360_deploy.py preflight` |
| Phase 18规格首次提交前 `git diff --check` 报日期行尾空格，但PowerShell组合命令仍继续提交 | 1 | 用精确补丁删除尾空格，重新执行diff check并amend；随后计划自审把检查改为失败即退出 |
| Phase 18实施计划初稿示例引用不存在的 `IdentityAnchor.none()` 和未定义 `invalid_enabled` | 1 | 对照当前数据类改为显式构造 `IdentityAnchor`，并直接断言 `evaluate_capture_gate` 的失败结果 |
| 新目录最初为空且不是 Git 仓库 | 1 | 作为正式迁移目标，不在盘点前写入旧项目文件 |
| 首次迁移清单 `total_bytes` 为 `null` | 1 | PowerShell 对有序哈希表属性求和未生效，改为显式 `[long]` 累计并重新生成清单 |
| 一次 `rg` 命令向 Windows 传递 shell 风格文件通配符而报路径语法错误 | 1 | 改为目录目标配合 `-g`，不重复使用 PowerShell 未展开的文件通配符 |
| 尚无可用 Git `user.name` / `user.email` | 1 | 不修改全局或仓库配置；仅本次自动基线提交临时使用明确的 `Codex <codex@localhost>`，后续用户提交仍需配置自己的身份 |
| 150 帧 Viewer 详情检查遇到进程结束竞态 | 1 | 已取得运行时 loopback 监听和最终清理证据；持续模式启动后再核验完整进程命令行和窗口状态 |
| 二维码核验后的组合文档补丁上下文不匹配 | 1 | 重新读取 PROJECT_STATUS/Todo 当前文本并拆为小补丁，确认无部分写入后完成更新 |
| 专用 key 生成命令把 `-or` 写进 Test-Path 参数 | 1 | 命令在生成前退出；确认路径不存在后改为两个带括号 Test-Path 条件 |
| 私钥导出公钥的初次 exact_match=false | 1 | 指纹一致；发现 Windows ssh-keygen -y 保留 comment，改为比较算法和 base64 两个核心 token 后通过 |
| Edge/Chrome 均无法自动化本地 file:// 页面 | 1 | 未绕过策略；审计网页源码后调用已运行后端的只读 ExportMapFromRobot 命令，未执行导入或控制 |
| 后端导出文本在 Windows 落盘后哈希不一致 | 1 | 定位为 write_text 将 LF 转 CRLF；逐字节确认后改用 LF bytes，map/CSV 哈希恢复为机器人原文件值 |
| mount_v2 单次 300 帧空场超过采集内存上限 | 1 | 观测最大约 24,000 点/帧时三缓冲估算 561,600,000 B > 512 MiB；在首帧后主动拒绝且无部分文件，改为连续两段 150 帧后无损合并 |
| 隔离 worktree 初次全套测试缺少被忽略的 Rerun EXE 和 Matplotlib | 1 | 对正式 Rerun 二进制建立本地硬链接，并在计划依赖安装后使用项目 venv；基线恢复 87/87 |
| PowerShell 向 `rg` 传递 `work\\*.py` 风格通配符失败 | 1 | 改为目录目标配合 `-g '*.py'`，未重复错误语法 |
| 读取Step 4规格时误写了不存在的文件名 | 1 | 先用`rg --files`列出实际名称，再读取`2026-08-30-public-deployment-map-design.md` |
| 清理七点replay临时副本的两次PowerShell递归删除均被本地策略在进程启动前拦截 | 2 | 未绕过策略；保留已验证的本地重放工件并将`outputs/deployment_replay/`加入Git忽略，避免进入提交 |
| Step 4首次三点真实replay在QR13报`persistent foreground is ambiguous` | 1 | 根因为逐位置减空场保留了多个持续场景组件；改为先采全参考点，再用跨位置体素出现差提取移动标定目标 |
| Step 6命令首轮GREEN生成目标yaw时`NameError: math` | 1 | 堆栈定位为部署模块缺少标准库导入；补`import math`后重跑同一live/replay测试 |
| 四段回归启用 tracemalloc 后运行远慢于预期 | 1 | 中止无输出的有界运行，改为逐帧采样进程 RSS；四段约 35 秒完成，P95 约 36–39 ms |
| Viewer 首次 v2 RRD 被旧 `RobotTracker` 类型检查拒绝 | 1 | RED 测试复现后改为统一 `step()` 协议并验证返回 `RobotTrackResult`；完整 10 帧 RRD 通过 |
| SSH prior 最新样本时间晚于已打戳的雷达帧 | 1 | RED 测试后保留短历史并选择不晚于雷达帧的最近 prior；80 帧静止记录使用量由 1 提升到 34 |
| 最终验证组合命令的秘密扫描正则被 PowerShell 解析拒绝 | 1 | 命令在执行测试前停止；拆分为无歧义扫描并从头运行完整验证 |
| 前端大补丁同时删除并新增同一路径被补丁工具拒绝 | 1 | 无部分写入；拆成删除占位资源和分别新增 HTML/CSS/JS |
| 首次真实 Uvicorn 只有 HTTP、WebSocket 升级返回 404 | 1 | 系统化定位为缺 `websockets` runtime；新增启动前依赖门、锁定 `websockets==17.1` 并用真实浏览器复验 |
| 实时画布仍显示“等待监控快照” | 2 | 第一次补 `[hidden]` 后发现浏览器缓存旧 CSS；新增 no-store 响应头测试/中间件并重启复验 |
| demo 重启后重复使用 `alarm-000001` | 1 | RED 测试后从 JSONL 恢复最大 alarm 序号，demo/live 均继续编号 |
| 严格 known_hosts 中没有 `172.20.0.47` 别名 | 1 | 未放宽校验；用 `HostKeyAlias=192.168.2.123` 强制当前地址匹配此前固定的同机 ED25519 指纹 |
| 初次远端 `ros2 topic echo` 无法解析自定义消息 | 1 | 只读命令未执行控制；补充 source `core_ros2/install` 和 `slam_ros2/install` 后成功读取 `/location` 与服务类型 |
| 最初找到的四转向 `chassis_node.py` 与在线参数不一致 | 1 | 不沿用备用源码结论；用 PID 940 `/proc` 和实际 `/opt/t4b_ros2/nodes/diff_chassis_node.py` 重新核对在线 diff2 `/disable` 语义 |
| Phase 13 三文件组合补丁顶部上下文匹配失败 | 1 | 补丁整体未写入；改为逐文件小补丁并核对各文件头部，不重复组合补丁 |
| worktree 基线先使用系统 Python 导致依赖缺失 | 1 | 改用正式 `work/.venv-rerun`；再为被忽略的 Rerun EXE 建同哈希硬链接，基线 146/146 通过 |
| 旧 prior SSH 长连接 0 样本 | 1 | 定位为 Python ROS CLI 块缓冲；改用 `python3 -u /opt/ros/humble/bin/ros2`，现场 5 秒接受 5 条样本 |
| live prior 触发跨模块 `isinstance` 拒绝 | 1 | RED 测试复现同源码双模块名类型不相等；在跟踪边界按字段归一化为本模块 `RobotLocationPrior` |
| bridge 使用机器人 monotonic 与 Windows monotonic 比较 | 1 | Go to 在发送前被 `ROBOT_DISCONNECTED` 拒绝；改为本机接收时刻打戳并加回归测试 |
| QR13 起点立即触发二维码接管 | 1 | 增加外部位移 0.30 m 门；目标外起点二维码不再提前终止外部引导 |
| 直接 MoveCtrl 接受但 70 秒无物理运动 | 1 | 超时后统一 stop/disable；确认其未进入机器人原生导航仲裁，新增 5 秒无活动状态自动停止 |
| `/pose_nav` CLI 12 秒不返回，桥内 rclpy 5 秒无活动状态 | 2 | 两次均停止并底盘失能；撤回未验证 PoseNav桥改动，停止继续现场运动，等待架构选择 |
| Phase14新worktree基线6项Rerun CLI测试缺可执行文件 | 1 | 代码无失败；`.gitignore`未携带203 MB Rerun，按既有做法从main工具目录建立同文件硬链接、校验SHA后从头重跑 |
| Task2最终验证foreach后直接管道被PowerShell拒绝 | 1 | 命令在测试前停止；改为先收集 `$rows` 再ConvertTo-Json，并从头重跑完整验证 |
