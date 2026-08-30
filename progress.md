# Mid-360 项目进度日志

## 2026-08-30：启动 Phase 17 二维码联合标定与随机多轮回归

- 用户授权重新精确标定二维码并随机多跑几轮。启用brainstorming、systematic-debugging、planning-with-files；当前先只读探索，尚未修改生产算法或发送新运动命令。
- 正式8766当前LiDAR ONLINE、prior FRESH、TRACKING/QR_STRONG、INSIDE/alarm=false、bridge ONLINE/generation1/reconnect0；机器人QR12、STOPPED_DISABLED、底盘失能。
- 当前QR12雷达跟踪约`(0.0157,-0.8616)`，与合同`(0,-1)`差约13.9 cm。代码确认位置来自前景簇中位中心，旧变换质量说明也指出朝向相关可见面偏置；根因不是简单把QR13坐标平移15 cm。
- 探查命令首次在Windows用`rg work\\mid360_*.py`，通配符由rg接收为非法路径并返回os error123；改用`rg -g '*.py' ... work`后成功，不重复原命令。
- QR12只读60样本稳定复现14.19 cm外部中心残差；内部score中位0.999689、60/60 QR_STRONG，bridge始终ONLINE/generation1/reconnect0，排除二维码识别差或桥抖动造成的假偏差。
- 用户批准方案C。将批准内容固化为正式设计规格和8任务TDD/现场执行计划；选择当前会话inline execution，不派发子代理。
- 创建`codex/qr-reference-calibration`隔离worktree并建立同SHA Rerun硬链接；使用正式venv基线280/280通过，正式8766和机器人状态未修改。开始Task1 RED。
- Task1完成纯NumPy参考点模型：验证/JSON/应用测试先因模块缺失RED；拟合测试再因函数缺失RED。实现±15°确定角搜索、线性最小二乘translation/body offset、非共线与yaw跨度门、按QR残差报告，5/5 GREEN。
- Task2探查首次又使用Windows路径通配`rg work\\test_*.py`并触发os error123；已按既有结论改用目录加`-g '*.py'`，将该错误记为重复操作并不再使用路径通配。
- Task2 RED分别为构造器不接受theta和buffer prior无theta属性；增加可选有限theta并转发CSV字段后14项identity/prior测试GREEN。RED本身已证明删除字段或转发会被两项测试捕获。
- Task3两项RED因observation-test构造器不接受calibration而报错。实现可选参考标定、raw centroid诊断、CALIBRATED_BASE和YAW_UNAVAILABLE；修正位置进入轨迹、围栏和control observation。2项定向、60项monitoring/geofence/control/API回归GREEN。
- Task4三项RED分别暴露CLI字段缺失、`none`未识别和factory未转发。增加默认production路径、候选显式none、live文件门和from_paths loader；22项server/engine/model回归GREEN。
- Task5 QR12完成两个yaw窗口：约-95.50°时centroid`(0.01249,-0.85737)`，约-10.30°时`(0.00916,-0.81067)`；同一QR中心仅换朝向，centroid Y变化约4.67 cm，直接支持yaw旋转offset模型。
- 首条QR12→QR13采样路线在转向后刚进入EXTERNAL_APPROACH时再次CHASSIS_DISABLED；桥始终ONLINE/generation1/reconnect0，机器人仍在QR12附近且最终disabled。暂停后续运动，转入systematic-debugging测量manual velocity发布间隔/TTL边界。
- 第二次QR12→QR13复现期间`ros2 topic hz`为约9 Hz、最大间隔0.395 s且未触发watchdog；机器人实际走到QR13附近后按TARGET_QR_NOT_DETECTED停止。停止后底层enabled=false/odom zero，但`t4b/state.cmd`仍残留`vx=0.03,w=-0.06`。
- 根因定位到`_observe_direct()`的decision.stop_reason分支：只发送一次`manual_velocity_stop`，没有调用真实SSH bridge的`clear_manual_velocity()`，所以heartbeat线程继续重发缓存非零速度。新增RED证明desired_velocity未清，最小修复后37项control测试GREEN。该问题解释了上一轮结束后下一次enable的异常行为。
- 切换到含cache清理修复的8876后，QR13→QR21仍在转向刚切直行时CHASSIS_DISABLED，说明cache bug不是唯一原因。为避免继续猜测，新增只读manual watchdog诊断：远端累计expiry count、最大接收gap和最近expiry gap，经本地telemetry/API透出；4项RED后68项bridge/control GREEN。
- 诊断版实测QR21→QR18在1.5 s内watchdog expiry count 0→2、最大manual接收gap 0.683 s，桥仍ONLINE/generation3，直接确认0.50 s租约被本机LiDAR调度抖动穿透。TDD把协议、本地refresh和远端adapter统一改为1.00 s；4项RED后73项bridge/control GREEN。0.08 m/s下租约内最大理论行程8 cm。
- 1.00 s租约复测未再expiry，但长路线出现>5 s遥测停顿和reconnect storm；机器人top显示独立`ros2 topic echo /location --csv`约28% CPU，而控制桥已传同一location。新增`BridgeRobotPriorSource`复用控制遥测并保证不使用未来样本；2项RED后24项prior/server/engine GREEN，正式web将少一个远端ROS2 Python进程。
- 去掉重复prior后，单一control SSH连续15 s ONLINE/generation1/reconnect0、遥测最大年龄0.105 s；QR21→QR18长路线31 s全程ONLINE、0 reconnect、0 watchdog expiry，证明负载架构修复有效。
- 联合拟合7窗口/4 QR/yaw跨度178.4°：raw RMSE12.33 cm→fit RMSE2.37 cm，逐窗口留出RMSE3.54 cm/max5.45 cm，通过部署门。QR18 live raw约`(-1.97,-0.92)`校正到约`(-1.99,-1.00)`，与内部底盘厘米级一致。
- 随机Leg1 QR18→QR12校正位置到目标2.6 cm却因旧3 cm阈值在QR未检测时立即TARGET_QR_NOT_DETECTED；现场再前移约5 cm即fresh QR12/score0.997。新增4 s有界QR_ACQUIRE纵向穿越，9项guidance和37项control GREEN，超时仍clear cache+disable。
- 随机Leg2首次观察60 s仍处EXTERNAL_TURN，机器人只旋转约76°，说明实际底盘角速度远低于0.12 rad/s命令，观察窗不足而非错误平移；人工Stop后底盘已disabled/zero，但LiDAR速度抖动使状态卡STOPPING。新增RED并改为只用底盘cmd/odom线角速度确认停止，38项control GREEN。
- Leg2延长到90 s仍持续转向。现场同时读取`/location yaw≈122.5°`与底盘`odom yaw≈-158.5°`，相差约79°；控制器使用漂移的map yaw而反复认为未对准。新增底盘odom yaw遥测，并在每次Go to以map yaw定锚、用odom增量更新控制yaw；2项RED后57项bridge/control GREEN。
- 停止状态仍曾被adapter订阅的旧`/cmd_vel`线速卡住；底层`t4b/state.cmd`已经zero。TDD改为bottom chassis cmd.vx权威覆盖旧顶层cmd_speed，停止合同与真实底盘一致。
- 首次live验证odom yaw改动时监控sequence在运动后停止；新增`/api/health.last_error`后复现为`'NoneType' object is not iterable`。根因是校正配置在极短yaw不可用窗口把training_xy置空，active direct仍执行`tuple(None)`；新增RED后改为立即清速度、0.5 s持续缺失才TRACKING_LOST停止，40项control GREEN且不改变既有搜索期身份丢失立即停止。
- 上述修复首轮仍因prior帧相位连续0.5 s缺yaw而TRACKING_LOST。校正层增加fresh owned bridge yaw回退：同步prior优先，短暂不可用时复用同一控制桥location yaw；无任何yaw才YAW_UNAVAILABLE。1项RED后12项monitoring GREEN。
- yaw/phase修复后QR12→QR13在18 s内真实平移到QR13、fresh目标QR、score约0.955、bridge generation1/reconnect0，但进入score搜索后`QR_SEARCH_POINT_TIMEOUT`。根因是刚到QR时底盘仍有速度，QrQuality把`CHASSIS_MOVING`标成FAILED_WINDOW，search误认为低质量并立即移动。TDD改为清空窗口并返回PENDING，等静止0.5 s再判分；64项quality/search/control GREEN。
- 最新候选QR13原地Go to在1.25 s经QR_CREEP→QR_SCORE_VERIFY→ARRIVED，score0.990；QR13→QR12在31 s完整ARRIVED，score0.990，均generation1/reconnect0、expiry0。
- QR12→QR21运行41 s到内部约`(0.031,0.860)`后因远距离TRACKING_LOST安全停止；随后机器人高负载下bridge恢复出现连接重试。按预设条件门停止QR11/14/17扩展，不把不可观测点强行运动。
- 候选停止后严格SSH确认`t4b/state`为enabled=false、cmd/odom `vx=0,w=0`、estop/bumper false。完整298项、compileall、JS、diff通过。
- 分支fast-forward合并main，部署远端最终bridge/protocol并启动正式8766 PID19040。浏览器WebSocket下持续ONLINE/generation1/reconnect0、无后台last_error。
- 随机失败后机器人在QR21前约14 cm、score0.625；关闭服务后有界前移约14 cm并自动zero+disable，正式重启恢复QR21 fresh、score约0.999、QR_STRONG/TRACKING/INSIDE。
- 正式QR21原地Go to进入QR_SCORE_VERIFY→ARRIVED；首次enable回执迟到复现需第二次点击。新增RED并保留5 s同请求late-ack token，迟到enabled可自动恢复READY、无来源外部使能仍不采纳；41项control GREEN，完整测试升至299项。
- 最终正式重启前机器人端因累计DDS/ROS负载连续PROCESS_EXITED；停止本机重连循环后受控重启机器人，TCP/22约7 s恢复。底盘`auto_enable`启动后为enabled=true但cmd/odom零，立即调用底层disable并确认false/zero。
- 最新main正式8766 PID5536：bridge ONLINE/generation1/reconnect0，QR21 fresh、score约0.9987、QR_STRONG/TRACKING/CALIBRATED_BASE/INSIDE、alarm=false、后台last_error空，机器人STOPPED_DISABLED。

## 2026-08-30：启动 Phase 16 Go to 不动诊断

- TDD完成0.10 s刷新、0.50 s速度TTL；ROS 2实测manual velocity约9.9 Hz但最大间隔0.308 s，证明旧0.25 s TTL会误触发disable。
- 去除heartbeat/manual velocity逐帧成功ACK，保留错误与低频命令ACK，降低控制桥stdout与遥测读取竞争。25秒空闲验收保持generation1/reconnect0，旧版同条件已累计14次重连。
- 首次真实QR12→QR13运动约0.53 m、最近目标0.019 m，全程不再出现CHASSIS_DISABLED；因QR13未检测进入正确的TARGET_QR_NOT_DETECTED停止路径。停止阶段LiDAR计算相位仍使1.50 s本地阈值误报TELEMETRY_STALE，远端已零速失能。
- 同一次自动测试复现页面`can_goto=true`但请求返回CHASSIS_NOT_READY的就绪竞态。TDD将按钮门与底盘enabled/VCU safe/QR initialized对齐，并将本地遥测阈值调为5.0 s；远端0.50 s速度失效保护不变。
- 分段自动归零/失能校正到QR13二维码中心后，定位score恢复约0.997且QR_STRONG/TRACKING/INSIDE。第二条QR13→QR12完整路线桥始终ONLINE、generation1/reconnect0，进入QR_LONGITUDINAL_SEARCH、QR_SCORE_HOLD后ARRIVED，QR12 score约0.9975。
- ARRIVED连续10个0.5 s样本均enabled=true；底层`/t4b/state`确认cmd/odom `vx=0,w=0`。随后网页手动Stop在约2 s内STOPPED_DISABLED，底层enabled=false且线角速度仍全0。
- 合并main首次启动正式8766并接入现有浏览器后，持续大点云WebSocket序列化使旧0.75 s远端bridge回收阈值误触发PROTOCOL_EOF；机器人始终失能零速。新增RED/GREEN默认阈值测试，将进程回收调为5.0 s而保留0.50 s速度TTL，完整280项通过。
- 部署新远端脚本后正式8766在现有浏览器WebSocket和API采样负载下连续30/30样本ONLINE、generation1/reconnect0，LiDAR ONLINE、prior FRESH、TRACKING、INSIDE、alarm=false。
- 正式QR12原地Go to验证页面就绪门：enable回执前can_goto=false，底盘确认enabled后连续true；请求进入QR_SCORE_VERIFY后ARRIVED，score约0.9995。ARRIVED保持3秒enabled+cmd/odom全0，最终人工Stop后STOPPED_DISABLED、enabled=false、cmd/odom全0。

- 用户点击QR12并Go to。API证据为selected/active target=00000012，随后STOPPED_DISABLED/error=CHASSIS_DISABLED，说明网页已发令而底盘在引导初期失能。
- 正式supervisor达generation9/reconnect8，且heartbeat线程在closed stdin上有未捕获ValueError。
- 根因假设：supervisor重构将heartbeat/manual velocity刷新改为0.25 s，与remote velocity TTL同为0.25 s，抖动导致过期零速+disable；缩短刷0.10 s而不改TTL/掉线安全门。
- 原厂auto_enable参数代码显示只在启动后有限重试；我们的ARRIVED也只清零不disable。当前任务后失能是异常路径，不是预期设计。
- 创建`codex/bridge-motion-refresh`隔离worktree，同SHA Rerun硬链接下基线272/272通过，正式8766保持运行。

## 2026-08-30：启动 Phase 15 控制桥自动重连 Supervisor

- 用户报告 Go to 不可用。只读现场核验确认：LiDAR ONLINE、prior FRESH、TRACKING、INSIDE、alarm=false；但robot control connection=OFFLINE，桥遥测已过期约7512 s。
- Windows 正式8766只剩`/location` prior SSH子进程，没有control bridge SSH子进程；机器人端没有遗留bridge。机器人本体可达，`enabled=false`、cmd/odom线角速度0、VCU safe。
- 代码根因：`SshRobotBridgeClient` reader/heartbeat退出后无supervisor；机器人端heartbeat timeout只在adapter.active时生效，空闲半开连接可能遗留进程。
- 对比三种方案后推荐bridge内嵌supervisor，用户确认。确定不恢复旧速度/goto/QR搜索，不自动enable，重连后必须disabled+zero+VCU-safe。
- 创建`codex/bridge-reconnect-supervisor`隔离worktree，建立同SHA Rerun硬链接，基线250/250通过。正式8766、运行时围栏和机器人未修改。
- 写入 Phase 15 正式设计：supervisor状态机、connection generation、0.5/1/2/5 s退避、断线先清速度、连续3帧安全遥测门、远端空闲heartbeat退出、snapshot/UI诊断和8876三次实机重连验收。
- 规格首次提交前`git diff --cached --check`报告文档头两处Markdown换行空格；提交命令未用`$LASTEXITCODE`阻断而仍创建了提交。立即删除尾随空格、更新用户已授权自审状态，并通过amend修正；后续提交门显式检查exit code。
- 用户要求自行审核并完成当前任务，因此书面规格审核门由当前会话执行。规格无TBD/TODO/未定义状态，线程所有权、generation、退避、旧速度禁止、初次/重连差异和关闭边界一致。
- 完成8任务TDD计划：纯supervisor合同、远端空闲heartbeat、本地generation生命周期、fail-closed安全门、snapshot/UI、完整回归、8876三次重连和main/8766部署。选择当前会话Inline Execution，不派发子代理。
- Task1 RED：5项supervisor合同测试均因`mid360_bridge_supervisor` 缺失而按预期失败。GREEN实现状态/断开枚举、不可变JSON-safe快照、精确0.5/1/2/5 s退避和三帧disabled/zero/VCU-safe门；5/5定向、36项bridge/control回归通过。
- Task2 RED：3项新测试因`run_bridge` 缺少clock/select注入而报TypeError，同时覆盖空闲超时、活动手动速度超时和heartbeat刷新。GREEN后空闲bridge也在0.75 s heartbeat超时退出，不误disable；活动手动速度仍零速+disable。12项bridge/protocol和py_compile通过。
- Task3 RED：3项lifecycle测试先因client不接受backoff_waiter而TypeError。实现单supervisor所有者、generation-bound reader/heartbeat、精确退避、有界process清理和stop取消后定向GREEN。自审新增“成功ONLINE后退避必须重置”RED，当前实现错误返回1.0 s而非0.5 s；将backoff变为client共享状态并在ONLINE处reset后GREEN。连续10轮17项线程测试和完整262项回归通过。
- Task3兼容性测试首轮有1项失败：旧FakeProcess的空stdout在supervisor中正确触发EOF和stdin关闭，但旧测试仍假设单次连接永远存活。将该测试升级为ControllableProcess并先注入真实telemetry后，连续heartbeat速度刷新行为通过；未放宽生产EOF处理。
- Task4 RED：非ONLINE速度命令当前被静默缓存，未抛RuntimeError；reconnect首条enabled遥测当前直接ONLINE且未发disable，两项按预期失败。旧速度不重放测试已因Task3清理顺序直接通过。GREEN后非ONLINE不缓存速度，reconnect先WAITING_SAFE_TELEMETRY，enabled/motion只zero+disable，三帧disabled/zero/VCU-safe后ONLINE，新generation旧速度重放0。
- 协调器新增安全收敛RED：当bridge仅WAITING_SAFE_TELEMETRY时，现有STOP_FAILED在首条fresh disabled遥测上过早恢复。改为必须supervisor ONLINE后才恢复STOPPED_DISABLED，49项定向和完整266项回归通过。
- Task5 RED：robot-control snapshot缺`bridge_supervisor`导致KeyError，HTML缺5个诊断ID导致assets测试失败。GREEN将supervisor快照加入现有snapshot/API/WebSocket，页面显示状态、generation、重连次数、retry和断开原因；按钮仍只使用服务端`can_*`。71项定向和node check通过。
- Task6自审发现：snapshot已把WAITING_SAFE_TELEMETRY视为OFFLINE，但active-control、Go to和Enable的内部前置检查仍只看遥测时间。两项RED证明active状态会继续EXTERNAL_TURN、Go to会被接受。统一增加`_bridge_supervisor_online()`门后，active进入BRIDGE_TIMEOUT/STOP_FAILED，Go to/Enable fail-closed，57项定向和py_compile通过。
- Task6变异验证：保留旧`_desired_velocity`时no-replay测试失败；安全门降为1帧时three-safe-samples测试失败；强制supervisor_online=True时active timeout测试失败；恢复`adapter.active` heartbeat条件后空闲桥测试在0.6 s有界父进程中按预期超时。四项变异逐一恢复。
- 恢复正式生产代码后完整269项测试、compileall、node check和diff check全通过；无未提交代码差异。离线阶段未连接或控制机器人。
- Task7预检：正式8766 PID42136保持LiDAR ONLINE/prior FRESH/TRACKING/INSIDE/alarm=false，围栏`mount-v2-web-0002` SHA为`8b2855...f1e98`；机器人enabled=false、cmd/odom线角速度0、VCU safe，远端无bridge。
- 首次部署命令包含远端`$(...)/awk`，在PowerShell解析阶段失败，scp/备份/覆盖均未执行。改用无命令替换的`sha256sum -c` 清单后，成功备份远端旧版到`mid360_ros2_bridge.py.backup-20260830-165348`，部署SHA `7a8cf9...11539`并py_compile通过。
- 8876初始为ONLINE/generation1/reconnect0/STOPPED_DISABLED。三次只终止候选control SSH PID8420/48936/34608，prior PID8512未变；分别在7.033/5.833/7.057 s内完成BACKOFF→WAITING_TELEMETRY→WAITING_SAFE_TELEMETRY→ONLINE，generation增加1、reconnect增加1、safe samples=3。
- 每轮远端bridge收敛为1，底盘未观测到enabled=true。三轮后候选ONLINE/generation4/reconnect3、TRACKING/QR_STRONG/INSIDE/alarm=false，底盘cmd/odom全0、VCU safe。
- 8876浏览器desktop和390x844无横向溢出，5个supervisor字段可见，选择QR21不发命令，WebSocket重载后序列增长，console零error/warn。
- 候选8876关闭后无listener、远端bridge在heartbeat超时后收敛为0，正式8766 PID42136和感知状态未变。保存ignored证据`phase15_bridge_reconnect_acceptance.json`，重跑完整269项/compileall/node/diff全通过。
- 最终复核命令再次因嵌套`pgrep` 正则引号在PowerShell解析阶段失败，未执行API/SSH。拆除该正则后重新执行候选/正式快照和底盘/VCU，验证通过；远端进程数已在三轮内逐次独立核对。
- Phase15首次main合并到`ddc1acc`，合并269项通过。生产代码敏感信息组合扫描首次误把计划文档中英文“secret”当成密钥而退出1；限定`work/`和赋值/私钥头/已知明文模式后通过。
- 正式8766初次部署PID22800为supervisor ONLINE/STOPPED_DISABLED。解除停止后enabled=true且cmd/odom全0；但READY手动Stop在3 s轮询内未确认完成，稍后确认最终安全失能。根因是READY无导航任务仍串行等待`stop_navigation`。
- 新增READY/ARRIVED停止RED，现有命令为`stop_navigation,disable`而失败；修改为无活动导航时直接disable，完整270项通过并合并`386f6c1`。重启后解除停止1.697 s，立即停止1.107 s回STOPPED_DISABLED，满2 s门。
- 正式复验时发现supervisor始终ONLINE，但网页50样本仅24 ONLINE/26 OFFLINE，can_enable仅24次true。两项RED证明跨LiDAR相位会误报OFFLINE，且真实bridge unhealthy反而会误报ONLINE。改以`supervisor ONLINE + bridge.healthy`为真实桥权威新鲜度，旧fake适配器才使用时差回退，完整272项通过。
- 最终main `a3b7f1a`、正式PID40788。连续50/50样本bridge/connection ONLINE、can_enable可用，LiDAR/prior/TRACKING/QR_STRONG/INSIDE/alarm=false；机器人enabled=false、cmd/odom全0、VCU safe，远端bridge数1。合并后272项、compileall、JS、diff通过。

## 2026-08-30：启动Phase 14身份拒绝与二维码局部精定位诊断

- 用户提出两个现场问题：远距离机器人LOST后人员可能接管机器人ID；二维码到达后score常为0.60–0.70，希望读取x/y/yaw/score并以score>0.90作为局部搜索合格线。
- 启用systematic-debugging、brainstorming和planning-with-files流程；当前阶段只读，未启用底盘、未发送速度、未修改正式服务。
- 重启后严格SSH只读连接成功；QR21 fresh位姿约 `(-0.0023,1.0151,-129.9°)`，location score约99.94%，底盘disabled且cmd/odom线角速度均0。
- 定位人体误关联的三层原因：候选几何门允许人体；Stone Soup仅用XY Mahalanobis；score<0.80时prior失效且LOST可在0.80 m种子门内自动重建。
- 只读探查出现两项无副作用错误：首次/location探针遇ROS discovery窗口，后续已确认publisher和连续样本；远端节点过滤命令被本地PowerShell解析括号，改为不含正则括号的完整node/topic查询后成功。另确认候选实现位于 `mid360_robot_tracking.py`，不存在单独 `mid360_robot_candidates.py`。
- 重新启动本机正式8766并完成只读状态验收：LiDAR ONLINE、prior FRESH、TRACKING、QR21、INSIDE、alarm=false；机器人仍STOPPED_DISABLED。
- 采集50帧只读候选统计：机器人50/50命中，距雷达约2.63 m，footprint中位约0.311×0.330 m，高度约1.194 m，点数约100；高score prior下最近其他候选仍相距2.15 m。
- 搜索确认当前没有人员负样本工件；后续人体拒绝需要历史七点机器人模板加一段受控人员负样本，不能只靠主观尺寸阈值。
- 已定位七个mount_v2静止NPZ正样本，下一步离线计算每个点位随雷达距离变化的候选extent/高度/点数分布。
- 七点700帧离线重算完成：成功标签481帧；机器人正样本的extent/高度/点数变化过宽，QR17完整候选0/100，证明固定尺寸硬门不可行。身份策略应先禁止无锚LOST重建，几何只作软评分。
- 当前QR21连续28个location样本score均约99.963%，确认score>90%判据可实时读取；正式网页尚未展示x/y/yaw/score，需要纳入设计。
- 用户接受“无可信锚点宁可LOST、不自动接管候选”的身份原则；进入方案比较和完整设计确认阶段，尚未实现或运动。
- 用户确认采用保守身份方案，并要求人员负样本最后采集、二维码搜索取消旋转，仅做前后直线位移；开始写正式设计规格。
- 用户补充横向例外：证明为横向偏移后允许旋转平移。设计改为纵向直线优先、横向证据门控的二级搜索。
- 正式规格完成自审；修正旧“禁止横向”表述，并按0.05 rad/s的90°实际用时将单次转向/横向总超时设为40/240秒。等待用户复核书面设计。
- 用户授权自行完成升级并明确差速底盘无横向速度；规格补充linear.y/vy恒0，开始编写TDD实施计划。
- 完成11任务TDD实施计划自审：身份锚点、保守LOST、soft compatibility、定位显示、score窗口、差速搜索、协调器、网页、离线/无运动/分级运动、最后人员样本。选择当前会话Inline Execution，不派发子代理。
- 创建 `codex/identity-qr-score-search` 隔离工作树。首次201项基线有6个错误，全部是ignored `work/tools/rerun-0.36.3/rerun.exe`缺失；未改测试绕过，准备建立与main同SHA硬链接后重跑。
- 从main工具目录建立Rerun EXE硬链接，源/目标SHA-256均为 `5AC9FA...812E2`；隔离工作树201项基线和JS语法通过，开始Task1 RED。
- Task1按TDD完成：5项RED均因策略缺失失败；实现QR_STRONG/PRIOR_STRONG/PRIOR_WEAK/NONE及严格score/age/输入边界后5/5 GREEN。
- Task2 LOST门控RED复现NONE/WEAK两帧接管和强锚无3/5帧差异；实现后8项身份测试GREEN。soft compatibility两项RED复现XY匹配的人员式外形接管，实现归一化二次成本后15项定向和212项全套GREEN。
- 新增soft测试时补丁一度把旧candidate helper return放到新函数后，导致5个旧测试fixture返回None；定位为测试文件结构错误并只修测试helper，未改生产逻辑，15项随后全绿。
- Task2离线证据完成：930帧无锚动态回放0 TRACKING；七点QR强锚核心点QR21/13/12/18均99%，QR14/17保留碎裂限制。保存两个ignored JSON报告，未提交大工件。
- Task2最终组合验证首次因PowerShell foreach后直接管道语法在测试前退出；无副作用，改用 `$rows` 收集后重新执行。
- Task3 RED复现location receipt/QR yaw/控制快照字段缺失；保持既有 `qr_detected_at` 命名后实现本机时钟转换、x/y/yaw/score/age/fresh/qualified快照。bridge/control27项和机器人端telemetry字符化测试GREEN。
- 机器人端字符化测试初次大补丁因单/双引号上下文不匹配整体未应用；拆为精确导入和测试插入补丁后通过，无生产文件部分写入。
- Task4七项RED因QR质量模块缺失失败；实现0.50秒/10样本/score与QR比例/四速度静止窗口后7/7 GREEN。score=.90边界通过，.60–.70、错误QR、0.011线/角速度均失败。
- Task5纵向7项RED后实现固定offset/entry frame/零vy零角速度/超时和停止门；横向证据2项、差速转移转3项、最佳点回退2项随后按TDD完成，共14项GREEN。
- 横向11样本0.50秒证据首次因浮点边界裁掉首样本而保持PENDING；只在裁剪比较加入1 ns容差，未放宽0.50秒合同，全部证据测试恢复GREEN。
- Task6两项RED复现协调器缺search配置；接入质量窗口/差速搜索器后，高score零运动ARRIVED、低score仅linear.x纵向搜索GREEN。live CLI新增qr-search配置，测试双补齐新构造边界后web server全绿。
- Task6完整discover首次暴露QR配置类双模块isinstance误拒绝；按完整dataclass字段重建本模块类型后239项GREEN。
- Task7 RED复现监控identity字段和网页内部定位读数缺失；贯通anchor/candidate到监控与控制快照，HTML/JS增加内部x/y/yaw/score/age、QR fresh、身份锚点/原因和搜索阶段；239项全套与node check通过。
- Task7初次组合补丁因 `process_robot_frame` 参数名/换行上下文不同整体未应用；拆成Python、HTML、JS精确补丁后完成，无部分写入。
- Task8新增搜索中identity LOST统一零速失能测试；完整241项通过。8876首轮live发现QR遥测常比雷达帧晚数毫秒，导致页面qr fresh但identity仅PRIOR_STRONG；TDD允许最多50 ms采集异步，超过仍拒绝，回归和全套GREEN。
- 8876真实QR21首两轮无运动验收保持PENDING：第一次证明协调器只有10 Hz而quality要求10样本/0.50 s；改为5样本后第二次证明滑动窗口在0.512 s删掉入口样本。TDD改为有界固定入口窗口后，6个样本/0.657 s进入ARRIVED，score约99.9896%，非零速度命令0。
- 真实使能首轮触发旧disabled遥测竞态：底盘已enabled但状态机回退STOPPED_DISABLED。新增1.0 s有界使能回执宽限后，实机0.666 s确认enabled，手动Stop在1.505 s内进入STOPPED_DISABLED。
- 完成QR21分级差速实机验收：+3/-3/+6/-6/+9/-9 cm目标误差绝对值最夦6.84 mm，回原点最夦9.91 mm；全程只用`linear.x=±0.03 m/s`，`linear.y=0`、`angular.z=0`，每段后零速失能。
- 首轮6 cm工具错用融合`/location`作短位移尺，QR重定位跳变导致返回超时；异常finally已零速失能。改用与生产搜索器一致的Mid-360 `training_xy`中位数闭环后6/9 cm均通过。
- 首轮9 cm期间TCP/22短时超时，远端0.75 s心跳失效保护将底盘零速失能。TDD新增桥遥测stale显示OFFLINE、运动中锁存`BRIDGE_TIMEOUT/STOP_FAILED`、只在fresh+disabled+zero后恢复，并允许最多50 ms异步未来遥测。
- 横向证据13样本/0.605 s：forward中位数-2.21 mm、lateral中位数11.47 mm，因`LATERAL_ERROR_TOO_SMALL`标记NOT_APPLICABLE，未发旋转。
- 8876浏览器desktop和390x844通过；选择QR21不发命令，WebSocket重载后序列继续增长，console无warning/error。完整验证升至249项GREEN，compileall/node/diff全通过。
- 用户明确允许自动优化、迭代和本地合并；人员负样本保留为最后的未来任务，本次不采集且不阻塞main/8766部署。
- `main` 从`f88c8b5` fast-forward到`d7c499e`，运行时 `mount-v2-web-0002` 围栏、audit、backup和evidence均未覆盖。合并后250/250、compileall、node check、diff check通过。
- 旧8766 PID11632经命令行身份核对后停止，正式新服务PID42136从`main d7c499e`启动。最终live为LiDAR ONLINE、prior FRESH、TRACKING、QR_STRONG、QR21 score约99.97%、INSIDE、alarm=false、围栏`mount-v2-web-0002`。
- 最终机器人底层为`enabled=false`、cmd/odom `vx=0,w=0`、VCU estop/前后bumper全false；候选8876已关闭，远端仅剩正式8766所属的一个bridge进程。

## 2026-08-29：启动底盘停止与二维码归位引导

- 用户要求下一阶段增加底层停止和二维码归位引导，并强调不能依赖厂商网页或上层网页停止。
- 只读核对在线 diff2 底盘源码，确认真正底层停止为现有 `/disable` 写左右轮 CANopen 失能；正常停止不会重启底盘，因此保留 `auto_enable=true`。
- 只读核对机器人定位/导航：二维码＋轮速＋IMU EKF 输出 `/location`，move_base 忽略 score；机载 Vanjee 当前没有实际点云/栅格样本，生产 launch 未启用点云全局定位。
- 用户确认第一版只处理机器人已经在二维码上初始化后的驶出或漂移，固定 Mid-360 负责带回二维码识别范围，不处理二维码外重启冷启动。
- 用户确认 fresh、连续且与 Mid-360 一致的任意已知 `/agv/result` 自动接管，随后机器人自身二维码定位完成精确导航。
- 地图增加 7 个二维码标记，点击和右侧下拉双向联动；选择不运动，Go to 才发送命令。
- 正式设计写入 `docs/superpowers/specs/2026-08-29-mid360-robot-control-guidance-design.md` 并以 `b30b055` 提交，用户批准继续自动执行。
- 已编写 `docs/superpowers/plans/2026-08-29-mid360-robot-control-guidance.md`，采用当前会话 Inline Execution，不派发子代理；下一步创建隔离 worktree 并跑基线。
- 创建 `codex/robot-control-guidance` worktree；正式 venv和同哈希Rerun硬链接下基线146/146通过。
- 按TDD完成8个代码提交阶段：二维码、恢复状态机、ROS桥、严格SSH、监控ALARM、Web API、二维码控制UI和live输入修复；当前全套192项通过。
- Demo真实浏览器桌面/390×844验证通过；二维码选择不会触发命令，控制台无error/warn。
- 机器人侧桥部署到 `/opt/tetraelc/applet/mid360_monitor/`，本地/远端SHA一致并远端编译通过。
- 静止底层停止和显式恢复通过；正常 `/disable` 未重启底盘，恢复后仍0速。
- 修复prior Python缓冲、双模块prior类型、跨主机monotonic、起点QR过早交接和无活动导航超时五个现场问题。
- QR21路线未通过：MoveCtrl被接受但未进入原生仲裁，PoseNav两种调用均不可确认/无活动状态；每次最终均stop/disable，机器人未完成目标运动。
- 未验证PoseNav桥改动已撤回；远端桥恢复为SHA `0f14a9d3...580abb4`，机器人最终 `enabled=false`、速度0、无桥进程。功能分支未合并，正式main/8766未替换。

## 2026-08-29：方案2外部低速速度闭环

- 用户批准方案2，并确认二维码识别后继续以最高0.05 m/s爬行到中心。
- 写入设计 `718b928` 和计划 `f4e070e`；按TDD实现纯控制器、短时速度协议、桥端手动速度发布、协调器直接控制和live构造。
- 分级现场通过：失能干跑、使能零速度、8.8°原地旋转、4.93 cm直行和返回起点。
- 完整路线将机器人从QR13附近带到QR21坐标附近；目标QR21始终没有fresh读码结果，未宣告ARRIVED。
- 现场发现并修复速度刷新与感知循环耦合、0.20秒误过期、底盘已失能但协调器继续显示控制、缺QR搜索过目标后不重新转向等问题。
- 预测围栏退出触发后成功停止/失能；随后将机器人低速退离上边界，最终约 `(0.046,1.061)`，底盘失能、速度0。
- 停止继续现场升级；功能分支未合并，正式8766保持main。
- 用户人工重新对准QR21后，重新读取到fresh `00000021`，二维码位置误差约7.7 mm、score 0.99976、当前yaw约1.4974 rad；确认本次任务只要求位置恢复，下一条指令决定后续朝向。
- 按TDD移除二维码地图yaw末端旋转，并进一步把fresh目标QR位置作为Mid-360到二维码定位的交接条件；fresh但位置未确认仍爬行，QR/LiDAR差异>0.30 m统一零速后失能。
- 静止判断改用底盘cmd/odom的线速度和角速度，避免Mid-360静止速度约0.022 m/s的点云抖动阻止ARRIVED，同时防止原地旋转时过早到达；网页把兼容状态 `FINAL_ALIGN` 显示为“二维码确认”。
- 无运动现场验收：30帧中29帧TRACKING，末10帧均FRESH；QR/LiDAR差异0.11889 m，首帧零速度二维码确认，0.51秒后零速度ARRIVED，未连接控制桥、未发布命令，底盘全程失能。
- 同时发现正式8766的SSH prior未使用已配置HostKeyAlias，机器人IP切换后其状态为STALE/LOST；按TDD将alias从web CLI贯通到prior SSH参数，真实临时live在约4.5秒启动后连续5帧FRESH/TRACKING。未重启正式8766，修复将在合并后生效。
- 首次fast-forward到main后，6项测试因直接读取用户已保存的 `mount-v2-web-0001` 围栏而失败；没有覆盖或暂存用户文件，三份SHA-256前后相同。增加专用默认围栏测试夹具后，受影响22项恢复通过。
- 正式8766首次用合并代码启动后LiDAR ONLINE、prior FRESH、TRACKING恢复；同时发现底盘disabled但控制状态仍READY。按TDD增加空闲状态同步，STOPPED_DISABLED下Go to禁用、显式解除停止可用，且不自动enable。
- QR21当前几何中心在有效围栏边缘抖动，正式live触发alarm-000010；按TDD把AlarmManager锁存状态传入控制合同，报警active期间Go to/enable按钮和API均禁止。未自动修改用户围栏，机器人保持失能零速。
- 用户随后通过网页将围栏保存为 `mount-v2-web-0002`，审计outcome=activated并自动备份web-0001；没有覆盖或提交运行态围栏。新有效区域下QR21为INSIDE、alarm=false。
- 功能分支最终fast-forward到main `c806d26`，合并后使用实际运行态围栏完成201项测试；正式8766重启后LiDAR ONLINE、prior FRESH、TRACKING、控制状态STOPPED_DISABLED、Go to禁用、解除停止可用。
- 功能工作树已从Git注销并删除已合并分支；Windows宿主拒绝删除被占用的空目录壳 `.worktrees/robot-control-guidance`，其中无文件且不影响Git。

## 2026-08-29：启动固定背景真实场景底图设计

- 用户要求根据激光雷达真实场景辅助框选围栏，并增加雷达位置，将机器人当前位置名称统一为“机器人”。
- mount-v2 10 cm 背景共 3,191 个稳定体素；高度 `0.15–2.20 m` 内可用于二维固定结构投影，雷达 training_map 坐标为 `(1.4579075,-1.0781026) m`。
- 用户批准方案 B：固定空场背景投影，不持续在线学习，避免把静止机器人或临时物品写入地图。
- 已写入 `docs/superpowers/specs/2026-08-29-mid360-static-site-map-design.md`，下一步等待书面规格审核。
- 用户批准继续，并明确“机器人”只作为圆点旁和右侧面板的 UI 名称，不需要修改 tracking 合同或增加 `display_name` 字段；规格已同步修正。
- 已编写 `docs/superpowers/plans/2026-08-29-mid360-static-site-map.md`，选择当前会话内联执行，不派发子代理。
- 在 `codex/static-site-map` worktree 按 TDD 实现确定性构建器、Demo/Live 缓存、`/api/site-map` 和 Canvas 三高度层。
- 真实场景构建为 405 格，LOW/MEDIUM/HIGH 58/212/135；Demo 和 live 浏览器确认雷达/机器人标签和读数，tracking 合同未增加 display_name。
- Live 验收不移动机器人；当前 score 0.7013 触发既定初始化门，底图/雷达正常而机器人状态为 TRACK_UNCERTAIN，结论如实记录。
- 本地 fast-forward 到 main 后重启正式 8766 服务，score 随后恢复到 0.9991，tracker 自动进入 TRACKING；浏览器显示真实底图、雷达和“机器人”标签。
- 验收报告保存为 `outputs/pointcloud/mount_v2_static_site_map_validation.json`。

## 2026-08-29：启动局域网监控网页 MVP 设计

- 用户要求继续实现网页，并明确研发阶段权限不要锁太死；首版默认监听 `0.0.0.0`、局域网可访问、不做登录鉴权。
- 比较三条路线后选择 FastAPI + 原生 HTML/CSS/JavaScript + Canvas，Rerun 继续用于完整三维诊断。
- 用户将报警交互缩减为同一 alarm ID 只出现一次页面通知；提示音、确认、消音和外部通知延后。
- 已写入 `docs/superpowers/specs/2026-08-29-mid360-web-dashboard-design.md`，下一步等待书面规格审核。
- 用户审核书面规格后要求继续自动执行；已编写 `docs/superpowers/plans/2026-08-29-mid360-web-dashboard.md`，选择当前会话内联执行，不派发子代理。
- 在 `codex/web-dashboard` 隔离 worktree 按 TDD 实现 SnapshotStore、demo/live 引擎、FastAPI、latest-only WebSocket、围栏配置管理器和原生 Canvas 操作台。
- 单元/集成测试从 117 增长到 139；真实浏览器额外发现并修复 WebSocket runtime、静态缓存、等待提示和报警 ID 重用问题。
- Demo 页面完成桌面/手机、一次报警通知、围栏副本预览/保存、自交拒绝、双客户端一致性和局域网地址验证；正式围栏哈希未变化。
- Live 前置确认机器人 QR21 静止、score 0.99984、安全输入清、雷达约 10.0149 Hz；网页实时显示 ONLINE/FRESH/TRACKING/NEAR_BOUNDARY，未发送运动命令。
- 验收报告保存为 `outputs/pointcloud/mount_v2_web_dashboard_validation.json`。

## 2026-08-29：启动跟踪优化与虚拟围栏报警 MVP 设计

- 用户重申最低交付：机器人走出可配置安全区域时报警；后续再实现急停、goto 和可视化网页。
- 当前只完成只读盘点和设计输入整理，尚未修改算法或连接/控制机器人。
- 已确认下一轮必须先解决 Leg 4 静态身份锁定，再将可信轨迹变换到 `training_map` 做边界状态判断。
- 用户确认先优化算法、再完成安全区域报警，并接受红色可视提示、提示音、事件日志和确认/消音方式。
- 已写入并自审 `docs/superpowers/specs/2026-08-29-mid360-tracker-geofence-alarm-design.md`；下一步等待用户审核书面规格，再编写 TDD 实施计划。
- 用户批准设计并授权自动执行，也授权在离线验收通过后操控机器人完成现场验证。
- 已编写 `docs/superpowers/plans/2026-08-29-mid360-tracker-geofence-alarm.md`，选择当前会话内联执行，不派发子代理；现场 ALARM 使用临时测试围栏，不让机器人实际驶出物理围栏。
- 在 `codex/tracker-geofence-alarm` 隔离 worktree 按 TDD 完成候选 provider、Stone Soup 跟踪、身份冲突、历史回归、Shapely 围栏、报警事件、Rerun 图层和 SSH 同步 prior。
- 单元/集成测试从 87 增长到 116，代码阶段最后一次全套为 116/116；10 帧 geofence RRD smoke 完整通过。
- 四段历史回放明确复现每段起点静态锁定，生成 `mount_v2_tracker_v2_regression.json`，状态为 `NEEDS_SYNCHRONIZED_PRIOR_CAPTURE`，避免误报通过。
- 用户授权现场运动后，先复核严格主机指纹、Task/Standby、fresh `/location`、零速、安全输入和雷达约 10.036 Hz；随后 QR18→QR21 完成同步先验记录，499/500 TRACKING、跨度 2.761 m、最大跳变 9.71 cm。
- 机器人静止 QR21 时用临时多边形触发唯一报警事件；恢复生产配置后最终为 NEAR_BOUNDARY、alarm=false。三份关键 RRD 均 `1 file verified without error`。
- 远端 validation helper 位于 `/tmp/mid360_tracker_validation_20260829`，仅含与本地哈希一致的两个 Python 文件，当前无运行进程；可在后续清理时删除。

## 2026-08-27：正式项目移交

- 用户确认 `C:\CODE\mid360雷达` 为唯一正式项目地址。
- 新目录盘点结果：空目录、无 Git、无项目文件。
- 旧项目盘点结果：约 917 MB；源码和文档很小，主要空间来自 venv、Rerun EXE 和点云工件。
- 用户批准由 Codex 自行审核并执行迁移；旧目录在完成验证前保持不动。
- 已写入迁移设计、任务计划、技术记忆和本进度日志。
- 生成迁移前清单；首次汇总总字节为 `null`，定位为 PowerShell 哈希表求和问题后使用显式 64 位累计重建。最终清单为 84 个文件、413,296,569 字节。
- 检查旧项目进程和端口：没有仍在运行的旧根 Viewer/Python，`127.0.0.1:9876` 未监听，因此无需杀死任何非检查进程。
- 非破坏性复制 `work/`、`outputs/` 和旧设计文档；跳过旧 `.venv-rerun` 与 `__pycache__`。
- 将旧 `task_plan.md`、`findings.md`、`progress.md` 保存到 `docs/history/pre-migration-*.md`。
- 按迁移前 manifest 对目标逐文件复核，84/84 的大小与 SHA-256 完全一致。
- 在新根用 Python 3.13.5 重建 `work/.venv-rerun`，安装 rerun-sdk 0.36.3、NumPy 2.5.2、PyArrow 25.0.1 等锁定依赖。
- 验证项目 Rerun EXE 为 Windows x86_64 0.36.3，203,755,008 字节，SHA-256 与原记录一致。
- 将两个前景 JSON 的输出路径改为项目相对路径，移除 Rerun 工具说明里的桌面绝对路径。
- 创建 `README.md`、`PROJECT_STATUS.md` 和 `.gitignore`；大型本地工件与 venv 被排除出普通 Git。
- 对活动文件执行普通、JSON 转义和二进制旧根扫描，均未发现旧项目绝对路径；所有项目 JSON 均可解析，NPZ 元数据也未发现旧根。
- 检查 Git 作者配置时发现全局 `user.name` 和 `user.email` 均为空；不伪造身份，待完成验证和 staging 审计后处理提交身份。
- 新根系统测试 58/58 通过，Rerun venv 定向测试 24/24 通过，system/venv 的两个生产模块 `py_compile` 均通过。
- bundled Rerun 对完整 100 帧 RRD 返回 `1 file verified without error`。
- 新根 150 帧实时只读 native 验证约 10.0029 Hz，最终 raw/dense/foreground 为 18,005/90,450/3,536；运行时监听为 `127.0.0.1:9876`，最终退出码 0，无 gRPC flush 错误。
- 有限运行结束后确认端口 9876 关闭，旧项目根进程数为 0，新 Python 和 Rerun 解析路径均位于 `C:\CODE\mid360雷达`。
- 初始化 Git `main`；大型 NPZ/RRD/PNG、Rerun EXE、venv 和缓存均被 `.gitignore` 排除。
- 初次 staging 共 59 个文件、354,274 字节；最大文件约 18 KB。精确聊天密码、常见私钥/令牌格式和旧项目根扫描均无命中。
- Git 首次 stage 提示 Windows CRLF 转换；新增 `.gitattributes` 将 Python、Markdown、JSON 等稳定为 LF，并将 NPZ/RRD/PNG/EXE 声明为 binary。
- `git diff --cached --check` 首次发现 8 个文本文件 EOF 多一个空行；统一规范化全部待提交文本为 LF 和单个结尾换行，复查通过。
- 当前机器没有 Git 作者配置；为不中断经用户批准的自动移交，基线提交只通过单次 `git -c` 使用透明的本地身份 `Codex <codex@localhost>`，不写入全局或仓库配置。
- 创建 Git 根提交 `537e5580a66da44b81f5155809dd510e16852e88`，消息为 `chore: establish canonical Mid-360 project baseline`；提交后确认 repo/global 作者配置仍为空。
- 从新根启动持续 native Viewer。唯一 listener 为 `127.0.0.1:9876`；Rerun PID 52872、Python PID 52140（仅为本次运行快照），窗口标题 `Rerun`、Responding=True。
- Rerun 可执行文件为 `C:\CODE\mid360雷达\work\tools\rerun-0.36.3\rerun.exe`，Python 为新 venv；两条命令均使用新根，旧根项目进程数为 0。
- 完成后新鲜复验：系统测试 58/58、Rerun venv 24/24、system/venv 编译和完整 RRD 校验全部通过。
- Git `main` 在 `7a5798f` 时为 clean；tracked old root 扫描为零，持续 Viewer 仍在 `127.0.0.1:9876` 且 Responding=True。
- 重新按迁移前 manifest 校验旧备份 84 个文件，大小与 SHA-256 不匹配数为 0，证明迁移没有改动源备份。

## 当前状态

- 已完成：Phase 1～5，正式项目移交、Git 基线和运行切换完成。
- 当前持续 Viewer：从 `C:\CODE\mid360雷达` 运行，只读订阅点云。
- 下一研发动作：逐帧机器人持续聚类和 500 ms 平移补偿。

## 2026-08-28：项目目录深入探查

- 应用户要求只读扫描 `C:\CODE\mid360雷达`，确认正式项目根、Git `main` 干净状态、`work/docs/outputs` 分层和 71 个已跟踪文件。
- 读取 `README.md`、`PROJECT_STATUS.md`、Rerun 中文说明、跟踪设计/实施计划、背景/前景/Viewer SDD 报告及关键 JSON 指标。
- 确认当前已完成闭环是“Mid-360 点云 → 背景差分 → `mid360_ground` → 单机器人候选/跟踪 → 机器人点平移补偿 → Rerun/离线评估”；二维码坐标合同已只读核验，但坐标配准、虚拟围栏、越界判定和任何机器人控制仍未实现。
- 本次没有启动实时进程、连接 ROS、修改远端或本地源码；仅按探查工作流补充本地 findings/progress 记录。

## 2026-08-28：持续跟踪与运动补偿设计

- 用户以“继续”推进 `task_plan.md` 中唯一 Next Step。
- 恢复并重读 `task_plan.md`、`progress.md` 和 `findings.md`；session catchup 没有报告未同步上下文。
- 检查 Git 为 clean、HEAD `4460769`，端口 9876 未监听。
- 重读当前前景与 Rerun 管线：现有数据层没有逐帧聚类、跟踪状态或运动补偿，进入设计澄清阶段。
- 重读 Viewer 日志接口、换位确认 JSON 和持续聚类摘要；确认现有两个 100 帧序列记录的是两个静止位置。
- 对两段序列各抽样 20 帧做已确认机器人 ROI 统计：换位前点数较少且平面中心跨度约 25.5 cm，换位后约 1.8 cm；这决定了跟踪器需要门控和时序平滑。
- 用户同意在静止离线跟踪通过后，配合采集约 10 秒机器人持续低速运动点云。
- 提出 ROI 辅助时序跟踪、全场自动聚类和点云神经网络三条路线；用户批准第一条传统几何方案。
- 确定运动补偿只作用于窗口内的机器人候选点，不能按机器人位移平移整个场景。
- 写入 `docs/superpowers/specs/2026-08-28-mid360-robot-tracking-motion-compensation-design.md`，等待用户书面审阅。
- 用户授权自行完成和测试，等同确认书面规格并选择内联执行。
- 写入 `docs/superpowers/plans/2026-08-28-mid360-robot-tracking-motion-compensation.md`，任务拆分为候选、跟踪、补偿、Viewer、离线评估和静态里程碑六部分。
- 在功能分支 `feature/robot-tracking-motion-compensation` 开始实施；基线测试 58/58 通过。
- Task 1 TDD RED：候选 API 不存在导致 5 个行为测试按预期失败。
- Task 1 GREEN：实现配置验证、XY 网格 8 邻域连通、三维点恢复、分位数包围范围、几何过滤、复制所有权和确定排序；新测试 5/5、全套 63/63、编译通过。
- Task 1 提交：`e48c4da feat: add deterministic Mid-360 robot candidates`。
- Task 2 TDD RED：跟踪器接口不存在导致 6 个新增状态/关联测试按预期失败，Task 1 的 5 个候选测试保持通过。
- Task 2 GREEN：实现稳定整数状态码、初始连续命中、恒速度预测、距离/几何/点数评分、α-β 更新、COASTING/LOST 和显式提示重初始化；跟踪测试 11/11、全套 69/69、编译通过。
- Task 2 提交：`e32927f feat: track one Mid-360 robot over time`。
- Task 3 TDD RED：机器人点时间窗、补偿编排和指标接口不存在导致 5 个新增测试按预期失败，已有 11 个测试保持通过。
- Task 3 GREEN：实现严格时间窗、复制所有权、纯平移补偿、仅 TRACKING 写窗和有限标量指标；跟踪模块 16/16、全套 74/74、system/venv 编译通过。
- Task 3 提交：`668e885 feat: compensate tracked robot point windows`。
- Task 4 Viewer RED：CLI、种子解析、跟踪摘要和 Rerun 图层 4 个新增测试按预期失败；修正测试自身的 FakeRerun 作用域问题后确认失败均来自缺失功能。
- Task 4 GREEN：接入跟踪 CLI、motion JSON 种子、逐帧编排、Rerun 机器人点/包围盒/中心/轨迹/绿色补偿层、状态诊断和 stale entity 清理；Viewer 20/20、全套 78/78、Rerun venv 44/44、双环境编译通过。
- 真实 moved 序列 5 帧 RRD smoke：4 帧 TRACKING、覆盖率 80%（首帧用于确认）、平面中心跨度约 1.05 cm、最终补偿点 1,337；RRD verify 通过。
- Task 4 提交：`f0725f5 feat: visualize tracked Mid-360 robot in Rerun`。
- Task 5 evaluator RED：缺失离线评估模块导致 4 个可重复报告测试按预期失败。
- Task 5 evaluator GREEN：实现 before/after 精确种子、纯离线跟踪、原始/滤波中心跨度、透明 acceptance checks、100 帧完整性和确定 JSON 输出；评估测试 4/4 通过。
- 完整静止评估 overall acceptance=True：两段覆盖率均 99%；换位前跨度 0.2673→0.1586 m（改善 40.67%），换位后 0.02383→0.01223 m（改善 48.68%）。
- 生成 before/after 两个 100 帧 RRD，大小约 52.9/54.9 MB，SHA-256 分别为 `FC7C9EFE...F002F` 和 `DAC3A470...E76F`；2 files verified without error，28 个实体路径、所有 timeline 有序。
- 打开 after 离线 RRD 做只读视觉检查：世界点云中黄色机器人包围盒可见，机器人速度/丢失帧等诊断曲线显示正常；随后关闭离线窗口，没有连接实时设备。
- 50 帧实时只读 RRD smoke：约 9.9958 Hz，文件通过 RRD verify；旧种子附近没有建立跟踪，50 帧均为 UNINITIALIZED，未错误跳到其他前景簇。
- 到达物理动作门：需要用户把机器人放回上一次换位后的已确认起点并确认场地可低速连续移动；在确认前不采集运动验收数据。
- 独立代码审查发现 2 个 Important、1 个 Minor：静止 acceptance 缺速度/补偿偏差/种子偏移，无限 live 指标列表无界，布尔坐标会被静默转成 0/1。
- 按系统化调试先重放两段数据量化阈值：before/after 补偿中心误差 P95 约 4.844/0.339 cm，种子偏移约 3.573/1.165 cm，速度中位数约 0.0947/0.00969 m/s。
- TDD RED 覆盖布尔坐标、固定样本环、补偿中心误差和三类 acceptance；GREEN 后跟踪/评估定向测试 22/22。
- 修复实现：布尔坐标显式拒绝；指标默认 10,000 样本环；报告新增过滤中心中位数、补偿误差 median/P95、种子偏移和明确阈值。重新生成静止指标后 overall acceptance 仍为 true。
- 复核确认两个 Important 已关闭，剩余 Minor 为混合 Python 列表及手工候选 center/extent 的布尔值仍可能先被提升为数值。
- 新增混合布尔坐标、布尔候选中心和布尔候选尺寸 RED 测试；实现递归前置布尔元素检查后 GREEN，全套 84/84、双环境编译通过。
- 布尔输入修复提交：`c744943 fix: reject boolean robot coordinates`，等待最终复核。
- 最终独立复核确认所有先前发现关闭：Critical 0、Important 0、Minor 0，结论 CLEAN PASS；18 个跟踪定向测试和全套 84 个测试均通过。
- 用户确认机器人到位、场地清空并保持静止。使用旧 after_move 种子采集 30 帧仍为 UNINITIALIZED，因此进入系统化定位而未盲目扩大门控。
- 保存当前 30 帧原始序列并聚合持续候选；确认机器人位于约 `[-2.9708,-1.4020,0.8972] m`，30/30 帧出现，与早期位置相近。
- 用当前种子重放静止片段：覆盖率 93.33%、无 LOST，确认可以开始运动采集。
- 用户按提示低速连续移动，保存 150 帧、约 14.90 秒、3,000,192 点，采样约 10.002 Hz；跟踪覆盖率 99.33%、无 COASTING/LOST。
- 初步运动补偿量化：窗口位移中位数约 6.85 cm，未补偿/补偿沿运动方向长度中位数约 49.50/48.25 cm，改善中位数约 2.68%；84.96% 窗口改善为正，最佳约 17.91%。保留本次有效数据，但建议用更长、更直、更明显的位移重采一段用于正式验收。
- 用户要求延长时间并重新采集。先重新定位当前静止机器人：候选中心约 `[-2.7660,-1.4057,0.9264] m`，20/20 帧持续出现；静止确认 19/20 帧 TRACKING、无 LOST。
- 正式复采 300 帧、约 29.90 秒、6,000,000 点，频率约 10.000 Hz；保存原始 NPZ 和跟踪 RRD。
- 正式复采跟踪 299/300 帧、覆盖率 99.67%、无 COASTING/LOST，平面跨度约 2.477 m，补偿中心误差 P95 约 1.866 cm。
- 默认 0.5 s 窗口改善中位数约 1.35%；同一录制的 1.0 s/1.5 s 敏感性分析为约 5.01%/10.59%，正改善窗口比例约 90.14%/95.27%。判定数据合格，无需第三次采集。
- 用户选择本地合并。`main` 从 `a3a1c10` fast-forward 到 `7d30731`，无冲突、无远程网络操作。
- 合并后的 `main` 重新验证：全套 84/84、Rerun 定向 50/50、双环境编译、正式运动 RRD 和 overall motion acceptance 均通过。
- 删除已合并的本地功能分支 `feature/robot-tracking-motion-compensation`；当前只保留 `main`。
- 下一阶段切换为训练场坐标对齐和虚拟围栏，仍只读监控、不发送机器人动作。
- 用户授权只读登录机器人 `192.168.2.123` 检查二维码地图坐标。当前网络和 SSH/22 可达，Paramiko 无认证握手的 ED25519 指纹与既有记录一致。
- Windows `ssh-keyscan` 因 KEX 兼容提示未返回 key；未重复同一失败方式，改用 Paramiko 握手完成主机身份验证。下一步通过本机遮罩输入建立 root SSH 会话。
- 用户在本机遮罩框完成认证；登录身份为 `cstipc`、machine-id 与既有记录一致。全程只读，未启动/停止服务、未发布、未调用服务、未写远端文件。
- 定位活动 `agv_code_reader_node`、`map_node` 和二维码 CSV；ROS 参数、配置文件、源码和启动日志四类证据相互一致。
- 确认二维码原点 `00000013=(0,0)`，共 7 个固定坐标；默认地图 JSON 的 5 个 LocationMark 与二维码坐标吻合。
- 有界读取 `/agv/result` 和 `/location` 未收到新消息；记录为“当前无 fresh sample”，不影响静态坐标合同结论。
- SSH 远端 shell已 `exit`；本地 helper 因 stdin 读取未自然退出，使用 Ctrl+C 结束本地 helper，确认无遗留登录进程，远端已先注销。
- 保存本地证据报告 `outputs/robot_qr_map_coordinates.json`；下一步选择 QR13、QR21、QR17 三个非共线参考点做雷达/二维码坐标配准。
- 更新 PROJECT_STATUS/Todo 的首个组合补丁因上下文匹配失败，重新读取当前文件后拆分为精确小补丁完成；没有产生部分写入。
- 用户授权安装专用 SSH 公钥并将 QR21 作为首个目标。首次 PowerShell key 生成命令因 `Test-Path $key -or` 语法错误在生成前退出；确认无文件后改用括号条件成功。
- 生成专用 ED25519 key 和专用 known_hosts；移除 Administrators 显式 ACL。最初公钥一致性比较误把 ssh-keygen 输出中的 comment 计入核心，指纹相同；改为比较前两个 token 后 core_match=true。
- 远端备份 authorized_keys 并追加来源 IP + restrict 公钥；免密码 BatchMode root 登录成功。保存 `outputs/robot_ssh_access_setup.json`。
- 导航前只读检查发现定位和状态门不满足：无 fresh `/location`、move_state=failed、充电状态进入 Charging。未调用 `/pose_nav`、`/nav_stop`、充电或马达服务。
- 用户提供已打开的本地配置工具。Computer Use 无法确认 Edge file URL 而停止；用户改用 Chrome，但 Chrome 页面级控制策略仍禁止 `file://`，没有执行页面点击。
- 第一次本地文件盘点 PowerShell 在 foreach 后直接接管道产生 empty pipe error；确认无副作用后改为数组变量。一次 Bash here-doc 写法在 PowerShell 中也被解析拒绝，改用 PowerShell here-string 管道。
- 审计 index.html 后，通过 `ws://127.0.0.1:8765` 发送网页同款只读 GetRobotIp/ExportMapFromRobot。后端目标已为 172.20.0.47，未切换 IP。
- 保存 `outputs/robot_export_172.20.0.47/` 三个导出/比较文件；地图、二维码哈希和二维码 7 行逐字段均与 SSH 审计一致。
- 用户授权开发环境的底层配置与运动。改用 `root@172.20.0.47` 密码会话，核对 ED25519 指纹与旧入口相同；密码未写入项目、脚本或 Git。
- 新 SSH 入口上 `/root/.ssh/authorized_keys` 不存在，原地扩展规则在备份前失败且无部分写入。重新安装同一把专用公钥，限制来源为 `192.168.2.125,10.101.15.2`；严格指纹 + `BatchMode` 免密登录成功，临时公钥文件已删除。
- 底层 MoveCtrl Stop 验证后，直接发送 QR21 `(0,1,0)` 单位姿目标，服务返回 0；机器人约 18.7 s 到达，最终 `finish`、`cmd_vel=0`，全程急停/碰撞条均未触发。
- 发现 `move_base` 不动态应用速度参数；备份远端 YAML，修改为 `linear_vel=0.15, linear_acc=0.2, angular_vel=0.3, angular_acc=0.3`，单独重启 `trobot-slam-ros2.service`。新 PID 读回新参数，全局定位恢复，机器人保持 QR21 静止。
- 采集 `mid360_qr21_static_100frames.npz`：100 帧、2,000,064 点、约 10.0012 Hz；保存 `mid360_qr21_reference.json`，记录 QR21 训练地坐标与 Mid-360 机器人中心的首个实测对应。
- 自动导航 QR21→QR13、QR13→QR17、QR17→QR14、QR14→REF-A；每次 MoveCtrl 返回 0、到达 `finish`，急停/碰撞条未触发。
- QR13 和 REF-A 分别采集 100 帧并达到 99% TRACKING、无 LOST；QR14/QR17 亦保存 100 帧原始数据，但经原始 ROI、持续差分簇和刚体关系三重检查确认为墙装雷达遮挡盲区，未伪造机器人中心。
- 用 QR21、QR13、REF-A 求得 `mid360_ground → training_map` 加权二维刚体变换：yaw `-83.2833°`、平移 `[1.72818,-1.66872] m`、RMSE 约 1.77 cm、最大误差约 1.96 cm；保存正逆齐次矩阵、逐点残差、盲区观测和工件哈希。
- 2026-08-29 用户已重新架设 Mid-360，授权连接机器人/雷达并让机器人在不同点位移动以验证覆盖。新安装位记为 `mount_v2`；旧背景、地面外参和地图变换只作为 `mount_v1` 历史数据，本轮不用于覆盖判定。
- 基线连接通过：机器人专用 SSH key、SLAM、Task/Standby、安全输入和零速正常；雷达 ROS Master/发布者正常，12 帧探针约 10.0105 Hz。
- 采集 `mount_v2_start_static_100frames.npz`：100 帧、1,999,968 点、有效点 1,544,375、约 10.0016 Hz。连续 5 次机器人 score 均为 0.6507，未绕过门槛发送运动。
- 用户手动移机器人后重新检查：`/location=(0.0110,1.0162,-1.5935)`、score 0.9987、`move_state=finish`、零速、无急停/碰撞条触发，无遗留运动进程。
- QR21 原地调整朝向的首次监控器过早接受旧 `finish`；后续实测确认机器人仍正常完成转向。按系统调试定位为状态时序判定缺失，TDD 新增 3 个失败用例后实现“目标后新成功状态 + XY/朝向容差”检查；定向 3/3、全套 87/87，远端两文件哈希与本地一致。
- 使用修复后监控器依次到达 QR13、QR14、QR17，均完整观测活动状态和新 `finish`；每点保存 100 帧 `mount_v2` 原始序列，并确认 QR17 采集前速度归零。
- 覆盖分析的第一种 70% 稳定背景交集只在 QR13 得到明显唯一簇；第二种逐帧相对稳定背景差分因非重复扫描产生大量跨场景伪前景，未用作结论。下一步改用四段原始序列的体素帧出现概率差。
- 体素帧出现概率差在四点均找到尺寸一致的主要簇；使用完整原生 XYZ 而不是原生 XY 拟合后，四簇到机器人地图位置的 XY RMSE 约 1.85 cm、最大约 2.53 cm。QR21/13/14/17 均 100/100 帧有专属回波，中位点数 146/343/133/80；为覆盖全部二维码位置，继续加测 QR18/QR11/QR12。
- 继续到达并采集 QR18、QR11、QR12；导航均完整观测新活动状态和目标位姿容差，采集前等待运动停止。
- 七点互比覆盖结果：QR21/13/12/11/14/17/18 均 100/100 帧有机器人专属回波，每帧中位点数为 137/343/452.5/326/133/79/73；最弱 QR18 最少 33 点但无断帧。
- 粗 10 cm 体素中心的七点 3D 刚体核对 XY RMSE 约 6.38 cm；改用各机器人簇内全部原始点的中位中心后，XY RMSE 约 4.17 cm、最大约 5.44 cm。新增 `mount_v2_coverage_report.json` 和七点覆盖图。
- 精化拟合首次脚本在 `np.linalg.norm` 参数处有语法错误，Python 在处理数据前退出，无工件写入；修正该单行后成功重跑。
- 提交前字节校验发现 Python `write_text` 在 Windows 把后端 LF 转成 CRLF，导致落盘 map/CSV 哈希与 WebSocket/SSH 原文件不同；确认只存在换行转换后用 `write_bytes` 恢复 LF，两个 SHA-256 随即与机器人原文件完全一致。
- Git 首次提交导出文件时提示未来 checkout 可能把 CSV/mapinfo 转为 CRLF；仓库 blob 哈希当前仍与机器人一致。新增 `.gitattributes` 将两类文件固定为 LF，防止未来 checkout 破坏可复核哈希。
- 2026-08-29 用户确认 `mount_v2` 训练区域已空场。本轮只读采集雷达原始点云，先用 30 帧预检和旧 QR12 机器人专属体素确认机器人回波已消失；通过后才采 300 帧正式空场。
- `mount_v2_empty_preflight_30frames.npz` 预检为 30 帧、600,000 点、约 10.0068 Hz。QR12 机器人专属体素在有机器人时中位/最少为 452.5/425 点，当前空场中位/最多为 30/35 点，降低 93.37% 且无分布重叠；空场门通过，允许正式 300 帧采集。
- 单次 300 帧正式采集在观测最大约 24,000 点/帧时触发内存保护：三缓冲估算 561,600,000 B，超过 512 MiB 上限。程序在保存前退出，目标 raw/background 文件均不存在，无遗留采集进程。不放宽内存门，改用连续两段 150 帧后无损合并为 300 帧。
- 连续完成 `mount_v2_empty_part1/part2_150frames.npz`：每段 150 帧、3,000,000 点，有效点 2,269,200/2,269,338，频率 10.0009/10.0032 Hz；两段三缓冲估算均为 234,000,000 B，低于上限。下一步合并为 300 帧并验证时间顺序。
- 无损合并结果为 300 帧、6,000,000 点、有效点 4,538,538；两段内部频率 10.00013/10.00018 Hz，段间间隔 11.1002 s，时间戳严格递增。保存 `mount_v2_empty_30s_300frames.npz`，生成 5 cm/70% 的 1,586 体素和 10 cm/50% 的 3,191 体素背景。
- 10 cm 背景的确定性平面候选经 300 帧原始点四轮 SVD 精配准，得地面高度 1.65310 m，2,024,842 个 5 cm 内点，中位/P95 误差 4.15 mm/1.30 cm。保存 `mount_v2_ground_frame_transform.json`。
- 七点中心投影到精配地面后求得研发级 `mount_v2_ground_to_training_map_transform.json`：yaw 83.06°、XY RMSE 6.52 cm、最大 8.84 cm，建议边界余量至少 15 cm。
- 地面精配准脚本首次因顶层 `if` 多一级缩进在计算前退出；地图重算又复用了旧的错误 `np.linalg.norm(..., 1 and axis=1)` 表达式并在解析期退出。两次均无文件写入；后者改为显式 `sqrt(sum(delta², axis=1))` 后成功，不再使用易错调用。
- 正式 300 帧空场对 QR12 机器人专属体素复验：空场中位/P90/最大 29/34/45 点，300 帧均低于有机器人最少 425 点，中位降低 93.59%。生成 `mount_v2_empty_background_10cm_p50_preview.png`，地面 Z=0 和固定结构视觉检查正常。
- 用户确认机器人和场地已准备好，进入 Phase 9：mount_v2 连续运动覆盖验收。本阶段显式使用新背景/新地面外参，先重新定位当前机器人跟踪种子，再录制边界/对角线路线。
- 动态验收前置：机器人在 QR13 附近、score 0.9991、Task/Standby、零速、无安全输入触发；雷达 12 帧探针约 9.97 Hz。`mount_v2_dynamic_start_qr13_30frames.npz` 为 30 帧、600,096 点、约 10.0033 Hz；新背景/外参下 29/30 TRACKING、0 COASTING/LOST，使用过滤中心 `[1.02894,1.61143]` 作为录制种子。
- 启动 900 帧 `mount_v2_dynamic_boundary_diagonal_900frames.rrd` 总记录。Leg 1 QR13→QR17 完整观察 `moving/rotate/finish`，终点误差约 2.73 cm、score 0.9942、无安全输入触发；原始段为 220 帧、4,400,064 点、3,324,453 有效点、约 10.0017 Hz。
- Leg 2 QR17→QR21 完成，终点误差约 2.85 cm、score 0.9941、无安全输入触发；原始段 260 帧、5,199,936 点、3,934,932 有效点、约 9.9998 Hz。第一份 900 帧 RRD 完成：899/900 TRACKING、0 COASTING/LOST、覆盖率 99.889%、平面跨度 2.814 m、最大跳变 10.4 cm、补偿误差 P95 9.74 cm。
- Leg 3 QR21→QR11 完成，终点误差约 0.75 cm、无安全输入触发；原始段 230 帧、4,599,936 点、3,481,655 有效点、约 10.0011 Hz。第二份 600 帧 RRD 为 599/600 TRACKING、0 COASTING/LOST、覆盖率 99.833%、平面跨度 2.763 m、最大跳变 9.73 cm、补偿误差 P95 5.09 cm。
- QR11 终点 `/location=(0.00046,-1.99253,-0.0449)`、零速、无安全触发，但 score 静止后仍为 0.7150；不绕过 0.8 运动门，Leg 4 等待用户在 QR11 上轻微重新对准。
- 两份 RRD 分别 425,498,541/281,651,605 字节，均 `1 file verified without error`；SHA-256 为 `E1163E...76E2` / `DE646D...F5AB`。合计 1,500 帧、1,498 TRACKING、0 COASTING/LOST，已完成路线动态覆盖率 99.867%。
- 对三段原始 NPZ 首次离线评估虽报告约 99.5% TRACKING，但轨迹跨度仅 1～3 cm，与实际运动和 RRD 2.8 m 跨度矛盾。核对发现粗静态种子可锁定起点附近的静态前景，QR17 粗种子在静态序列甚至 0/100 初始化。这些离线指标作废，保留原始数据；新增部分报告记录失败模式和待改进方法。
- 用户在 QR11 重新对准后 score 恢复 0.9991，Leg 4 QR11→QR18 完成，终点 `(-1.9933,-0.9734,0.0431)`、score 0.9930、零速、无安全触发。原始段 220 帧、4,399,968 点、3,321,864 有效点、约 10.0043 Hz；RRD 350 帧均通过完整性验证。
- Leg 4 RRD 表面为 349/350 TRACKING，但中心跨度仅 1.46 cm；逐帧全候选检查显示最大簇全程留在 QR11 起点约 `[-0.90,1.33]`，确认为静态前景身份锁定。不将该 349 帧并入有效动态覆盖率；动态报告最终结论为“传感器覆盖通过，Leg 1～3 跟踪通过，Leg 4 身份关联需改进”。
# 2026-08-30 Phase 18：多角度机器人聚类识别

- 用户批准完整采样以及“多角度软模板＋距离分桶＋候选拆分/合并＋保守身份门”设计。
- 写入规格 `docs/superpowers/specs/2026-08-30-mid360-multiview-robot-cluster-recognition-design.md`，完成占位符、合同、验收阈值和范围自审。
- 规格作为独立提交 `e63564d docs: design multiview robot cluster recognition` 进入main；既有围栏配置、审计和Phase14–17现场数据未被夹带。
- 用户书面批准规格并授权自行实施、测试；当前开始编写TDD实施计划，尚未控制机器人执行新的多角度采样。
# 2026-08-30 Public Deployment Step 1

- 规格和TDD计划提交于main `11dfb37`，隔离分支`codex/public-deployment-preflight`基线299项通过。
- RED后提取`probe_pointcloud()`，旧探针CLI保持兼容；定向4项通过，提交`14745cb`。
- RED后实现`mid360_deploy.py preflight`、ROS Master自动发现、验证、场地目录和原子JSON输出；定向11项通过，提交`718e398`。
- 真实命令对`/livox/lidar`读取30/30帧，频率10.0056 Hz，点数中位19968；site/report JSON可解析，244096字节快照可用`allow_pickle=False`加载。

# 2026-08-30 Public Deployment Step 2

- 写入空场背景规格和计划，提交`3d084e8`。
- RED后提取`capture_pointcloud_frames()`，保存receive monotonic时间并保持旧CLI兼容；5项通过，提交`3facb0a`。
- RED后实现`capture-background --site`、两批150帧、300帧合并、10 cm/50%背景、SHA-256报告、site工件索引和失败不覆盖；定向21项通过，提交`0cf1d2d`。
- 未在未确认空场的现场重新采集。使用既有300帧正式空场离线重建，3191个voxel keys、presence counts、threshold和全部参数与生产背景相等。

# 2026-08-30 Public Deployment Step 3

- 写入地面拟合规格和计划，提交`91bd15f`。
- RED后实现`mid360_ground_calibration.py`：确定性RANSAC、单侧支持选择、四轮协方差精化、右手变换和残差门；合成4项通过，提交`e8f6256`。
- RED后实现`calibrate-ground --site`、transform/report/PNG、runtime loader兼容、site索引和失败不覆盖；定向20项通过，提交`536f968`。
- 既有300帧真实数据验收：高度1.6529169 m、2025109个5 cm内点、P95 0.012952 m；相对正式transform高度差0.000188 m、法向差0.00399°、原点差0.000220 m。

# 2026-08-30 Public Deployment Step 4

- 写入训练场坐标标定规格和计划，提交`e3de358`。
- RED后实现`mid360_map_calibration.py`：2D Kabsch、残差门、持续前景目标提取和歧义拒绝；5项通过，提交`c86b71f`。
- RED后实现交互式`calibrate-map --reference ID X Y`、每点100帧、原始序列、samples/transform/report/preview、site索引和失败不覆盖；定向35项通过，提交`efe4f7f`。
- 七点旧机器人中心复核RMSE 0.0654 m、最大0.0872 m，复现旧transform但不通过新5/8 cm门；记录为标定目标语义限制，不放宽公开流程门槛。

# 2026-08-31 Public Deployment Step 5

- 用户批准机器人中心、边缘、角点覆盖验证，并提出统一可执行部署工具及逐步live/replay验收要求。
- 决定继续扩展`mid360_deploy.py`而不是创建第二套工具；Step 5从第一版同时支持现场采集和历史NPZ重放。
- 核对七点历史覆盖：全部100/100帧，最弱QR18中位73点/帧；沿用已经实证的多位置体素帧出现概率差，不采用已失败的逐帧背景相减。
- 覆盖核心RED为模块缺失的3项预期失败；首次GREEN中随机边缘体素使60个模拟点稳定保留59个，修正测试为55至60的行为范围，不改变20帧持续性算法。
- 覆盖核心3项GREEN，连同map/deploy既有15项通过；公共静态场景被消除，95/100帧、50点中位和0.20 m位置误差三门均有独立失败证据。
- 部署命令RED为`run_coverage_verification`缺失的3项预期失败。首轮GREEN中live/replay通过，失败路径测试因同一模块被两种名称加载而发生异常类身份不等；统一测试导入来源后继续，不改生产异常合同。
- `verify-coverage`三项GREEN：live保存100帧可重放序列，replay不调用ROS发现/采集，混合输入拒绝且失败不覆盖既有正式报告；命令帮助可正常解析。
- 历史验收输入已核对：正式根七个QR静止NPZ约24.6 MB/个均存在；worktree中的ground/map JSON分别来自mount-v2正式地面与工程七点地图拟合。
- 七点公开replay首次实际运行PASS，但自定义`--output-root outputs/deployment_replay`时终端仍打印默认`outputs/sites`。根因已定位为CLI展示层硬编码默认目录，实际写入路径和报告内容正确；先补命令输出回归测试再修正。
- 自定义输出根回归先失败并显示硬编码默认路径；统一使用解析后的`args.output_root/site`后GREEN，deploy/coverage定向17项通过。
- 修正后七点公开replay再次PASS：全部100/100帧，中位点数137/343/452.5/326/133/79/73；与旧报告的frames/median/min逐项一致，位置误差0.010至0.094 m，7份保存序列哈希全部匹配，报告6390字节、预览30991字节。
- 尝试清理172,259,209字节的重放副本时，两次PowerShell递归删除均在执行前被本地策略拒绝；未绕过策略，工件继续本地保留并通过`.gitignore`排除。
- Step 5最终验证：完整329项测试通过，`compileall`、`node --check`、命令帮助和`git diff --check`均退出0；README加入陌生用户可直接执行的live命令和replay说明。

# 2026-08-31 Public Deployment Step 4 Replay + Step 6

- 用户要求补齐Step 4实际/重放验证后继续下一步。
- 找到旧安装位QR21、QR13、REF-A三份100帧原始NPZ及配套background/ground transform；原报告三点RMSE 0.01765 m、最大0.01956 m，可作为严格replay候选，不使用已知超门的mount-v2七点几何中心冒充PASS。
- Step 4 replay合同2项RED后GREEN，CLI已支持完整`--sequence ID NPZ`映射且重放不连接ROS。
- 首次真实三点replay在QR13失败：单序列背景差分返回`persistent foreground is ambiguous`。对照旧工程方法确认应使用多位置体素出现次数差，下一轮先增加跨位置目标提取核心。
- 新增跨位置目标提取2项RED后GREEN，并让Step 4默认先采全参考点、统一提取；map/coverage定向12项通过。
- 同一组三点真实replay随后PASS：RMSE 0.026692 m、最大0.033711 m、det 1、预览42480字节；QR21/QR13/REF-A分别提取8231/16503/21662点，规范化序列哈希与原始文件一致。
- Step 6规格固定：live选择4个coverage点并逐窗口录入实测yaw；replay读取manifest且不连接ROS；复用GRID候选，完成32窗口后生成只读多视角/距离软模板。
- Step 6核心4项RED后GREEN；部署命令2项RED后首轮运行在目标yaw计算处发现缺少`math`导入，按堆栈做单点修正。
- Step 6命令层修正后GREEN：完整32窗口合成现场采集经真实background/ground/GRID候选生成模型，再从生成manifest完全离线重放；replay未调用ROS，模型保留6训练方向/2留出方向合同。
- 自审补充“采集不合格仍保留证据”RED：56/60稀疏窗口原实现会随stage清理丢失全部数据；修正后32份NPZ、manifest、INCOMPLETE报告和预览保留，但不写生产模型。
- Step 6最终软件验证：完整340项测试通过，Python compileall、网页JS、Step4/Step6帮助和git diff检查均退出0；实际32窗口因历史无逐帧多视角NPZ而未伪造，现场可直接运行README命令。
