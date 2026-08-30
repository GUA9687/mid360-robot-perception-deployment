# Mid-360 技术记忆

## 2026-08-30 Phase 17 二维码精标定初始发现

- 当前正式QR12为QR_STRONG、内部位置约`(-0.0087,-0.9828)`、score约0.99968；同一时刻Mid-360跟踪`training_xy≈(0.0157,-0.8616)`，相对二维码合同`(0,-1)`残差约13.9 cm。
- 当前`ground_to_training_map`七点Kabsch拟合历史RMSE约6.52 cm、最大8.84 cm，但其质量说明明确指出：目标位置使用非对称可见机器人点云几何中心，不同可见面会移动中心，需要专用标记或估计base-to-geometry offset。
- 生产候选中心由前景连通分量的逐轴中位数生成；它不是底盘旋转中心。只重新拟合一套全局二维刚体变换无法消除随机器人yaw变化的可见中心偏置。
- 单独修改二维码注册表坐标会把外部雷达引导坐标和机器人内部`/location`/`/agv/result`坐标混在一起，破坏QR确认、冲突检查和局部搜索，因此不应按每个QR硬改坐标。
- 推荐模型是在全局刚体变换之外联合估计机器人机体系`centroid→base`二维偏置；用QR13/QR21/QR17等非共线点和多个yaw采样，保留一个统一training_map合同。
- QR12正式只读60样本复测：雷达中位`(0.01094,-0.85851)`、X跨度约3.89 cm、Y跨度约1.13 cm；内部位置中位`(-0.00870,-0.98282)`、yaw中位`-95.50°`、score中位0.999689，60/60均QR12/QR_STRONG/bridge ONLINE。相对合同中心残差稳定为14.19 cm，证明不是单帧噪声。
- QR12原地旋转到约-10.30°后，内部中心仍约`(-0.00910,-0.98094)`且score0.99837，但雷达centroid变为`(0.00916,-0.81067)`；与-95.50°窗口相比Y改变约4.67 cm，证实可见中心具有朝向依赖。
- Phase17首条运动在bridge全程ONLINE且无generation/reconnect变化时出现CHASSIS_DISABLED，位置几乎未平移、yaw已从约-10°转到90°。故障边界位于EXTERNAL_TURN→EXTERNAL_APPROACH/速度刷新链，不是SSH断线或目标坐标误差。
- 复现测得manual topic最大间隔0.395 s，小于0.50 s TTL；第二轮没有watchdog失能，却在正常TARGET_QR_NOT_DETECTED停止后留下非零`t4b.state.cmd`。代码证据显示direct stop_reason路径未清`SshRobotBridgeClient._desired_velocity`，heartbeat会在stop帧后继续重发旧速度。真正修复点是clear cached velocity，不是继续放宽TTL。
- 加入远端watchdog计数后，QR21→QR18明确出现2次expiry，最大接收gap0.683 s且桥不重连，证明还存在独立的正常调度穿透0.50 s租约问题。租约改为1.00 s保留有界失效：最高线速0.08 m/s时最大8 cm，低于现有0.35 m机器人半径+0.15 m标定余量；heartbeat进程回收仍为5.0 s。
- 机器人进程证据显示独立prior的`python3 ros2 topic echo /location --csv`约占28% CPU；同时控制桥已经订阅/location并携带位置、yaw、score和本机接收年龄。复用控制遥测可删除重复DDS participant/SSH/Python负载，并用历史缓存保持“不得取未来样本”合同。
- 复用bridge prior后长路线的control gap最大0.382 s、expiry0、generation/reconnect不变，确认之前reconnect storm主要来自重复远端ROS/Python负载，而不是Mid-360运动本身。
- 校正后的外部中心已经能到QR合同2–3 cm，但QR floor reader的有效足迹和模型留出误差使“到3 cm立即失败”过早。实测继续前进约5 cm获得fresh QR和高score，支持增加有界QR_ACQUIRE，而不是扩大无限搜索或硬改二维码坐标。
- STOPPING完成语义应由底盘enabled、cmd和odom线角速度决定；Mid-360跟踪速度用于外部运动估计，会在静止点云上有厘米级抖动，不应阻止已经物理失能零速的底盘进入STOPPED_DISABLED。
- `/location.theta`在长时间原地旋转时可与底盘odom yaw相差约79°，不适合作为连续转向反馈；它仍适合任务开始的map方向锚。控制方向应使用`map_yaw_at_start + wrap(odom_yaw-current - odom_yaw_start)`，二维码/高质量定位可在下一任务重新锚定。
- adapter订阅的顶层`/cmd_vel`在发布停止后可能保留旧值；`/t4b/state.cmd.vx/w`才是底盘实际命令状态。停止确认和快照速度应优先使用bottom cmd字段。
- 已配置base校正时，prior yaw与LiDAR帧可能短暂错相而产生`training_xy=None/reference_mode=YAW_UNAVAILABLE`；active control必须把它作为可恢复的不确定帧：立即清零，持续0.5 s才停止，绝不能继续旧速度或对None做坐标运算。`/api/health.last_error`用于让后台线程异常不再静默。
- 参考点校正不应只依赖`latest_at(lidar_time)`返回的prior yaw；同一owned control bridge还保留fresh location yaw，可作为相位错开时的等价回退，避免正常ROS异步被误判为连续位置缺失。
- `CHASSIS_MOVING`不是定位质量失败，而是“静止评估尚不能开始”。将它作为FAILED_WINDOW会让刚检测二维码的机器人立刻启动不必要的纵向搜索；正确语义是清空质量窗口、保持PENDING和零速度，静止后重新累计。
- enable服务回执可能晚于1 s UI grace：状态先回STOPPED_DISABLED、随后物理enabled=true。状态机应在同一次明确请求后保留最长5 s的late-ack token并自动READY；没有token的意外外部使能不能被采纳。

## 2026-08-30 Phase 16 Go to与使能保持发现

- 原厂`auto_enable=true`只在底盘节点启动后有限重试使能，不会在每个任务结束时disable；正常ARRIVED应清零速度并保持enabled。
- 旧0.25 s控制刷新和0.25 s远端速度TTL没有调度余量；ROS 2实测约9.9 Hz但曾出现0.308 s间隔，足以触发远端watchdog disable。
- 高频成功ACK和LiDAR计算相位会放大本地stdout读取抖动。只移除heartbeat/manual velocity成功ACK即可保留错误可见性和低频命令确认。
- 本地遥测陈旧/远端进程回收阈值不是物理停车时间：真正速度失效保护仍在机器人端0.50 s TTL。正式WebSocket大点云序列化会让0.75 s进程阈值误退出，改为5.0 s只避免重启健康桥，不改变底盘失联0.50 s停车边界。
- 页面`can_goto`若只看READY状态，会在enable服务回执前短暂显示可用；必须同步检查最新telemetry的chassis_enabled、vcu_safe和qr_initialized。
- QR13外部地图目标与二维码实际中心约有15 cm差异，首次接近正确触发TARGET_QR_NOT_DETECTED并失能；校正到QR13后score恢复约0.997，完整QR13→QR12路线成功。
- 实机成功路线证明正常ARRIVED保持enabled=true、cmd/odom均为0；只有随后的人工Stop才执行disable。

## 2026-08-30 Phase 15 控制桥自动重连设计发现

- 正式8766的LiDAR帧线程和`/location` prior与control bridge是独立SSH链路；因此control bridge掉线不影响TRACKING，也不应通过重启整个8766来恢复。
- `SshRobotBridgeClient.start()`只spawn一次；`_read_loop()`在EOF后return，`_heartbeat_loop()`在BrokenPipe/OSError/RuntimeError后return，二者都不会触发新连接。
- 现有`healthy`属性可判断process+telemetry freshness，但没有生命周期操作；重连应由bridge内部supervisor拥有，不应在LiDAR帧线程同步stop/start。
- 当前机器人端`run_bridge()`仅当`adapter.active` 且heartbeat超时才break；重连之前必须使空闲bridge也因heartbeat超时退出，否则半开SSH可产生多个同名ROS 2 node。
- 断线最重要的不是尽快重连，而是在任何进程清理前原子丢弃`_desired_velocity`；否则新heartbeat线程可在新连接上重放旧速度。
- 初次连接不主动disable；只有已曾ONLINE后的reconnect generation强制收敛到disabled+cmd/odom zero+VCU safe，并且永不自动enable。
- Supervisor ONLINE门不能只用于页面按钮；active-control的telemetry freshness、`request_goto()`和`request_enable()`必须复用同一门。否则快速reconnect可在三帧安全确认前把新遥测当成可控遥测。
- 成功连接后必须reset backoff；否则一次历史失败会使下一次无关掉线从1/2/5 s开始，与每次新故障0.5 s首试合同不符。
- 真实Windows `Stop-Process` 终止属于8876的ssh.exe后，supervisor首先观测到`PROTOCOL_EOF`，约0.2 s内进入BACKOFF，约0.5 s后spawn新generation；ROS 2连接/discovery约3.5–4.0 s，然后三帧安全遥测收敛ONLINE。
- 三次实机中断均未影响LiDAR、prior、TRACKING、围栏或WebSocket；证明重连循环没有运行在LiDAR帧线程中。
- 空闲远端bridge在候选服务关闭后自动退出，进程数由1收敛为0，无需`pkill`；这是空闲heartbeat修正的真实验收。
- READY/ARRIVED本身没有活动导航，手动停止不应被`stop_navigation` ROS service串行阻塔；直接底层disable可将正式停止确认从>3 s降到1.107 s。活动导航/外部引导的取消路径未放宽。
- 当一个组件已拥有自己的本机时钟存活性判断（`SshRobotBridgeClient.healthy`）时，不应再用另一个10 Hz LiDAR帧时间与桥遥测时间做严格相位比较。两个正常异步源可导致连接按钤约50%时间假OFFLINE。

## 2026-08-30 Phase 14 初始问题（待现场验证）

- 用户报告：远离雷达时，机器人目标丢失附近若有人移动，现有跟踪可能把人继续显示为机器人；问题通常伴随原机器人目标LOST。
- 用户报告：引导到二维码附近后 `/location.score` 常只有0.60–0.70，希望能读取 `x/y/yaw/score` 并在二维码附近做局部搜索，以score>0.90为合格。
- 当前已知架构边界：固定背景差分和几何候选不提供人/机器人语义类别；Stone Soup Kalman/Mahalanobis解决时序估计与统计门控，但不能凭空区分外形相容的人体簇。需要现场确认误关联发生在连续关联、COASTING恢复还是LOST重新播种阶段。
- 机器人已被用户放到二维码正上方并刚重启；本轮先只读连接，不启用、不发布速度。

### 重启后只读现场证据

- 机器人身份仍为既有 `cstipc`/machine-id；core、middleware和slam_ros2服务均active，底盘 `enabled=false`，cmd/odom `vx=0,w=0`。
- `/agv/result` 连续fresh识别 `00000021`，二维码位姿约 `x=-0.0023 m,y=1.0151 m,yaw=-2.267 rad(-129.9°)`；`/location` 稳定约95 Hz，当前 `score≈0.99937`。因此score字段可直接读取，机器人在二维码正上方时>0.90已成立。
- 第一次紧接重连的 `/location` 探针因ROS 2 discovery尚未完成显示“无发布者”；随后topic info确认EKF publisher存在并成功连续读取，不能把第一次结果解释为定位节点故障。
- EKF参数：`init_without_qr=false`、`laser_min_score=0.9`、QR/laser chi2门均16.27；`/location.score`是EKF定位置信度，而fresh二维码身份仍应以 `/agv/result.is_detected/code_id` 为准。
- 本机正式8766未随电脑/会话重启自动恢复；从main只读live命令重新启动后，LiDAR ONLINE、prior FRESH(score约0.99947)、TRACKING、QR21、safety INSIDE/alarm=false，底盘状态STOPPED_DISABLED。服务恢复没有发送运动命令。
- 额外4秒 `/location --csv` 得到28个完整样本：score最小/中位/最大约0.99962778/0.99962785/0.99962791，28/28均≥0.90；X/Y几乎不变，yaw约-2.2691至-2.2672 rad。当前二维码正上方可作为局部搜索的高质量参考点。
- 现有 `RobotControlSnapshot`/网页未暴露机器人内部 `/location` 的x/y/yaw/score；Phase 14设计需增加只读显示和score稳定窗口，不能只在SSH诊断中可见。

### 人体误关联的代码根因

- 前景候选只做二维网格连通域和宽泛几何过滤：Z裁剪0.10–1.70 m、点数12–5000、水平尺寸0.05–1.20 m、高度0.20–1.80 m；正常人体簇完全可以通过，没有人/机器人语义分类。
- Stone Soup使用二维恒速Kalman和XY Mahalanobis门9.21；候选Z、extent和点数不进入关联代价。连续关联只回答“哪一簇最符合XY预测”，不能回答“是不是机器人”。
- `max_missed_frames=5`，约10 Hz下丢失约0.5秒进入LOST；LOST后重新初始化只要求候选距初始种子不超过0.80 m，连续2帧，按距离优先、点数次优。人在旧种子附近时可以取得机器人ID。
- identity reassociation仅在 `/location` prior score≥0.80且age≤0.5秒时有效，并直接选离prior最近候选、连续3帧确认；score降到0.60–0.70时prior整体失效，恰好失去最重要的身份约束。
- 初步改进方向应是“LOST后禁止无prior自动重建 + 机器人外形模板/高度拒绝 + fresh QR/高score prior硬绑定”，而不是只缩小Mahalanobis门或训练通用点云网络。

### 当前QR21机器人模板

- 以fresh QR21 `/location` 为标签对50帧live foreground做候选统计，50/50帧均找到prior 0.30 m内机器人候选；每帧候选总数中位20、P95约24.55、最大29。
- 当前机器人距雷达约2.63 m；候选prior距离P05/中位/P95约0.060/0.080/0.098 m，footprint中位约0.311×0.330 m，高度中位1.194 m（P05–P95约1.109–1.244 m），点数中位100（P05–P95约77–122）。
- 当前场景其他候选共939行，但离QR prior最近仍为2.15 m；高score prior存在时不会混淆。需要用七点历史静止数据建立距离相关模板，并补采明确标注的人员负样本。
- 仓库当前没有human/person/pedestrian标注工件，不能凭机器人正样本宣称人体拒绝阈值已经验证。
- 七点机器人正样本实际位于被Git忽略的 `outputs/pointcloud/mount_v2_qr{21,13,12,11,14,17,18}_static_100frames.npz`；`rg --files`默认不显示ignored大工件，已改用限定目录的只读文件枚举定位，未重复错误搜索方式。

### 七点距离相关模板结果

- 用当前生产背景/候选器重算七个二维码各100帧，以二维码坐标0.35 m内最近候选标注机器人。QR21/13/12/18为100/100，QR11为63/100，QR14为18/100，QR17为0/100；当前单帧背景差分在遮挡/粘连点位无法稳定产生完整机器人簇。
- 成功标注的481帧跨雷达距离约1.44–3.48 m；机器人extent X总体0.279–0.957 m、Y总体0.099–0.724 m、高度0.570–1.311 m、点数33–396。范围宽到足以与人员局部点云重叠，固定硬尺寸阈值不可作为唯一身份判据。
- QR18约3.46 m时仍100/100有候选，点数中位76、最低33；“远距离无点”不是必然，主要问题是候选碎裂、背景粘连和身份重建策略。
- 结论：LOST后没有fresh QR或可信prior时必须保持LOST/IDENTITY_UNCERTAIN，不允许仅凭0.80 m种子门自动接管候选；连续TRACKING阶段可将extent/Z/点数的变化作为软关联成本，但阈值必须用动态正样本和人员负样本联合标定。
- 用户已明确接受保守身份原则：没有fresh QR或score≥0.80可信prior时宁可报告LOST/IDENTITY_UNCERTAIN并阻止相关控制，也不自动把普通前景候选认作机器人。
- Phase14实现回归：四段lidar-only动态NPZ共930帧在anchor NONE下全部保持UNINITIALIZED、0帧TRACKING，Leg4静态假锁未复活；报告为 `phase14_identity_unanchored_regression.json`。
- 七点QR_STRONG回归：QR21/13/12/18均99% TRACKING，QR11为62% TRACKING+37% COASTING，QR14为5%，QR17保持100% UNINITIALIZED；没有跳到其他候选。候选碎裂点宁可不认，符合保守身份原则。
- 用户调整实施顺序：人员负样本采集放在最后；二维码局部搜索不做任何旋转，只直接执行受限前后位移测试。当前阶段不得隐式加入二维横向或yaw搜索。
- 用户随后补充：如果数据证明偏移主要在横向，可以加入旋转和平移。修订边界为“纵向优先；横向残差有稳定证据才启用转向搬移；不把旋转本身当作score搜索点”。
- 用户进一步明确机器人没有横向运动能力。横向搬移不是 `linear.y/vy`，只能由“原地转向→linear.x前进/后退→原地转回”组合实现；协议和测试必须拒绝任何非零横向速度概念。

### Phase 14最终现场结论

- 高score QR21不需要强制搜索：固定入口0.50 s窗口用6个现场样本在0.657 s合格，从`QR_SCORE_VERIFY`进入`ARRIVED`，物理cmd/odom全为0。
- 差速纵向相对entry的±3/±6/±9 cm实机均通过，目标和回原点误差都不超过1 cm；运动测量必须使用Mid-360外部`training_xy`，不得用正在受QR重定位影响的融合`/location`作短距离真值。
- 横向残差仅11.47 mm，低于30 mm门限，因此正确行为是不旋转；强行做横向搬移会违反证据合同。
- SSH短时中断时，远端bridge心跳失效保护确实在0.75 s级别零速失能；本地状态机现在也会把旧遥测显示为OFFLINE并锁存`BRIDGE_TIMEOUT/STOP_FAILED`，不再把旧score当成实时值。
- 人员负样本没有采集，所以当前可以证明“无/弱锚时不接管任何候选”，但不宣称已完成人/机器人语义分类器的真实负样本验收。

## 2026-08-29 底盘停止与二维码归位引导设计输入

- 当前在线机器人是 `diff2` 两轮差速底盘，PID 940 运行 `/opt/t4b_ros2/nodes/diff_chassis_node.py`；全局 ROS 2 `/disable` 先把左右轮目标速度归零，再通过 CANopen `0x6040=0x06` 失能。
- `/stop_motor` 属于升降 Modbus 节点，不是行走轮停止；不得按名字误用。
- 正常 `/disable` 不重启底盘、ROS 2 或机器人。启动期 `auto_enable=true` 的定时器成功后停止，不会因为后续正常失能再次触发；设计保留现状。
- 当前全局定位是 `/agv/result` 地面二维码绝对校正，加 `/odom` 和 IMU 的 EKF 航位推算；`/livox_location` 已预留但没有发布者。
- 当前 `/location` 在没有新二维码时仍约 95 Hz 输出，现场样本约 `(-0.0046,0.5776,0.129)`、score 0.6117；score 来自 EKF 协方差，不代表 fresh QR。
- `move_base` 的 location callback 只读取 `x/y/theta`，不读取 score；它只在 `/location` 停止超过 0.5 秒后零速、60 秒后失败，因此低 score 仍可能继续导航。
- 机载 Vanjee 节点和 publisher endpoint 存在，但 6 秒内 `/livox/lidar` 无样本，`/livox/lidar/trans`、`/grid_map`、`/scan_obstacle` 同样无样本；生产 launch 未启动点云全局定位器，当前不能按有效激光 SLAM 返航设计。
- EKF `init_without_qr=false`，`LaserCallback` 在 EKF 未初始化时直接忽略 `/livox_location`；第一版明确不支持二维码外重启冷启动。
- 已初始化后，小位置漂移使用最多 5 Hz `/livox_location` 修正；大偏差在外部跟踪稳定且机器人静止时允许一次 `region_reloc`，使用 Mid-360 `x/y` 和内部连续 `theta`。
- 二维码自动接管以 fresh、连续、已知且与 Mid-360 一致的 `/agv/result` 为证据；任意已知二维码均可接管，不要求等到目标二维码。
- `/pose_nav` 将 `(0,0,0)` 判为空目标，QR13 正好是全零；全部 7 个二维码统一使用已经现场验证过的 `/slam/move_base/move_control`。
- 网页目标只提交二维码 ID；地图点击与右侧下拉联动，选择不运动，Go to 才启动。手动停止和围栏 ALARM 都走导航终止后 `/disable`，报警恢复不会自动 enable。

### Phase 13 实现与现场结论

- 功能分支 `codex/robot-control-guidance` 已完成二维码注册表、恢复状态机、有界JSONL、机器人ROS桥、严格SSH、ALARM停止、API和Canvas控制区；测试从146增长到192。
- 静止现场验证通过：`finish/enabled/0速` → 导航停止＋`/disable` → `cancel/disabled/0速` → 显式 `/enable` → `enabled/0速`，VCU始终安全。
- 真实浏览器验证7个二维码、下拉选择和地图标记；选择QR18只更新目标和提示，未发送Go to；390×844无横向溢出，控制台无error/warn。
- prior原有 `stdbuf -oL ros2` 对Python ROS CLI无效；`python3 -u /opt/ros/humble/bin/ros2` 才能在长连接中实时出行。修复后现场5秒接收5条，live为FRESH/TRACKING。
- Windows不得比较机器人远端 monotonic；桥遥测改用本机接收 monotonic，避免把在线机器人误判为断连。
- 现场 Go to QR21 首次在起点QR13过早交接且70秒不运动，超时统一stop/disable；状态机新增起点位移门和5秒fresh活动状态门。
- 直接 MoveCtrl 不会驱动当前 robot_base 原生导航仲裁；`/pose_nav` CLI 12秒未返回，桥内 rclpy调用也未出现fresh活动状态。两次均未完成路线并最终底盘失能。
- 机载 Vanjee `/livox/lidar`、`/grid_map`、`/planner_state`、`/obstacle_dist` 当前均无样本，原生导航依赖也不完整。
- 要完成自动归位，下一步必须选择：修复机器人原生导航状态机/机载感知，或新增外部 Mid-360 低速速度闭环。后者超出已批准“复用原生导航”的设计范围。

### 方案2外部速度闭环现场结论

- 新增分段控制器、0.05 m/s QR爬行、0.25秒短时命令、桥端双限幅和Windows专用10 Hz刷新线程。
- 静止零速度、约8.8°原地旋转、4.93 cm短直行和4.2 mm返回起点均通过；底盘每级最终失能。
- QR13→QR21外部控制可完成180°转向并沿目标方向行驶；全程Mid-360 `TRACKING/INSIDE`，接近阶段≤0.08 m/s、爬行阶段≤0.05 m/s。
- 机器人到达并越过QR21地图坐标附近时，桥始终没有收到fresh `00000021`，因此不能满足“目标二维码已识别”的ARRIVED合同。
- 0.20秒速度有效期会被调度抖动误触发；改为批准上限0.25秒并由专用10 Hz线程刷新后，桥不再中途误失能。
- 缺QR搜索分支曾在越过目标后继续前进，预测围栏退出及时停止/失能；新增航向误差>25°时零线速原地转向的回归测试。
- 最终机器人约 `(0.046,1.061)`、NEAR_BOUNDARY、底盘失能、速度0、无桥进程；不再自动移动。
- 用户人工重新对准QR21后，fresh `/agv/result` 为 `(0.0020,1.0074,1.4974)`，`/location.score=0.99976`；二维码地图 `yaw=0` 是地图元数据，不是机器人固定终点朝向，下一条指令应从当前真实yaw重新计算方向。
- 当前朝向下Mid-360点云几何中心末20帧中位约 `(-0.0559,1.1139)`，距QR21地图点约0.127 m，静止点云速度中位仍约0.022 m/s；二者受可见面和滤波抖动影响，不适合作为二维码接管后的厘米级到达/静止判据。
- 到达合同改为：fresh目标QR报告位置误差≤0.12 m、QR/LiDAR差异≤0.30 m、底盘cmd/odom线速度≤0.01 m/s且角速度≤0.01 rad/s保持0.5秒；到达阶段始终输出零线速和零角速，不强制二维码地图yaw。
- 无运动现场验收30帧中29帧TRACKING，末10帧均FRESH/TRACKING；QR误差0.00767 m、QR/LiDAR差异0.11889 m，纯控制器由零速度 `FINAL_ALIGN` 在0.51秒后进入零速度 `ARRIVED`，发布命令数0，底盘始终失能。
- 正式8766旧进程的prior在机器人IP改为172.20.0.47后未传递 `HostKeyAlias=192.168.2.123`，导致strict known_hosts连接失败并最终STALE/LOST。分支已按TDD贯通 web CLI→monitoring factory→prior source；真实strict SSH约4.5秒启动后收到47条prior，临时live连续5帧FRESH/TRACKING、age约0.003–0.066秒。正式8766需合并重启后生效。
- 首次fast-forward后在main实测发现6项测试读取了用户网页保存的运行态围栏，并硬编码期待默认版本；三份用户围栏工件哈希均未改变。新增独立 `work/testdata/mount_v2_default_geofence.json`，四组测试改用确定性夹具，运行态配置与测试基线不再耦合。
- 合并后正式live恢复FRESH/TRACKING，但服务重启时协调器初始READY未同步真实 `chassis_enabled=false`，导致Go to表面可点而解除停止不可用。新增空闲失能回归：READY/ARRIVED观察到底盘disabled后只更新为STOPPED_DISABLED，不自动发命令；UI由合同自动禁用Go to并开放显式解除停止。
- 正式live在QR21有效围栏边缘约±1 mm抖动并触发锁存报警 `alarm-000010`；控制观察原先只有瞬时safety state，报警active但瞬时回到OUTSIDE_PENDING/NEAR时可能过早开放enable。现将 `alarm_active` 纳入观察、snapshot、Go to和enable三层门，报警恢复前按钮和直接API均拒绝，围栏配置保持用户原值。

## 2026-08-29 固定背景真实场景底图

- 使用 mount-v2 10 cm/50% 稳定背景、地面变换和 training_map 变换构建固定二维场景；不在线学习背景。
- 高度过滤为 `0.15 ≤ Z < 2.20 m`，0.10 m 占据格，同格保留最高类别。真实结果为 405 格：LOW 58、MEDIUM 212、HIGH 135。
- 场景底图版本为 `1AB753DF...32C091`，输入工件或高度/分辨率参数变化时版本改变；当前构建约 17.28 ms。
- 雷达位置直接使用地图变换平移 `(1.4579075,-1.0781026) m`；网页显示雷达图标、标签和 X/Y 读数，没有 JavaScript 硬编码坐标。
- 静态 cells 只由 `GET /api/site-map` 返回；10 Hz WebSocket 只携带 `site_map_version`，实测 API/snapshot 版本一致，tracking 无 `display_name`。
- Canvas 先画 LOW/MEDIUM/HIGH 固定结构，再画实时点、前景、围栏、轨迹、雷达和机器人；远处静态格不会扩大默认视野。
- 右侧标题由“实时读数”改为“机器人”，机器人圆点旁固定显示“机器人”；这是 UI 文案，不修改 tracking 合同。
- Demo 浏览器雷达坐标为模拟 `(1.5,-1.0)`；live 浏览器真实雷达坐标为 `(1.458,-1.078)`，固定结构轮廓清晰，控制台无 error/warn。
- Live 验收时机器人已在 QR13 附近但 `/location` score 为 0.7013，低于 0.80 初始化门，因此页面正确显示 UNINITIALIZED/TRACK_UNCERTAIN；未降低门、未发送运动。
- 合并并重启正式 8766 live 服务后 score 恢复到 0.9991，tracker 自动初始化；最终页面为 ONLINE/FRESH/TRACKING/NEAR_BOUNDARY，机器人 training_map 位置约 `(-0.0281,0.0846)`，场景底图 405 格。

## 2026-08-29 局域网监控网页 MVP

- 网页技术栈为 FastAPI 0.141.1、Uvicorn 0.52.4、HTTPX 0.28.1、websockets 17.1 和原生 Canvas；无 Node 构建链。
- 默认监听 `0.0.0.0:8766`，实测本机 `127.0.0.1` 和局域网 `192.168.2.125` 均可访问；不做登录鉴权，但没有 `/api/robot/*` 控制路由。
- DemoMonitoringEngine 和 LiveMonitoringEngine 输出同一 `mid360-monitor-snapshot-v1`；SnapshotStore 深拷贝且 WebSocket 只发当前/最新序列，不保留无限客户端队列。
- 浏览器俯视图采用等比例米制 Canvas，显示抽样场地点、前景、轨迹、原始/有效围栏、机器人包络和到最近边界的连线；payload 上限为 2000/1000/500。
- 围栏网页编辑采用草稿预览和正式保存。后端 Shapely 再验证、备份、同目录临时文件 `os.replace`、reload、回滚和来源 IP 审计；临时副本保存通过，自交草稿返回 400，正式配置哈希未变化。
- 首版报警只有一次页面通知，不播放声音、没有确认/消音/OS 通知。Alarm ID 从已有 JSONL 最大值继续编号，防止服务重启后浏览器误判为已看过的旧 ID。
- 真实浏览器发现 Uvicorn 缺 WebSocket runtime；TestClient 没暴露该层。锁定 websockets 17.1 并新增启动前检查后，真实浏览器连接成功。
- 真实浏览器还发现 CSS 缓存导致旧资源和等待提示残留；页面/静态资源现在使用 `Cache-Control: no-store`。
- Demo 本机/LAN 健康均为 ok，两个 WebSocket 客户端序列完全一致；390×844 手机宽度正确单列，报警通知固定在首屏。
- Live 页面在机器人静止 QR21 时为 lidar ONLINE、prior FRESH、TRACKING、NEAR_BOUNDARY，余量约 6.4 cm；本机/LAN HTTP 和双 WebSocket 序列一致，浏览器控制台无 error/warn，未移动机器人。

## 2026-08-29 跟踪优化与虚拟围栏 MVP 设计输入

- 用户确认最低目标是：机器人走出安全区域时报警；安全范围初值由项目自行决定，后续网页允许框选和修改。
- 后续阶段再接机器人急停和 goto；当前第一增量必须先把感知、边界状态和报警事件做成可离线验证的只读闭环。
- 当前跟踪候选、关联和 α-β 状态估计均为项目内纯 NumPy 实现；通用跟踪核心适合逐步升级，但固定雷达背景、坐标变换和场景规则仍需保留。
- `mount_v2_ground_to_training_map_transform.json` 是研发级首版标定：XY RMSE 约 6.52 cm、最大约 8.84 cm，文件要求边界余量至少 15 cm。
- Leg 4 QR11→QR18 已证明真实故障模式：机器人移动约 2.24 m，而错误轨迹仅移动约 1.46 cm；新暴露的静态前景通过几何过滤并保持在预测位置附近。
- 第一版安全判定应使用 `training_map` 坐标、可编辑多边形、机器人平面安全包络和状态迟滞；不能只判断机器人中心点，也不能把单帧前景候选直接当机器人。
- 机器人 `/location` 适合作为可选弱先验和冲突诊断，不能成为越界结论的唯一数据源，否则在机器人自身定位异常时会失去外部监督价值。
- 当前系统 Python 和项目 Rerun venv 均为 3.13.5，项目 venv 为 NumPy 2.5.2、Rerun SDK 0.36.3；尚未安装 SciPy、Stone Soup 或 Open3D。
- Stone Soup 1.9.1 在当前 Python 3.13 venv 的 `pip install --dry-run` 能解析出 Windows cp313 依赖，可作为成熟 Kalman、Mahalanobis 门控和关联框架。
- Open3D 最新官方文档已列 Python 3.13，但当前项目 venv 的 PyPI 实测对 `open3d` 和 `open3d-cpu` 均返回 `No matching distribution found`。DBSCAN A/B 必须做成可插拔、非阻塞路径，并在可安装官方 wheel 的独立兼容环境中执行；不能为了 A/B 破坏现有 Rerun 环境。

## 2026-08-29 跟踪 v2 与虚拟围栏验收结论

- 主跟踪器升级为 Stone Soup 1.9.1 Kalman + Mahalanobis，旧 α-β 继续作为显式 baseline；Open3D DBSCAN 是可插拔 A/B provider，缺依赖时明确返回 `DEPENDENCY_UNAVAILABLE`。
- 四段历史 per-leg NPZ 没有同步 `/location`，即使表面约 99.5% TRACKING，轨迹跨度仍仅 1.3～2.6 cm。新回归器全部判为 `STATIC_IDENTITY_LOCK`，不再接受假高指标。
- 新增严格 SSH `/location --csv` prior 流：只使用专用 key、严格 known_hosts、禁用密码/交互；以本机接收单调时间打戳，并为每个雷达帧选择不晚于该帧的最近 prior。score < 0.80 或年龄 > 0.5 s 自动忽略。
- QR18→QR21 同步现场记录为 500 帧、约 10.00045 Hz、499 TRACKING、0 COASTING/LOST、跨度 2.76135 m、最大跳变 9.71 cm；prior 使用 330 帧，验收通过。
- 默认围栏使用 training_map 顶点 `(-2.65,-2.65) (0.65,-2.65) (0.65,1.65) (-2.65,1.65)`，机器人包络 0.35 m、标定余量 0.15 m、预警 0.20 m、报警迟滞 0.30 s、恢复迟滞 1.00 s。
- 报警现场验证不让机器人驶出物理围栏：机器人静止 QR21，临时 validation-only 多边形将其排除，产生唯一 `alarm-000001` triggered 事件；随后恢复生产配置，QR21 状态 `NEAR_BOUNDARY`、余量约 7.11 cm、alarm=false。
- 最终机器人位于 QR21，`/location=(-0.011206,0.993799,0.04527)`、score 0.999223、cmd_vel 全零、急停/碰撞条全 false、move_state=finish；无 Viewer、SSH prior 或运动 helper 遗留进程。
- 报警核心现有确认/消音 API 和 JSON 状态合同，但本轮未实现完整操作网页；下一步应基于该合同实现俯视地图、围栏编辑和报警操作，再独立接入急停/goto。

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

## 2026-08-28 QR21 底层导航与雷达参考点

- 通过 `root@172.20.0.47` 确认为同一台 `cstipc`，SSH 转发入口在远端看到来源 `10.101.15.2`，因此原免密 key 的 `from="192.168.2.125"` 限制不匹配。
- 该入口当时没有 `/root/.ssh/authorized_keys`；首次尝试在备份步骤即失败，没有产生部分覆盖。后续使用已核对指纹的同一把专用公钥重建，限制来源为 `192.168.2.125,10.101.15.2` 并启用 `restrict`；严格主机指纹、`BatchMode`、禁用密码/键盘交互的独立登录已通过。
- 底层 Stop 链路 `/slam/move_base/move_control` 返回 `result=0`。使用单目标位姿 `(0,1,0)` 到达 QR21，初始位置约 `(0,-0.982,-1.508)`，约 18.7 s 后 `move_state=finish`，到达位置约 `(0.0059,0.9924,0.0436)`，平面误差约 9.6 mm。
- 直接 `ros2 param set` 虽返回成功并可读回新值，但首次运动仍观测到约 `0.57 m/s` 和 `0.8 rad/s`，证明当前 `move_base` 只在启动时缓存限速。已备份 YAML，把限速改为 `0.15/0.20/0.30/0.30`，并单独重启 `trobot-slam-ros2.service`；重启后参数和定位均恢复，但新限速尚未用第二段运动验证。
- QR21 静止采集 100 帧、2,000,064 点、约 10.0012 Hz。跟踪机器人几何中心的中位数为 `[-2.83048,-1.40183,0.77415] m` (`mid360_ground`)，91/100 帧 TRACKING、8 帧 COASTING、无 LOST。这是首个可用的二维对应点，单点不足以求取刚体变换。

## 2026-08-28 多参考点采集与坐标变换

- QR13 到达位置约 `(0.0039,0.0165,-0.0437)`，静止序列 100 帧、2,000,064 点；机器人 `mid360_ground` 中心 `[-1.88617,-1.49906,0.95695] m`，99/100 TRACKING、无 COASTING/LOST。
- QR17 和 QR14 均成功导航并采集 100 帧，但在刚体预测位置的机器人高度范围内没有原始回波；两次中最持续的变化簇在雷达坐标中保持不动，不符合机器人移动。判定为围栏/场景遮挡盲区，不强行用于标定。
- 临时非二维码参考 REF-A 目标 `(-0.5,0,0)`，实际 `/location=(-0.50213,-0.01143,0.04195)`、score 约 0.736；雷达中心 `[-1.91094,-2.03941,1.06660] m`，99/100 TRACKING、无 COASTING/LOST。
- QR21、QR13、REF-A 加权二维刚体拟合得 `training = R * mid360 + t`：yaw `-83.2833°`，`t=[1.72818,-1.66872] m`，RMSE 约 1.77 cm，最大残差约 1.96 cm。相似变换诊断尺度 1.00816，与刚体模型一致到约 0.82%。
- 重启后的 QR13/QR17 运动仍观测到高于 YAML 参数的 `/cmd_vel`（最高样本约 `0.75 m/s`, `0.8 rad/s`），证明 `linear_vel/angular_vel` 不是最终限速源，需单独追踪 `param_server/nav_param_set` 或控制器内部倍率。

## 2026-08-29 mount_v2 覆盖验收

- 机器人 `172.20.0.47` 专用 key 登录成功，`trobot-slam-ros2.service=active`；雷达 ROS Master `192.168.61.20:11311` 和 `/livox/lidar` 正常，12 帧探针约 10.0105 Hz、单帧约 20,064 点。
- 新安装位首段静止基线 `mount_v2_start_static_100frames.npz` 为 100 帧、1,999,968 点、约 10.0016 Hz、有效点 1,544,375；显著低于旧安装位约 180 万有效点，证明 FOV/姿态已实质改变。
- 首次连接时机器人定位稳定但 score 仅 0.6507，因此没有绕过 0.8 运动门槛。用户手动移到正确位置后，`/location=(0.0110,1.0162,-1.5935)`、score 0.9987，Task/Standby、安全输入和零速均通过；当前位置在 QR21 附近但朝向为约 -91.3°。
- 首次 QR21 调整朝向时，MoveCtrl 实际完成了转向，但监控器在等待服务响应期间收到旧 `finish`，未比较 `move_state_seen` 与目标接受时刻，也未检查目标位姿，因此过早报告成功。新增纯函数判定，必须是目标接受后的成功状态且 XY/朝向均进入容差；TDD 3/3、全套 87/87 通过。
- 修复后完整观测 QR21→QR13→QR14→QR17 的 `moving/rotate/finish`，四点最终 score 均约 0.996 或更高，安全输入未触发。已分别保存 `mount_v2_qr21/13/14/17_static_100frames.npz`。
- 直接使用 70% 稳定背景逐帧差分会被非重复扫描的静态稀疏性淹没，四组均产生跨场景大型伪前景，不用于覆盖判定。后续改用四段序列的体素帧出现概率差，直接消除四个点位共有静态环境。
- 10 cm 体素帧出现概率差在 QR21/QR13/QR14/QR17 分别得到 123/138/104/94 个机器人专属体素，四点均 100/100 帧有回波；每帧中位点数分别为 146/343/133/80，QR17 最少帧仍有 62 点。
- 新安装位的地面运动同时进入雷达原生 XYZ，仅拟合原生 XY 会错误判为不刚性。使用四个大簇的完整 XYZ 到 `training_map` 的 3D 刚体拟合后，地图 XY RMSE 约 1.85 cm、最大约 2.53 cm，确认四簇随机器人刚性移动。
- 补测 QR18、QR11、QR12 后，7 个二维码点位均 100/100 帧有机器人专属回波。QR21/13/12/11/14/17/18 的中位点数分别为 137/343/452.5/326/133/79/73；最弱 QR18 最少 33 点，最弱角落仍无断帧。
- 七簇内原始点中位中心做完整 XYZ 刚体核对后，训练地图 XY RMSE 约 4.17 cm、最大约 5.44 cm；该粗变换只用于身份/覆盖核验，不替代 mount_v2 空场后的正式地面和地图标定。
- 覆盖结论为“7 个固定二维码点静止覆盖通过”，不等于已直接证明任意连续轨迹。如需更强验收，可在新标定后录制一段覆盖边界和对角线的连续运动序列。
- 用户确认空场后采集 30 帧预检。QR12 有机器人时，153 个机器人专属体素内中位 452.5 点/帧、最少 425；空场同体素中位 30、最多 35，中位降低 93.37% 且两分布完全不重叠。残留少量点是原机器人包络中的地面/固定背景，空场物理门通过。
- 正式空场按连续两段各 150 帧采集：part1/part2 均为 3,000,000 点，有效点 2,269,200/2,269,338，频率约 10.0009/10.0032 Hz；两段均在 234 MB 三缓冲估算内安全完成。
- 两段无损合并后为 300 帧、6,000,000 点、有效点 4,538,538；段内频率均约 10.0002 Hz，段间间隔 11.1002 s，所有消息时间戳严格递增。生成 5 cm/70% 背景 1,586 体素和 10 cm/50% 背景 3,191 体素，后者作为研发基线。
- 使用 300 帧原始空场地面点精配准：雷达离地 1.65310 m，法向 `[-0.12535,-0.03532,-0.99148]`，5 cm 内点 2,024,842，中位/P95/P99 绝对残差 4.15 mm/1.30 cm/2.96 cm，平面投影跨度约 9.15×5.66 m。
- 七个机器人几何中心沿精配地面法向投影后拟合 `mid360_ground_v2 → training_map`：旋转约 83.06°，XY RMSE 6.52 cm、最大 8.84 cm。地面外参质量高，地图误差主要来自不同视角下机器人几何中心漂移；研发越界应保留至少 0.15 m 余量，更紧精度需激光反光标记或 base-to-geometry 偏移模型。
- 正式 300 帧空场再次对 QR12 机器人专属体素验证：空场中位/P90/最大为 29/34/45 点，有机器人最少为 425 点；300/300 帧都低于机器人最小值，中位降低 93.59%。预览中地面 Z=0 连续，围栏/墙/固定设备高度结构清晰。
- Phase 9 开始时机器人在 QR13 附近 `(-0.0066,0.0162,0.0278)`，score 0.9991，Task/Standby、安全输入和零速均通过；雷达约 9.97 Hz。使用 mount_v2 新背景/外参采 30 帧得 29/30 TRACKING、0 COASTING/LOST，平面中心跨度约 1.20 cm，最大跳变约 1.05 cm，动态种子采用当前过滤中心 `[1.02894,1.61143] m`。
- 第一份 900 帧 mount_v2 动态 RRD 覆盖 QR13→QR17→QR21：899/900 TRACKING、0 COASTING/LOST，覆盖率 99.889%，平面轨迹跨度 2.814 m，最大平面跳变 10.4 cm，补偿中心误差 P95 9.74 cm。
- 第二份 600 帧 RRD 覆盖 QR21→QR11：599/600 TRACKING、0 COASTING/LOST，覆盖率 99.833%，平面跨度 2.763 m，最大跳变 9.73 cm，补偿误差 P95 5.09 cm。QR11 终点位姿准确但 score 持续 0.715，因此不绕过 0.8 门槛发送 Leg 4。
- 两份 RRD 都通过官方 `rrd verify`，合计 1,500 帧中 1,498 TRACKING、2 帧初始化、0 COASTING/LOST，已完成路线合并覆盖率 99.867%。原始分段用粗静态种子离线重放时会锁定起点附近静态前景，出现“高 TRACKING 但厘米级跨度”的假指标，不用于动态结论；当前权威证据为从现场实测种子连续关联的有限 RRD。
- Leg 4 QR11→QR18 物理路线完成，原始 220 帧和 RRD 350 帧均完整、终点 score 0.993、零速、无安全触发。但 RRD 的“349/350 TRACKING”中心仅跨 1.46 cm，逐帧候选显示最大簇始终留在 QR11 约 `[-0.90,1.33]`，是机器人离开后起点新暴露静态前景的身份锁定，其跟踪指标已排除。结论分层为：传感器覆盖/原始记录通过；Leg 1～3 连续跟踪通过；Leg 4 身份关联失败，需引入 `/location` 或上一段轨迹终点先验。
# Phase 18 多角度机器人聚类识别发现（2026-08-30）

- 当前 `CandidateIdentityReference` 只有 `extent_xyz`、`center_z`、`point_count` 的方向无关EWMA，不能表达机器人不同可见面的轮廓变化。
- GRID候选是稳定生产基线；Open3D DBSCAN已有显式可用/缺依赖边界，但当前没有统一的候选来源、合并、拆分和软模板评分合同。
- 关键自变量不是机器人绝对yaw，而是 `robot_yaw - bearing(lidar→robot)` 的圆周相对视角；同一绝对yaw在不同二维码位置可能对应完全不同的雷达可见面。
- 既有身份合同必须保持：`NONE/PRIOR_WEAK`不能授权LOST重建；多角度模板只能改进候选召回和排序，不能成为绕过身份锚点的分类捷径。
- 现场正样本矩阵锁定为QR13、QR12、QR21、QR18各8个45°朝向、每窗口60个有效帧；QR17只做困难留出验证。
- 为了能离线重算GRID/DBSCAN/MERGED/SPLIT，采样必须保存锚点ROI前景点和frame offsets，不能只保存最终候选中心或摘要。
- 现场旋转/采样应复用当前持久控制桥和速度租约；不能为每个角度反复启动新的ROS CLI publisher/subscriber，避免复现此前DDS/桥负载和断连问题。
- 设计验收门包括：留出方向召回≥95%、QR17至少50/100 TRACKING（仅QR_STRONG）、930个无锚帧错误恢复0、校正base中心P95≤8 cm、评分P95<90 ms。
# Public Deployment Guide（2026-08-30）

- 旧 `ros1_topic_probe.py` 的点云解码和TCPROS订阅可复用，但要求用户提供动态publisher node URI，不能直接作为陌生用户入口。
- 新入口 `mid360_deploy.py preflight` 通过ROS Master的`getPublishedTopics/lookupNode`自动发现并验证PointCloud2发布者。
- 步骤1输出固定为每场地目录下的`site.json`、`preflight_snapshot.npz`和`preflight_report.json`；后续命令只读取site ID，不重复输入ROS参数。
- 当前真实验收为30/30帧、10.0056 Hz、点数中位19968；字段含x/y/z/intensity/tag/line/timestamp，快照可用`allow_pickle=False`加载。
- `capture-background`复用site配置，固定两批150帧；每帧metadata保存本机单调接收时间，跨批次时间不递增时拒绝替换正式背景。
- 背景参数固定为10 cm、50%帧出现率、5 cm最小距离。使用既有300帧空场离线重建得到3191个体素，voxel keys、presence counts、threshold和参数均与生产背景完全相同。
- 地面自动选择使用“RANSAC inliers × 单侧点比例”；mount-v2最佳候选约1720背景体素、99.7%场景点位于地面上方，未误选墙面。
- 新地面拟合对既有300帧得到高度1.6529169 m；与正式1.6531047 m相差0.188 mm，法向夹角0.00399°，原点差0.220 mm，旋转矩阵最大元素差6.9e-5，P95残差1.295 cm。
- Map标定核心使用proper 2D Kabsch，要求目标和测量点都不共线；交互采集从100帧背景差分中选择唯一最大持续前景组件，并保存每个参考点原始序列。
- 现有七点机器人中心复算RMSE 6.54 cm、最大8.72 cm，旋转矩阵与旧文件最大差3.29e-4、平移差6.61 mm；它复现了旧工程结果但不通过新5/8 cm门，证明公开流程应使用专用对称标定目标。
- 覆盖验证不能退回单帧背景相减：历史mount-v2已经证明Mid-360非重复扫描会产生跨场景伪前景。可复用的判据是多位置100帧体素出现次数差，保留目标位置相对其他位置至少20帧优势的最大连通组件。
- 七点历史实测均为100/100帧有回波；最弱QR18中位73点/帧、最少33点。因此公开覆盖门采用检测率>=95%、中位点数>=50，并把位置误差<=0.20 m作为坐标一致性门。
- 部署流程有必要产品化，但当前`mid360_deploy.py`已经是统一核心入口。先让每步live/replay使用同一算法并完成固定数据回归，流程稳定后再封装PowerShell或EXE，避免封装层与算法层分叉。
- 七段历史原始NPZ属于`.gitignore`管理的大工件，只存在正式项目根`C:\CODE\mid360雷达\outputs\pointcloud`，功能worktree只有被Git跟踪的JSON报告；重放命令必须接受外部绝对NPZ路径并将规范化的100帧副本保存到site目录。
- 历史重放采用mount-v2正式ground transform与工程级map transform；后者七点拟合RMSE 6.52 cm、最大8.84 cm，仍足以检查公开覆盖门的0.20 m位置一致性，但不能冒充Step 4严格5/8 cm标定验收。
- 公开`verify-coverage`对七段历史NPZ实际重放PASS；七点检测帧数、点数中位和最小值与旧报告逐项完全一致，位置误差0.010至0.094 m，所有规范化序列SHA-256与新报告匹配。
- Step 4存在可用于严格历史重放的旧安装位三点原始序列：QR21、QR13、REF-A各100帧；原工程Kabsch报告RMSE 1.765 cm、最大1.956 cm，低于公开5/8 cm门。它们必须配套旧安装位background与ground transform，不能和mount-v2工件混用。
- Step 4首次逐位置背景差分在QR13出现多个持续前景；改为跨参考位置体素出现差后，QR21/QR13/REF-A真实replay得到RMSE 2.669 cm、最大3.371 cm、det=1，严格5/8 cm门PASS。三份规范化NPZ的SHA-256与原始文件完全一致。
- Step 6不能只保存“计划yaw”：模板索引必须使用实际机器人yaw。现场命令因此打印目标yaw并要求录入机器人显示的实测yaw；重放从manifest读取实测yaw与NPZ路径。相对视角按`yaw-bearing(lidar->robot)`计算。
- 现有Phase17只有7个窗口摘要，没有对应逐帧原始NPZ，不能伪装成完整32窗口训练集；它只能用于角度/坐标合同参考，Step 6生产模型仍要求4点×8视角×60帧。
