# Progress Log

## Session: 2026-08-25

### Phase 1: 需求与现场约束澄清
- **Status:** in_progress
- **Started:** 2026-08-25
- Actions taken:
  - 读取被引用对话的近期内容并恢复第一阶段技术背景。
  - 确认第一阶段以单雷达、单机器人、固定场地为边界。
  - 检查当前工作区；未发现既有项目文件或 Git 仓库。
  - 建立持久化任务计划、发现记录与进度记录。
  - 快速检索相关历史经验，确认可复用的驱动接入边界与必须重新验证的内容。
  - 用户提供机器人 SSH 目标并授权先扫描；已声明只读、无运动、无配置修改边界。
  - 枚举 Windows 网卡、地址、路由和邻居；确认机器人经 Wi-Fi 到达，雷达经独立有线网卡连接。
  - 对有线 `192.168.61.0/24` 做定向 ARP 发现，找到三台外部设备并确认 `.31` 可达。
  - 通过 SSH 核验机器人身份、网络和 ROS 2 生产栈；未发送任何控制或配置指令。
  - 读取 ROS 2 节点、话题、服务、消息定义、关键运行参数和活动源码，建立定位与控制链路图。
  - 通过 `.20` 的 ROS 1 Master 确认外部 Livox 驱动运行，并用只读订阅实测点云速率与字段。
  - 确认外部雷达 ROS 1 网络与机器人 ROS 2 网络尚未接通，并识别停止接口缺少持久锁存的问题。
  - 退出本次机器人 SSH 会话，并执行完成前复核；未发现遗留 Nmap 扫描进程。系统中另有用户原先存在的 SSH 会话，未予干预。
  - 重新查询 ROS Master 后再次只读采样 5 帧，点云仍为约 10.00 Hz、约 19968 点/帧，验证扫描结论具有新鲜证据。
- Files created/modified:
  - task_plan.md（创建）
  - findings.md（创建）
  - progress.md（创建）

### Phase 2: 路线比较与总体设计
- **Status:** pending
- Actions taken:
  - 尚未开始；等待关键安全动作边界确认。
- Files created/modified:
  - 无

## Test Results
| Test | Input | Expected | Actual | Status |
|------|-------|----------|--------|--------|
| 工作区上下文检查 | 文件列表与 Git 状态 | 找到既有资料或确认空工作区 | 未找到项目文件，目录非 Git 仓库 | 完成 |
| 外部 Mid-360 实时数据 | 只读采样 12 帧 `/livox/lidar` | 能收到稳定点云并解析字段 | 10.02 Hz，约 20064 点/帧，含逐点 timestamp | 通过 |
| 机器人侧 Livox 接入 | ROS 2 发布者与 8 秒监听 | 存在实时发布者和点云 | 发布者为 0，无数据 | 未接入 |
| 机器人运动链只读审计 | ROS 图、参数和活动源码 | 找到控制仲裁与停止边界 | 已定位完整链路及非锁存 `/estop` 风险 | 完成 |
| 完成前新鲜复核 | 重新查询 ROS Master 并采样 5 帧 | 雷达仍可达且持续输出 | 端点全部可达；点云 10.00 Hz，字段与首次采样一致 | 通过 |

## Error Log
| Timestamp | Error | Attempt | Resolution |
|-----------|-------|---------|------------|
| 2026-08-25 | 当前目录不是 Git 仓库 | 1 | 记录现状，不在设计阶段强行初始化 |
| 2026-08-25 | 单次读取 `/t4b_chassis max_vx` 超时 | 1 | 该参数不影响扫描结论；停止重复查询以加快进度 |

## 5-Question Reboot Check
| Question | Answer |
|----------|--------|
| Where am I? | Phase 1：需求与现场约束澄清 |
| Where am I going? | 路线比较、总体设计、设计文档、实施计划和后续现场验证 |
| What's the goal? | 完成可执行、可验收的 Mid-360 第一阶段方案 |
| What have I learned? | 见 findings.md |
| What have I done? | 已恢复原对话、检查工作区并建立规划文件 |

## Session: 2026-08-26

### Phase 1: 范围调整为点云学习研发
- **Status:** in_progress
- Actions taken:
  - 用户确认 `.20` 为长期 Mid-360 研发主机。
  - 将近期目标从完整监控/控制闭环收窄为点云查看、记录、解析、裁剪和聚类。
  - 尝试使用既有 SSH 信任记录只读核验 `.20`；发现本地旧 host key 与当前密钥不一致，未修改信任文件、未继续登录。
  - 从 ROS Master 动态解析当前发布节点地址并重新采样点云；确认 2026-08-26 仍稳定输出约 10.10 Hz、约 2 万点/帧。
  - 验证 `.20` 未配置当前 Windows 的公钥认证；没有尝试猜测密码。
  - 用户批准点云游乐场方向并要求建立可勾选的 todolist。
  - 创建用户清单、设计说明和逐任务实施计划。
  - 自审三份文档：占位符扫描无结果；todolist 有 10 个已验证勾选、90 个待办，唯一当前任务为 A1。
  - 启动 `comstar@192.168.61.20` 的交互式 SSH 终端，当前停在本地密码输入提示；尚未将 A1 勾选。
  - comstar 密码认证失败后，使用本地遮罩弹窗完成 root 登录；密码未写入文件或聊天。
  - 确认 cstipc、aarch64、Ubuntu 20.04、comstar uid 1000、图形桌面 DISPLAY :0。
  - 确认 ROS Noetic、rostopic、rosbag、RViz、NumPy 1.17.4 和 pcl_ros 可用；Open3D 未安装。
  - 以 comstar 身份重新测得 /livox/lidar 约 10 Hz，并将 Todo 的 A1–A6 勾选。
  - 尝试在 `.20` 的 comstar 图形会话启动 RViz；程序未保持运行。
  - 系统化复现并定位：缺失 `rockchip_dri.so`，Xorg 回退 swrast；软件渲染下仍在 OGRE RenderSystem_GL 构造阶段崩溃，退出码 139。
  - 确认 `.20` 的 HDMI/DP 均未连接，调整第一版架构为 `.20` 发布点云、Windows Matplotlib 查看。
  - 按 TDD 增加 Livox PointCloud2 解码与 NPZ 往返测试；相关点云测试 2/2 通过。
  - 从实时 `/livox/lidar` 保存 `mid360_first_snapshot.npz`，独立验证 20,064 点、7 个字段和全部有限 XYZ。
  - 按 TDD 创建 Matplotlib 数据准备层，查看器测试 2/2 通过；全部本地相关测试 7/7 通过。
  - 生成按高度着色的静态预览，并启动 Windows 交互式 Matplotlib 窗口。
  - 用户报告重启后重新连接；旧 SSH/查看器进程均已结束。
  - 重新核验 `.20` 的 ping、SSH 22、ROS Master 11311 和 ED25519 指纹，均正常。
  - 使用本地遮罩弹窗重新完成 root 登录；确认同一 cstipc、服务 active/running、实时点云约 10.00 Hz。
  - 重新启动 Windows Matplotlib 交互式点云窗口。
  - 用户请求亲手学习如何绘制点云；切换为 executing-plans 逐步教学。
  - 执行 worktree 检查：当前目录不是 Git 仓库，因此不创建 worktree，也不初始化 Git。
  - 教学前复跑 Matplotlib、PointCloud2 解码和 SSH 指纹测试，共 7/7 通过。
  - 从 Codex 底部终端获得实际证据：用户已提取 XYZ、过滤 6,224 个零/近零点，并亲手执行 Matplotlib 3D scatter、高度着色和 plt.show()。
  - 将 Todo 的 B3、B4、B5 勾选，当前任务更新为 B6 距离着色。
  - 从底部终端确认用户完成第二个 3D Figure、distance_valid 着色、距离颜色条和 plt.show()；将 B6 勾选。
  - 从底部终端确认用户完成 intensity 统计、99% 显示上限、第三个 3D Figure、强度颜色条和 plt.show()；将 B7 勾选。
  - 确认用户以 s=2、linewidths=0 绘图，最终有效视角为 elev=90/azim=-90，并执行 savefig。
  - 独立验证 `my_first_intensity_cloud.png` 存在、大小 253,186 字节且可正常渲染；将 B8、B9 勾选。
  - 完成 B10 单帧稀疏结构讲解，用户选择继续；将 B10 勾选，B 阶段完成。
  - 准备进入 C 阶段 rosbag 记录；旧 SSH 会话已结束，启动新的 root 本地遮罩认证弹窗。
  - 重新 root 登录 `.20`，确认 Livox/roscore active、点云和 IMU 类型正常。
  - 创建 `/home/comstar/lidar_playground/recordings`，验证目录为 comstar:comstar 0755；将 C1 勾选。
  - 以 comstar 录制 10 秒 `/livox/lidar` 和 `/livox/imu`，生成约 44 MB 的 `mid360_first_10s.bag`，无 `.active` 残留；将 C2 勾选。
  - `rosbag info` 验证 bag 有效时长 8.7 秒、43.8 MB、1,834 条消息：点云 87、IMU 1,747；将 C3 勾选。
  - 将 bag 重映射到 `/playback/livox/*` 回放，实测回放点云约 10 Hz，日志正常 `Done.` 且无遗留进程；将 C4 勾选。
  - 根据既有 NPZ 实时快照和独立重读证据，将 C7、C9 勾选。
- Files created/modified:
  - task_plan.md（更新范围）
  - findings.md（记录新需求与 SSH 身份问题）
  - progress.md（新增会话）
  - outputs/todolist.md（创建）
  - docs/superpowers/specs/2026-08-26-mid360-pointcloud-playground-design.md（创建）
  - docs/superpowers/plans/2026-08-26-mid360-pointcloud-playground.md（创建）

### Error Log Addendum

| Timestamp | Error | Attempt | Resolution |
|-----------|-------|---------|------------|
| 2026-08-26 | 三文件补丁中的 Markdown 反引号导致 JavaScript 字符串解析失败 | 1 | 确认目录仍为空，拆分为独立补丁后成功写入 |
| 2026-08-26 | 更新 Todo 可视化路线的首个补丁上下文不匹配 | 1 | 重新读取准确行后按当前文件内容更新 |
| 2026-08-26 | 重启后轮询旧 SSH/查看器进程返回 Unknown process id | 1 | 将旧进程视为已结束，重新核验身份后建立新会话 |

## Session: 2026-08-27

### C 阶段：重启后恢复

- **Status:** in_progress
- Actions taken:
  - 用户要求重新连接 `.20`。
  - 核验 ping、SSH 22、ROS Master 11311 和 ED25519 指纹，均正常且身份不变。
  - 使用本地遮罩弹窗重新完成 root 登录；密码未写入文件或聊天。
  - 确认本次 boot ID 为 `aa05aac1-126e-4fbf-b8f4-de1c4bbcc7c1`，启动时间为 2026-08-27 16:15:25。
  - 确认 roscore 和 Mid-360 服务 active/running，实时 `/livox/lidar` 约 10 Hz。
  - 确认 `/home/comstar/lidar_playground` 和 44 MB 的第一份 rosbag 均持久保留。
- Next:
  - 等待用户确认现场为空场，然后执行 C5 空场快照。
  - 用户再次确认当前以研发速度和直观结果优先；技术顺序固定为“实时点云已接通 → 空场背景采集 → 体素背景模型 → 动态点提取 → 单目标聚类”，不先做传统 SLAM。
  - 用户提供三张现场照片并授权开始空场构建；确认雷达位于消火栓墙面高位，中央训练区开阔，围栏、货架和纸箱属于可移动背景风险。
  - 重新查询 ROS Master 并只读采样 12 帧，点云约 10.05 Hz；保存 C5 空场快照 `outputs/pointcloud/mid360_empty_scene.npz`。
  - 独立验证快照有 19,968 点、7 个完整字段、0 个无效 XYZ，并生成 `mid360_empty_scene_preview.png`。
  - 将当前任务更新为 I1：采集约 30 秒空场多帧序列，随后构建体素占据背景。
  - 按 TDD 创建多帧序列封装和体素背景模块；初次独立审查发现 3 个 Important、2 个 Minor，修复轮 1 补齐非有限参数/溢出、元数据一致性和内存预算后复审 4 项全部关闭。
  - 新鲜复跑全部离线测试 16/16 通过，两个生产模块通过语法编译。
  - 只读采集 300 帧空场点云：约 10.00 Hz、5,999,904 点、5,414,538 个有效点，保存完整原始序列和帧边界。
  - 保存 5 cm/70% 严格背景模型（3,248 体素）；参数对比后追加 10 cm/50% 推荐研发模型（5,838 体素）与预览图。
  - 独立重读原始序列与两个背景文件，检查帧数、总点数、字段、metadata、阈值、体素排序、空间范围与 SHA-256 均通过。
  - 将下一任务切换为 C6：有目标快照，随后进行第一次背景差分。
  - 用户确认机器人已放好；立即只读采集 12 帧并保存首帧 `mid360_robot_scene.npz`，点云约 9.98 Hz。
  - 独立验证机器人场景快照为 19,968 点、七字段完整、全部 XYZ 有限，并记录 SHA-256；当前任务切换为 I4 背景差分。
  - 按 TDD 实现前景差分；初次独立审查发现 3 个 Important、1 个 Minor，修复整数边界、非有限汇总、object dtype 和大 margin 内存后复审全部关闭。
  - 新鲜复跑 28/28 离线测试并对真实机器人快照执行 margin=1 差分，得到 3,374 个前景点、占输入 16.90%。
  - 生成前景预览时稳定复现 `KeyError: frame_id`；证据表明前景文件正确嵌套 `source_metadata.frame_id`，而旧查看器只读取顶层 `metadata.frame_id`，进入查看器兼容性修复。
  - 系统化定位并按 TDD 修复查看器 metadata 合同；独立审查要求补 flat/nested 优先级与非字符串回退测试，修复轮后 2 项关闭，全套测试 34/34 通过。
  - 用户指出第一次快照采集时有人；保留污染样本，重新采集 clean 快照并用相同背景重做 margin=1 差分。
  - clean 单帧得到 3,508 个前景点；与有人时 3,374 点相近，确定单帧残留主要不是人员造成。
  - 追加只读采集 100 帧 clean 机器人序列，约 10.009 Hz、2,002,080 点；建立 10 cm/50% 持续占据模型。
  - 持续模型对空场背景做 1 体素邻域差分后只剩 214 个新增体素；生成 3D/XY 候选簇摘要与预览，最大两个候选为 105 和 41 体素。
  - 下一步需要机器人换位，以随动性确认候选身份；当前不把任何簇武断标记为机器人。
  - 用户确认机器人已换位；立即只读采集第二组 100 帧，约 10.007 Hz、1,999,968 点，并建立 10 cm/50% 持续模型。
  - 从空场持续背景中拟合地面：法向量约 `[-0.9808,0.0149,0.1944]`，雷达高度约 1.7907 m；生成正交右手 `mid360_ground` 变换。
  - 将两次持续新增体素旋转到地面坐标并聚类；机器人候选从 `[-2.84,-1.37]` 移到 `[-1.43,-1.59] m`，平面位移约 1.423 m、两次高度范围约 1.27 m，静态大簇未移动。
  - 保存世界坐标变换、换位前后候选 NPZ、确认 JSON 与双色预览；机器人身份通过随动性确认。
  - 用户询问开源网页/app 点云可视化与增密方案；核对 Foxglove、Rerun、rosbridge/ros3djs、ROSboard 和 Open3D WebRTC 的官方资料、许可证/维护状态和浏览器能力。
  - Firecrawl 已认证但 search/developer 均返回 404；按系统化调试确认参数格式后改用内置搜索，并限定官方文档/GitHub 来源。
  - 基于实测 20k 点/帧、10 Hz、26 B/点完成浏览器带宽与 200/500/1000 ms 累积窗口估算；形成 Rerun 优先、Foxglove 快速验证、ROS3D 自定义网页的分层建议。
  - 用户确认采用 Rerun 路线；检查 Windows Python 3.13.5，系统环境未安装 Rerun，PyPI 当前稳定版为 0.36.3。
  - 决定创建项目内 `work/.venv-rerun` 并固定 `rerun-sdk==0.36.3`，不修改 `.20` 或系统 Python。
  - 创建 `work/.venv-rerun`，成功安装 rerun-sdk 0.36.3、NumPy 2.5.2、PyArrow 25.0.1；核对原生/Web/gRPC/RRD 的实际 0.36.3 API。
  - 用户从官方 Release 下载 Windows Viewer 到桌面；验证为 rerun-cli 0.36.3、x86_64，SHA-256 `5AC9FA4131C37F738DE3F7D292CF47E33E70A251C4B351866FFB59B2188812E2`。
  - 按用户授权复制到版本化项目目录 `work/tools/rerun-0.36.3/rerun.exe`，原桌面文件保留；复制前目标不存在，复制后大小、哈希、版本均独立一致。未替用户启用或禁用匿名统计。
  - 按 TDD 实现 `mid360_rerun_pipeline.py` 与 `mid360_rerun_viewer.py`：世界变换、500 ms 时间窗、背景/raw/dense/foreground、换位标注、诊断标量、RRD/native/web 三种模式。
  - 独立审查发现 Web/gRPC 摘要命名、无限 live RRD、额外读取一帧和 CLI 覆盖问题；修复轮 1 后 4 项关闭，Spec compliance 与 Code quality 均通过。
  - 系统 Python 全套测试最终 58/58 通过；Rerun venv 定向测试 24/24 通过，两个生产模块在 system/venv 均通过 `py_compile`。venv 旧 Matplotlib 测试因未安装 Matplotlib 仍不可收集，未扩大范围安装无关依赖。
  - 生成 5 帧 RRD smoke 和完整 100 帧 RRD；完整 RRD 为 51,510,871 字节，Rerun `rrd verify` 通过，含 13 个实体路径、116 个数据块、时间线全部有序。
  - 通过 20 帧实时只读 smoke 验证 `.20 → TCPROS → mid360_ground → Rerun RRD`，实测约 10.027 Hz。
  - 启动原生 Viewer 并完成视觉检查；首次防火墙提示未操作，改为 127.0.0.1 本地绑定后正常显示。用户开始在窗口中操作后停止 UI 自动化。
  - 运行 300 帧实时原生检查时发现 Rerun 默认监听 `0.0.0.0:9876`；未操作 Windows 防火墙提示，停止精确进程后改为受程序拥有的外部 CLI，并强制 `--bind 127.0.0.1`。
  - 五轮独立修复/复核依次关闭 endpoint 摘要、无限 live RRD、额外取帧、真实 CLI 参数不兼容、flush 顺序和 connect 失败子进程泄漏；最终独立结论为 Spec compliance 通过、Code quality Approved。
  - 最终版 150 帧现场回归约 10.0012 Hz，最终 raw/dense/foreground 为 18,024/90,481/3,459 点；退出无 gRPC/flush 错误，端口与项目子进程均自动清理。
  - 再次启动最终版无限持续 native 模式；Rerun 窗口 Responding=True，gRPC 仅监听 `127.0.0.1:9876`，点云读取进程持续运行。
  - 生成干净无头截图并更新 Rerun 使用说明和 manifest；匿名统计当前为 enabled，本项目未代用户修改。
