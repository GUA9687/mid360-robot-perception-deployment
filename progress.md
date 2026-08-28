# Mid-360 项目进度日志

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
