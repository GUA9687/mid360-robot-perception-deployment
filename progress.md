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
