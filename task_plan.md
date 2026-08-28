# Mid-360 项目正式移交计划

## Goal

将上一阶段 Mid-360 研发成果完整移交到 `C:\CODE\mid360雷达`，使该目录成为唯一正式项目根；建立可持续的 Todo、技术记忆、进度日志和 Git 基线，同时保证大型点云数据可用但不进入普通 Git。

## Next Step

静止和连续运动验收均已完成；下一步决定是否将 `feature/robot-tracking-motion-compensation` 合并到 `main`。

## Current Phase

Phase 6：逐帧机器人跟踪与运动补偿已完成静止和连续运动验收。

## Phases

### Phase 1：设计、盘点和迁移前证据

- [x] 用户确认 `C:\CODE\mid360雷达` 为今后唯一正式项目目录。
- [x] 盘点旧项目约 917 MB，其中虚拟环境约 522 MB、Rerun 工具约 194 MB、outputs 约 200 MB。
- [x] 确认旧目录不是 Git 仓库，新目录为空且尚未初始化 Git。
- [x] 确定旧目录保留不删，迁移采用复制和校验。
- [x] 保存迁移前文件清单和关键哈希：84 个文件、413,296,569 字节。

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

## Errors Encountered

| Error | Attempt | Resolution |
|---|---:|---|
| 新目录最初为空且不是 Git 仓库 | 1 | 作为正式迁移目标，不在盘点前写入旧项目文件 |
| 首次迁移清单 `total_bytes` 为 `null` | 1 | PowerShell 对有序哈希表属性求和未生效，改为显式 `[long]` 累计并重新生成清单 |
| 一次 `rg` 命令向 Windows 传递 shell 风格文件通配符而报路径语法错误 | 1 | 改为目录目标配合 `-g`，不重复使用 PowerShell 未展开的文件通配符 |
| 尚无可用 Git `user.name` / `user.email` | 1 | 不修改全局或仓库配置；仅本次自动基线提交临时使用明确的 `Codex <codex@localhost>`，后续用户提交仍需配置自己的身份 |
| 150 帧 Viewer 详情检查遇到进程结束竞态 | 1 | 已取得运行时 loopback 监听和最终清理证据；持续模式启动后再核验完整进程命令行和窗口状态 |
