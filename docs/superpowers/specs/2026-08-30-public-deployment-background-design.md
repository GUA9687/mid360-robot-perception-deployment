# Public Deployment Step 2: Empty-Scene Background Design

日期：2026-08-30

## 命令

```powershell
python work\mid360_deploy.py capture-background --site my_site
```

默认读取：

```text
outputs/sites/<site>/site.json
outputs/sites/<site>/preflight_report.json
```

默认采集300帧，内部按两批150帧执行；背景参数固定为10 cm体素、50%帧出现率和5 cm最小距离。

## 输出

```text
outputs/sites/<site>/empty_sequence.npz
outputs/sites/<site>/background.npz
outputs/sites/<site>/background_report.json
```

原始序列保留结构化点、frame offsets和逐帧metadata。背景保存稳定体素、帧出现次数、体素大小和阈值。

## 处理合同

1. 验证步骤1报告为PASS；
2. 从site配置自动发现publisher；
3. 每批采集前执行内存预算；
4. 每帧metadata增加本机单调接收时间；
5. 合并批次并检查总帧数和接收时间严格递增；
6. 使用`build_voxel_background(frames, voxel_size=0.10, min_presence_ratio=0.50, min_range=0.05)`；
7. 在临时目录完成全部文件，验证后再替换正式输出；
8. 报告记录帧数、频率、点数、稳定体素、参数和SHA-256。

## 失败合同

```text
SITE_NOT_FOUND
PREFLIGHT_NOT_PASSED
POINTCLOUD_TIMEOUT
FRAME_COUNT_MISMATCH
TIMESTAMP_ORDER_INVALID
BACKGROUND_EMPTY
BACKGROUND_WRITE_FAILED
```

失败不得替换已有正式空场序列、背景或报告。

## 验收

- 单元测试覆盖两批采集、精确合并、参数、时间顺序和失败无覆盖；
- 使用已有300帧空场序列离线重建10 cm/50%背景，结果与既有基线一致；
- 完整项目测试不得退化；
- 现场空场确认后再运行真实采集命令。
