# 本地输出目录

`outputs/` 保存采集点云、背景模型、标定结果、RRD、截图和验证报告。

大型运行工件默认被 `.gitignore` 排除。受版本控制的 JSON 报告和 manifest 用相对路径、文件大小和 SHA-256 标识对应的本地文件。

新场地部署文件位于：

```text
outputs/sites/<site_id>/
```

各文件含义见 [docs/ARTIFACTS.md](../docs/ARTIFACTS.md)。
