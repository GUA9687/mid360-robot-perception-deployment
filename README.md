# Livox Mid-360 外部机器人监控系统

本项目使用一台固定安装的 Livox Mid-360，从场外监测训练区域中的单台机器人。代码已经覆盖点云接入、空场建模、坐标标定、覆盖验证、单目标跟踪、虚拟围栏、网页监控、底盘停止与二维码归位辅助。

部署工具统一从 `work/mid360_deploy.py` 进入。现场采集和历史数据重放使用同一套处理代码。

## 已实现功能

- 自动检查 ROS 1 `PointCloud2` 话题、字段、点数和频率。
- 采集 300 帧空场点云，建立 10 cm / 50% 帧出现率的体素背景。
- 自动拟合地面，建立右手、米制、Z 轴向上的 `mid360_ground` 坐标系。
- 使用三个以上不共线参考点拟合 `mid360_ground → training_map` 二维刚体变换。
- 在训练区多个位置验证机器人回波帧数、点数和坐标误差。
- 采集四个位置、八个相对视角的机器人样本，生成距离/视角软模板。
- 使用 GRID 候选、Kalman Filter、Mahalanobis 门控和身份锚点跟踪单台机器人。
- 在二维地图中显示固定场景、雷达、机器人、轨迹、二维码和虚拟围栏。
- 机器人越界时生成页面报警和事件记录。
- 通过底层控制桥执行停止、低速外部引导和二维码附近交接。
- 使用 Rerun 查看三维点云、候选、轨迹、围栏和诊断数据。

## 文档

- [部署指南](docs/DEPLOYMENT_GUIDE.md)：从实时点云检查到多视角样本生成。
- [输出文件说明](docs/ARTIFACTS.md)：每个 JSON、NPZ、PNG 和配置文件的用途。
- [验证记录](docs/VALIDATION.md)：真实数据重放、现场结果和自动化测试。
- [项目状态](PROJECT_STATUS.md)：已经交付的模块和对应入口。
- [Rerun 使用说明](work/README_RERUN_zh.md)：三维查看与离线 RRD 回放。

## 快速检查

在项目根目录运行：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py --help
```

部署的第一条命令：

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_deploy.py preflight `
  --site my_site `
  --master-uri http://192.168.61.20:11311/ `
  --publisher-node /livox_lidar_publisher2 `
  --topic /livox/lidar
```

`my_site` 是本次部署的场地名称。后续命令只需要引用这个名称，ROS 地址和生成文件由 `site.json` 保存。

## 测试

```powershell
work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py"
work\.venv-rerun\Scripts\python.exe -m compileall -q work
node --check work\web\app.js
```

当前分支完整测试为 340 项，全部通过。

## 目录

```text
docs/       部署、产物和验证文档
work/       Python 源码、测试、网页和配置
outputs/    本地采集数据、报告、图像和审计结果
```

大型 NPZ、RRD、PNG、Rerun 可执行文件和 Python 虚拟环境不进入普通 Git。代码通过 manifest、相对路径、文件大小和 SHA-256 管理这些本地工件。

## 许可证

本项目依据 [GNU General Public License v3.0 或更高版本](LICENSE) 发布，SPDX 标识为 `GPL-3.0-or-later`。
