# 验证记录

本文只记录已经执行并保留结果的验证。

## 实时点云

公开预检命令对真实 `/livox/lidar` 读取 30/30 帧：

```text
观测频率：10.0056 Hz
每帧点数中位数：19968
字段：x/y/z/intensity/tag/line/timestamp
```

保存的快照可用 `numpy.load(..., allow_pickle=False)` 读取。

## 空场背景

mount-v2 空场共 300 帧、600 万点。公开背景构建代码离线重算得到 3191 个稳定体素，以下内容与正式背景逐项一致：

- voxel keys；
- presence counts；
- threshold count；
- voxel size；
- presence ratio；
- minimum range。

## 地面标定

公开地面标定代码处理同一份 300 帧空场数据：

```text
雷达高度：1.6529169 m
5 cm 内原始点：2,025,109
P95 绝对残差：0.012952 m
```

与正式 mount-v2 外参比较：

```text
高度差：0.000188 m
法向夹角：0.00399°
原点差：0.000220 m
旋转矩阵最大元素差：6.9e-5
```

## 训练场坐标

旧安装位 QR21、QR13、REF-A 三份真实 100 帧序列通过公开 `calibrate-map --sequence` 重放：

```text
RMSE：0.026692 m
最大误差：0.033711 m
旋转行列式：1.0
```

三个序列重写后的 SHA-256 与原文件一致。

## 七点机器人覆盖

mount-v2 的 QR21、QR13、QR12、QR11、QR14、QR17、QR18 七份真实序列通过公开 `verify-coverage --sequence` 重放。

| 位置 | 检测帧数 | 点数中位数 | 最少点数 | 位置误差 |
|---|---:|---:|---:|---:|
| QR21 | 100/100 | 137 | 117 | 0.068 m |
| QR13 | 100/100 | 343 | 313 | 0.064 m |
| QR12 | 100/100 | 452.5 | 425 | 0.052 m |
| QR11 | 100/100 | 326 | 298 | 0.083 m |
| QR14 | 100/100 | 133 | 87 | 0.094 m |
| QR17 | 100/100 | 79 | 62 | 0.055 m |
| QR18 | 100/100 | 73 | 33 | 0.010 m |

检测帧数、点数中位数和最少点数与原覆盖报告逐项一致。七份规范化序列的 SHA-256 与新报告匹配。

## 连续运动跟踪

两段有效动态 RRD 合计：

```text
总帧数：1500
TRACKING：1498
COASTING：0
LOST：0
跟踪覆盖率：99.867%
```

RRD 已通过完整性检查。另一段出现静态身份锁定的记录没有并入有效动态覆盖率。

## 多视角样本工具

完整 32 窗口合成数据执行了两遍：

1. 通过现场采集接口生成 32 份 60 帧 NPZ、manifest、报告和模型；
2. 使用刚生成的 manifest 完全离线重放。

两遍均经过真实背景差分、地面变换、GRID 候选、特征提取、距离/视角分桶和模板生成。重放期间没有调用 ROS 发现或点云采集。

另外验证了 56/60 稀疏窗口：程序保存原始 NPZ、manifest、INCOMPLETE 报告和预览，不生成生产模型。

## 自动化测试

执行命令：

```powershell
work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py"
work\.venv-rerun\Scripts\python.exe -m compileall -q work
node --check work\web\app.js
```

结果：

```text
Ran 340 tests
OK
Python compileall：通过
JavaScript syntax：通过
git diff --check：通过
```
