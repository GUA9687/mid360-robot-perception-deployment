# Mid-360 身份拒绝与二维码 Score 直线搜索设计

## 1. 目标

本阶段解决两个已经现场出现的问题：

1. 机器人远离雷达、原轨迹进入LOST后，人员候选可能取得机器人ID；
2. 机器人到达二维码附近后，内部 `/location.score` 有时只有0.60–0.70，现有系统却可能过早宣告到达。

完成后系统必须满足：

- 无可信身份锚点时宁可保持 `LOST/IDENTITY_UNCERTAIN`，不得把普通候选自动认作机器人；
- 网页/API持续显示机器人内部 `x/y/yaw/score/age` 和二维码fresh状态；
- 目标二维码fresh后，只有score稳定不低于0.90才允许 `ARRIVED`；
- score不合格时，先沿进入搜索时的机器人车身前后轴做有界直线搜索；
- 只有位置残差稳定证明主要是横向偏移时，才允许通过转向、横向平移、恢复entry yaw完成侧向搜索；
- 人员负样本采集和最终人体拒绝验收放在全部软件与无运动验证之后。

## 2. 非目标

本阶段不实现：

- 通用人/机器人点云神经网络；
- 多机器人ID管理；
- 无证据的二维网格搜索；
- 把原地旋转本身当作score搜索点；
- 任何 `linear.y`、`vy` 或全向底盘横移命令；
- 二维码外冷启动；
- 无监督在线学习背景或人员模型；
- 自动放宽围栏、身份门或score门槛。

默认一维直线搜索不旋转。若fresh QR位置残差经过稳定窗口证明横向分量占主导，本阶段允许执行受门控的侧向搬移；旋转只用于差速底盘改变平移方向，评分前必须恢复entry yaw。

## 3. 已验证输入

### 3.1 当前高质量QR21参考

重启后机器人在QR21正上方的只读实测：

```text
QR ID: 00000021
x:      约 -0.0023 m
y:      约  1.0151 m
yaw:    约 -129.9°
score:  约 0.99963
```

连续28个 `/location` 样本全部不低于0.90。该状态是本阶段无运动score验收的参考点。

### 3.2 当前候选与跟踪边界

当前生产候选允许：

```text
Z裁剪：      0.10–1.70 m
点数：       12–5000
水平尺寸：   0.05–1.20 m
高度：       0.20–1.80 m
```

七点机器人正样本表明：机器人候选的测量高度、尺寸和点数随距离、遮挡与背景粘连变化很大，固定尺寸门不能单独承担身份分类。

当前Stone Soup只用XY恒速度Kalman和Mahalanobis门；LOST后0.80 m种子门允许普通候选重新初始化，是人员接管ID的主要入口。

## 4. 身份锚点合同

新增身份锚点等级：

```text
QR_STRONG
PRIOR_STRONG
PRIOR_WEAK
NONE
```

### 4.1 QR_STRONG

同时满足：

- `/agv/result.is_detected=true`；
- QR ID为当前机器人已知二维码；
- QR age不超过0.30 s；
- `/location.score >= 0.90`；
- `/location` age不超过0.50 s。

允许用于身份确认、LOST重新播种和二维码score验收。

### 4.2 PRIOR_STRONG

同时满足：

- `/location.score >= 0.80`；
- age不超过0.50 s；
- 没有与fresh QR或Mid-360产生冲突。

允许在小范围内选择候选，但必须连续确认后才能恢复TRACKING。

### 4.3 PRIOR_WEAK

同时满足：

- `0.40 <= score < 0.80`；
- age不超过0.50 s。

弱prior只能用于负门控：排除明显远离内部位置的候选。它不能单独授权候选取得机器人ID。

### 4.4 NONE

任一情况属于无锚点：

- score低于0.40；
- prior stale；
- 没有fresh QR；
- QR、prior与Mid-360互相冲突。

无锚点时禁止LOST自动重建。

## 5. 跟踪状态机

### 5.1 连续跟踪

`TRACKING`阶段仍使用Stone Soup二维恒速度模型和XY Mahalanobis作为主要运动项，但候选关联增加软兼容代价：

```text
总成本 =
    XY Mahalanobis
  + extent变化成本
  + Z中心变化成本
  + 高度变化成本
  + log(点数比例)成本
  + 速度方向/大小突变成本
  + prior距离成本
```

extent、Z、点数只作软成本，不使用单一人体/机器人硬阈值。距离模板按雷达范围分桶，并由现有七点机器人正样本初始化。

### 5.2 COASTING

候选暂时未匹配时最多COASTING 5帧：

- 只输出预测位置；
- 不更新外形模板；
- 不更换机器人ID；
- 控制层视为不允许开始新任务。

### 5.3 LOST与重新关联

进入LOST后：

- `QR_STRONG`：候选需与QR/prior一致，连续3帧后可恢复TRACKING；
- `PRIOR_STRONG`：候选需通过位置和软模板，连续5帧后可恢复TRACKING；
- `PRIOR_WEAK`：保持 `IDENTITY_UNCERTAIN`，只允许排除明显远候选，不确认ID；
- `NONE`：保持LOST，不运行0.80 m种子自动初始化。

无锚点时页面可以显示未知前景候选，但不得把它标为“机器人”。

## 6. 身份状态与控制联动

只有明确 `TRACKING` 且身份锚点不冲突时允许：

- Go to；
- 二维码局部搜索；
- 机器人越界判定；
- 机器人轨迹更新。

`COASTING/LOST/IDENTITY_UNCERTAIN` 时：

- 不启动或继续局部搜索；
- 不把人员候选位置用于机器人越界结论；
- 页面显示目标丢失或身份不确定；
- 活动控制任务立即走零速度和 `/disable`；
- 未知移动物体可以单独显示，但不拥有机器人ID。

## 7. 内部定位与网页合同

`RobotControlSnapshot`和网页新增：

```text
location_x_m
location_y_m
location_yaw_deg
location_score
location_age_s
score_qualified
detected_qr_id
qr_age_s
qr_fresh
identity_anchor_level
identity_reason
candidate_count
```

score显示为百分比，但API继续使用0–1浮点数。

网页必须明确区分：

- Mid-360外部位置；
- 机器人内部 `/location`；
- fresh二维码位置；
- score是否合格。

## 8. Score稳定窗口

新增纯状态 `QR_SCORE_VERIFY`。检测到目标二维码后立即输出：

```text
linear.x = 0
angular.z = 0
```

然后采集0.50 s窗口：

- 至少5个由10 Hz控制循环观测到的完整 `/location` 样本（正常0.5秒约6个）；
- score中位数不低于0.90；
- 至少80%的样本score不低于0.90；
- 目标QR fresh覆盖率至少80%；
- QR ID始终等于目标；
- cmd/odom线速度不超过0.01 m/s；
- cmd/odom角速度不超过0.01 rad/s。

全部满足则直接 `ARRIVED`，不执行搜索。当前QR21高质量参考应在不运动的情况下通过。

## 9. 纵向优先、横向证据门控的局部搜索

### 9.1 搜索坐标

进入搜索时保存：

```text
entry_xy
entry_yaw
```

车身前向单位向量：

```text
forward = [cos(entry_yaw), sin(entry_yaw)]
```

搜索点：

```text
entry_xy + offset * forward
```

offset顺序固定为：

```text
0.00 m
+0.03 m
-0.03 m
+0.06 m
-0.06 m
+0.09 m
-0.09 m
```

搜索过程中禁止更新entry_yaw，避免路径随着定位抖动旋转。

### 9.2 纵向运动限制

```text
最大线速度：       0.03 m/s
纵向阶段角速度：   0.00 rad/s
最大搜索半径：     0.09 m
单点到达容差：     0.015 m
单点超时：         7 s（±9 cm最大跳转理论最短5 s，保留至少1 s加速/调度余量）
总搜索超时：       35 s
每点静止采样：     0.50 s
允许yaw漂移：      不超过3°
```

纵向阶段控制器只输出前进或后退线速度；该阶段任何非零角速度决策均视为实现错误并停止。

### 9.3 横向偏移证据

纵向所有点均未通过score门后，不得立即旋转。必须先用fresh目标QR报告的机器人位置计算entry车身坐标中的位置残差：

```text
error_map = target_xy - qr_robot_xy
forward_error = dot(error_map, [cos(entry_yaw), sin(entry_yaw)])
lateral_error = dot(error_map, [-sin(entry_yaw), cos(entry_yaw)])
```

允许横向搜索必须同时满足：

- 目标QR在连续0.50 s内保持fresh；
- 至少10个完整QR/location样本；
- `abs(lateral_error)`中位数不小于0.03 m；
- `abs(lateral_error)`比 `abs(forward_error)`至少大0.02 m；
- lateral_error符号在至少80%的样本中一致；
- QR/LiDAR差异不超过0.30 m；
- 身份保持可信TRACKING；
- 横向目标和整个机器人包络位于有效围栏内。

任一条件不满足，则不允许旋转，直接进入 `QR_SCORE_SEARCH_FAILED`。

### 9.4 横向搬移动作

横向方向由lateral_error符号确定。差速底盘按以下顺序执行：

```text
1. 原地转向 +90° 或 -90°，使车头指向横向误差方向
2. 直线平移 0.03 m
3. 原地转回 entry_yaw
4. 静止0.50 s后评分
5. 若仍不合格且证据方向不变，再扩展到相对entry位置0.06 m
6. 最大只允许扩展到相对entry位置0.09 m
```

“横向搬移”只描述最终位移方向，不代表底盘具备横向速度。所有机器人命令始终满足：

```text
linear.y = 0
```

横向搬移只能由以下两类原语组合：

```text
原地转向：linear.x=0，angular.z非零
直线前后：linear.x非零，angular.z=0
```

禁止同时发送线速度和角速度来走弧线，也禁止构造任何vy命令。

横向搬移限制：

```text
最大线速度：          0.03 m/s
最大角速度：          0.05 rad/s
转向角绝对值：        每次不超过90°
评分时yaw误差：        相对entry yaw不超过3°
最大横向半径：        0.09 m
单次转向超时：        40 s
单次平移超时：        7 s
横向阶段总超时：      240 s
```

旋转过程中不评估score，也不把旋转姿态保存为最佳点。只有恢复entry yaw、底盘线角速度归零后才采score窗口。

### 9.5 搜索评分

每个点记录：

```text
offset
x/y/yaw
score min/median/max
score>=0.90比例
目标QR fresh比例
QR ID
QR/LiDAR差异
```

任一点满足第8节稳定窗口即停止搜索并 `ARRIVED`。

### 9.6 搜索失败

全部点失败时：

1. 沿同一直线返回本轮score最高的搜索点；
2. 连续发送至少5帧零速度；
3. 调用 `/disable`；
4. 状态设为 `QR_SCORE_SEARCH_FAILED`；
5. 页面保留各点score供诊断；
6. 不把0.60–0.70 score报告为成功。

如果最高score点无法安全返回，直接在当前位置零速失能并报告 `QR_SCORE_RETURN_FAILED`。

## 10. 搜索中止条件

任一条件立即零速度和 `/disable`：

- 身份状态不是可信TRACKING；
- 身份锚点降为 `PRIOR_WEAK/NONE`；
- 目标QR变为其他ID；
- QR与Mid-360差异超过0.30 m；
- Mid-360数据、机器人遥测或桥超时；
- 预测机器人包络越出有效围栏；
- geofence alarm active；
- VCU急停或碰撞条触发；
- 纵向评分点或横向评分点的yaw相对entry_yaw漂移超过3°；
- 没有满足第9.3节横向证据却出现非零角速度命令；
- 单点或总搜索超时。

## 11. 人员负样本顺序

人员负样本明确放在最后，顺序为：

1. 保守身份门纯单元测试；
2. 现有机器人正样本离线回归；
3. score/API/网页只读验证；
4. 搜索规划器纯测试，包括纵向无角速度合同和横向证据门；
5. 当前QR21无运动score验收；
6. 机器人纵向3 cm、6 cm、9 cm分级移动验证；
7. 仅当纵向验证后能构造稳定横向残差证据，才验证一次90°转向、3 cm横向搬移和转回entry yaw；
8. 全部软件和机器人搜索验证通过后，才采集人员负样本；
9. 用人员样本只调整软关联成本和拒绝报告，不放宽无锚LOST原则。

人员样本阶段机器人保持失能，由人员在不同距离正常走动、停止和弯腰；不要求机器人同时运动。

## 12. TDD与回归要求

身份测试必须覆盖：

- LOST+NONE不初始化任何候选；
- LOST+PRIOR_WEAK不确认ID；
- LOST+PRIOR_STRONG连续5帧才恢复；
- LOST+QR_STRONG连续3帧恢复；
- 人体样式候选进入种子门仍不能在NONE状态接管；
- 连续TRACKING外形突变进入IDENTITY_UNCERTAIN；
- 身份不可信时控制任务零速失能。

score/search测试必须覆盖：

- 当前QR21的高score窗口不运动直接ARRIVED；
- score 0.60–0.70不通过；
- 纵向搜索offset顺序固定，纵向所有决策 `angular.z=0`；
- 横向证据不足时任何非零角速度都失败；
- 横向证据充分时只允许“±90°→平移→恢复entry yaw”序列；
- 任意状态产生非零linear.y/vy或线角速度同时非零时测试失败；
- 速度、半径、yaw漂移、超时边界；
- 任一点达到0.90立即停止；
- 全失败返回最佳点后失能；
- QR ID变化、身份不确定、围栏和VCU故障停止。

完整现有测试不得退化；现有七点静止、动态路线、QR21无运动ARRIVED和正式网页合同均纳入回归。

## 13. 分级现场验收

现场运动必须逐级执行：

1. 机器人保持当前QR21、底盘失能，验证score显示和无运动ARRIVED；
2. 显式使能后仅纵向移动+3 cm，零速失能并核对方向；
3. 验证纵向-3 cm；
4. 扩展到纵向±6 cm；
5. 最后才扩展到纵向±9 cm和完整纵向搜索序列；
6. 只有横向证据门已用真实残差通过，才做一次横向3 cm搬移；
7. 横向3 cm通过后才允许6 cm和9 cm；
8. 人员负样本始终放在最后。

任一级失败，停止升级并保持机器人失能。

## 14. 完成标准

- 无可信身份锚点时不再产生机器人重新关联；
- 人员候选不能在NONE/PRIOR_WEAK状态取得机器人ID；
- 网页实时显示内部x/y/yaw/score和QR freshness；
- 当前QR21在不运动时score窗口通过；
- score低于0.90时先按固定前后offset搜索；
- 纵向搜索全程 `angular.z=0`；
- 横向搜索只有证据门通过才允许旋转，评分前恢复entry yaw；
- 全部运动原语只使用linear.x和angular.z，linear.y/vy恒为0；
- 搜索最大半径不超过0.09 m，线速度不超过0.03 m/s；
- score稳定达到0.90才ARRIVED；
- 失败路径零速并失能；
- 现有测试、围栏、停止和正式live功能不退化；
- 人员负样本在最后完成并形成单独验收报告。
