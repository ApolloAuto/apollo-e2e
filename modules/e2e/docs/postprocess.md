# 后处理：从模型路径到 `ADCTrajectory`

planner 交出来的只是一串 ego 系路点。真正决定"车怎么走"的是后处理：
地图规则、障碍物、速度、曲率、停车剖面全在这一层。
`docs/planning.md` 讲的是有哪几种模式、整条链路长什么样；这一篇讲**每一步具体怎么算**。

代码：`pipeline/ego_trajectory_output.cc`、`util/e2e_planning_converter.cc`、
`e2e_component.cc` 的转换后段。

## 1. 调用链

```text
E2EComponent::OnReceiveImage()
  ├─ output_.BuildWithRoute(...)            pipeline/ego_trajectory_output.cc:179
  │    ├─ enable_postprocessing=false → BuildModelTrajectory()   只补坐标和缺失的动力学量
  │    └─ enable_postprocessing=true  → E2EPlanningConverter::Convert()  本文主体
  │         └─ BuildTrajectory() → PlanSpeed() → SetWindowedKappa()
  ├─ 失败原因判定 / 停车原因判定 / 停车剖面
  └─ planning_writer_->Write()
```

旁路：`PublishDegradedHoldStopTrajectory()`（`e2e_component.cc:1440`）在 planner 失败、
输入无效、Pad STOP、倒车、无路由等情况下直接发一条零速轨迹，**不经过**本文的流水线。

## 2. 输入：`ego_points`

`BuildWithRoute()` 从 `frame_ptr_->trajectory` 抽点（`ego_trajectory_output.cc:202`）：

- `ego_waypoints_are_absolute=true` → 直接取 `x/y`
- 否则按旧的 nuScenes 增量做 `(y, -x)`

**少于 2 点直接返回 false**（`:203`），不会为空结果编一条前进路径。
所以 `Convert()` 里"0 点 → 6 段直线"的分支只在直接调用转换器（测试）时才会走到。

`Convert()` 开头的拒绝条件（`e2e_planning_converter.cc:1795`）：
`ego_speed` 非有限、`lidar2world` 有非有限元素、`num_output_points < 2`、
任一输入点非有限 —— 都清空轨迹并打一条 warn。

## 3. 路径阶段

### 3.1 锚定

第 0 点是当前车辆位姿，模型点从第 1 点开始。绝对输入直接用，增量输入逐点累加
（`:1811`）。**模型给几个点就用几个点**，不做截断。

### 3.2 低速起步辅助（`route_departure`）

同时满足才触发（`:1838`）：

- 模型路径总长 < 0.3 m，且所有点 `x∈[-0.1, 0.5)`、`|y| < 0.3`
- 命令是直行、车速 < 1.0 m/s
- 速度规划开着、`route_departure_distance_m > 0`、有路由车道和障碍物列表

触发后路径被替换成沿当前航向的 6 段直线，步长 = 剩余距离 / 6，
并把终点约束设成"剩余距离处停车"。它解决的是"起步时模型给近零位移，
纵向控制器拿不到前进速度参考"。

另有 `APOLLO_E2E_BOOTSTRAP_FORWARD` 控制的兜底：模型路径 < 0.5 m 时生成
6 段直线（步长 `max(车速*0.5, 0.5)`）。默认关闭。

### 3.3 弯道制动引导（`GuidePathOnCurve`，`:740`）

车速在 0.05~1.5 m/s、有 `route_curve` 和路由车道、且不是起步辅助时尝试：

- 模型路径允许一段不超过 0.30 m 的后退前缀（VAD 低速会这样）
- 用路由曲线做路径，起点用实测位姿和航向，4 m 内平滑收敛到车道中心
- 模型路径不足 `v²/(2a) + 0.02 m` 时只保留制动能力（`braking_only`），
  速度上限再压到当前车速

命中后**跳过** `ApplyRoadRules`（`:1901`），因为路径已经是路由曲线。

### 3.4 直行去偏移（默认关闭）

`straight_debias_enable` 打开且命令直行时，把 `abs_y` 整体乘 `1 - strength`
（`:1894`）。组件里恒为 false（`e2e_component.cc:1222`），因为它是某个导出模型的特性。

### 3.5 `ApplyRoadRules`（`:589`）

逐点做三件事：

| 做什么 | 细节 |
| --- | --- |
| 曲率限幅 | 相邻点航向差被夹到 `max_kappa * min(step, max_step_m)`；`max_kappa` 取配置与车辆参数里更小的那个 |
| 车道中心收敛 | 只在直行且有路由车道时生效。权重 `lane_pull * min(1, 已走距离/2 m)`，2 m 内渐入，避免路径前端突然横跳 |
| 走廊截断 | 路径倒退超过 0.05 m、匹配不到路由车道、或横向越出车道超过 1.0 m，就在该点截断 |

匹配车道时先按航向差（< 1.2 rad）过滤，再在 8 m 内找投影，按
"越界量、横向偏移、航向差"排序取最优。

**地图没加载但有路由时**（`:599`），路径被截成 2 点并返回 true，
后续样条插值会让转换失败——这类回放不证明真实 HD-map 规则通过。

## 4. 几何阶段

| 步 | 做什么 |
| --- | --- |
| 三次 B 样条 | 均匀 clamped 三次 B 样条，重采样到 `planning_num_output_points`（默认 60）点（`:336`） |
| 三点平滑 | `0.25/0.5/0.25`，端点不动（`:1916`） |
| 航向 | 中心差分；相邻点重合时沿用前一个；**`theta[0] = 0`**（`:1946`） |

`theta[0]=0` 是 ego 系约定：首点航向就是当前航向，世界系旋转在 `BuildTrajectory` 里加。

## 5. 障碍物与机动

### 5.1 `FindObstacleStop`（`:828`）

1. **置信度门限**：普通检查用 `obstacle_stop_min_confidence`；
   绕行检查用 0（绕行必须对弱框也留空）。
2. **未来位置**：有 `drops` 时取未来 1.2 s（绕行 3.0 s）内的点，每个点都作为一个有向盒；
   没有 `drops` 的运动目标按速度外推 `0.5 * horizon`，并把半长/半宽按外推量放大。
3. **自车盒**：前 = `车头长度 + 停车缓冲`，后 = `车尾长度`，半宽 = `走廊半宽`。
4. **扫掠**：每个采样段按航向变化切成不超过 0.05 rad 的子段，
   用分离轴求自车盒与目标盒的进入比例，取最早接触点。
   子段内再加 `角半径 * 转角/2` 的 padding，保证旋转中不会漏检。
5. 返回 `接触距离 - 停车缓冲`。

行人特例：车速 ≤ 0.2 m/s 时，在车头前方 2 m 处额外查一次行人，
命中就把停车距离置 0（`:2003`），避免纵向框抖动导致蠕行。

### 5.2 绕行与路由变道

- `SelectObstacleBypass()`（`:1445`）：生成"绕过静止障碍物再回到路由"的候选路径，
  速度上限 1.8 m/s。
- `SelectRouteLaneChange()`（`:1222`）：处理路由本身要求的变道。

两者都要求候选路径通过地图与占用检查。失败时：

| 情况 | 处理 |
| --- | --- |
| 目标车道被占 | 保持源车道中心线（`path_override`），**不重用模型路径**（它的横向分量可能已经指向被占车道） |
| 几何无效 | 原地停车（调用方发降级 hold-stop） |
| 变道完成 | 末点速度 > 0.1 或已到终点 → 清空机动状态；否则下一帧继续 |

绕行占用检查用 `AppendCoasted(..., for_bypass=true)`，包含补发框——绕行必须更保守。

## 6. 速度阶段 `PlanSpeed`（`:390`）

上界 `v_upper` 由四项取最小：

| 来源 | 公式 |
| --- | --- |
| 全局限速 | `speed_limit`（绕行 1.8、起步 0.8、弯道 2.3，其余取配置） |
| 超速恢复 | 当前车速超限时不直接砍，按 `a_brake` 在后续距离内收回到限速 |
| 终点约束 | `sqrt(2 * decel * 剩余距离)` |
| 曲率 | `sqrt(横向加速度上限 / |kappa|)` |

然后：

1. `v[0]` = 实测车速（起步辅助关闭时；打开时取 `max(实测, 0.5)`）
2. **前向**：`v[i] = min(v_upper[i], sqrt(v[i-1]² + 2*a_acc*ds))`
3. **后向**：从末点往前，`v[i-1] = min(v[i-1], sqrt(v[i]² + 2*a_brake*ds))`
4. 若路径总时间小于输出网格长度（`dt*(N-1)`），把末点归零再后向传播一次，
   避免"检查过的几何已经走完、还在按网格外推"
5. **可行性检查**：`v[0]² > v[1]² + 2*a_brake*ds[1]` → 清空点集，
   `BuildTrajectory` 返回 false，组件发 `TRAJECTORY_INVALID` 降级停车。
   宁可停车，也不伪造初速
6. 逐点算 `dt = ds / v_avg`、`a`（夹在配置加速度边界内）、`da`（夹在舒适性目标内）
7. **重采样**到 N 个等时间网格点：段内速度线性、位置按 `0.5*(v0+v)*t` 二次插值，
   再重算 `s`，`da` 用实际差分（不是夹过的值）

`planning_speed_max_jerk_mps3` 只影响元数据里的 `da` 夹取，**不约束运动**；
输出 `da` 是实际差分，包络切换处仍可能有尖峰。

## 7. 装配 `BuildTrajectory`（`:1702`）

- 每个点变换到世界系，`theta = lidar_yaw + heading`，`s` 按世界系弧长累加
- 终点约束：`length >= remaining` 时把该点钉在终点（按比例插值），
  并置 `stop_at_end=true`，后续重复点由后向速度传播归零
- `SetWindowedKappa()`（`:287`）：用前后各约 0.5 m 的弦估计曲率，
  弦长不足 0.1 m 的点沿用邻点；端点向内复制。
  这样极短首段不会把航向差放大成巨大曲率
- 最后调 `PlanSpeed`，返回 `!points.empty()`

## 8. 组件侧：转换之后（`OnReceiveImage()` 的 `else` 分支，`e2e_component.cc:2257`）

顺序不能换：

| # | 做什么 |
| --- | --- |
| 1 | `RetainBlockingObstacle()`：把达到停车置信度的阻塞框锁定，短暂漏检期间保留（`:1652`） |
| 2 | `BuildWithRoute(...)` |
| 3 | 构建失败的原因判定：有障碍物 → `OBSTACLE`；到终点 → `DESTINATION`；否则 `TRAJECTORY_INVALID` |
| 4 | 停车原因判定，按代码顺序取第一个命中：**off-map → stop line → destination → obstacle** |
| 5 | 写 `main_decision.stop()` 的 `reason_code` 和 `stop_point` |
| 6 | 终点/停止线用 `ApplyDestinationStopProfile()`；off-map 用 `ApplyImmediateHoldStopProfile()` |
| 7 | 障碍物在停车缓冲内（距离 ≤ 1e-6）时额外置 `estop.is_estop` |
| 8 | `TrajectoryHasNonFinite()` → 立即 hold-stop |
| 9 | 写 `/apollo/planning` |

`RetainBlockingObstacle()` 的匹配规则：同 `track_id`，或中心距 < 1.25 m，
或同子类且 3D IoU ≥ 0.25。判定"已通过"用
`前向投影 + 目标半径 < -车尾长度 - 1.0 m`。行人会在持续漏检时一直保留。
只有"车已停稳 + 观测同步 + `clear_after_s > 0`"时才允许清除证据。

两种停车剖面：

| 函数 | 行为 |
| --- | --- |
| `ApplyDestinationStopProfile()`（`:323`） | 按 `sqrt(2*decel*剩余)` 给每点限速；只有被制动曲线真正限制的点才禁止加速；距离 ≤ hold 距离时整条归零 |
| `ApplyImmediateHoldStopProfile()`（`:180`） | 保留空间路径，速度和曲率全部归零，让控制沿已发布的几何刹停 |

## 9. 降级 hold-stop 旁路

`PublishDegradedHoldStopTrajectory()`（`:1440`）：

- 用当前定位位姿建 `num_output_points` 个重合点（`BuildStationaryHoldTrajectory`，`:276`），
  时间网格照常递增，`total_path_length = 0`
- 当前位姿无效时复用上一次有效位姿；从来没有有效位姿就只打日志、不发消息
- `NO_ROUTING` / `OBSTACLE` / `TRAJECTORY_INVALID` 会置 `estop`
- 按原因写 `reason_code`，填 `stop_point`，然后发消息

**降级零速轨迹是停车请求，不是车辆已经物理停下的声明。**

## 10. 调参入口

| 配置 | 作用 | 默认 / 当前 |
| --- | --- | --- |
| `planning_num_output_points` | 输出点数 | 60 / 60 |
| `planning_trajectory_time_step` | 点间隔（秒） | 0.05 / 0.05 |
| `planning_speed_max_velocity_mps` | 全局速度上限 | 30 / 2.3 |
| `planning_speed_max_acceleration_mps2` | 最大加速度 | 2.5 / 0.5 |
| `planning_speed_min_acceleration_mps2` | 最大减速度（负数） | -4.0 / -1.5 |
| `planning_speed_max_jerk_mps3` | 舒适性目标，**非硬约束** | 4.0 / 2.0 |
| `planning_speed_max_lateral_acceleration_mps2` | 弯道限速 | 2.0 / 1.2 |
| `planning_max_kappa` | 曲率上限（与车辆参数取小） | 0.4 / 未设 |
| `planning_max_step_m` | 单点最大步长 | 4.0 / 4.0 |
| `planning_lane_pull` | 直行时向车道中心收敛强度 | 0.65 / 0.65 |
| `planning_obstacle_stop_buffer_m` | 障碍物前停车缓冲 | 2.0 / 3.2 |
| `planning_obstacle_stop_min_confidence` | **能截断轨迹**的最低置信度 | 0.5 / 0.22 |
| `planning_obstacle_stop_clear_after_s` | 阻塞框锁定后的清除等待 | 0.0 / 2.0 |
| `enable_obstacle_bypass` | 允许绕行 | false / true |
| `enable_route_departure` | 空旷直道起步辅助 | false / true |
| `enable_postprocessing` | false 时跳过本文全部内容 | true / 未设 |

全部字段的说明见 [config.md](config.md)。

## 11. 已知边界与常见误判

- **模型输出一定会被重规划**：路径经样条 + 平滑 + 地图规则，速度完全重算。
  校验通过不等于保留了模型预测的速度曲线。
- **速度是沿路径的一维包络**，没有换道代价、红绿灯、让行规则。
- **障碍物走廊是车前的简单走廊**，不是沿曲线的扫掠体，也没有动态碰撞检测；
  未来点只是把当前框平移到预测位置。
- **地图没加载时**，有路由的路径会被截成 2 点导致转换失败。
- **`E2E trajectory spacing mismatch`** 是相邻点位移与速度积分差超过 0.25 m 的告警，
  说明几何和时间网格不自洽，不必然导致停车。
- **`speed plan produced no points`** 后面通常跟着
  `converted trajectory has 0 points` 和降级停车：模型给的路径短于当前车速的制动距离。
  这是安全路径按设计工作。
- **`planning_obstacle_stop_min_confidence` 调低不会增加幽灵停车**（发布门限是另一个），
  但会让弱框也能触发停车，要配合停车缓冲一起看。
- 起步辅助和弯道制动引导都会**替换**模型路径，只在条件严格满足时触发。

## 相关

- 两种模式与链路总览：[planning.md](planning.md)
- 场景规则（路由、转向、各类停车判定）：[scene_rules.md](scene_rules.md)
- 接口契约：[planner_api.md](planner_api.md)
- 日志字段与耗时：[../tools/README.md](../tools/README.md)
