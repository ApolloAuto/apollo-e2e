# 规划链路：模型输出的路径怎么变成 `ADCTrajectory`

两个入口，由 `enable_postprocessing` 选择：

| 值 | 走什么 | 用在哪 |
| --- | --- | --- |
| `true`（默认） | `EgoTrajectoryOutput::BuildWithRoute` → `E2EPlanningConverter::Convert` | 全部实车/CARLA 配置 |
| `false` | `EgoTrajectoryOutput::BuildModelTrajectory`：保留模型自己的采样，只补坐标和缺失的动力学量 | `conf/adversa_config.pb.txt`，用来核对网络原始输出 |

代码：`pipeline/ego_trajectory_output.cc`、`util/e2e_planning_converter.cc`。

这一篇是总览。**每一步具体怎么算**（公式、阈值、失败条件、停车剖面）见
[postprocess.md](postprocess.md)。

## 1. 模式 A：`enable_postprocessing = false`

组件调 `output_.Build(...)`。行为：

- 取 planner 给的全部路点（绝对 ego FLU），变换到世界坐标
- 沿几何弧长累加 `s`
- 用差分补齐缺失的 `theta / v / a / kappa`
- **跳过**地图约束、障碍物走廊、停止线、终点修正、车道变换

仍然生效：Pad STOP、倒车、无路由停车、无效输入降级、`TrajectoryHasNonFinite` 检查。

ADVersa 的 CARLA 插件在这个模式下自己用 iLQR 生成 17 个控制参考状态，公共层不再改几何。

## 2. 模式 B：`E2EPlanningConverter::Convert`

`BuildWithRoute` 先把 `frame_ptr_->trajectory` 抽成 `ego_points`：
`ego_waypoints_are_absolute` 为真时直接用 `x/y`，否则按旧的 nuScenes 增量做 `(y, -x)`。
**少于 2 点直接返回 false**——不会为空结果编一条前进路径。

`Convert()`（`e2e_planning_converter.cc:1770`）的流水线：

| 步 | 做什么 | 关键点 |
| --- | --- | --- |
| 1 | 累加成 ego 系绝对位置（绝对输入则直接取） | 点数不限，有几个用几个 |
| 1b | 低速起步辅助 | 模型路径 < 0.3 m 且直行且 `route_departure_distance_m > 0` 时，沿当前航向生成直线，共 6 段，步长 = 剩余距离/6 |
| 1c | 弯道制动引导 | 车速 ≤ 1.5 m/s 且模型路径能贴合路由曲线时，用曲线做路径并只保留制动能力 |
| 1d | 直行去偏移 | `straight_debias_*`，组件里恒为 false |
| 2 | `ApplyRoadRules` | 曲率限幅、车道中心收敛（`lane_pull`，只在直行时生效）、路径倒退或驶出可行驶走廊就截断 |
| 3 | 三次 B 样条插值到 `planning_num_output_points`（默认 60） | |
| 4 | 三点平滑（端点不动） | 抑制模型噪声 |
| 5 | 逐点航向由中心差分求得，`theta[0] = 0` | 相邻点重合时沿用前一个航向 |
| 6 | 障碍物停车 / 行人让行 / 绕行 / 路由变道 | 见下 |
| 7 | `PlanSpeed` | 起点用实测车速，前后向包络，`stop_at_end` 时末端归零 |
| 8 | `BuildTrajectory` + `SetWindowedKappa` | 曲率用 ±0.5 m 的弦窗口估计，避免极短首段放大航向差 |

转换后 `BuildWithRoute` 还会做两件事：

- 如果没选中绕行、车速 < 0.1 m/s、模型位移 < 0.3 m，就把整条轨迹的速度和曲率归零（贴地静止）
- 检查相邻点的位移和速度积分是否一致，差超过 0.25 m 打一条 `E2E trajectory spacing mismatch`

失败时返回 < 2 点的轨迹并打
`E2E output: converted trajectory has N points (raw=… absolute=… ego_speed=… points_finite=…)`。

### 障碍物停车

`FindObstacleStop()`（`:828`）把每个检测框取到 ego 系，做有向盒与路径的相交，只看
`confidence >= planning_obstacle_stop_min_confidence` 的框。停车距离要扣掉车头长度和
`planning_obstacle_stop_buffer_m`；车头已经重叠的框不再被忽略。

行人让行的特例：车速 ≤ 0.2 m/s 时，在车头前方 2 m 处额外查一次行人，命中就把停车距离置 0，
避免纵向框抖动导致蠕行。

### 绕行与路由变道

`enable_obstacle_bypass` 打开且存在可通行相邻车道时，`SelectObstacleBypass()`（`:1445`）
生成"绕过静止障碍物再回到路由"的候选路径；`SelectRouteLaneChange()`（`:1222`）处理路由
本身要求的变道。两者都要求候选路径通过地图与占用检查，否则：

- 目标车道被占 → 保持源车道中心线（`path_override`），不重用模型路径（它的横向分量可能
  已经指向被占车道）
- 几何无效 → 原地停车

绕行占用检查用 `AppendCoasted(..., for_bypass=true)`，包含补发框——绕行必须更保守。

## 3. 组件在转换之后做的事

顺序不能换（`OnReceiveImage()` 的 `else` 分支，`e2e_component.cc:2257`）：

1. `RetainBlockingObstacle`：把达到置信度门限的阻塞框锁定，短暂漏检期间保留
2. `BuildWithRoute(...)`
3. 构建失败时的原因判定：有障碍物 → `OBSTACLE`；到终点 → `DESTINATION`；否则 `TRAJECTORY_INVALID`
4. 停车原因判定，按代码顺序取第一个命中：off-map → stop line → destination → obstacle
5. 写 `main_decision.stop()` 的 `reason_code` 和 `stop_point`
6. 终点/停止线用 `ApplyDestinationStopProfile`（按距离和减速度做减速剖面）；
   off-map 用 `ApplyImmediateHoldStopProfile`（立即零速）
7. 障碍物在停车缓冲内时额外置 `estop.is_estop`
8. `TrajectoryHasNonFinite` → 立即 hold-stop
9. 写 `/apollo/planning`

## 4. 已知边界

- **速度不是完整规划器**：只做沿路径的一维包络，没有换道代价、没有红绿灯、没有让行规则。
  `planning_speed_max_jerk_mps3` 是舒适性目标，不是硬约束，输出的 `da` 是实际差分。
- **障碍物走廊是车前的简单走廊**，不是沿曲线的扫掠体，也没有动态碰撞检测。
- **模型输出会被重规划**：路径经 B 样条 + 平滑 + 地图规则，速度完全重算。
  校验通过不等于保留了模型预测的速度曲线。
- **地图没加载时**，`ApplyRoadRules` 在有路由的情况下会把路径截成 2 点，导致转换失败。
  这类回放不证明真实 HD-map 规则通过。
- 控制轨迹覆盖 `(planning_num_output_points - 1) × planning_trajectory_time_step` 秒。
  ADVersa 配置用 81 点、间隔 0.05 秒，覆盖 0 至 4 秒；各时刻的车位由速度规划决定。
- 低速起步辅助和弯道制动引导都会**替换**模型路径，只在条件严格满足时触发。

调参入口见 [config.md](config.md)。
