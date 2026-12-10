# 场景规则：路由、地图、转向命令与各类停车

`E2ESceneGuard`（`scene/e2e_scene_guard.h`）是**所有 planner 共用**的道路安全层。
一条硬规则：**模型不能自己决定终点、驶出地图、无路由停车**——这些判定只在这里做。

地图细节在 `util/e2e_map.h`（`E2EMap`，实现 `planning::PncMapBase`）。

## 1. 每帧 `Update()` 做什么

顺序（`e2e_scene_guard.cc:120`）：

1. **PadMessage 边沿处理**：只在 action 或 header 变化时才生效。
   `STOP` 置 `pad_stop_active_`；`CHANGE_LEFT/RIGHT` 进手动变道；
   `FOLLOW/RESUME_CRUISE` 解除；`CLEAR_PLANNING` 全部清空。
2. 用定位 + 底盘更新 `VehicleStateProvider`（没有底盘时用定位速度合成一个）。
3. `RefreshOffMapGuard()`：**不依赖路由**，只看车体四角是否越出 HD-map 车道可行驶面。
4. `UpdateStopLine()`：30 m 内找 stop sign，取车头前方 0~20 m、横向 ±4 m 内最近的停止线。
5. 路由无效（空、没有 `road`、waypoint 少于 2 个）→ 清状态返回。
6. 新路由判定 → `map_->UpdatePlanningCommand()`。
7. 车辆与路由匹配（`route_matched_`）：投影到当前车道，横向在 `±(车道宽 + 1.0 m)` 内、
   航向差小于 90°。
8. 转向命令与 `route_curve_`。

## 2. 转向命令（`TurnType`）

有路由时：取 `map_->SampleForwardRoute(16 m)`，在前视距离
`max(turn_heading_lookahead_m, 7.0)` 内找相对起点航向的最大偏角 `heading_diff`。

- `heading_diff > threshold` → `TURN_LEFT`；`< -threshold` → `TURN_RIGHT`
- `threshold = turn_heading_diff_thr_deg`，但**同一转向连续保持时降到 0.65×**（迟滞，防抖）
- 前视采样不足 5 点时退回 `GetForwardHeadingDiffUsingAdcWaypoint`

无路由且 `enable_no_routing_hold_stop = false` 时（只用于回放）：

1. 先看实测横摆角速度：`> 0.05 rad/s` 左转，`< -0.02` 右转，`|wz| < 0.02` 直行
   （进入和退出用不同阈值）
2. 还没转起来时看当前车道唯一后继链的航向差；**分叉或死路不猜**

官方 VAD 用横向距离划分左右转，这里用航向角差，因为实际场景和数据集差别大。

## 3. `route_curve_`：车道保持用的引导曲线

满足以下条件才填：前视采样里 `lookahead+3 m` 内航向变化超过 0.10 rad（或者上一帧有、
这一帧路由变短），并且车辆横向偏移不超过 0.8 m、与入口航向差小于 0.35 rad。

它让转换器在**命令仍是直行**时也沿弯道走，并在低速时只保留制动能力。
这是"模型不转弯但路在弯"时的兜底。

## 4. 各类停车判定

| 判定 | 条件 | 组件里的动作 |
| --- | --- | --- |
| `ShouldStopForOffMap` | `E2EMap::IsOffMapStopRequired()` | 正常轨迹 + 立即零速剖面；原因字符串见 `OffMapStopReason()` |
| `ShouldStopForStopLine` | 停止线距离 ≤ `stop_line_hold_distance_m` | 按距离做减速剖面 |
| `ShouldStopForDestination` | 路由匹配且 `map_->IsStopForDestination()` | 按距离做减速剖面；距离 ≤ `destination_stop_hold_distance_m` 时发 hold-stop |
| `ShouldStopForNoRouting` | 开关打开且未匹配路由 | 降级 hold-stop |
| `ShouldStopForPad` | PadMessage STOP | 降级 hold-stop |

`ObstacleBypassPassage()` 和 `GetRouteLaneChange()` 在上面任一停车条件命中时返回空——
**要停车的场景不允许同时做绕行或变道**。

## 5. 起步辅助（`enable_route_departure`）

解决的问题：从静止起步时模型可能输出近零位移的轨迹，纵向控制器拿不到前进速度参考。

- 新路由且车速 < 0.15 m/s 时 `ArmRouteDeparture()` 记下当前 lane 和 s
- `RouteDepartureDistanceMeters()` 返回剩余可走距离，要求：直行、非 off-map、
  剩余距离 = `min(3.0 m - 已走过, 到终点距离)`、停止线不在剩余距离内、
  前方是净空直路
- 车速超过 1.0 m/s、换 lane、或者走过 3 m 就解除
- 障碍物解除后也会重新起一段

转换器拿到这个距离后沿当前航向生成直线路径，但仍然走完整的地图、障碍物、停止线检查。

## 6. 已知边界

- 没有红绿灯、没有让行规则、没有限速牌识别。
- 停止线只看 stop sign 关联的 `stop_line`，不是完整的停止场景。
- off-map 判定用车体四角对最近车道的可行驶面，车道宽度来自 HD-map；地图没加载时不判定。
- 无路由时的转向推断只是"让模型跑对分支"，不能替代驾驶意图或 routing。
- `route_matched_` 的 1 m joins tolerance 是为"从路边汇入路由"留的，会让贴边行驶也算匹配。
- 变道过程中有一套放宽逻辑（源/目标走廊投影 + 航向差小于 0.45 rad），比正常匹配宽松。

调参字段见 [config.md](config.md)。
