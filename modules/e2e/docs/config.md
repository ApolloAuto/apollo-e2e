# 配置参考

组件配置是 `conf/*.pb.txt`（proto 在 `proto/e2e_planner.proto`）。
"默认"指 proto 里的默认值，"当前"指 `conf/e2e_config.pb.txt` 的值。

模型自己的配置（`data/flowad.pb.txt` 等）不在这张表里，见对应 planner 的 README。

## 1. 模型与话题

| 字段 | 默认 | 当前 | 说明 |
| --- | --- | --- | --- |
| `model_plugin` | `E2EPlanner` | `FlowADPlanner` | 类名，必须和 `plugins.xml` 里注册的全限定类名对应 |
| `camera_detection.camera_name` | `front_6mm` | `CAM_BACK` | 传给 `DataProvider` 的传感器名。**不参与触发相机的选择**——触发相机固定为后视那一路，见 [runtime.md](runtime.md) 第 2 节 |
| `camera_detection.plugin_param` | — | `e2e/data` + `flowad.pb.txt` | 模型配置的路径和文件名 |
| `camera_detection.frame_id` | — | `LIDAR_TOP` | 检测框所在的传感器坐标系名 |
| `camera_detection.gpu_id` | 0 | 0 | 只对读它的 planner 有效（VAD 不读） |
| `chassis_topic` / `localization_topic` | — | `/apollo/canbus/chassis`、`/apollo/localization/pose` | |
| `routing_response_topic` | `/apollo/raw_routing_response` | `/apollo/routing_response` | |
| `planning_command_topic` / `planning_pad_topic` | — | `/apollo/planning/command`、`/apollo/planning/pad` | |
| 三个输出频道 | — | `/apollo/perception/obstacles`、`/apollo/prediction`、`/apollo/planning` | |

## 2. 相机同步

| 字段 | 默认 | 当前 | 说明 |
| --- | --- | --- | --- |
| `camera_history_depth` | 3 | 3 | 每路 reader 保留几帧；1 = 只用最新帧 |
| `enable_camera_sync_wait` | false | false | 选完帧后是否再轮询等更齐的一帧 |
| `camera_sync_tolerance_ms` | 60 | 60 | 偏差超过它就等 |
| `camera_sync_wait_timeout_ms` | 120 | 120 | 每帧最多等多久 |

这四个都能用环境变量临时覆盖，方便不改配置做 A/B：
`APOLLO_E2E_CAMERA_SYNC=1/0`、`APOLLO_E2E_CAMERA_SYNC_TOL_MS`、
`APOLLO_E2E_CAMERA_SYNC_TIMEOUT_MS`、`APOLLO_E2E_CAMERA_HISTORY_DEPTH`。

把 tolerance 调更严换不到更齐的帧（六路解码本身就差几十毫秒），只是增加等待。

## 3. 转向判定

| 字段 | 默认 | 当前 | 说明 |
| --- | --- | --- | --- |
| `turn_heading_diff_thr_deg` | 45 | 15 | 前视路由的航向差超过它就判左转/右转 |
| `turn_heading_lookahead_m` | 3 | 5 | 沿路由前视多少米算航向差 |

同一转向连续保持时阈值会自动降到 0.65×，防止在阈值附近来回跳。见 [scene_rules.md](scene_rules.md)。

## 4. 轨迹与速度

| 字段 | 默认 | 当前 | 说明 |
| --- | --- | --- | --- |
| `planning_num_output_points` | 60 | 60 | 输出轨迹点数 |
| `planning_trajectory_time_step` | 0.05 | 0.05 | 点间隔（秒） |
| `planning_speed_max_velocity_mps` | 30 | 2.3 | 全局速度上限 |
| `planning_speed_max_acceleration_mps2` | 2.5 | 0.5 | 最大加速度 |
| `planning_speed_min_acceleration_mps2` | -4.0 | -1.5 | 最大减速度（负数） |
| `planning_speed_max_jerk_mps3` | 4.0 | 2.0 | 舒适性目标，**不是硬约束** |
| `planning_speed_max_lateral_acceleration_mps2` | 2.0 | 1.2 | 弯道限速用 |
| `planning_max_kappa` | 0.4 | 未设 | 曲率上限 |
| `planning_max_step_m` | 4.0 | 4.0 | 地图规则里单点最大步长 |
| `planning_lane_pull` | 0.65 | 0.65 | 直行时向车道中心收敛的强度，0~1 |
| `enable_postprocessing` | true | 未设 | false 时跳过地图/障碍物/速度重规划，见 [planning.md](planning.md) |

## 5. 停车行为

| 字段 | 默认 | 当前 | 说明 |
| --- | --- | --- | --- |
| `enable_destination_stop` | true | true | 快到路由终点时发停车轨迹 |
| `destination_stop_hold_distance_m` | 0.5 | 0.3 | 小于这个距离就零速保持 |
| `destination_stop_max_decel_mps2` | 1.5 | 1.5 | 终点减速剖面的减速度（正数） |
| `enable_off_map_stop` | true | true | 车体越出可行驶面就停 |
| `off_map_lane_boundary_margin_m` | 0.2 | 0.2 | 距车道边线的内缩量，越大越早停 |
| `off_map_hdmap_search_radius_m` | 5.0 | 5.0 | 找附近车道的半径 |
| `stop_line_hold_distance_m` | 2.0 | 2.0 | 距停止线多近开始停 |
| `enable_no_routing_hold_stop` | true | true | 没有匹配路由时禁止行驶 |
| `enable_route_departure` | false | true | 空旷直道上的起步辅助 |
| `planning_obstacle_stop_buffer_m` | 2.0 | 3.2 | 障碍物前的停车缓冲 |
| `planning_obstacle_stop_min_confidence` | 0.5 | 0.22 | **只有**置信度不低于它的框能截断轨迹 |
| `planning_obstacle_stop_clear_after_s` | 0.0 | 2.0 | 阻塞框锁定后，要连续这么久没有匹配检测才清除 |
| `enable_obstacle_bypass` | false | true | 允许绕过静止障碍物 |

`planning_obstacle_stop_min_confidence` 和模型配置里的 `score_threshold` 是两件事：
后者决定什么被发布，前者决定什么能让车停下。前者调低不会增加幽灵停车，
但会让弱框也能触发停车，要配合 `planning_obstacle_stop_buffer_m` 一起看。

## 6. 日志与可视化

| 字段 | 默认 | 当前 | 说明 |
| --- | --- | --- | --- |
| `enable_perf_log` | true | true | 每帧一行耗时日志 |
| `module_perf_log_path` | `e2e_log/e2e_module_perf.log` | `e2e_log/…` | |
| `enable_debug_log` | false | **true** | 调试统计和 io dump，开销大。交付或实车前必须改回 false |
| `debug_stats_log_path` | `e2e_log/e2e_debug_stats.log` | `e2e_log/…` | |
| `enable_routing_debug_log` | false | **true** | 路由与转向判定日志。同上，交付前改回 false |
| `online_save_visualization` | false | false | 每帧存可视化图 |
| `image_cpu_threads` | 1 | 1 | OpenCV 单算子线程数，不要调大 |

日志路径都相对工作区根目录，换机器不用改。

## 7. 已经不生效的字段

留着是为了兼容旧配置，代码里不再读：

| 字段 | 编号 | 实际情况 |
| --- | --- | --- |
| `planning_obstacle_corridor_half_width_m` | 50 | 走廊半宽改用车宽/2 加 `off_map_lane_boundary_margin_m` |
| `vehicle_front/back/left/right_edge_to_center_m` | 43~46 | 车身尺寸一律取 `modules/common/data/vehicle_param.pb.txt` |

保留的编号：8~13、20、63~70、72~78（都是删掉的离线图像回放模式）。
