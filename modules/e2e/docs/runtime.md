# 运行时：一帧数据怎么流过整个模块

代码：`e2e_component.cc`。

## 1. 启动顺序（`Init()`，`e2e_component.cc:942`）

顺序不能随便换：

| 步 | 做什么 |
| --- | --- |
| 1 | 读组件配置 `E2EConfig` |
| 2 | `cv::setNumThreads(image_cpu_threads)`：限制 OpenCV **单个算子**的线程数。六路相机已经在外层并行，不限的话 OpenCV 会开满全机线程 |
| 3 | 读日志路径、可视化开关、停车开关等标量配置 |
| 4 | 环境变量覆盖相机同步参数（`APOLLO_E2E_CAMERA_SYNC*`、`APOLLO_E2E_CAMERA_HISTORY_DEPTH`），方便不改配置做 A/B |
| 5 | 决定 TensorRT 精度：没设 `APOLLO_ONNX_TRT_FORCE_FP32` → 设为 `1`；设成空串 → 重写成 `1`（空串在底层等价于 FP16）；其他值 → 尊重外部设置 |
| 6 | `ResolveE2EPipelineTypes()`：解析兼容用的 input/model/output 插件名 |
| 7 | `InitDetector()`：按 `model_plugin` 从 Cyber 插件管理器创建 planner，调 `Init()`，检查 `InputSpec().num_cameras` 与相机 topic 数一致 |
| 8 | `InitCameraFrame()`：建六路 DataProvider、标定、undistort 映射 |
| 9 | `InitListeners()` + `InitTransformWrapper()`：订阅相机/定位/底盘/路由/Pad，建 TF 查询器 |

**改精度必须删 `.trt.engine` 缓存**，见 [inference.md](inference.md)。

## 2. 触发与相机同步

- **触发相机**：`num_cameras == 1` 时用那一路；否则固定用 topic 映射为 `CAM_BACK` 的那一路
  （`e2e_component.cc:805`，即 `/apollo/sensor/camera/rear/image`）。配置里的
  `camera_detection.camera_name` **不参与**这个选择，它只用于 `DataProvider` 的传感器名。
  只有触发相机的 reader 带回调，其余 reader 只缓存历史帧。
  找不到触发相机只警告不失败——但整条链路不会跑。
- **历史深度**：每路 reader 保留 `camera_history_depth` 帧（默认 3）。录包里六路时间戳
  是对齐的，但六路 JPEG 解码完成的时刻会散开几十毫秒，触发时其余相机通常还差一点。
- **选帧**：`SnapshotCameraFrames()`（`:1520`）给每路挑拍摄时间离触发帧最近的一帧。
  触发相机永远用回调里那张，不从队列取——否则下一帧会重复规划同一张图。
- **可选等待**：`enable_camera_sync_wait` 打开后，如果最好的一轮里仍有相机偏差超过
  `camera_sync_tolerance_ms`，就每 1 ms 轮询，直到超时或偏差开始变大（提前退出）。
  保留偏差最小的那一轮，不是最后一轮。
- **陈旧判定**：任何一路与触发帧相差超过 `kCamStaleSeconds = 0.15 s`（`:1512`）就算不可用。

## 3. 定位配对与时间单调

定位 reader 维护一个 3 秒窗口。时间倒退超过 0.5 s 时清空窗口（回放重启或换包）。
位姿非有限的 `LocalizationEstimate` 直接在回调里丢掉，保留上一条。

`OnReceiveImage()`（`:1764`）用**图像时间**（`measurement_time + timestamp_offset`）
在窗口里找时间差最小且小于 0.2 s 的位姿，不是"用最后到达的那个"——JPEG 解码可能比
定位流晚几百毫秒。找不到就降级停车（`LOCALIZATION_INVALID`）。

## 4. 每帧完整流程

```text
相机回调（触发相机）
  ├─ 加锁快照 routing / pad / localization / chassis
  ├─ 六路选帧 SnapshotCameraFrames（+ 可选等待）
  ├─ 并行填图：JPEG/PNG 解码 → undistort → resize → 上传 GPU
  ├─ 倒车检测：速度在航向反方向超过 0.15 m/s 连续 2 帧 → reversing_
  ├─ scene_guard_.Update()：Pad、车辆状态、离图、停止线、路由匹配、转向命令
  ├─ planner_ptr_->Step(observation, &model_output)      ← 模型的全部工作在这一行里
  ├─ ValidE2EPlanOutput(model_output) 校验
  ├─ 算两个位姿：车辆参考位姿（给规划）+ 传感器安装位姿（给检测）
  ├─ ResampleAgentFutures：把预测轨迹重采样到 60 点 × 0.05 s
  ├─ CameraToWorldCoor：检测框 → 世界坐标
  ├─ object_tracker_.Update()：分配 track_id、确认速度
  ├─ 发布副本：ApplyClassAwareNms → AppendCoasted
  ├─ MakePerceptionProtobufMsg → 写 obstacles + prediction
  ├─ Pad STOP / 倒车 / 无路由 → 降级 hold-stop（感知照常发布）
  ├─ BuildWithRoute → 停车原因判定 → 停车剖面 → 写 /apollo/planning
  └─ 性能日志
```

## 5. 两个位姿不能混用

同一个 `msg_timestamp` 要算两个变换（`:2008`）：

| 变换 | 用途 | 来源 |
| --- | --- | --- |
| `lidar2world_trans` | 自车规划轨迹的锚点 | 定位的车辆参考位姿，外推到图像时间 |
| `sensor2world_trans` | 检测框的世界位置 | TF 的传感器（lidar 安装）位姿 |

本车传感器比参考位姿靠前约 0.85 m、高约 1.5 m，两者差约 1.72 m 杆臂。
用参考位姿放检测框，所有障碍物会偏 1.7 m（主要在 z 向）；用传感器位姿放规划轨迹，
整条轨迹会往前挪。

TF 查询开销大：`QueryTrans` 每次查不到都会阻塞 10 ms。没有 `/tf_static` 的录包会每帧
吃一次。现在的做法是缓存首次查到的"传感器相对参考位姿的偏移"（这个偏移是固定的），
查询失败时用 `参考位姿 × 缓存偏移` 构造传感器位姿，并按 1→8 秒指数退避重试。

检测框转到世界坐标时**只取传感器位姿的平移，旋转用自车航向**——解码输出已经是
x 前 y 左的自车轴系，再套 profile 里 LIDAR_TOP 的旋转会把每个障碍物转 90°。

## 6. 降级停车

`PublishDegradedHoldStopTrajectory()`（`:1440`）发一条零速轨迹代替正常规划。
感知和预测照常发布——降级只影响规划。

触发原因（`util/e2e_safety_terminal_log.h` 的 `E2ESafetyStopReason`）：

| 原因 | 什么时候 |
| --- | --- |
| `CAMERA_MISSING` | 某路相机连续缺失超过阈值（`HandleTransientCameraFault`，`:1419`） |
| `CAMERA_FILL_FAILED` | 填图失败 |
| `LOCALIZATION_INVALID` | 配不到定位，或感知消息构造失败 |
| `REVERSE` | 车辆在倒车 |
| `PLANNER_FAILED` | `Step()` 返回 false |
| `TRAJECTORY_INVALID` | 输出没过校验，或轨迹里有非有限值 |
| `PAD_STOP` | 收到 PadMessage STOP |
| `NO_ROUTING` | 开了无路由停车且当前没有匹配路由 |
| `OBSTACLE` | 到障碍物的制动距离不够 |
| `DESTINATION` | 到达路由终点 |
| `OFF_MAP` / `STOP_LINE` | 这两个走正常轨迹 + 停车剖面，不是降级轨迹 |

日志是边沿触发的（`E2ESafetyTerminalReporter`）：原因变化时才打一条，不会每帧重复打印。

## 7. 日志与耗时字段

`enable_perf_log` 打开后每帧一行，四段耗时：

| 字段 | 含义 |
| --- | --- |
| `fill_ms` | 从回调进入到六路填图完成（解码 + 去畸变 + resize + 上传） |
| `plan_ms` | planner 那一次 `Step()` 的全部耗时 |
| `others_ms` | 位姿、跟踪、转换、发布 |
| `total_ms` | 以上三段之和 |

`plan_ms` 里还有 planner 自己填的细分字段（`detail_*`），含义见 [../tools/README.md](../tools/README.md)。
相机同步相关的 `cam_skew_ms` / `cam_sync_wait_ms` / `cam_dt_ms` 也在同一行。

`enable_debug_log` 是另一套（`debug_stats_log_path` 和 io dump），开销大，实车运行时不要开启。
