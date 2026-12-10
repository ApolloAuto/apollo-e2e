# VAD planner（`E2EPlanner`，simp_vad）

> **致谢**：结构与实现来自 VAD（ICCV 2023）：
> Bo Jiang, Shaoyu Chen, Qing Xu, Bencheng Liao, Jiajie Chen, Helong Zhou,
> Qian Zhang, Wenyu Liu, Chang Huang, Xinggang Wang.
> *VAD: Vectorized Scene Representation for Efficient Autonomous Driving*.
> [arXiv:2303.12077](https://arxiv.org/abs/2303.12077) ·
> [hustvl/VAD](https://github.com/hustvl/VAD)（Apache-2.0）。
> 权重 `model/simp_vad.sim.onnx`。感谢以上作者的工作。

四个 planner 里最完整的一个：图像打包、`can_bus` 编码、`prev_bev` 时序反馈、
TensorRT 推理、解码、nuScenes→Apollo 坐标变换全在 `Step()` 里。
公共层只提供相机/定位观测，并做跟踪、轨迹转换和安全兜底。

定位：只做部署，不加算法。要改行为优先改配置或公共层，
不要在 `e2e_inference.cc` 里加驾驶逻辑。

## 1. 文件与插件

```text
planners/vad/
  e2e_base/e2e.{h,cc}                    E2E 基类：配置读取、resize 尺寸、类别表、建 engine
  inference/e2e_inference.{h,cc}         E2EPlanner：张量打包/时序/推理/解码
  input/vad_input.{h,cc}                 VadInput：MultiCameraInput 的空壳别名
  trajectory/vad_trajectory_output.{h,cc} VadTrajectoryOutput：EgoTrajectoryOutput 空壳别名
  model/simp_vad.sim.onnx                权重（约 129 MB，不入版本库）
  BUILD, plugins.xml
```

`plugins.xml` 注册三个类，但**只有 `E2EPlanner` 会被运行时当 planner 用**：

| 类 | 基类 | 现状 |
| --- | --- | --- |
| `E2EPlanner` | `BaseE2EModel` | 真正的 planner |
| `VadInput` | `BaseE2EInput` | 兼容旧配置的名字，实现全在 `MultiCameraInput` |
| `VadTrajectoryOutput` | `BaseE2EOutput` | 兼容旧配置的名字，实现全在 `EgoTrajectoryOutput` |

`tools/check_architecture.py` 会检查 FlowAD 与 VAD 互不依赖、`pipeline/` 不含具体模型名、
组件不按模型名分支。加代码时别破坏这三条。

## 2. 模型配置

配置是 `data/vad.pb.txt`（`config_path: "e2e/data"` + `config_file: "vad.pb.txt"`）。
仓库里**没有**加载它的组件配置——现有三份配置分别用 FlowAD / AdversaPlanner /
AdversaCarlaPlanner。要跑 VAD 得自己写一份，把 `model_plugin` 设为 `E2EPlanner`，
`plugin_param` 指向 `e2e/data` + `vad.pb.txt`。

权重查找顺序（`e2e_base/e2e.cc` 的 `Init`）：先找
`modules/e2e/planners/vad/model/<proto_file.file>`，找不到再退回
`GetModelPath(model_info.name())`（读 `APOLLO_MODEL_PATH`）。

### 输入（5 个，名字与顺序不可改）

| 名字 | shape | 怎么填 |
| --- | --- | --- |
| `image` | `[1,6,3,384,640]` | 6 路相机，resize 640×360 后**底部补零**到 384 |
| `lidar2img` | `[1,6,4,4]` | 见第 3 节 |
| `can_bus` | `[18]` | 见第 4 节 |
| `prev_bev` | `[10000,1,256]` | 上一帧的 `bev_embed`，常驻显存 |
| `use_prev_bev` | `[1]` | 首帧 0，之后 1 |

### 输出（8 个）

| 名字 | shape | 用途 |
| --- | --- | --- |
| `bev_embed` | `[10000,1,256]` | 拷回 `prev_bev` |
| `obj_outputs_class` | `[1,300,10]` | 每 query 的 10 类 logit |
| `obj_outputs_coord` | `[1,300,10]` | 3D 框 |
| `obj_outputs_traj_class` | `[1,300,6]` | 6 条候选轨迹的分数 |
| `obj_outputs_traj` | `[1,300,6,6,2]` | 6 条 × 6 点 × 2 |
| `map_outputs_class` | `[1,100,3]` | 地图元素类别 |
| `map_outputs_pts_coord` | `[1,100,20,2]` | 地图折线 |
| `outputs_ego_trajs` | `[1,3,6,2]` | 3 个命令分支 × 6 点增量 |

地图输出只用于可视化和 `map_pass` 统计，**不进规划**——地图约束不来自模型。

## 3. `lidar2img`：两条分支，只有一条在用

`InitProjection()`（`e2e_inference.cc:1107`）：

- **有 `camera_projection`（当前 `vad.pb.txt` 走这条）**：直接用配置里的 6 个 4×4 矩阵，
  按 `camera_detection.channel` 的顺序，像素缩放 `sx = width_/704`、`sy = height_/396`。
  会校验每矩阵最后一行是 `[0,0,0,1]` 且第三行非零，不满足直接 `Init` 失败。
- **没有 `camera_projection`（旧路径）**：用编译期常量 `kLegacyLidar2Img`
  （768×432 像素空间，原始导出顺序），缩放 `width_/768`，此时
  `APOLLO_E2E_LIDAR2IMG_SCALE` 才生效。

两条分支都只缩放像素行（第 0、1 行），不做裁剪偏移——因为图像是**底部/右侧补零**，
内容原点没动。

## 4. `can_bus`：18 维，只影响时序

`CanbusPreprocess()` 先把定位位姿从 Apollo ego2 轴系换到 nuScenes ego1 轴系
（平移/旋转/速度/加速度/角速度都换，四元数也换），再按
`nuscenes_vad_dataset.get_data_info + union2one` 的布局填：

| 下标 | 内容 |
| --- | --- |
| 0–2 | 位置（默认是相对上一帧的增量） |
| 3–6 | ego1 轴系四元数 `qw,qx,qy,qz` |
| 7–9 | 加速度，注意 `[9]` 加了 9.8 |
| 10–12 | 角速度 |
| 13–15 | 速度（只有 `[13]` 有值） |
| 16 | 绝对 yaw（弧度） |
| 17 | yaw 增量（度） |

`APOLLO_E2E_CANBUS_MODE` 做对照：

| 值 | `[0:3]` / `[17]` |
| --- | --- |
| 默认（`delta_rot`） | ego1 轴系帧间增量 / yaw 增量 |
| `delta_world` | 定位轴系帧间增量 / yaw 增量 |
| `abs` | ego1 绝对位置 / 绝对 yaw |
| `ref` | BEVFormer 检测器布局（世界系增量 + 原始 yaw） |

平移在双精度里做完帧间差再转 float——先转 float 会把 UTM 量级坐标量化到约 0.5 m。
NaN/Inf 一律写 0，位置有 NaN 时不更新历史。

**`ref` 模式是已知有问题的**（`e2e_inference.cc:1359` 把 `cb[3..6]` 都写成了 `qw`），
只作对照，不作为参考实现。

`can_bus` 只影响 `prev_bev` 的对齐，**当前帧检测不依赖它**。所以
`APOLLO_E2E_CANBUS_MODE` 改坏了也只表现为时序检测抖动，不会让单帧框整体偏移。

## 5. 时序状态与复位

- `prev_bev` 常驻显存（设备到设备拷贝，约 10 MB），不经内存往返
- `bev_embed` 只取第 0 个元素判 NaN（`ReadBlobFirstElement`），**不**为它把整张量拷回内存
- `bev_embed` 出现 NaN → 打一条 `[E2E_SAFETY]` 并置 `first_frame_ = true`，**不**强制停车
- 任一步失败（`PackInputs` / `Infer`）→ `InvalidateTemporalState()`：
  首帧标志、`can_bus` 历史、显存里的 `prev_bev` 一起清掉。
  绝不把不同帧的 `can_bus` 位姿和 BEV 配在一起
- `APOLLO_E2E_NO_PREV_BEV=1` 每帧发 `use_prev_bev=0`，做单帧对照

## 6. 解码

`DecodeObjectsSigmoidTopK()`（`e2e_inference.cc:764`）：

1. 每 query 取 10 类 logit 的最大值，`sigmoid` 后与阈值比
2. 阈值优先级：`APOLLO_E2E_SCORE_THR` > `vad.pb.txt` 的 `score_threshold`（当前 0.3）
3. 范围裁剪（模型 LIDAR 系）：`x∈[-20,20]`、`y∈[-35,35]`、`z∈[-10,10]`
4. 按分数排序取 TopK，`kObjTopK = 100`
5. 轨迹取 6 条候选里分数最高的一条，6 点写入 `obj->drops`

ego 分支：`outputs_ego_trajs` 是 nuScenes 增量（y 前、x 右），0.5 s 一步，
按 `static_cast<int>(turn_type) * 12` 选分支，累加时转成 Apollo
（`apollo_x += nus_y`、`apollo_y += -nus_x`），`relative_time = 0.5*(i+1)`。
交给公共层前标 `ego_waypoints_are_absolute = true`。

> **命令分支下标**：这里把 `TurnType` 枚举值直接乘 12。上游 VAD 的分支顺序是
> 右/左/直，而 `TurnType` 是 `STRAIGHT=0, TURN_LEFT=1, TURN_RIGHT=2`，两套顺序不同。
> 对不上时表现为"路口走错分支"，不会报错。换模型或重新导出 ONNX 时必须核对。

`Step()` 里还有一条 VAD 专属修正：`command == STRAIGHT` 时把轨迹所有点的 `y` 置 0
（直行不侧移）。这条以前放在公共输出配置里，会连带压平 FlowAD，现在只在这里。

## 7. nuScenes → Apollo 坐标

`Nuscenes2Apollo()` 对 `center`、`camera_supplement.local_center`、`theta`、
`direction`、6 个 `drops` 做同一变换：

```text
apollo_x = nus_y      apollo_y = -nus_x      apollo_z = nus_z
theta_apollo = theta_nus - π/2   （归一化到 (-π, π]）
```

之后组件用 TF 的 `LIDAR_TOP` 位姿把检测送到世界系，见 [runtime](../../docs/runtime.md)。

## 8. 图像打包

`ImagePreprocess()`：DataProvider 给的是 resize 后的内容尺寸（640×360），
底部/右侧补零到 384×640（32 的倍数）。

- 默认走 CUDA（`planners/common/image_preprocess_gpu.h` 的 `NormalizeImageGpu`），
  6 路循环里完成 uint8→float、ImageNet 归一化、HWC→CHW、补零，
  BGR 输入直接按 RGB 平面写出，不分配整帧交换缓冲
- `APOLLO_E2E_CPU_PREPROCESS=1` 切 CPU 参考路径（6 路并行）。CUDA 失败**不会**静默回退，直接报错

## 9. 诊断

| 开关 | 输出 |
| --- | --- |
| `enable_debug_log`（组件配置，默认 false） | `debug_stats_log_path` 每帧一行；`io_dump_default_path` 的 jsonl |
| `APOLLO_E2E_IO_DUMP` / `_PATH` | 覆盖 io dump 开关与路径 |
| `APOLLO_E2E_DECODE_DUMP=<path>` | 解码统计，见 [tools/README.md](../../tools/README.md) |
| `APOLLO_E2E_OBJ_DUMP=<path>` | 模型系（变换前）检测框 jsonl，可直接和激光点云比 |
| `APOLLO_E2E_GPU_TIMING=1` | CUDA event 跨度（含提交间隙，不是只有 kernel 的时间） |
| `enable_routing_debug_log` | 路由/转向判定日志 |

**debug log 开销大**：它会把 `image`、`lidar2img`、`can_bus` 三个输入张量做 `cpu_data()`，
等于每帧把约 28 MB 从显存拷回内存，加上统计和文件 I/O。实车运行时不要开启。

## 相关

- 接口契约：[planner_api](../../docs/planner_api.md)
- 配置字段：[config](../../docs/config.md)
- 轨迹后处理：[planning](../../docs/planning.md)
- 转向命令来源：[scene_rules](../../docs/scene_rules.md)
- 接入新模型：[onboarding](../../docs/onboarding.md)
