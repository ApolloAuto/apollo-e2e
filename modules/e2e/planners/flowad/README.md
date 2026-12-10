# FlowAD planner（`FlowADPlanner`，SparseDrive stage-2）

> **致谢**：模型、张量契约和时序状态设计来自 FlowAD（ICLR 2026）：
> Mingzhe Guo, Yixiang Yang, Chuanrong Han, Rufeng Zhang, Shirui Li, Ji Wan,
> Zhipeng Zhang. *FlowAD: Ego-Scene Interactive Modeling for Autonomous Driving*.
> [OpenReview](https://openreview.net/pdf?id=m4JpoJRgAr) ·
> [AutoLab-SAI-SJTU/FlowAD](https://github.com/AutoLab-SAI-SJTU/FlowAD)（Apache-2.0，
> 上游基于 [SparseDrive](https://github.com/swc-17/SparseDrive)）。
> 权重 `model/flowad_stage2_fused.onnx`（`flowad_stage2.onnx` 为未融合导出，仅对照）。
> 感谢以上作者的工作。

`FlowADPlanner` 在 Apollo 进程内跑 FlowAD stage-2 的 ONNX。它是 VAD 的**同级插件**，
不复用 VAD 的生命周期：一次 `Step()` 自己完成图像/元数据打包、显式时序状态、
TensorRT 推理、状态反馈和解码。公共层只提供相机/定位观测，并做跟踪、
轨迹转换和安全兜底。

定位：这是**模型的忠实部署**，不是新算法。

## 1. 目录与职责

```text
planners/flowad/
  e2e_base/      帧级编排：打包图像 → 打包元数据 → 推理 → 解码 → 回灌状态 → 提交锚点
  inference/     模型配置、engine 创建、张量契约（flowad_model_config / flowad_spec）
  input/         六路相机图像输入与整车标定（lidar2img、裁剪、resize、归一化）
  state/         位姿原点/会话时钟、T_global*、复位策略、10 对 *_out → 输入
  decoder/       det_* / motion_* → Apollo 对象，plan_* → 绝对 6 点自车规划
  model/         ONNX 与 engine 资产
  BUILD, plugins.xml, README.md
```

`flowad:libflowad_model.so` 只注册 `FlowADPlanner`。FlowAD 和 VAD 都用
`common:image_preprocess_gpu` 以及框架的 `engine/` 和 `e2e_interface_base/`，
FlowAD 目标**不依赖** VAD 目标，也不读 VAD 的 `prev_bev` 或 `can_bus` 状态。
轨迹转换是公共运行时工具，不属于模型生命周期。
`tools/check_architecture.py` 会在这三条被破坏时报错。

## 2. 模型与资产

当前生效的模型由 `data/flowad.pb.txt` 指定：

```text
modules/e2e/planners/flowad/model/flowad_stage2_fused.onnx
```

`flowad_stage2.onnx` 是未融合的导出，只用于对照。

查找顺序（`inference/flowad_model_config.cc` 的 `ResolveModelPath`）：
`APOLLO_FLOWAD_ONNX` 显式指定优先并打日志；否则先找安装包里的
`modules/e2e/planners/flowad/model/<proto_file.file>`，找不到再退回源码工作区。
两处都缺失或 engine 初始化失败都直接报错，**不会**自动切到更旧的近似模型。

engine 缓存写在 ONNX 旁边的 `<model>.fp32.trt.engine`，所以模型目录必须可写。
仓库里的 `.trt.engine` 是某台机器的产物（这里是软链到安装目录），不要当交付物，也不要提交。

FlowAD 默认打开 CUDA Graph（`APOLLO_ONNX_TRT_CUDA_GRAPH=1`）；
做和普通 TensorRT 提交的对照时设 `APOLLO_ONNX_TRT_CUDA_GRAPH=0`。
FlowAD 的 builder workspace 默认 8192 MB（`APOLLO_ONNX_TRT_WORKSPACE_MB`），
这是部署默认值，不是"最少需要多少"的证明。

当前导出保留了 **5 个真实按分数选择的 TopK**（K=300/600/67/50/10，K 以常量携带），
TensorRT 8.6 可以直接构建，**不要**再对它做静态 first-K 替换
（`onnx_export/flowad_replace_topk_static.py` 是非等价近似，现在默认报错）。
结构校验：

```bash
python3 modules/e2e/tools/check_flowad_model.py \
    modules/e2e/planners/flowad/model/flowad_stage2_fused.onnx
```

它验证 19 入 21 出的名称/形状/类型与 5 个 TopK 的属性，
**结构通过不等于数值等价或召回达标**。

## 3. 张量契约

19 个输入、21 个输出，除 `ins_period` 和 `ego_period`（int64，TensorRT 按 int32 绑定，
只用数值）外都是 float32。

| 输入 | shape | 从哪来 |
| --- | --- | --- |
| `img` | `[1,6,3,256,704]` | 6 路相机，resize 到 704×396 后裁行 `[140,396)` |
| `projection_mat` | `[1,6,4,4]` | 整车 `lidar2img` 缩放到 704×396 裁剪后的像素空间 |
| `image_wh` | `[1,6,2]` | `(704, 256)`，grid_sample 归一化用 |
| `timestamp` / `prev_timestamp` | `[1]` | 会话开始以来的秒数 |
| `ego_pose` | `[1,18]` | 绝对 ego 位置、FLU 四元数 `(w,x,y,z)`、ego 系速度/加速度/角速度、yaw 弧度、yaw 度；定位 heading 有限时以它为准，否则用 RFU→ENU 四元数兜底；proto 未设的分量（NaN 默认）写 0 |
| `T_global` / `T_global_inv` / `prev_T_global` | `[1,4,4]` | 模型世界系下的位姿 |
| `cached_feature` / `cached_anchor` / `prev_bank_confidence` | `[1,600,*]` | 上一帧的状态输出 |
| `ins_feat_queue` / `ins_anchor_queue` / `ins_period` | `[4,1,900,*]`、`[1,900]` | 上一帧的状态输出 |
| `ego_feat_queue` / `ego_anchor_queue` / `ego_period` | `[4,1,1,*]`、`[1,1]` | 上一帧的状态输出 |
| `prev_ego_status` | `[1,10]` | 上一帧的状态输出（冷启动全零） |

Apollo 消费：`det_cls` + `det_reg` + `det_quality`（框）、
`motion_cls` + `motion_reg`（每个目标的未来）、`plan_cls` + `plan_reg`（自车规划）。
`*_out` 输出是下一帧的时序状态，**设备到设备**直接拷回对应输入，
模型因此闭环运行，不经内存往返。`map_cls` / `map_pts` / `plan_status` 网络会产出但暂未消费。

## 4. 坐标与解码约定

- 模型坐标系是 nuScenes `LIDAR_TOP`：`x` 右、`y` 前、`z` 上。Apollo 激光是
  `x` 前、`y` 左，所以 `apollo_x = model_y`、`apollo_y = -model_x`、
  `theta_apollo = theta_model - π/2`。
- `det_reg` 是**绝对**量（不是相对 anchor 的残差）：
  `[x, y, z, log(size0), log(size1), log(size2), sin_yaw, cos_yaw, vx, vy, vz]`，
  其中 `size0` 沿航向（对应 Apollo `size[0]`）。
- `motion_reg` 是 `[6 模式][12 步][2]` 的逐步偏移，从框中心累加，每步 0.5 s。
- `plan_reg` 是 `[3 命令][6 模式][6 步][2]` 的偏移，从自车原点累加，每步 0.5 s。
  命令顺序是 右=0、左=1、直=2（与 Apollo `TurnType` 相反），适配器按 `turn` 重映射。

`det_cls` 的门限与参考 `SparseBox3DDecoder` 一致：最高类概率 `sigmoid(det_cls)` 达到
`score_threshold`（默认 0.3，可用 `APOLLO_E2E_SCORE_THR` 覆盖）。
`sigmoid(det_quality[:, 0])` 的 centerness 给通过者排序，并成为
`Object.confidence = class_score * quality`，对应参考实现的
"topk → 分数门限 → 乘 centerness"。
所以一个 query 可能类别过关、但融合置信度仍低于下游的
`planning_obstacle_stop_min_confidence`；那个独立的安全门限不会因类别门限而放宽。

## 5. 时序状态

- 冷启动：所有状态张量清零；`prev_timestamp = timestamp - 3 s`，
  让 InstanceBank 的时间掩码（`|dt| <= 2 s`）为假，bank 用默认间隔。
- 每次推理后，10 对 `*_out` 拷进对应输入。任何一个失败都逐张量报错，不静默忽略。
- 复位条件：会话开始、时间戳倒退、间隔超过 2 s（录包边界、回放暂停）。

## 6. 跑起来（只做隔离回放，绝不接控制）

```bash
# 1. 建一次 engine（写到模型旁边）
buildtool build -p modules/e2e --gpu
CYBER_PATH=$APOLLO_HOME/cyber \
APOLLO_CONF_PATH=$APOLLO_HOME:/opt/apollo/neo/share \
GLOG_log_dir=<日志目录> CYBER_DOMAIN_ID=181 \
timeout 3600 mainboard -d $APOLLO_HOME/modules/e2e/dag/e2e.dag -p flowad_init

# 2. 回放录包（不启控制、不接底盘、不接车）
CYBER_DOMAIN_ID=181 python3 -I modules/e2e/tools/replay_record.py <record> <日志文件>
```

诊断：`APOLLO_E2E_TRACK_DUMP`、`APOLLO_E2E_GPU_TIMING`、`APOLLO_E2E_SCORE_THR`、
`APOLLO_FLOWAD_ONNX`，以及每 30 帧一行的
`[FLOWAD] frame=... objects=... best_conf=... cmd=... plan_points=... plan_len_m=...`。
转换器拒绝时会出现 `E2E converter: speed plan produced no points`，
接着 `E2E output: converted trajectory has 0 points` 和降级停车。

## 7. 回放时该期待什么

这些是模型的结构性后果，不是某次运行的测量结果：

- 输出速率受推理限制：一次推理出一条规划，不跳帧。
- 每帧检测数是**场景相关**的，不是召回指标（见第 8 节）。
- 有些帧发布的是降级停车而不是轨迹。当模型预测接近静止、而回放报出非零车速时，
  转换器会拒绝"检查后路径短于当前车速制动距离"的规划。
  这是安全路径按设计工作，不是崩溃。
- 位姿契约只有一条优先级规则：定位 `heading` 有限时优先，否则用 RFU→ENU 四元数转 FLU。
  这样 `ego_pose`、`T_global`、时序锚点和下游轨迹航向在两个字段都存在时仍然一致。

## 8. 已知边界

- 权重在 nuScenes 上训练，实车录包用的是另一套相机（六路、各自内外参和顺序不同）。
  适配器喂的是整车标定，几何自洽，但检测质量**不预期**和 VAD 适配器在这些包上持平。
  第一个里程碑只要求"能运行、能解码、不崩溃"。
- `ego_pose[:3]` 是绝对 UTM，与训练一致。只有 `T_global*` 锚点矩阵减掉第一个位姿，
  因为 float32 在 UTM 量级上会丢约 0.5 m；`ego_pose` 本身保留全局平移。
- Apollo 的 `Point3D` / `Quaternion` 分量在 geometry proto 里默认是 NaN。
  未设的运动分量按训练的 `ego_status` 约定写 0；缺失的 `qw` 在归一化前用
  `sqrt(max(0, 1-qx*qx-qy*qy-qz*qz))` 重建。
- `ego_pose[7:16]` 用定位的加速度、角速度和速度（FLU，缺失分量写 0）。
  `prev_ego_status` 是另一个张量：从零开始，之后由网络的 `prev_ego_status_out`
  设备到设备回灌，不是定位。
- 地图时序状态（`map_*` 记忆）不在 ONNX 导出里，地图头逐帧独立运行。
- 规划是 6 个点、0.5 s 一步（3 s 时域）；下游转换器重采样到配置的 60 点 / 0.05 s。

## 相关

- 接口契约：[planner_api](../../docs/planner_api.md)
- 推理引擎与 engine 缓存：[inference](../../docs/inference.md)
- 轨迹后处理：[planning](../../docs/planning.md)
- 接入新模型：[onboarding](../../docs/onboarding.md)
