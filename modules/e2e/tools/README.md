# 离线工具与运行约束

这些工具用于录包回放和合成场景检查，**不是自动驾驶安全认证，也不是闭环测试**。
录包中的相机图像不会随规划/控制改变，因此重发定位、画出轨迹或做固定轨迹的运动学跟踪，
均不算端到端视觉闭环。

## 1. 构建与测试

在工作区根目录执行：

```bash
python3 -I modules/e2e/tools/check_architecture.py
buildtool build -p modules/e2e --gpu
bash modules/e2e/tools/run_offline_regressions.sh
# 有 CUDA 设备时，另外逐元素比对 CPU/CUDA 图像预处理（不加载模型）
bash modules/e2e/tools/run_offline_regressions.sh --gpu
```

| 测试 | 覆盖什么 |
| --- | --- |
| `e2e_converter_regression_test` | 起点速度、曲率、时间单调性、速度/位置积分一致性、重采样后的 `s` 与总长度、加速度边界、真实 jerk 元数据、短路径停车、不可行制动拒绝、世界坐标下的前车停车与车头重叠障碍物 |
| `e2e_object_tracker_test` | 重排、交叉、类型门限、短暂遮挡、不补发幽灵目标、过期、回放倒退、重复时间戳、速度确认/平滑、异常值与几何保持不变；3D Kalman 关联门限（z 分离目标、类别参数、关掉后与旧 xy 关联逐位一致、长序列稳定性）；类别相关 NMS（IoU/中心距、保持顺序、相邻行人/自行车不误删、旋转框、UTM 精度、NaN/空/零尺寸、同分排序与输入顺序无关、coasted 去重） |
| `e2e_pipeline_test` | 源图像几何与张量 padding 区分、模型配置冲突/未知 stage 拒绝、单次 planner Step 的显式结果、空/非有限/非递增结果拒绝、VAD 0.5 s 与 FlowAD 0.05 s future 网格、旧配置兼容、轨迹转换等价和不可行制动拒绝 |
| `e2e_flowad_input_test` / `e2e_flowad_decoder_test` | FlowAD 的输入打包与解码 |
| `e2e_image_preprocess_test`（`--gpu`） | 六路图像预处理的 float 位模式与 CPU 参考一致 |

`check_architecture.py` 另外检查：公共接口不暴露 PackInputs/Infer；组件不加载 input/output
插件、不链接模型；没有重复插件注册；FlowAD 的 config/calibration/image packer/temporal
state/decoder 各自成文件，planner 头文件不重新声明这些职责，也不引用 `planners/vad`
或 VAD 的 `prev_bev`/`can_bus` 状态。

几条使用约束：

- 测试程序不加载 VAD、不发送控制指令。合成坐标不在实际地图上；
  缺省地图未加载的日志不代表实地图检查通过。实地图行为要单独回放。
- **以进程退出码为准**，不能只看到 `PASSED` 就认定成功。运行脚本统一使用安装库及
  日志符号加载顺序。
- 不要把 `bazel-bin` 的 perception 库混到安装库前面。不同 Eigen 编译选项会改变
  `base::Object` 的对齐/布局，可能产生堆越界。安装库使用 AVX 对齐；
  裸 `g++` 的默认选项并不等价于 `buildtool` 构建。
- 测试用假 planner，**不验证真实模型的时序状态故障恢复**。

## 2. 感知诊断开关（仅回放调试，默认关闭）

只在排查检测质量时临时设置，正常跑车不要设置；它们只影响统计输出或显式对照，
不改变默认行为。

| 变量 | 作用 |
| --- | --- |
| `APOLLO_E2E_DECODE_DUMP=<path>` | 逐帧写解码统计：300 query × 10 类网格、每 query 最高类 sigmoid、过阈值/超范围/top-k 截断/最终发布数、每类通过→发布数、被拒样本。`=1` 时写到组件配置的 `debug_stats_log_path` 同目录 |
| `APOLLO_E2E_TRACK_DUMP=<path>` | 逐帧写跟踪计数：检测数、匹配数、新建/过期/coasting 轨迹、速度覆盖、回放倒退重置、重复时间戳、存活轨迹 |
| `APOLLO_E2E_SCORE_THR=<0..1>` | 覆盖 `data/vad.pb.txt` 的 `score_threshold`，只改发布门槛，不能产生模型没提出的检测 |
| `APOLLO_E2E_NO_PREV_BEV=1` | 关闭时序 BEV（每帧 `use_prev_bev=0`），做单帧对照 |
| `APOLLO_E2E_CANBUS_MODE=abs\|ref\|delta_world` | 切换 `can_bus` 编码做对照；默认是 VAD 数据集的相对平移布局 |
| `APOLLO_E2E_LIDAR2IMG_SCALE=<0.1..3>` | 覆盖 `lidar2img` 每个相机矩阵像素行（0、1）的整体缩放。**只在模型配置没有 `camera_projection` 时生效**（走编译期 `kLegacyLidar2Img`，768×432 像素空间，默认缩放 `width_/768`）。当前 `data/vad.pb.txt` 带 `camera_projection`（704×396），缩放是 `width_/704`、`height_/396`，设这个变量会被忽略 |
| `APOLLO_E2E_CORRIDOR_DEBUG=1` | 规划每次因障碍物截断轨迹时打印 `[E2E_CORRIDOR] stop_x=… block_x=… block_conf=…`，用于统计误停和触发框置信度 |
| `APOLLO_E2E_CPU_PREPROCESS=1` | 仅用于对照，走原 CPU 图像归一化/CHW 打包；默认用 CUDA，保持 RGB 顺序、均值/标准差和补零语义不变 |
| `APOLLO_E2E_NO_COAST=1` | 关闭跟踪器的短时补发（coasted）框，做闪烁对照 |
| `APOLLO_E2E_NO_NMS=1` | 关闭发布列表的类别相关 3D 去重 NMS，做重复框对照。只影响发布副本，不影响跟踪输入和停车走廊 |
| `APOLLO_E2E_NO_KALMAN_GATE=1` | 关闭跟踪器的 3D Kalman 关联门限和 Kalman 预测，退回旧的 xy 关联，做 ID 跳变对照 |
| `APOLLO_E2E_GPU_TIMING=1` | 额外记录 `detail_gpu_span`/`detail_image_gpu`（CUDA event 跨度，含提交间隙，不是只有 kernel 的时间）。默认关闭以免引入额外 event 开销 |

`track.jsonl` 的每帧还包含 `coasted`（本帧补发的 coasted 框数）、
`nms_in/nms_out/nms_suppressed`（发布去重前后条数）、`coast_dups`（因与真实框重复而跳过的
coasted 框）、`kalman_rejected`（过了 xy 门限但被 3D 卡方门限拒掉的配对）和 `objs`：
发布对象的 `id/type/sub/x/y/z/conf/coast`，可检查同一 ID 的跳跃、出生时是否已有近邻轨迹
以及类别跳变；这仍然不是人工标注的 ID-switch 真值。

```bash
python3 -I modules/e2e/tools/analyze_track_dump.py track.jsonl
```

会统计 ID 寿命、掉帧间隙（含 1 帧闪烁）、出生点附近已有同类 ID 的比例和类别跳变。

跟踪器只给真实检测分配 ID；检测连续漏 1~2 帧时，`AppendCoasted()` 会把该轨迹按最后观测的
尺寸/朝向补发最多 0.3 秒（需至少 2 次观测，确认速度后才外推中心），只进入发布的障碍物列表，
不进入规划停车走廊，因此不会因为补发框产生幽灵停车。补发框若与同帧真实框重复则被跳过
（`coast_dups`）。

### 跟踪稳定性开关

默认行为（Kalman 关联、双门限、类别相关 NMS、只洗发布副本）的设计说明见
[runtime](../docs/runtime.md)。改行为的开关已在上面的表里，不再重复。

### 解码统计怎么读

`APOLLO_E2E_DECODE_DUMP` 把"模型没提出"和"提出后被我们筛掉"分开：
`range_rejected` 是解码范围门限（nuScenes x∈[-20,20]、y∈[-35,35]、z∈[-10,10]）拒掉的候选，
`truncated` 是 top-k 截断。两者都为 0 时，发布数就等于模型过阈值数——
此时检测数量低是模型 proposal 强度问题，不是解码过滤问题。

```bash
python3 -I modules/e2e/tools/analyze_decode_dump.py <dump>
```

发布与停车的门限是分开的：`data/vad.pb.txt` 的 `score_threshold`（当前 0.3）决定什么被发布到
`/apollo/perception/obstacles`；规划的车前障碍物走廊只接受置信度 >=
`planning_obstacle_stop_min_confidence`（默认 0.5）的框。提高召回不会引入幽灵停车。

## 3. CPU / GPU 性能

- `image_cpu_threads: 1` 限制 **OpenCV 单个算子**的线程数，六路相机仍在外层并行。
  这台机器的 OpenCV 使用 OpenMP，默认会开满所有核，活跃等待导致 CPU 饱和。
  该配置在组件初始化时设置，影响整个进程，所以 e2e 应独立运行于自己的 mainboard。
- RGB 图像保持在 GPU 上，由 CUDA 完成 uint8→float、ImageNet 归一化、HWC→CHW 和 pad；
  不下载 RGB 到 CPU 打包，也不每帧上传约 17.7 MB 的 float 输入。
- TensorRT 执行之后，用阻塞 CUDA event 等完成，CPU 睡眠而非忙等。这依赖当前
  `SingleBatchInference` 的阻塞流/默认流顺序；换成非阻塞流后必须改成显式流/event 交接。
- `e2e_image_preprocess_test` 比较所有输出 float 的位模式，包括六路 640×360→640×384、
  带步长的图像、横/纵补边、不补边、保护区域和非法几何。它证明打包数值一致，
  不证明感知召回或实车安全。

### 分阶段耗时字段

`enable_perf_log` 的每行在 `plan_ms` 后新增这些字段，单位都是毫秒（实际经过的时间，
不是 CPU 时间）：

| 字段 | 含义 |
| --- | --- |
| `detail_image_wall` | planner 自己打包六路图像的总耗时（相机 0 不取像素，只读几何） |
| `detail_image_gpu` | 图像预处理的 CUDA event 跨度；未开 `APOLLO_E2E_GPU_TIMING` 时为 -1 |
| `detail_meta` | canbus / lidar2img / 路由等元数据打包 |
| `detail_enqueue` | `RunEngine()` 在 CPU 侧的耗时（张量交接 + 把任务提交给 TensorRT），不含 GPU 真正算的时间 |
| `detail_gpu_wait` | 提交任务之后，CPU 停下来等 GPU 算完的时间 |
| `detail_gpu_span` | 用 CUDA event 量出的 GPU 侧跨度，含提交和数据传输的间隙，**不是**只有 kernel 执行的时间。未开启时为 -1 |
| `detail_output_fetch` | 把输出张量从显存拷回内存的耗时 |
| `detail_decode` | 300 query × 10 类解码 + 后处理 |

读法：

- `detail_enqueue` 大、`detail_gpu_wait` 小 → 卡在 CPU 侧（张量交接、提交任务）。
- `detail_gpu_wait` 占绝大部分 → 时间花在模型本身，预处理和后处理不是瓶颈；
  这时不要靠 FP16 或跨帧流水去"优化"，那会改变数值和时序语义。
- 比较优化前后只看**同一次录包回放内**的数字。不同次回放之间 CPU 占用波动很大
  （连没改过的 JPEG 解码进程都会大幅波动），拿两次的 CPU% 对比等于比噪声。
- 统计要丢掉开头若干帧（预热），否则首帧建 engine 的时间会污染结果。
- 这些数字是这一次录包在这台机器上的处理耗时，不是实车端到端延迟，
  也不能当别的硬件的承诺。

## 4. 时间域与感知统计

```bash
/opt/apollo/neo/bin/e2e_eval_time SOURCE.record OUTPUT.record.*
python3 -I modules/e2e/tools/summarize_perf.py captured_module_perf.log
```

`SOURCE.record` 提供定位，`OUTPUT.record.*` 是新输出录包；至少录制：

```text
/apollo/planning
/apollo/perception/obstacles
/apollo/prediction
```

规划按 header 的传感器时间排序，感知按 `header.camera_timestamp` 匹配。
回放时消息 header 里写的是当前系统时间，和原录包里的时间差得很远，两者不能混用。

评估内容：

- 0.5、1、2、2.9 秒处的位置纵向/横向误差和速度误差。
- 相邻两帧对**同一个未来绝对时刻**的预测差异，分解为位置、横向、航向变化。
- 相邻轨迹点的实际加速度、实际 jerk、位移与平均速度积分误差。
- 输出帧间隔和超过 0.15 秒的间隔数。它们只是消息覆盖率线索，
  不等于已证明输入掉帧或端到端延迟。
- 所有零速规划数量；初速误差分别给出包含零速规划的总体和非全零速规划子集，
  避免安全停车被当成初速计算错误。
- 感知帧数、检测数、唯一 ID 数、已有跟踪年龄的检测数、同帧 ID 重复数、非有限值、
  跟踪年龄和速度分布。

### 指标解释

- 位置/速度与手动驾驶轨迹的差异是**开环模仿误差**，不是安全性真值。
  安全停车时，规划与继续开车的人工轨迹不同可能正是正确行为。
- 沿用基线的运动帧筛选：未来 2.9 秒的净前向位移 >= 0.5 米，且定位覆盖整个窗口。
  因此不会代表全部静止/倒车帧，也不会评估录包尾部缺失未来的窗口。终端会显示入选数量。
- 不跨越超过 0.2 秒的定位缺口插值。2.9 秒处通常无法计算相邻帧一致性，
  因为上一帧的预测时域不够；`n=0` 不是零误差。
- 感知没有标注真值：唯一 ID、跟踪年龄和合成测试不能替代 precision/recall、
  真实 ID-switch、遮挡恢复的人工标注评估。
- 旧版本 `infer` 在异步提交后结束，GPU 等待落在 `postprocess`；当前版本用阻塞 event，
  `infer` 包含 GPU 完成等待。`preprocess` 现在测 input 插件打包时间，不再固定为 0。
  跨版本比较 `infer + postprocess` 或 `plan_ms`，不能把计时归属变化当成计算提速。
- `total_ms` 是组件处理耗时，不含完整相机采集、传输、控制、执行器链路。
  缺少硬件时间同步时不能声称端到端时延达标。

## 5. FlowAD 模型校验

```bash
# 需要 onnx / numpy；只读校验，不推理、不启动控制。
python3 modules/e2e/tools/check_flowad_model.py \
    modules/e2e/planners/flowad/model/flowad_stage2_fused.onnx
python3 modules/e2e/tools/test_check_flowad_model.py
```

检查器验证 19 输入 / 21 输出的名称、静态形状、类型及 5 个 TopK 的 K、axis、
largest/sorted 和非常量分数输入；输出模型 SHA256，便于比较安装版与源文件。
缺失 TopK（例如旧 Slice 模型）会失败。**结构通过不等于 ORT/TRT 数值等价，
也不代表实景召回率已经达标。**

默认路径只在安装版和源码 `flowad/model/` 中选择；模型缺失或初始化失败会报错，
不会悄悄回退到旧图。隔离对照实验可用 `APOLLO_FLOWAD_ONNX` 显式选择其他模型，
该选择会记录到日志。

转 ONNX 与导出后的改图脚本见 [`onnx_export/`](onnx_export/README.md)。

## 6. 运行约束

- 轨迹从定位参考点与实测速度开始；曲率按弧长窗口估计，避免极短首段放大航向差。
- 速度时域重采样按线性速度积分位置，重建 `s` 和总长度，不向未经检查的末端外推。
- 所有有限路径都保留末端制动包络；不足以从实测速度制动的路径通过输出插件拒绝并发布
  `TRAJECTORY_INVALID` 降级停车。降级零速轨迹是停车请求，不是车辆已经物理停下的声明。
- 前车停车距离扣除车头长度和停车缓冲；车头已重叠的障碍物不再被忽略。
  障碍物走廊仍是简单的车前走廊，不是完整的曲线路径扫掠体/动态碰撞检测。
- 无 routing 时，实测转动仍可选择转弯分支；尚未转动时可沿地图当前车道和唯一后继做前视。
  分叉、死路、匹配不可靠时不猜测后继。它无法替代驾驶意图或 routing。
- 跟踪给真实检测分配 ID、时间和经确认的速度，不移动/平滑真实检测框；短时补发仅用于发布的
  障碍物列表，不进入 e2e 停车走廊。倒车同样运行感知。
- 检测的世界坐标用 TF 传感器位姿；查不到 TF 时用"参考位姿 × 上次成功缓存的参考→传感器偏移"
  代替，偏移按车体安装固定（本车约 1.72 m 杆臂）。若整个录包都没有 `/tf_static`，
  缓存永远不会建立，检测会退回参考位姿，位置偏差就是这段杆臂：此时 z 方向误差约 1.5 m，
  不能当作检测精度问题去看。这类录包只能用于相对位置/跟踪统计，不能用于绝对测距评估。
- `planning_speed_max_acceleration_mps2` 从 2.0 调低为 0.5，属于低速舒适性调参，
  不是模型预测能力提升的证据。
- `planning_speed_max_jerk_mps3` 当前是**未硬约束的舒适性目标**。输出 `da` 为实际差分；
  速度包络切换仍可能有 jerk 尖峰。不能据此声称满足 jerk 限制。
- `enable_no_routing_hold_stop` 是为无 routing 回放保留的开关；
  默认安全门槛不应在实际车辆上关闭。
