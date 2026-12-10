# Apollo `modules/e2e` 架构

本文描述 `modules/e2e` 的运行时结构。模型接入所需的 CUDA、TensorRT、ONNX 版本和验收步骤见 [接入新模型](onboarding.md)。

`E2EComponent` 把对齐的相机和车辆观测交给一个 `BaseE2EModel` 实例。模型插件在一次 `Step()` 中完成输入打包、推理、解码和模型时序状态管理。组件收回解码结果，再完成世界坐标转换、对象跟踪、速度规划、地图和障碍物安全规则以及 Cyber 消息发布。当前配置选择 FlowAD，也可选择 VAD。 [组件源码](../e2e_component.cc) · [模型接口](../e2e_interface_base/base_e2e_model.h) · [当前配置](../conf/e2e_config.pb.txt)

```mermaid
flowchart LR
    CAM["六路相机"] --> OBS["E2EComponent<br/>对齐时间、填充 DataProvider"]
    LOC["定位 / 底盘 / 路由"] --> OBS
    OBS --> SCENE["E2ESceneGuard<br/>计算驾驶命令和道路安全条件"]
    OBS --> STEP["BaseE2EModel::Step<br/>由当前选中的插件实现"]
    SCENE -->|驾驶命令| STEP
    STEP <-->|命名 Blob| TRT["InferenceEngine<br/>SingleBatchInference / TensorRT"]
    STEP --> PLAN["E2EPlanOutput<br/>对象、自车路径、预测时间网格"]
    PLAN --> OBJ["对象坐标转换和跟踪"]
    OBJ --> PUB["发布列表"]
    PUB --> PERC["/apollo/perception/obstacles"]
    PUB --> PRED["/apollo/prediction"]
    PLAN -->|enable_postprocessing=true| CONV["E2EPlanningConverter"]
    PLAN -->|enable_postprocessing=false| RAW["保留模型路点和时间<br/>坐标转换、补齐缺失动力学"]
    RAW --> ADC
    OBJ -->|实测对象| CONV
    SCENE -->|地图、路由和安全条件| OUT["应用规划约束"]
    CONV --> OUT
    OUT --> ADC["/apollo/planning"]
```

## 1. 目录与职责

| 位置 | 当前运行时职责 |
| --- | --- |
| [`dag/`、`conf/`](../dag/e2e.dag) | `mainboard` 加载组件，配置 planner、摄像头、定位、底盘、路由和输出通道 |
| [`e2e_component.*`](../e2e_component.cc) | 消息订阅、时间配对、并行填图、单帧编排、坐标转换、跟踪、降级及消息发布 |
| [`e2e_interface_base/`](../e2e_interface_base/base_e2e_model.h) | 定义 `Init()`、`InputSpec()`、`Step()`、`Name()` 和帧级输入输出 |
| [`engine/`](../engine/inference_engine.cc) | 按 `ModelInfo` 创建推理后端，提供按名访问张量与同步的方法 |
| [`planners/vad/`](../planners/vad/BUILD) 和 [`planners/flowad/`](../planners/flowad/BUILD) | 两个并列的 planner 插件，各自管理模型、标定、输入输出及跨帧状态 |
| [`planners/common/`](../planners/common/image_preprocess_gpu.h) | 可复用的 CUDA 图像归一化、通道布局转换和补边 |
| [`pipeline/`](../pipeline/BUILD) | 解析旧配置，校验 planner 输出、重采样对象预测，提供 `EgoTrajectoryOutput` |
| [`scene/`](../scene/e2e_scene_guard.cc) | 根据定位、车辆状态、地图和路由计算驾驶命令及道路安全条件 |
| [`util/`](../util/e2e_planning_converter.cc) | 地图辅助、对象坐标变换、跟踪和去重、轨迹几何与速度转换 |
| [`data/`](../data/flowad.pb.txt) 和 [`proto/`](../proto/model_param.proto) | 模型配置及定义。组件配置是 `E2EConfig`，模型配置是包含 `ModelInfo` 的 `ModelParam` |
| [`tools/`](../tools/README.md) | 架构检查、离线回归、模型结构检查、录包与诊断 |

`brake_limiter.dag` 单独加载 `BrakeLimiterComponent` 并订阅 `/apollo/control`。上图展示的是 `e2e.dag` 的相机到规划链路。 [独立 DAG](../dag/brake_limiter.dag)

## 2. 启动与依赖

1. `mainboard` 读取 `dag/e2e.dag`，加载 `libe2e_component.so`。`E2EComponent::Init()` 读取组件配置，解析 `model_plugin`。兼容字段 `pipeline.model.type` 也可指定模型。两个字段同时显式填写时必须指向同一个类。 [DAG](../dag/e2e.dag) · [配置解析](../pipeline/pipeline_config.h)
2. `InitDetector()` 通过 Cyber `PluginManager` 加载 `BaseE2EModel`。未带命名空间的类名会补为 `apollo::perception::camera::<类名>`。构建生成的插件索引关联 `plugins.xml`，XML 关联 `.so`、派生类和 `BaseE2EModel`。C++ 注册宏负责让加载后的类可以实例化。 [组件源码](../e2e_component.cc) · [VAD 插件描述](../planners/vad/plugins.xml) · [FlowAD 插件描述](../planners/flowad/plugins.xml)
3. 组件把 `camera_detection.plugin_param.config_path/config_file` 和 `gpu_id` 传给 `planner->Init()`。`config_path: "e2e/data"` 按 `modules/e2e/data` 在 `APOLLO_CONF_PATH` 中解析，随后拼接 `config_file`。planner 读取模型配置并解析 ONNX 路径。`framework: Onnx` 由推理工厂映射到 `SingleBatchInference`。`ModelInfo` 中的名字和形状用于分配 `Blob<float>`，后端加载或构建 TensorRT engine。 [路径解析](../../perception/common/util.cc) · [推理封装](../engine/inference_engine.cc) · [推理工厂](../../perception/common/inference/inference_factory.cc)
4. `Init()` 通过后，组件读取 planner 的 `InputSpec()`，检查相机数与配置列表一致，按 resize 尺寸初始化 `DataProvider`。组件还持有 `EgoTrajectoryOutput`、TF 查询对象和三个 Cyber writer。 [组件源码](../e2e_component.cc) · [组件成员](../e2e_component.h)

| 模型 | `model_plugin` | `config_file` | 模型包 |
| --- | --- | --- | --- |
| FlowAD（当前配置） | `FlowADPlanner` | `flowad.pb.txt` | `planners/flowad/libflowad_model.so`，默认先找安装目录中的 `flowad_stage2_fused.onnx`，工作区文件是第二候选 |
| VAD | `E2EPlanner` | `vad.pb.txt` | `planners/vad/libvad_model.so`，从工作目录下的模型目录找 `simp_vad.sim.onnx`，缺失时走 `APOLLO_MODEL_PATH` 的模型目录查找 |

两个 `.so` 通过插件加载，组件的构建目标依赖公共接口和公共处理单元。`pipeline.input/output` 的旧别名会经过解析和校验，帧处理直接调用 planner 的 `Step()` 和组件持有的 `output_.Build()`。模型预处理和解码属于 planner，公共速度与轨迹转换属于 `EgoTrajectoryOutput`。 [组件构建](../BUILD) · [兼容配置](../pipeline/pipeline_config.h) · [输出转换](../pipeline/ego_trajectory_output.cc)

## 3. 一帧如何进入模型

| 顺序 | 函数 | 数据和判断 |
| --- | --- | --- |
| 1 | `InitListeners()` → `OnReceiveImage()` | 代码以 `/apollo/sensor/camera/rear/image` 为触发通道。其余相机 reader 保留历史帧。相机在模型中的槽位按 `input_camera_channel_name` 的配置顺序排列 |
| 2 | `OnReceiveImage()` | 对有效正时间戳，用触发帧采集时间加 `timestamp_offset` 配对定位缓存，选时间差最小且小于 0.2 秒的样本。扫描历史时会跳过无效时间戳。底盘和路由来自最新缓存 |
| 3 | `SnapshotCameraFrames()` | 固定本次后相机触发帧，为其他相机找采集时间最接近的历史帧。可按配置短暂等待，默认关闭等待。距触发相机超过 150 ms 的图像视为陈旧 |
| 4 | `FillDataProviderFromDriversImage()` | 组件并行填充各路图像，处理解码、可选去畸变和 resize。`InputSpec()` 的尺寸对应 `DataProvider`，模型所需的 crop、pad、归一化和张量布局在 planner 完成 |
| 5 | `E2ESceneGuard::Update()` → `Step()` | 组件从地图、路径和车辆状态计算直行、左转或右转，将 `CameraFrame`、定位、底盘、可用路由与 `command` 放入 `E2EObservation`，调用一次 planner |

当前配置的六槽顺序为 `front → right_front → left_front → rear → left_rear → right_rear`。定位、底盘和路由分别来自 `/apollo/localization/pose`、`/apollo/canbus/chassis` 和 `/apollo/routing_response`。配置存在 `planning_command_topic` 时，组件读取 `/apollo/planning/command` 并使用其中的车道路线。`planning_pad_topic` 可提供停止、恢复巡航和手动变道命令。当前版本不执行停车位命令或靠边停车命令。`InputSpec()` 可以声明相机数量，触发相机和组件中的去畸变标定仍依赖当前布局。`camera_detection.camera_name` 参与初始化 `DataProvider`，触发判断使用的是后相机 topic。 [相机配置](../conf/e2e_config.pb.txt) · [相机订阅与同步](../e2e_component.cc)

## 4. 模型插件和公共推理引擎

| 内容 | VAD | FlowAD |
| --- | --- | --- |
| 帧入口 | `E2EPlanner::Step()`，调用 `PackInputs()` 和内部 `Plan()` | `FlowADPlanner::Step()`，编排 `FlowADInput`、`FlowADTemporalState`、引擎和 `FlowADDecoder` |
| 图像输入 | 六路 640×360，打包时补边到 640×384，写入 `image` | 六路 resize 到 704×396，裁剪行 `[140,396)`，写入 `img` |
| 元数据 | `lidar2img`、18 维 `can_bus`、`use_prev_bev` | `projection_mat`、`image_wh`、`ego_pose`、当前和上一帧的时间及 pose |
| 跨帧模型状态 | `bev_embed` 反馈给下一帧 `prev_bev`，与上一帧 can-bus 位姿配合 | bank、queue、period 和 ego status 共十对绑定反馈。首帧、重复或逆序时间戳、间隔超过 2 秒时触发 reset。步骤失败会作废状态 |
| 自车输出 | `outputs_ego_trajs`，按当前命令取分支并累加为绝对点。现有直行横向修正在 VAD 内 | `plan_cls` 在命令对应的六个 mode 中选一个，再累加对应 `plan_reg`。显式映射 `right=0`、`left=1`、`straight=2` |
| 对象预测网格 | 6 点，0.5 秒间隔 | `Step()` 向公共运行时声明 100 点，0.05 秒间隔 |
| 等待 GPU | VAD 当前用默认流上的 CUDA event 等待推理，依赖现有 CUDA stream 的执行关系 | FlowAD 调用 `engine_->Synchronize()`，等待推理后端的 stream |

模型读取 `engine_->Blob(name)` 访问张量。CPU 元数据通过 `mutable_cpu_data()` 写入，GPU 图像通过 `mutable_gpu_data()` 写入。同步后，decoder 可将输出读到 CPU，或将时序状态直接在 GPU 内复制。`SingleBatchInference` 根据模型路径和精度选取相邻 engine 缓存。没有可用缓存时调用 ONNX parser 和 TensorRT builder。 [VAD 单帧入口](../planners/vad/inference/e2e_inference.cc) · [FlowAD 单帧入口](../planners/flowad/e2e_base/flowad_planner.cc) · [FlowAD 时序状态](../planners/flowad/state/flowad_temporal_state.cc) · [TensorRT 后端](../../perception/common/inference/onnx/onnx_single_batch_infer.cc)

## 5. 模型结果如何变成三路消息

`E2EPlanOutput` 是模型和组件的交接点。`objects` 使用传感器原点、前左上（FLU）的坐标。`ego_plan` 使用车辆参考点、前左上的绝对局部路径点。`agent_future_dt_s` 和 `agent_future_points` 描述对象的 `drops[]` 时间网格，点 `k` 对应 `k × dt`。`ValidE2EPlanOutput()` 检查网格范围和自车路径，自车路径至少两个点，`x/y` 和时间有限，未来采样时间严格递增。允许第一个点是车辆原点的 `t=0` 实测状态，后续点继续使用严格递增的时间。 [模型接口](../e2e_interface_base/base_e2e_model.h) · [运行时检查](../pipeline/plan_contract.h)

```mermaid
flowchart TD
    R["E2EPlanOutput"] --> CHECK["校验自车路径和预测网格"]
    CHECK -->|有效| ITS["对象预测重采样与世界坐标转换"]
    CHECK -->|无效| STOP["以可用位姿生成 hold-stop"]
    ITS --> TRACK["跟踪当前帧实测对象"]
    TRACK --> COPY["发布副本<br/>按类别去重、补发短时失配对象"]
    COPY --> OBS["PerceptionObstacles"]
    COPY --> PRED["PredictionObstacles"]
    TRACK --> CORRIDOR["规划行驶走廊<br/>使用当前帧实测对象"]
    CHECK -->|enable_postprocessing=true| CORRIDOR
    CHECK -->|enable_postprocessing=false| RAW["保留模型采样<br/>坐标转换、补齐缺失动力学"]
    RAW --> PLAN
    CORRIDOR --> CONV["地图约束、路径重采样、速度规划"]
    CONV --> GUARD["场景安全逻辑"]
    GUARD --> PLAN["ADCTrajectory"]
    STOP --> PLAN
```

| 发布通道 | 消息类型 | 组成 |
| --- | --- | --- |
| `/apollo/perception/obstacles` | `PerceptionObstacles` | 世界坐标下的对象框及跟踪 ID |
| `/apollo/prediction` | `PredictionObstacles` | 同一份对象发布列表及每个对象的一条离散轨迹。当前配置默认输出 60 点，0.05 秒间隔 |
| `/apollo/planning` | `ADCTrajectory` | 模型提供路径几何，转换器结合车辆速度、地图和实测障碍物生成速度及轨迹，组件再应用终点、停止线和安全停车条件 |

坐标转换区分两个原点。自车规划以定位的车辆参考位姿为基准。对象使用传感器位置，并在自车位姿有效时沿用自车朝向，因为 decoder 已把对象旋转到 FLU 轴。TF 查不到时会尝试上次缓存的安装偏移，再退到车辆参考位姿。在最后一种情况下，障碍物绝对位置会带上传感器安装偏移误差。 [坐标变换及发布](../e2e_component.cc) · [对象几何变换](../util/e2e_object_transform.h)

公共转换器从自车轨迹提取 `x/y`，执行行驶走廊障碍物截断、地图约束、插值和速度计算。当前帧实测对象用于跟踪和走廊安全检查。按类去重和短时补发作用于感知及预测的发布列表。 [公共转换](../util/e2e_planning_converter.cc) · [对象跟踪和去重](../util/e2e_object_tracker.h)

`E2EConfig.enable_postprocessing` 默认为 `true`，执行以上公共轨迹后处理。设为 `false` 时，`EgoTrajectoryOutput` 保留 planner 的路点、时间和已有动力学字段，将自车 FLU 位姿转换为世界坐标，累计几何距离 `s`，用差分补齐缺失的航向、速度、加速度、曲率等字段。组件跳过地图、障碍物、停止线、终点修正和车道变换。手动 STOP、倒车、按原配置启用的无路由停车及无效数据降级仍生效。ADVersa 的独立配置关闭公共后处理，供核对八个网络输出。CARLA 配置默认开启，关闭后由模型插件按 HUGSIM 的跟踪方式生成 17 个控制参考状态。 [配置定义](../proto/e2e_planner.proto) · [两种输出路径](../pipeline/ego_trajectory_output.cc) · [ADVersa 运行说明](../planners/adversa/README.md)

## 6. 失败路径与状态归属

| 触发 | 源码中的行为 |
| --- | --- |
| 相机时间重复或逆序 | `OnReceiveImage()` 跳过本次。某些录包切换会先被组件过滤，因此模型内部的 reset 条件不能替代组件层的时间边界 |
| 相机缺帧、陈旧、解码失败或无匹配定位 | 相应连续故障计数达到三次时尝试发布 hold-stop。前两次跳帧 |
| planner `Step()` 返回失败，或 `E2EPlanOutput` 无效 | 进入降级规划分支。本帧在正常感知、预测消息发布之前退出 |
| 倒车或轨迹转换失败 | 此时感知和预测已经发布，规划尝试发送 hold-stop |
| 离开道路、无路由、停止线或到达终点 | 正常转换路径按代码顺序选择停车条件。无路由停车由配置控制，当前配置为关闭 |
| 降级时位姿不可用 | 先用最新定位，失败时用最近一次有效的停车位姿，两者都缺失时跳过本次 hold-stop 发布 |

组件负责消息缓存、时间配对、对象跟踪和场景规则。planner 负责模型内部的历史状态。TensorRT backend 负责执行上下文、stream、Blob 及 engine 缓存。`Step()` 完成后才运行公共输出校验，模型时序更新与三路消息发布分属不同调用阶段。 [组件单帧处理](../e2e_component.cc) · [场景规则](../scene/e2e_scene_guard.cc)

## 7. 接入第三个模型时的实际边界

常规 camera E2E 模型的改动落在自己的 `planners/<model>/`、`data/<model>.pb.txt` 和运行配置。planner 需要把 `CameraFrame` 和车辆观测翻译成 ONNX 输入，再把命名输出翻译成 `E2EPlanOutput`。如果模型输入、输出和传感器布局均落在现有接口内，两个示例共用的组件与推理引擎即可继续使用。 [模型插件接口](../e2e_interface_base/base_e2e_model.h) · [操作步骤](onboarding.md)

| 当前实现 | 对接入的影响 |
| --- | --- |
| 开启后处理时，`EgoTrajectoryOutput` 将 `ego_plan` 提取为 `x/y` 输入，关闭时保留 planner 交付的全部采样 | 至少需要两个时间严格递增的绝对 ego-FLU 路点。零时刻只允许出现在首点，需显式给出局部原点、零航向、有限速度和加速度。 [输出适配](../pipeline/ego_trajectory_output.cc) · [转换器](../util/e2e_planning_converter.cc) |
| 公共推理接口以 `Blob<float>` 暴露绑定，后端按名、方向、绑定维度和字节数检查，配置的逐轴尺寸与 dtype 仍需核对 | 元素总量相同的维度交换可以通过字节检查。FlowAD period 的整型绑定属于模型特例。 [推理接口](../engine/inference_engine.h) · [绑定检查](../../perception/common/inference/onnx/onnx_single_batch_infer.cc) |
| Apollo wrapper 的 `Infer()` 调用底层 `void Infer()`。TensorRT enqueue 失败由底层记录日志 | wrapper 的 `true` 只表示底层调用已发起。`Synchronize()` 检查的是 stream 同步状态，不能单独证明 enqueue 成功。 [推理封装](../engine/inference_engine.cc) · [底层 enqueue](../../perception/common/inference/onnx/onnx_single_batch_infer.cc) |
| 组件负责时间过滤，planner 负责自己识别时序不连续，公共接口只有 `Init()` 和 `Step()` 等生命周期方法 | 回放切换应显式检查组件是否放行新时间戳，以及 planner 是否启用首帧状态。VAD 的 `prev_bev` 和 FlowAD bank 的重置行为分别以各自源码为准。 [组件时间过滤](../e2e_component.cc) · [模型接口](../e2e_interface_base/base_e2e_model.h) |
| routing 命令经公共组件生成，模型分支索引经 decoder 映射 | FlowAD 有显式映射。VAD 当前按 `TurnType` 下标选分支，导出图语义仍需用直行、左转、右转样本核对。 [VAD 解码](../planners/vad/inference/e2e_inference.cc) · [FlowAD 解码](../planners/flowad/decoder/flowad_decoder.cc) |

阅读源码时从 `InitDetector()` 和 `OnReceiveImage()` 入手，沿 `base_e2e_model.h` 的两个数据结构进入选中的 planner。跟踪输出问题时再看 `ValidE2EPlanOutput()`、TF 转换、`MakePerceptionProtobufMsg()` 和 `EgoTrajectoryOutput::Build()`。部署时用 `check_architecture.py` 检查依赖与插件边界，用 `run_offline_regressions.sh --gpu` 检查公共逻辑、FlowAD 输入及解码、CUDA 预处理。整图推理和三路消息仍由目标环境下的构建与录包验证覆盖。 [架构检查](../tools/check_architecture.py) · [离线验证](../tools/run_offline_regressions.sh)
