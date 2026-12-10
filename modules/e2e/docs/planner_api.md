# 写 planner 要知道的接口约定

planner 是一个 Cyber 插件，继承 `BaseE2EModel`（`e2e_interface_base/base_e2e_model.h`）。
运行时只调一次 `Step()`，模型内部的打包、时序状态、推理、解码全是私有的。

## 1. 要实现四个方法

| 方法 | 做什么 |
| --- | --- |
| `Init(options, runtime)` | 读模型配置、建 engine、初始化时序状态。失败返回 false，组件启动就失败 |
| `InputSpec()` | 告诉运行时相机数、resize 尺寸、裁剪区域。`Init()` 之后有效 |
| `Step(observation, output)` | 一帧的全部工作。返回 false 时运行时会丢弃输出并发降级停车 |
| `Name()` | 日志用的名字 |

`Init` 的 `runtime` 里带日志路径、转向阈值、离图停车开关等由组件配置传下来的参数，
不要在 planner 里重新读组件配置。

## 2. 输入 `E2EObservation`

| 字段 | 说明 |
| --- | --- |
| `frame` | 相机帧（`CameraFrame*`，`data_provider` 每路一个，数量等于 `InputSpec().num_cameras`）。图像已 resize 到 `resize_w × resize_h`；crop、pad、归一化在 planner 里做。**不要改它**，解码结果只能通过 `E2EPlanOutput` 返回 |
| `routing` | 当前路由，可能为空 |
| `localization` | 与图像时间配对的定位，可能为空 |
| `chassis` | 底盘，可能为空 |
| `command` | 转向命令，由运行时的场景规则算好。planner 只消费，不自己判 |
| `vis` | 离线可视化输入（只读），可为空 |

`frame` 或 `localization` 为空时应当清掉时序状态并返回 false。

## 3. 输出 `E2EPlanOutput`

| 字段 | 说明 |
| --- | --- |
| `objects` | 解码后的障碍物，位置是**传感器轴系**（x 前 y 左）的绝对坐标 |
| `ego_plan` | 自车轨迹，绝对 ego 坐标，时间递增 |
| `command` | 一般原样填回 `observation.command` |
| `agent_future_dt_s` / `agent_future_points` | 预测轨迹的时间网格，**必须显式声明**，没有默认值 |
| `timing` | 各阶段耗时，运行时写日志用 |

`ValidE2EPlanOutput()`（`pipeline/plan_contract.h`）会检查：

- `agent_future_dt_s` 有限且 > 0，`agent_future_points` 在 1~100
- 轨迹至少 2 个点，每个点的 x/y 有限
- 时间严格递增。**唯一例外**是第一个点可以是 `t=0` 的当前状态，此时要求
  x=y=z=theta=0 且 v、a 有限

不通过就发降级停车。所以宁可返回 false，也不要交一个无效轨迹。

## 4. 三条坐标与下标约定

1. **模型轴系 → Apollo 自车轴系**。nuScenes 的 `LIDAR_TOP` 是 x 右 y 前，Apollo 是
   x 前 y 左：`apollo_x = model_y`、`apollo_y = -model_x`、
   `theta_apollo = theta_model - π/2`。
2. **投影矩阵的像素基准**。标定分辨率和实际输入尺寸不同时必须缩放像素行，否则投影点
   会向主点外侧偏。
3. **命令分支下标**。`TurnType` 是 `STRAIGHT=0, TURN_LEFT=1, TURN_RIGHT=2`，但上游
   VAD/FlowAD 训练时的分支顺序是**右、左、直行**。FlowAD 做了显式重映射；VAD 直接拿
   枚举值当下标（`planners/vad/inference/e2e_inference.cc:925`），两套顺序不同，
   接入时必须按样本核对。

## 5. 用引擎

```cpp
auto engine = CreateInferenceEngine(model_info, model_root, gpu_id);
engine->Blob("img")->mutable_gpu_data();          // 图像张量放显存
engine->Blob("timestamp")->mutable_cpu_data()[0] = t;
engine->Infer();
engine->Synchronize();                            // 读输出前必须同步
```

细节（engine 缓存、精度、绑定校验）见 [inference.md](inference.md)。

图像预处理不要各写一份：`planners/common/image_preprocess_gpu.h` 提供 CUDA 版
uint8→float + 归一化 + HWC→CHW + 补零，与 CPU 参考路径位级一致。

## 6. 时序状态的重置责任

planner 自己管时序状态，出现下面情况必须清掉：

- 首帧
- `Step()` 任一步失败（不要留着半更新的状态和下一帧的数据配对）
- 时间戳倒退
- 模型输出出现 NaN/Inf

## 7. 模型特有的修正留在 planner 里

公共转换器（`util/e2e_planning_converter.cc`）是所有 planner 共用的，不要往里加某个模型
的补偿。例如"直行时横向不许有位移"是 VAD 模型自身的行为，写在 `E2EPlanner::Step()` 里；
公共配置里的 `straight_debias_*` 在组件里被硬编码成 false（`e2e_component.cc:1222`），
就是为了不把它施加给 FlowAD。

## 8. 交付清单

1. `planners/<name>/`：`BUILD`（`apollo_plugin` + `apollo_package`）、`plugins.xml`、
   `CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(YourPlanner, BaseE2EModel)`
2. 模型配置 `ModelParam`：`info.inputs/outputs` 的名字、顺序、每一维必须与 ONNX 完全一致，
   全静态 shape，batch 1
3. `InputSpec()` 的相机数、resize、裁剪
4. `tools/check_architecture.py` 通过
5. `tools/run_offline_regressions.sh --gpu` 通过
6. 隔离总线回放，三个输出频道都有消息

第 4~6 步的详细做法见 [onboarding.md](onboarding.md) 和 [../tools/README.md](../tools/README.md)。
