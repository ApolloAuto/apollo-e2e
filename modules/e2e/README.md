# modules/e2e：相机端到端驾驶

把多路相机图像变成 Apollo 的三路消息：`/apollo/perception/obstacles`、
`/apollo/prediction`、`/apollo/planning`。

它不是"一个模型"，而是**一个公共运行时 + 四个可插拔 planner**：

- **公共运行时**（本目录根部的 `e2e_component.*`）：订阅 Cyber 消息、把六路相机对齐到
  同一时刻、和定位配对、把检测框转到世界坐标、给目标分配跟踪 ID、查地图和路由做安全
  判定、出问题时降级停车、发布消息。
- **planner**（`planners/<name>/`）：一个模型从输入打包、时序状态、推理到解码的完整
  生命周期。运行时只调用一次 `planner->Step(observation, &output)`，不知道模型内部
  长什么样。

## 我该看哪一篇

| 我想… | 读这篇 |
| --- | --- |
| 弄清一帧数据怎么流过整个模块 | [docs/runtime.md](docs/runtime.md) |
| 写一个新 planner，要知道的接口约定 | [docs/planner_api.md](docs/planner_api.md) |
| 改轨迹生成、障碍物停车、绕行 | [docs/planning.md](docs/planning.md) |
| 弄清后处理每一步具体怎么算 | [docs/postprocess.md](docs/postprocess.md) |
| 改路由、地图、转向判定、各类停车 | [docs/scene_rules.md](docs/scene_rules.md) |
| 查某个配置项是什么、调哪里 | [docs/config.md](docs/config.md) |
| TensorRT / engine / 精度 / 推理报错 | [docs/inference.md](docs/inference.md) |
| 接入并验收一个新模型 | [docs/onboarding.md](docs/onboarding.md) |
| 跑离线回归、看日志字段、回放录包 | [tools/README.md](tools/README.md) |
| 某个具体模型的张量和注意事项 | [minimal](planners/minimal/README.md)、[vad](planners/vad/README.md)、[flowad](planners/flowad/README.md)、[adversa](planners/adversa/README.md) |

## 目录职责

```text
e2e_component.{h,cc}     Cyber 组件：订阅、对齐、跟踪、安全、发布
e2e_interface_base/       planner 接口与数据结构（E2EObservation/E2EPlanOutput）
pipeline/                 轨迹输出（坐标变换、有效性检查）
util/                     规划转换器、目标跟踪、地图、场景规则、日志
engine/                   ONNX → TensorRT 的薄封装
proto/                    组件配置与模型配置
conf/, dag/               组件配置与启动文件
data/                     模型配置：flowad.pb.txt、vad.pb.txt
planners/                 四个模型插件（权重在各自 <planner>/model/）
tools/                    架构检查、离线回归、回放、诊断脚本
tools/onnx_export/        转 ONNX 与导出后的等价改写（不参与运行时构建）
```

## 四个 planner

| 类名（写进配置的 `model_plugin`） | 库 | 模型配置 | 相机数 | 特点 |
| --- | --- | --- | --- | --- |
| `MinimalPlanner` | `planners/minimal/libminimal_model.so` | `minimal.pb.txt` | 1 | 教学示例，1 入 1 出，只用自车速度 |
| `E2EPlanner` | `planners/vad/libvad_model.so` | `data/vad.pb.txt` | 6 | simp_vad；有时序 BEV 和 18 维 can_bus 反馈 |
| `FlowADPlanner` | `planners/flowad/libflowad_model.so` | `data/flowad.pb.txt` | 6 | SparseDrive stage-2；19 入 21 出，10 对时序张量 |
| `AdversaPlanner` / `AdversaCarlaPlanner` | `planners/adversa/libadversa_model.so` | `planners/adversa/model/adversa.pb.txt` + `adversa_step.pb.txt` | 1 | ADVersa-Plan Null；context + 5 步 DDIM 两个 engine |

选哪个 planner 由组件配置（`conf/*.pb.txt`）的 `model_plugin` 决定，同时
`camera_detection.plugin_param` 要指向对应的模型配置。现有的启动文件：

| DAG | 组件配置 | planner | 规划输出频道 |
| --- | --- | --- | --- |
| `dag/e2e.dag` | `conf/e2e_config.pb.txt` | `FlowADPlanner` | `/apollo/planning` |
| `dag/adversa.dag` | `conf/adversa_config.pb.txt` | `AdversaPlanner` | `/apollo/e2e/adversa/planning` |
| `dag/adversa_carla.dag` | `conf/adversa_carla.pb.txt` | `AdversaCarlaPlanner` | `/apollo/planning` |
| `dag/brake_limiter.dag` | 无（组件自带 reader） | — | `/apollo/control_limited` |

VAD 没有配套的 DAG 和组件配置，要跑得自己写一份，见 [planners/vad/README.md](planners/vad/README.md)。

## 三条不变量

改代码前先记住这三条，模块里大部分"看起来奇怪"的设计都是它们的推论：

1. **planner 拥有完整的模型生命周期。** 公共层不暴露打包和推理接口，也不按模型名分支。
   模型特有的修正（例如 VAD 的直行不侧移）留在 planner 里，不下沉到公共转换器。
2. **两个坐标原点不同。** 自车规划锚在定位给出的车辆参考位姿（控制用的那个）；检测框锚在
   TF 里的传感器安装位姿。本车两者差约 1.72 m 的杆臂，混用会让障碍物整体偏 1.7 m。
3. **发布和停车用不同的置信度门限。** 模型配置里的 `score_threshold` 决定什么被发布；
   `planning_obstacle_stop_min_confidence` 决定什么能截断轨迹。所以提高召回不会引入幽灵停车。

## 构建与检查

```bash
python3 -I modules/e2e/tools/check_architecture.py     # 依赖与插件边界
buildtool build -p modules/e2e --gpu
bash modules/e2e/tools/run_offline_regressions.sh --gpu
```

离线回归只覆盖合成用例和图像预处理的数值一致性，**不加载模型、不启动控制、不证明感知质量**。
回放验证必须在隔离总线上做（例如 `CYBER_DOMAIN_ID=181`），并且要确认三个输出频道都真的有消息，
不能只看进程退出码。详见 [tools/README.md](tools/README.md)。

## 致谢

本模块复用了三个开源项目的模型与实现，各自的出处见对应 README：

| 项目 | 上游 | 本模块中的用法 |
| --- | --- | --- |
| VAD | [hustvl/VAD](https://github.com/hustvl/VAD) | `E2EPlanner` 的网络结构与实现 |
| FlowAD | [AutoLab-SAI-SJTU/FlowAD](https://github.com/AutoLab-SAI-SJTU/FlowAD) | `FlowADPlanner` 的 stage-2 模型与实现 |
| ADVersa-Plan | [K2026AI/ADVersa_Plan](https://github.com/K2026AI/ADVersa_Plan) | `AdversaPlanner` / `AdversaCarlaPlanner` 的 DiT 模型与采样流程 |
