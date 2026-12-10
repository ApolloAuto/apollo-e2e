# e2e：相机端到端驾驶（核心模块）

把多路相机图像变成 Apollo 的三路消息：`/apollo/perception/obstacles`、
`/apollo/prediction`、`/apollo/planning`。它不是"一个模型"，而是
**一个 e2e 组件 + 四个可插拔 planner**。

> 本文是精炼总览。逐函数的细节、完整参数表和排障步骤见
> [`modules/e2e/docs/`](../../../../modules/e2e/docs/README.md) 下的原文。

## e2e 组件 + planner

- **e2e 组件**（`e2e_component.*`）：订阅 Cyber 消息、把六路相机对齐到同一时刻、
  和定位配对、检测框转世界坐标、分配跟踪 ID、查地图与路由做安全判定、出问题时降级停车、
  发布消息。组件只调用一次 `planner->Step(observation, &output)`，不知道模型内部长什么样。
- **planner**（`planners/<name>/`）：一个模型从输入打包、时序状态、推理到解码的完整生命周期。

## 三条不变量

改代码前先记住这三条，模块里大部分"看起来奇怪"的设计都是它们的推论：

1. **planner 拥有完整的模型生命周期。** 公共层不暴露打包/推理接口，也不按模型名分支。
   模型特有的修正（如 VAD 直行不侧移）留在 planner 里，不下沉到公共转换器。
2. **两个坐标原点不同。** 自车规划锚在定位的车辆参考位姿；检测框锚在 TF 的传感器安装位姿。
   本车两者差约 1.72 m 杆臂，混用会让障碍物整体偏约 1.7 m。
3. **发布和停车用不同的置信度门限。** 模型配置 `score_threshold` 决定什么被发布；
   `planning_obstacle_stop_min_confidence` 决定什么能截断轨迹。提高召回不会引入幽灵停车。

## 四个 planner

| 类名（写进配置 `model_plugin`） | 模型配置 | 相机数 | 特点 |
| --- | --- | --- | --- |
| `MinimalPlanner` | `minimal.pb.txt` | 1 | 教学示例，1 入 1 出，只用自车速度 |
| `E2EPlanner`（VAD/simp_vad） | `data/vad.pb.txt` | 6 | 时序 BEV + 18 维 can_bus 反馈 |
| `FlowADPlanner`（SparseDrive stage-2） | `data/flowad.pb.txt` | 6 | 19 入 21 出，10 对时序张量（当前默认） |
| `AdversaPlanner` / `AdversaCarlaPlanner` | `adversa.pb.txt` + `adversa_step.pb.txt` | 1 | context + 5 步 DDIM 两个 engine |

选哪个由组件配置 `conf/*.pb.txt` 的 `model_plugin` 决定，同时
`camera_detection.plugin_param` 要指向对应模型配置。

## 目录职责

```text
e2e_component.{h,cc}     Cyber 组件：订阅、对齐、跟踪、安全、发布
e2e_interface_base/       planner 接口与数据结构（E2EObservation/E2EPlanOutput）
pipeline/                 轨迹输出（坐标变换、有效性检查）
scene/                    E2ESceneGuard：路由、转向、道路安全、各类停车
util/                     规划转换器、目标跟踪、地图、日志
engine/                   ONNX → TensorRT 的薄封装
proto/, conf/, dag/       模型/组件配置与启动文件
data/                     模型配置：flowad.pb.txt、vad.pb.txt
planners/                 四个模型插件（权重在各自 <planner>/model/）
tools/                    架构检查、离线回归、回放、诊断脚本
```

## 读哪一篇

| 我想… | 读这篇 |
| --- | --- |
| 弄清一帧数据怎么流过整个模块、失败怎么降级 | [01_架构与数据流](01_架构与数据流.md) |
| 改轨迹生成、障碍物停车、绕行、速度、各类停车 | [02_规划与后处理](02_规划与后处理.md) |
| 推理引擎/精度、接入新模型、planner 接口、配置项 | [03_推理与接入](03_推理与接入.md) |

原文（含每个函数的行号、完整参数表、排障清单）见
[`modules/e2e/docs/`](../../../../modules/e2e/docs/README.md)。

## 构建与检查

```bash
python3 -I modules/e2e/tools/check_architecture.py     # 依赖与插件边界
buildtool build -p modules/e2e --gpu
bash modules/e2e/tools/run_offline_regressions.sh --gpu
```

离线回归只覆盖合成用例和图像预处理的数值一致性，**不加载模型、不启动控制、不证明感知质量**。
回放验证必须在隔离总线上做（如 `CYBER_DOMAIN_ID=181`），并确认三个输出频道都有消息。
