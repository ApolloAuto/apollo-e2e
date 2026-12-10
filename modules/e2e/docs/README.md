# 文档索引

按任务找，不用从头读。模块总览见 [../README.md](../README.md)。

## 按任务

| 任务 | 文档 |
| --- | --- |
| 弄清一帧数据的完整流向 | [运行时](runtime.md) |
| 写新 planner 要知道的接口约定 | [planner 接口](planner_api.md) |
| 调参数（速度、停车、相机同步、日志） | [配置参考](config.md) |
| 改轨迹生成、障碍物走廊、绕行 | [规划链路](planning.md) |
| 弄清后处理每一步具体怎么算（地图规则、速度、曲率、停车剖面） | [后处理](postprocess.md) |
| 改路由、转向判定、地图停车 | [场景规则](scene_rules.md) |
| TensorRT / engine / 精度问题 | [推理引擎](inference.md) |
| 接入并验收一个新模型 | [接入新模型](onboarding.md) |
| 跑回归、看日志字段、评估指标 | [离线工具](../tools/README.md) |

## 按模型

| 模型 | 文档 |
| --- | --- |
| Minimal（`MinimalPlanner`，教学示例） | [planners/minimal/README.md](../planners/minimal/README.md) |
| VAD（`E2EPlanner`，simp_vad） | [planners/vad/README.md](../planners/vad/README.md) |
| FlowAD（`FlowADPlanner`，SparseDrive stage-2） | [planners/flowad/README.md](../planners/flowad/README.md)（含模型资产位置） |
| ADVersa（`AdversaPlanner` / `AdversaCarlaPlanner`） | [planners/adversa/README.md](../planners/adversa/README.md) |

## 深入

| 文档 | 内容 |
| --- | --- |
| [架构](e2e_architecture.zh-CN.md) | 模块整体结构、一帧的完整路径、失败路径与状态归属、接入第三个模型的边界 |

## 三条读代码的入口

- 组件：`E2EComponent::Init()`（`e2e_component.cc:942`）、`OnReceiveImage()`（`:1764`）
- 接口：`e2e_interface_base/base_e2e_model.h` 里的 `E2EObservation` / `E2EPlanOutput`
- 校验与重采样：`pipeline/plan_contract.h`

输出有问题时按顺序看：`ValidE2EPlanOutput()` → TF 坐标变换 → `MakePerceptionProtobufMsg()`
→ `EgoTrajectoryOutput::Build()`。
