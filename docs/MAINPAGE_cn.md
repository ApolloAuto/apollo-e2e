# apollo-e2e

> `apollo-e2e` 基于 Apollo 12.0，聚焦端到端自动驾驶（E2E）的研究与验证。

![Apollo_logo.png](02_Quick%20Start/demo_guide/images/Apollo_logo.png)

`apollo-e2e` 把相机端到端模型接入 Apollo 的消息链路：输入多路相机、定位和底盘信号，
输出 `/apollo/perception/obstacles`、`/apollo/prediction`、`/apollo/planning` 三路
结果；同时提供 CARLA 联合仿真桥，用于在仿真中验证感知、规划和控制的完整闭环。

## 主要能力

### 相机端到端规划

- **e2e 组件 + 可插拔 planner**：组件负责订阅、六路相机时间对齐、定位配对、目标跟踪、
  地图与路由安全判定、降级停车和消息发布；模型相关的输入打包、时序状态、推理和解码封装在
  planner 插件内。
- **四个 planner**：`MinimalPlanner`（教学示例）、`E2EPlanner`（VAD/simp_vad）、
  `FlowADPlanner`（SparseDrive stage-2，默认）、`AdversaPlanner` /
  `AdversaCarlaPlanner`（ADVersa-Plan Null）。
- **ONNX → TensorRT**：统一的推理封装，支持 engine 构建、精度配置和模型配置切换。
- **配置选模型**：组件配置里的 `model_plugin` 与 `camera_detection.plugin_param` 决定
  实际加载的 planner 和模型，不需要改 e2e 组件代码。

### CARLA 联合仿真

- **两种推进方式**：`STREAM` 按实时节奏推进，`LOCKSTEP` 由 `/clock` 驱动、等待规划和
  控制结果后步进。
- **完整数据通路**：六路相机、激光雷达、定位、底盘、TF、障碍物真值、交通灯和可行驶路面。
- **控制闭环**：CARLA 桥订阅 `/apollo/control`，转换为油门、刹车和转向后写回车辆，
  形成感知—规划—控制闭环。
- **多套 DAG**：实时传感器、障碍物、标准 Apollo 锁步、Compass 锁步和实时 Compass 演示
  分别对应不同的启动入口。

### 可选组件

- `modules/compass`：无地图规划与 CARLA 联调，可按需构建和启用。
- `carla_cosim`：CARLA C++ 桥，独立于端到端 planner，也可以给标准 Apollo 提供仿真数据。

## 快速开始

```bash
git clone https://github.com/<your-github-account>/apollo-e2e.git
cd apollo-e2e

bash setup.sh
aem start
aem enter
```

进入容器后编译，并准备地图和车型配置：

```bash
buildtool build
buildtool map get carla_town10hd
aem profile use nuscenes_e2e
aem bootstrap start --plus
```

浏览器打开 `http://localhost:8888`，选择对应模式即可。CARLA 联合仿真还需要先启动
CARLA Server，具体步骤见
[CARLA 联合仿真安装](应用实践/开发调试教程/CARLA联合仿真/Carla安装.md)，然后在
DreamView+ 中按 [Carla 与 Apollo 联合仿真](应用实践/开发调试教程/CARLA联合仿真/Carla与Apollo联合仿真.md)
下发路线。

## 文档导航

| 我想… | 文档 |
| --- | --- |
| 安装基础环境、编译并启动 | [apollo-e2e 安装方式](安装指南/源码安装方式.md) |
| 安装并启动 CARLA 联合仿真 | [CARLA 联合仿真安装](应用实践/开发调试教程/CARLA联合仿真/Carla安装.md) |
| 在 DreamView+ 里跑 Carla 联合仿真 | [Carla 与 Apollo 联合仿真](应用实践/开发调试教程/CARLA联合仿真/Carla与Apollo联合仿真.md) |
| 了解 e2e 模块的整体设计 | [e2e 核心模块概述](框架设计/核心模块/e2e/README.md) |
| 看一帧数据怎么流过 e2e 组件 | [架构与数据流](框架设计/核心模块/e2e/01_架构与数据流.md) |
| 改轨迹、障碍物停车和绕行 | [规划与后处理](框架设计/核心模块/e2e/02_规划与后处理.md) |
| 接入新模型、排查推理问题 | [推理与接入](框架设计/核心模块/e2e/03_推理与接入.md) |
| 选择 CARLA DAG、查看启动现象 | [CARLA DAG 说明](../modules/carla_cosim/dag/README.md) |
| 使用 Compass 做无地图规划 | [Compass CARLA 联调](../modules/compass/CARLA.md) |
| 学习 Apollo 规划与感知 | [规划模块综述](应用实践/开发调试教程/Apollo规划实践/规划模块综述.md)、[感知模块综述](应用实践/开发调试教程/Apollo感知实践/感知模块综述.md) |
| 了解 Apollo 框架和工具 | [框架设计](框架设计/系统与环境/概述.md)、[DreamView+](工具使用/Dreamview+/Dreamview+%20概述.md) |

## 版本说明

- `apollo-e2e` 基于 Apollo 12.0，安装和编译使用 `aem` + `buildtool` 包管理工具链，不再使用
  `dev_start.sh`、`dev_into.sh` 和 `apollo.sh`。
- 文档中部分内容仍会提到 Apollo 9.0、10.0，那些是对应功能引入时的版本说明。
- 地图和数据包不随源码分发，按各文档说明单独获取。

## 许可与声明

`apollo-e2e` 遵循 Apache-2.0 许可，见仓库根目录的 `LICENSE`。
