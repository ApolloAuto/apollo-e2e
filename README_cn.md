![](docs/02_Quick%20Start/demo_guide/images/Apollo_logo.png)

```

We choose to go to the moon in this decade and do the other things,

not because they are easy, but because they are hard.

-- John F. Kennedy, 1962

```

欢迎来到 Apollo 的 GitHub 页面！

[Apollo](http://apollo.auto) 是一个高性能、灵活的自动驾驶开放平台，用于加速自动驾驶车辆的开发、测试和部署。

商务合作请访问 [Apollo 官网](http://apollo.auto)。

## 目录

1. [介绍](#介绍)
2. [前置条件](#前置条件)
3. [版本演进](#版本演进)
4. [Apollo 12.0](#apollo-120)
5. [架构](#架构)
6. [安装](#安装)
7. [快速开始](#快速开始)
8. [文档](#文档)

## 介绍

Apollo 12.0 在既有自动驾驶软件栈上加入相机端到端规划和 CARLA 联合仿真。端到端模块把多路相机、定位和底盘转换成感知、预测和规划消息；CARLA 桥把仿真场景中的传感器、真值和车辆控制接入同一条链路，用于闭环验证。

使用前请先确认硬件、驱动和容器环境满足前置条件，再按安装步骤编译和启动。

## 前置条件

**[2024-11 更新]** Apollo 稳定版已升级软件包和依赖库，主要包括：

1. CUDA 升级到 11.8，支持 NVIDIA Ada Lovelace（40 系）GPU，NVIDIA 驱动版本不低于 520.61.05。
2. LibTorch 在 arm64 上升级到 1.11.0（CPU 和 GPU 版本）；x86_64 仍使用 1.7.0。

从旧环境迁移时：

1. 将宿主机 NVIDIA 驱动更新到 510.61.05 或更高版本
   （[下载页面](https://www.nvidia.com/Download/index.aspx?lang=en-us)）。
2. 拉取最新代码，重启并进入 Apollo 开发容器后清理旧的 Bazel 输出：

```bash
rm -rf /apollo/.cache/{bazel,build,repos}
```

3. 使用包管理工具重启环境容器：

```bash
aem start
```

---

- 车辆需具备线控能力，包括线控制动、线控转向、线控油门和线控换挡。Apollo 当前主要在 Lincoln MKZ 上测试。
- 至少 8 核处理器和 16 GB 内存。
- 强烈建议使用 NVIDIA Turing 或更新的 GPU，也可使用 AMD GFX9、RDNA、CDNA GPU。
- 支持 Ubuntu 18.04、20.04、22.04。
- NVIDIA 驱动 520.61.05 及以上（[下载页面](https://www.nvidia.com/Download/index.aspx?lang=en-us)），或 [ROCm v5.1](https://docs.amd.com/bundle/ROCm-Installation-Guide-v5.1/page/Prerequisite_Actions.html) 及以上。
- Docker CE 19.03 及以上（[官方文档](https://docs.docker.com/engine/install/ubuntu/)）。
- NVIDIA Container Toolkit（[官方文档](https://github.com/NVIDIA/nvidia-docker)）。

**请注意：** 建议按 **1.0 → 目标版本** 的顺序验证。先确认各硬件和模块工作正常，再进入能力更完整的版本，以保障测试安全。

## 版本演进

各版本的范围和主要能力如下：

![](docs/02_Quick%20Start/demo_guide/images/Apollo_Roadmap_8_0.png)

[**Apollo 1.0：**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_1_0_hardware_system_installation_guide.md)

Apollo 1.0 也称为自动 GPS 路径点跟随，适用于封闭测试场或停车场。该版本用于确认 Apollo 与车辆的基础集成是否正常。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_1.png)

[**Apollo 1.5：**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_1_5_hardware_system_installation_guide.md)

Apollo 1.5 面向固定车道巡航。加入 LiDAR 后，车辆可以更好地感知周围环境、估计自身位置并规划车道内轨迹。图中黄色模块为本版本新增或升级的部分。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_1_5.png)

[**Apollo 2.0：**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_2_0_hardware_system_installation_guide_v1.md#key-hardware-components)

Apollo 2.0 支持车辆在简单城市道路上自动驾驶，包括车道内巡航、避障、交通灯停车，以及必要时变道到达目的地。图中红色模块为本版本新增或升级的部分。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_2.png)

[**Apollo 2.5：**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_2_5_hardware_system_installation_guide_v1.md)

Apollo 2.5 支持车辆在地理围栏高速公路上自动驾驶，并使用相机进行障碍物检测。车辆可以保持车道、巡航并避开前方车辆。

```
如需测试 Apollo 2.5，请出于安全考虑联系 Apollo 工程团队。
请在确认 Apollo 2.5 已正确集成到车辆后，再进行道路测试。
```

![](docs/02_Quick%20Start/demo_guide/images/Apollo_2_5.png)

[**Apollo 3.0：**](docs/02_Quick%20Start/apollo_3_0_quick_start.md)

Apollo 3.0 主要面向封闭场地中的低速开发平台，支持车道保持、巡航和前方障碍物避让。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_3.0_diagram.png)

[**Apollo 3.5：**](docs/02_Quick%20Start/apollo_3_5_quick_start.md)

Apollo 3.5 能够处理住宅区和市区等复杂驾驶场景。车辆具备 360 度视野，并升级了感知算法和基于场景的规划能力，可处理无保护转弯、窄路和停车标志等场景。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_3_5_Architecture.png)

[**Apollo 5.0：**](docs/02_Quick%20Start/apollo_3_5_quick_start.md)

Apollo 5.0 面向地理围栏自动驾驶的规模化应用。车辆具备 360 度视野，感知深度学习模型支持更复杂的道路条件，基于场景的规划增加了靠边停车和通过无信号交叉口等能力。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_5_0_diagram1.png)

[**Apollo 5.5：**](docs/02_Quick%20Start/apollo_5_5_quick_start.md)

Apollo 5.5 增强了复杂城市道路能力，并引入路边到路边驾驶。车辆具备完整的 360 度视野，同时升级了感知深度学习模型和预测模型，以处理复杂道路与路口场景。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_5_5_Architecture.png)

[**Apollo 6.0：**](docs/02_Quick%20Start/apollo_6_0_quick_start.md)

Apollo 6.0 引入新的深度学习模型，增强部分模块能力，并与数据流水线服务配合。该版本也开始集成部分无人化技术的试验功能。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_6_0.png)

**Apollo 7.0：**

Apollo 7.0 为感知和预测模块引入 3 个新的深度学习模型，并推出 Apollo Studio。结合数据流水线，它提供一站式在线开发平台，同时发布基于仿真服务的规划控制强化学习训练和评估服务。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_7_0.png)

[**Apollo 8.0：**](docs/02_Quick%20Start/apollo_8_0_quick_start.md)

Apollo 8.0 提供可扩展的软件框架和完整开发流程，使用可复用的 Package 组织软件模块。它打通模型训练、模型部署和端到端可视化验证，为感知模块增加 3 个深度学习模型，并把本地仿真器集成到 DreamView，方便规划控制调试。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_8_0.png)

[**Apollo 9.0：**](https://apollo.baidu.com/docs/apollo/9.0/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_x8C_x85_xE7_xAE_xA1_xE7_x90_x86_410bb1324792103828eeacd86377c551.html)

Apollo 9.0 继续改善开发和调试体验，提供统一的开发工具，以及便于扩展的规划控制和感知框架。新版本基于包管理重构扩展方式，优化组件拆分和配置管理，并增加更轻量的插件扩展方式。DreamView Plus 提供多场景模式、可定制面板和资源中心。LiDAR 与相机检测模型同步升级，并开放增量训练方法和 4D 毫米波雷达支持。该版本同时适配 ARM 架构，支持在 Orin 上编译和运行。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_9_0.png)

[**Apollo 10.0：**](https://apollo.baidu.com/docs/apollo/latest/md_docs_2_xE5_x8F_x91_xE7_x89_x88_xE8_xAF_xB4_xE6_x98_x8E_2_xE6_x96_xB0_xE7_x89_x88_xE8_xAF_xB4_xE6_x98_x8E.html)

Apollo 10.0 面向场景应用的规模化落地，优化各层和各模块的性能与稳定性，并提供相应工具提高优化效率。它通过扩展硬件生态降低硬件成本，通过升级操作系统、接入其他框架和复用生态软件降低开发成本，同时加强功能安全策略和框架能力。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_10_0.png)

**Apollo 11.0：**

Apollo 11.0 聚焦功能型无人车在高价值场景中的规模化落地，升级感知、定位、规划和开发工具链，降低软硬件研发门槛，帮助开发者构建端到端自动驾驶作业系统。详见 [发版说明](./RELEASE.md)。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_11_0.png)

**Apollo 11.0 Pro：**

Apollo 11.0 Pro 在 Apollo 11.0 基础上从三个方向升级：ARM 版升级到 JetPack 6.2.1，算力提升 50%；标定工具取消鉴权，登录 DreamView+ 后即可使用；slamlocalization 支持室外 RTK 与室内 SLAM 无缝切换，覆盖弱 GNSS、纯室内以及室内外切换场景。详见 [发版说明](./RELEASE.md)。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_11_0.png)

**Apollo 12.0：**

Apollo 12.0 提供相机端到端规划，并升级 Planning 与 Apollo Cyber RT。端到端模块接收多路相机、定位和底盘，直接输出感知、预测和规划结果；VAD、FlowAD、ADVersa 等模型以插件接入，切换模型只需要修改配置。同时补齐开发工具闭环：CARLA 闭环仿真用于验证场景，实车数据包回放用于复现路测问题，闭环验证把感知、规划和控制结果放回同一条链路检查。详见 [新版说明](docs/发版说明/新版说明.md)。

![](docs/02_Quick%20Start/demo_guide/images/Apollo_12_0_cn.svg)

## 架构

- **硬件与车辆**

![](docs/02_Quick%20Start/demo_guide/images/Hardware_overview_3_5.png)

- **硬件连接**

![](docs/02_Quick%20Start/demo_guide/images/Hardware_connection_3_5_1.png)

- **经典软件链路**

![](docs/02_Quick%20Start/demo_guide/images/Apollo_3_5_software_architecture.png)

## 安装

- [apollo-e2e 安装方式（包管理）](docs/安装指南/源码安装方式.md)：**必需**
- [CARLA 联合仿真安装](docs/应用实践/开发调试教程/CARLA联合仿真/Carla安装.md)
- [硬件安装指南](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_3_5_hardware_system_installation_guide.md)

完成软件安装后，即可在没有实车硬件的情况下编译和运行仿真。已有对应版本的车辆和硬件时，选择与硬件匹配的快速开始文档。

## 快速开始

```bash
git clone https://github.com/ApolloAuto/apollo.git
cd apollo

bash setup.sh
aem start
aem enter
```

进入容器后编译、获取 CARLA Town10HD 转换后的 Apollo 高精地图，并启动 DreamView+：

```bash
buildtool build
buildtool map get carla_town10hd
aem profile use nuscenes_e2e
aem bootstrap start --plus
```

浏览器打开 `http://localhost:8888`。CARLA 联合仿真的完整操作见
[CARLA 与 Apollo 联合仿真](docs/应用实践/开发调试教程/CARLA联合仿真/Carla与Apollo联合仿真.md)。

历史版本快速开始：

- [Apollo 10.0 快速开始](https://apollo.baidu.com/docs/apollo/10.x/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97.html)
- [Apollo 9.0 快速开始](https://apollo.baidu.com/docs/apollo/9.x/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_x8C_x85_xE7_xAE_xA1_xE7_x90_x86_410bb1324792103828eeacd86377c551.html)
- [Apollo 8.0 快速开始](docs/02_Quick%20Start/apollo_8_0_quick_start.md)
- [Apollo 6.0 快速开始](docs/02_Quick%20Start/apollo_6_0_quick_start.md)
- [Apollo 5.5 快速开始](docs/02_Quick%20Start/apollo_5_5_quick_start.md)
- [Apollo 5.0 快速开始](docs/02_Quick%20Start/apollo_5_0_quick_start.md)
- [Apollo 3.5 快速开始](docs/02_Quick%20Start/apollo_3_5_quick_start.md)
- [Apollo 3.0 快速开始](docs/02_Quick%20Start/apollo_3_0_quick_start.md)
- [Apollo 2.5 快速开始](docs/02_Quick%20Start/apollo_2_5_quick_start.md)
- [Apollo 2.0 快速开始](docs/02_Quick%20Start/apollo_2_0_quick_start.md)
- [Apollo 1.5 快速开始](docs/02_Quick%20Start/apollo_1_5_quick_start.md)
- [Apollo 1.0 快速开始](docs/02_Quick%20Start/apollo_1_0_quick_start.md)

## 文档

- [安装指南](docs/安装指南/安装指南.md)
- [端到端模块说明](modules/e2e/README.md)
- [CARLA 桥说明](carla_cosim/README.md)
- [CARLA DAG 说明](carla_cosim/dag/README.md)
- [Compass CARLA 联调](modules/compass/CARLA.md)
- [快速开始](docs/02_Quick%20Start/)
- [包管理](docs/03_Package%20Management/)
- [Cyber RT](docs/04_CyberRT/)
- [定位](docs/05_Localization/)
- [感知](docs/06_Perception/)
- [预测](docs/07_Prediction/)
- [规划](docs/08_Planning/)
- [决策器](docs/09_Decider/)
- [控制](docs/10_Control/)
- [硬件集成与标定](docs/11_Hardware%20Integration%20and%20Calibration/)
- [地图采集](docs/12_Map%20acquisition/)
- [Apollo 工具](docs/13_Apollo%20Tool/)
- [其他](docs/14_Others/)
- [常见问题](docs/15_FAQS/README.md)

## 问题反馈

欢迎通过 [GitHub Issues](https://github.com/ApolloAuto/apollo/issues) 提交问题和缺陷报告。

## 版权与许可

Apollo 使用 [Apache-2.0 license](https://github.com/ApolloAuto/apollo/blob/master/LICENSE)。

## 声明

Apollo 开源平台提供模型、算法和流程的源代码。商业化和产品化部署时，需要结合相应的网络安全防护策略。

请同时阅读 [Apollo 官网声明](https://developer.apollo.auto/docs/disclaimer.html)。

## 联系我们

- [对 GitHub 页面有建议？](https://github.com/ApolloAuto/apollo/issues)
- [Twitter](https://twitter.com/apolloplatform)
- [YouTube](https://www.youtube.com/channel/UC8wR_NX_NShUTSSqIaEUY9Q)
- [Blog](https://www.medium.com/apollo-auto)
- [Newsletter](http://eepurl.com/c-mLSz)
- 方案或合作咨询：apollopartner@baidu.com
