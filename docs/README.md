# apollo-e2e 文档

`apollo-e2e` 基于 Apollo 12.0，聚焦端到端自动驾驶（E2E）的研究与验证。
文档首页见 [MAINPAGE_cn.md](MAINPAGE_cn.md)。

## 安装与仿真

- [apollo-e2e 安装方式（包管理）](安装指南/源码安装方式.md)：宿主机环境、`aem`、
  `buildtool`、地图和 DreamView+。
- [CARLA 联合仿真安装](应用实践/开发调试教程/CARLA联合仿真/Carla安装.md)：CARLA 镜像、
  NVIDIA 容器支持和桥接启动。
- [Carla 与 Apollo 联合仿真](应用实践/开发调试教程/CARLA联合仿真/Carla与Apollo联合仿真.md)：
  在 DreamView+ 里勾选协同仿真模块、下发路线，让主车在 CARLA 场景中自动行驶。

## 端到端规划

- [e2e 核心模块概述](框架设计/核心模块/e2e/README.md)
- [架构与数据流](框架设计/核心模块/e2e/01_架构与数据流.md)
- [规划与后处理](框架设计/核心模块/e2e/02_规划与后处理.md)
- [推理与接入](框架设计/核心模块/e2e/03_推理与接入.md)

## Apollo 基础文档

- [规划模块综述](应用实践/开发调试教程/Apollo规划实践/规划模块综述.md)
- [感知模块综述](应用实践/开发调试教程/Apollo感知实践/感知模块综述.md)
- [框架设计](框架设计/系统与环境/概述.md)
- [DreamView+](工具使用/Dreamview+/Dreamview+%20概述.md)
