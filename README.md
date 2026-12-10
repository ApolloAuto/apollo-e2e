![](docs/02_Quick%20Start/demo_guide/images/Apollo_logo.png)

```

We choose to go to the moon in this decade and do the other things,

not because they are easy, but because they are hard.

-- John F. Kennedy, 1962

```

Welcome to Apollo's GitHub page!

[中文](README_cn.md)

[Apollo](http://apollo.auto) is a high-performance, flexible open platform that accelerates the development, testing, and deployment of autonomous vehicles.

For business and partnership, please visit [our website](http://apollo.auto).

## Table of Contents

1. [Introduction](#introduction)
2. [Prerequisites](#prerequisites)
3. [Version History](#version-history)
4. [Apollo 12.0](#apollo-120)
5. [Architecture](#architecture)
6. [Installation](#installation)
7. [Quick Start](#quick-start)
8. [Documents](#documents)

## Introduction

Apollo 12.0 adds camera end-to-end planning and CARLA co-simulation to the existing autonomous driving stack. The end-to-end module turns multi-camera images, localization, and chassis data into perception, prediction, and planning messages. The CARLA bridge connects simulated sensors, ground truth, and vehicle control to the same pipeline for closed-loop verification.

Check the hardware, driver, and container prerequisites before building and launching Apollo.

## Prerequisites

**[Updated 2024-11]** The Apollo stable release now uses newer software packages and library dependencies, including:

1. CUDA upgraded to version 11.8 to support NVIDIA Ada Lovelace (40 series) GPUs, with NVIDIA driver 520.61.05 or newer.
2. LibTorch upgraded to version 1.11.0 on arm64, for both CPU and GPU builds. x86_64 still uses version 1.7.0.

To migrate from an older environment:

1. Update the NVIDIA driver on the host to version 510.61.05 or newer
   ([download page](https://www.nvidia.com/Download/index.aspx?lang=en-us)).
2. Pull the latest code, restart and enter the Apollo development container, then remove the previous Bazel output:

```bash
rm -rf /apollo/.cache/{bazel,build,repos}
```

3. Restart the environment container with the package-management tool:

```bash
aem start
```

---

- The vehicle must provide drive-by-wire control, including brake, steering, throttle, and gear. Apollo is currently tested mainly on Lincoln MKZ.
- A machine with at least an 8-core processor and 16 GB of memory.
- An NVIDIA Turing GPU or newer is strongly recommended. AMD GFX9, RDNA, and CDNA GPUs are also supported.
- Ubuntu 18.04, 20.04, and 22.04 are supported.
- NVIDIA driver 520.61.05 or newer ([download page](https://www.nvidia.com/Download/index.aspx?lang=en-us)), or [ROCm v5.1](https://docs.amd.com/bundle/ROCm-Installation-Guide-v5.1/page/Prerequisite_Actions.html) or newer.
- Docker CE 19.03 or newer ([official documentation](https://docs.docker.com/engine/install/ubuntu/)).
- NVIDIA Container Toolkit ([official documentation](https://github.com/NVIDIA/nvidia-docker)).

**Please note:** verify versions in the order **1.0 -> target version**. Confirm that the hardware and modules work correctly before moving to a more capable version.

## Version History

The following diagram highlights the scope and features of each Apollo release:

![](docs/02_Quick%20Start/demo_guide/images/Apollo_Roadmap_8_0.png)

[**Apollo 1.0:**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_1_0_hardware_system_installation_guide.md)

Apollo 1.0, also referred to as Automatic GPS Waypoint Following, works in enclosed venues such as test tracks and parking lots. It verifies the basic integration between Apollo and the vehicle.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_1.png)

[**Apollo 1.5:**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_1_5_hardware_system_installation_guide.md)

Apollo 1.5 targets fixed-lane cruising. With LiDAR added, the vehicle can better perceive its surroundings, estimate its position, and plan a trajectory within its lane. Modules highlighted in yellow are additions or upgrades in this version.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_1_5.png)

[**Apollo 2.0:**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_2_0_hardware_system_installation_guide_v1.md#key-hardware-components)

Apollo 2.0 supports autonomous driving on simple urban roads, including lane cruising, obstacle avoidance, stopping at traffic lights, and changing lanes when necessary. Modules highlighted in red are additions or upgrades in this version.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_2.png)

[**Apollo 2.5:**](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_2_5_hardware_system_installation_guide_v1.md)

Apollo 2.5 supports autonomous driving on geo-fenced highways and uses a camera for obstacle detection. The vehicle can maintain its lane, cruise, and avoid vehicles ahead.

```
For safety, contact the Apollo engineering team before testing Apollo 2.5.
Confirm that it is correctly integrated with the vehicle before road testing.
```

![](docs/02_Quick%20Start/demo_guide/images/Apollo_2_5.png)

[**Apollo 3.0:**](docs/02_Quick%20Start/apollo_3_0_quick_start.md)

Apollo 3.0 provides a development platform for low-speed operation in closed venues. It supports lane keeping, cruising, and avoiding obstacles ahead.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_3.0_diagram.png)

[**Apollo 3.5:**](docs/02_Quick%20Start/apollo_3_5_quick_start.md)

Apollo 3.5 handles complex scenarios such as residential and downtown roads. The vehicle has 360-degree visibility, upgraded perception, and scenario-based planning for unprotected turns, narrow roads, and stop signs.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_3_5_Architecture.png)

[**Apollo 5.0:**](docs/02_Quick%20Start/apollo_3_5_quick_start.md)

Apollo 5.0 targets scaled geo-fenced autonomous driving. It provides 360-degree visibility, an upgraded perception model for complex roads, and scenario-based planning such as pulling over and crossing bare intersections.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_5_0_diagram1.png)

[**Apollo 5.5:**](docs/02_Quick%20Start/apollo_5_5_quick_start.md)

Apollo 5.5 strengthens urban-road driving and introduces curb-to-curb driving. It provides full 360-degree visibility together with upgraded perception and prediction models for complex roads and junctions.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_5_5_Architecture.png)

[**Apollo 6.0:**](docs/02_Quick%20Start/apollo_6_0_quick_start.md)

Apollo 6.0 introduces new deep-learning models and works with the data pipeline service. It is also the first version to integrate selected driverless-technology experiments.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_6_0.png)

**Apollo 7.0:**

Apollo 7.0 adds three deep-learning models for perception and prediction, and introduces Apollo Studio. Together with the data pipeline, it provides a one-stop online development platform, as well as reinforcement-learning training and evaluation for planning and control.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_7_0.png)

[**Apollo 8.0:**](docs/02_Quick%20Start/apollo_8_0_quick_start.md)

Apollo 8.0 provides an extensible software framework and a complete development workflow. It organizes modules as reusable packages, connects model training, deployment, and visual validation, adds three perception models, and integrates a local simulator into DreamView for planning and control debugging.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_8_0.png)

[**Apollo 9.0:**](https://apollo.baidu.com/docs/apollo/9.0/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_x8C_x85_xE7_xAE_xA1_xE7_x90_x86_410bb1324792103828eeacd86377c551.html)

Apollo 9.0 improves development and debugging with a unified toolset and extensible planning, control, and perception frameworks. It restructures extension through package management, simplifies component configuration, and adds lightweight plugin extension. DreamView Plus provides scenario modes, customizable panels, and a resource center. LiDAR and camera detection models are upgraded, incremental training is opened, and 4D millimeter-wave radar is supported. This version also supports compilation and execution on Orin.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_9_0.png)

[**Apollo 10.0:**](https://apollo.baidu.com/docs/apollo/latest/md_docs_2_xE5_x8F_x91_xE7_x89_x88_xE8_xAF_xB4_xE6_x98_x8E_2_xE6_x96_xB0_xE7_x89_x88_xE8_xAF_xB4_xE6_x98_x8E.html)

Apollo 10.0 targets large-scale scenario deployment. It improves module performance and stability, expands the hardware ecosystem, lowers development cost through operating-system and framework integration, and strengthens functional safety.

![](docs/02_Quick%20Start/demo_guide/images/Apollo_10_0.png)

**Apollo 11.0:**

Apollo 11.0 focuses on scaled deployment of functional autonomous vehicles in high-value scenarios. It upgrades perception, localization, planning, and the development toolchain, lowering both hardware and software development barriers. See [Release Notes](./RELEASE.md).

![](docs/02_Quick%20Start/demo_guide/images/Apollo_11_0.png)

**Apollo 11.0 Pro:**

Apollo 11.0 Pro upgrades three areas: the ARM edition moves to JetPack 6.2.1 and provides 50% more compute; calibration tools no longer require authentication and can be used after logging in to DreamView+; and slamlocalization switches seamlessly between outdoor RTK and indoor SLAM for weak-GNSS, indoor, and indoor-outdoor scenarios. See [Release Notes](./RELEASE.md).

![](docs/02_Quick%20Start/demo_guide/images/Apollo_11_0.png)

## Apollo 12.0

Apollo 12.0 adds camera end-to-end planning and upgrades Planning and Apollo Cyber RT. The end-to-end module takes multi-camera images, localization, and chassis data, and directly outputs perception, prediction, and planning results. VAD, FlowAD, and ADVersa are loaded as planner plugins, so switching models only requires a configuration change. It also completes the closed-loop development workflow: CARLA closed-loop simulation verifies scenarios, onboard record playback reproduces road-test issues, and closed-loop verification checks perception, planning, and control on the same pipeline. See the [release notes](docs/发版说明/新版说明.md).

![](docs/02_Quick%20Start/demo_guide/images/Apollo_12_0_cn.svg)

## Architecture

- **Hardware and Vehicle Overview**

![](docs/02_Quick%20Start/demo_guide/images/Hardware_overview_3_5.png)

- **Hardware Connection Overview**

![](docs/02_Quick%20Start/demo_guide/images/Hardware_connection_3_5_1.png)

- **Software Overview**

![](docs/02_Quick%20Start/demo_guide/images/Apollo_3_5_software_architecture.png)

## Installation

- [apollo-e2e installation guide (package management)](docs/安装指南/Installation%20Guide.md) — **Required**
- [CARLA co-simulation installation](docs/应用实践/开发调试教程/CARLA联合仿真/Carla安装.md)
- [Hardware installation guide](docs/11_Hardware%20Integration%20and%20Calibration/%E8%BD%A6%E8%BE%86%E9%9B%86%E6%88%90/%E7%A1%AC%E4%BB%B6%E5%AE%89%E8%A3%85hardware%20installation/apollo_3_5_hardware_system_installation_guide.md)

After the software installation, Apollo can be built and run in simulation without vehicle hardware. If the vehicle and hardware for a specific version are available, use the matching Quick Start guide.

## Quick Start

```bash
git clone https://github.com/ApolloAuto/apollo.git
cd apollo

bash setup.sh
aem start
aem enter
```

Inside the container, build Apollo, download the Apollo HD map converted from CARLA Town10HD, and start DreamView+:

```bash
buildtool build
buildtool map get carla_town10hd
aem profile use nuscenes_e2e
aem bootstrap start --plus
```

Open `http://localhost:8888` in a browser. For the complete CARLA workflow, see
[CARLA and Apollo co-simulation](docs/应用实践/开发调试教程/CARLA联合仿真/Carla与Apollo联合仿真.md).

Quick Start guides for earlier versions:

- [Apollo 10.0 Quick Start](https://apollo.baidu.com/docs/apollo/10.x/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97.html)
- [Apollo 9.0 Quick Start](https://apollo.baidu.com/docs/apollo/9.x/md_docs_2_xE5_xAE_x89_xE8_xA3_x85_xE6_x8C_x87_xE5_x8D_x97_2_xE5_x8C_x85_xE7_xAE_xA1_xE7_x90_x86_410bb1324792103828eeacd86377c551.html)
- [Apollo 8.0 Quick Start](docs/02_Quick%20Start/apollo_8_0_quick_start.md)
- [Apollo 6.0 Quick Start](docs/02_Quick%20Start/apollo_6_0_quick_start.md)
- [Apollo 5.5 Quick Start](docs/02_Quick%20Start/apollo_5_5_quick_start.md)
- [Apollo 5.0 Quick Start](docs/02_Quick%20Start/apollo_5_0_quick_start.md)
- [Apollo 3.5 Quick Start](docs/02_Quick%20Start/apollo_3_5_quick_start.md)
- [Apollo 3.0 Quick Start](docs/02_Quick%20Start/apollo_3_0_quick_start.md)
- [Apollo 2.5 Quick Start](docs/02_Quick%20Start/apollo_2_5_quick_start.md)
- [Apollo 2.0 Quick Start](docs/02_Quick%20Start/apollo_2_0_quick_start.md)
- [Apollo 1.5 Quick Start](docs/02_Quick%20Start/apollo_1_5_quick_start.md)
- [Apollo 1.0 Quick Start](docs/02_Quick%20Start/apollo_1_0_quick_start.md)

## Documents

- [Installation Guide](docs/安装指南/Installation%20Guide.md)
- [End-to-End Module](modules/e2e/README.md)
- [CARLA Bridge](carla_cosim/README.md)
- [CARLA DAGs](carla_cosim/dag/README.md)
- [Compass CARLA Integration](modules/compass/CARLA.md)
- [Quick Start](docs/02_Quick%20Start/)
- [Package Management](docs/03_Package%20Management/)
- [Cyber RT](docs/04_CyberRT/)
- [Localization](docs/05_Localization/)
- [Perception](docs/06_Perception/)
- [Prediction](docs/07_Prediction/)
- [Planning](docs/08_Planning/)
- [Decider](docs/09_Decider/)
- [Control](docs/10_Control/)
- [Hardware Integration and Calibration](docs/11_Hardware%20Integration%20and%20Calibration/)
- [Map Acquisition](docs/12_Map%20acquisition/)
- [Apollo Tools](docs/13_Apollo%20Tool/)
- [Others](docs/14_Others/)
- [FAQs](docs/15_FAQS/README.md)

## Questions

You are welcome to submit questions and bug reports as [GitHub Issues](https://github.com/ApolloAuto/apollo/issues).

## Copyright and License

Apollo is provided under the [Apache-2.0 license](https://github.com/ApolloAuto/apollo/blob/master/LICENSE).

## Disclaimer

The Apollo open-source platform provides source code for models, algorithms, and processes. Cybersecurity defense strategies must be integrated during commercial deployment and productization.

Please also read the [Apollo disclaimer](https://developer.apollo.auto/docs/disclaimer.html).

## Connect with Us

- [Have suggestions for our GitHub page?](https://github.com/ApolloAuto/apollo/issues)
- [Twitter](https://twitter.com/apolloplatform)
- [YouTube](https://www.youtube.com/channel/UC8wR_NX_NShUTSSqIaEUY9Q)
- [Blog](https://www.medium.com/apollo-auto)
- [Newsletter](http://eepurl.com/c-mLSz)
- For turnkey solutions or partnership, email apollopartner@baidu.com
