# CARLA 联合仿真安装

本文讲 CARLA 服务端的安装、启动和 `apollo-e2e` 桥接的拉起方式。Apollo 侧选择哪个 DAG、
传感器和真值怎么配置，见 [CARLA Co-simulation DAGs](../../../../modules/carla_cosim/dag/README.md)。
在 DreamView+ 里勾选协同仿真模块、下发路线让主车自动行驶，见
[Carla 与 Apollo 联合仿真](./Carla与Apollo联合仿真.md)。

## 1. 环境要求

| 项目 | 要求 |
| --- | --- |
| 操作系统 | Ubuntu 20.04 / 22.04，x86_64 |
| GPU | NVIDIA GPU，支持 Vulkan；建议 8 GB 以上显存 |
| 驱动 | 520.61.05 以上；Apollo 测试链路和 CARLA 1.0 的 UE5 渲染建议 550 或更新 |
| Docker | 19.03 以上 |
| NVIDIA Container Toolkit | 必需，用于在容器内访问 GPU 和 Vulkan |
| 端口 | 默认使用 CARLA RPC `2000`、Traffic Manager `8000` |
| 磁盘 | 镜像约 14 GB，建议预留 30 GB 以上 |

不建议在虚拟机或 WSL 中运行 CARLA 渲染；驱动和 Vulkan 支持不完整时，容器会启动失败。

## 2. 安装 Docker 和 NVIDIA 支持

Docker、NVIDIA 驱动和 NVIDIA Container Toolkit 的安装步骤见
[apollo-e2e 安装方式](../../../安装指南/源码安装方式.md) 的“步骤一：准备基础环境”。
其中驱动要求 CUDA 11.8 及以上、版本 520.61.05 以上。

安装完成后确认：

```bash
nvidia-smi
docker info | grep -i runtime
```

`docker info` 的输出中应能看到 `nvidia` runtime。看不到时重新执行：

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

## 3. 拉取 CARLA 镜像

```bash
docker pull carlasim/carla:1.0
```

CARLA 镜像约 14 GB，首次拉取需要较长时间。国内网络拉取慢时，可以先为 Docker
配置镜像加速器。确认镜像存在：

```bash
docker images carlasim/carla
```

## 4. 启动 CARLA

### 方式一：使用启动脚本（推荐）

仓库内的 `modules/carla_cosim/scripts/start_carla.sh` 封装了下面的 `docker run` 命令：

```bash
modules/carla_cosim/scripts/start_carla.sh
```

默认行为：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--gpu` | `1` | 使用的 GPU 编号；只有一张显卡时改成 `--gpu 0` |
| `--port` | `2000` | CARLA RPC 端口 |
| `--quality` | `Low` | 渲染质量；实时六相机建议保持 `Low` |
| `--window` | 无窗口 | 加上 `--window` 后显示 CARLA 窗口 |

示例：

```bash
# 单卡机器
modules/carla_cosim/scripts/start_carla.sh --gpu 0

# 换端口
modules/carla_cosim/scripts/start_carla.sh --gpu 0 --port 2050

# 带窗口运行
modules/carla_cosim/scripts/start_carla.sh --gpu 0 --window
```

脚本默认使用容器名 `carla_1_0_server`：容器已在运行时会直接复用，已停止的同名
容器会先删除。脚本还读取 `CARLA_GPU`、`CARLA_PORT`、`CARLA_QUALITY`、`CARLA_IMAGE`、
`CARLA_CONTAINER` 等环境变量。

### 方式二：直接使用 docker run

不使用脚本时，以单卡、默认端口为例，等价命令如下：

```bash
docker run -d --name carla_1_0_server \
  --net=host \
  --runtime=nvidia \
  -e NVIDIA_VISIBLE_DEVICES=0 \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  carlasim/carla:1.0 \
  /bin/bash ./CarlaUnreal.sh \
  -carla-rpc-port=2000 \
  -quality-level=Low \
  -nosound \
  -SkipVulkanProfileCheck \
  -RenderOffScreen
```

说明：

- 使用 `--runtime=nvidia`，不要用 `--gpus` 代替。CARLA 镜像需要 NVIDIA 的 Vulkan ICD，
  `--gpus` 不会像 legacy nvidia runtime hook 那样注入它，容器内可能找不到 Vulkan。
- `NVIDIA_VISIBLE_DEVICES=0` 选择第一张显卡；多卡时改成对应编号。
- `-SkipVulkanProfileCheck` 用于兼容驱动报告的 Vulkan profile 低于 CARLA 要求的情况。
- `-RenderOffScreen` 表示无窗口运行；需要显示窗口时去掉，并把 Docker 的 `DISPLAY`
  和 `/tmp/.X11-unix` 挂进容器，同时允许容器访问 X11（如 `xhost +local:docker`）。
- `--net=host` 让 CARLA 直接监听宿主机的 `2000` 端口，Apollo 桥接默认连接
  `127.0.0.1:2000`。

## 5. 验证启动

查看容器状态：

```bash
docker ps --filter name=carla_1_0_server
```

查看启动日志：

```bash
docker logs -f carla_1_0_server
```

日志没有 Vulkan/GPU 报错，并且端口已监听，说明 CARLA 已启动：

```bash
ss -ltn | grep ':2000'
```

## 6. 启动 Apollo 桥接

CARLA 就绪后，在 DreamView Plus 中启动 `nuscenes_e2e` profile 并切换到
`vehicle_test` 模式，`CarlaCosim` 模块会拉起 `/apollo/modules/carla_cosim/dag/sensor.dag`，
进程组为 `carlacosim`。

不经过 DreamView 时，直接手动启动这个 DAG：

```bash
mainboard -d /apollo/modules/carla_cosim/dag/sensor.dag
```

CARLA 换了端口时，Apollo 侧要改成同一个端口。端口在配置文件里：

- 全局默认：`modules/carla_cosim/conf/common.pb.txt` 的 `port: 2000`，改后所有模式生效。
- 只改某个模式：在该模式配置（如 `modules/carla_cosim/conf/sensor.pb.txt`）里加
  `port: 2050`，模式配置会覆盖 `common.pb.txt`。

临时调试也可以不改文件，直接用环境变量覆盖：

```bash
CARLA_PORT=2050 mainboard -d /apollo/modules/carla_cosim/dag/sensor.dag
```

Traffic Manager 端口同理，配置项是 `traffic_manager_port`，环境变量是
`CARLA_TM_PORT`。

`modules/carla_cosim/scripts/start_mainboard.sh --bridge-only` 启动的是
`modules/carla_cosim/dag/carla_cosim.dag`（旧版兼容入口，固定使用 `sensor` 配置），
不是上面的 `sensor.dag`，只适合单组件调试。

其他模式（障碍物、锁步、Compass）请按
[CARLA Co-simulation DAGs](../../../../modules/carla_cosim/dag/README.md) 选择 DAG。

发布交通灯的 DAG（`obstacle.dag`、`obstacle_lockstep.dag`、`compass_lockstep.dag`）
会读取 `/apollo/modules/map/data/carla_town10hd/base_map.txt`。该目录由工作区的
`data/map_data/carla_town10hd` 挂载。在容器内执行下面的命令，获取由 CARLA Town10HD
转换后的 Apollo 高精地图：

```bash
buildtool map get carla_town10hd
```

如果地图源里没有 `carla_town10hd`，需要从已有工作区准备
`data/map_data/carla_town10hd`，或把 `modules/carla_cosim/conf/common.pb.txt` 的 `map_file`
指到已有的 Town10HD 地图。

各 DAG 启动后的现象：

| DAG | 启动后的现象 |
| --- | --- |
| `sensor.dag` | 六路相机、追车图、原始雷达、定位/底盘/TF 持续输出；不发 `/clock`，收到 `/apollo/control` 才动 |
| `obstacle.dag` | 发障碍物和信号灯（另有定位/底盘/TF），没有图像和点云；收到 `/apollo/control` 才动 |
| `obstacle_lockstep.dag` | 发 `/clock`，每一步等 `/apollo/planning` 和 `/apollo/control`；没有外部规划控制就停在原地 |
| `compass_lockstep.dag` | 发 `/clock`、planning frame、地图路面和信号灯；默认无背景交通，等 Compass 规划控制才动 |
| `carla_cosim_compass.dag` | 自带 Compass 执行器，主车自动沿路线行驶；相机、雷达、planning frame、路面和真值都有 |
| `carla_cosim.dag` | 旧版兼容入口，类似 `sensor.dag`，额外发 planning frame、真值和路面；没有执行器，车不会自己动 |

`sensor.dag` 和 `obstacle.dag` 是实时 `STREAM`，仿真按墙钟时间推进；两个
`*_lockstep.dag` 是锁步，仿真推进依赖外部 Planning/Control。
`carla_cosim_compass.dag` 需要仓库已编译并安装 `modules/compass` 的组件库。

## 7. 停止和清理

```bash
docker stop carla_1_0_server
docker rm carla_1_0_server

# 可选：删除镜像
docker rmi carlasim/carla:1.0
```

## 8. 常见问题

**unknown runtime: nvidia**

NVIDIA Container Toolkit 没有安装或 Docker 没有重启。重新安装 toolkit 后执行
`sudo systemctl restart docker`，再用 `docker info | grep -i runtime` 确认。

**容器启动后日志报 Vulkan/GPU 错误**

先确认宿主机 `nvidia-smi` 正常，再确认容器使用了 `--runtime=nvidia` 和
`NVIDIA_DRIVER_CAPABILITIES=all`。驱动过旧时升级到 550 或更新；不要删除
`-SkipVulkanProfileCheck`。

**端口 2000 被占用**

改用其他端口，CARLA 和 Apollo 两边保持一致。下面的例子用环境变量临时覆盖，
需要长期生效时按第 6 节改配置文件：

```bash
modules/carla_cosim/scripts/start_carla.sh --gpu 0 --port 2050
CARLA_PORT=2050 mainboard -d /apollo/modules/carla_cosim/dag/sensor.dag
```

**只有一张显卡，但 CARLA 启动失败**

启动脚本默认使用 GPU 1。改成 `--gpu 0`，或设置 `CARLA_GPU=0`。

**容器名冲突**

启动脚本会自动处理已停止的同名容器，运行中的同名容器会直接复用；手动启动时
可以执行：

```bash
docker rm -f carla_1_0_server
```
