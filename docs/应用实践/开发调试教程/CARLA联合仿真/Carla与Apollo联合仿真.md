# CARLA 与 Apollo 联合仿真

本文说明如何在 `apollo-e2e` 的 DreamView+ 中把 CARLA Town10HD 场景接到 Apollo：启动协同仿真后下发路线，主车沿路线自动行驶。

CARLA 服务端的安装见 [CARLA 联合仿真安装](./Carla安装.md)。桥接 DAG、通道和配置见 [modules/carla_cosim/dag/README.md](../../../../modules/carla_cosim/dag/README.md)。

![CARLA 联合仿真](images/carla_ue5.jpg)

## 1. 开始之前

| 项目 | 要求 |
| --- | --- |
| 宿主机 | Ubuntu，已安装 Docker 和 NVIDIA 驱动 |
| 项目 | `apollo-e2e`，基于 Apollo 12.0，已进入开发容器 |
| 车型 profile | `nuscenes_e2e`。只有该 profile 的 Vehicle Test 模式包含 `CarlaCosim` |
| CARLA | 容器名 `carla_1_0_server`，RPC 端口 `2000`，场景 `Town10HD_Opt` |
| 高精地图 | 容器内执行 `buildtool map get carla_town10hd`，DreamView+ 中选择 `Carla Town10hd` |
| DreamView+ | `http://localhost:8888` |

`carla_1_0_server` 是 `modules/carla_cosim/scripts/start_carla.sh` 的默认容器名。容器还没创建时，按 [CARLA 联合仿真安装](./Carla安装.md) 拉取镜像并启动；之后每次使用执行 `docker start`。

## 2. 操作流程

| 步骤 | 操作 | 预期结果 |
| --- | --- | --- |
| 1 | `docker start carla_1_0_server` | CARLA 容器进入运行状态 |
| 2 | `aem enter`，确认 profile | 进入开发容器，当前 profile 为 `nuscenes_e2e` |
| 3 | `buildtool map get carla_town10hd` | 获取转换后的 Apollo 高精地图 |
| 4 | `aem bootstrap start --plus` | DreamView+ 在 `8888` 端口启动 |
| 5 | 打开 `http://localhost:8888` | 进入 DreamView+ |
| 6 | 设置模式和地图 | `Vehicle Test`、`Auto_Drive`、`Carla Town10hd` |
| 7 | 勾选协同仿真模块 | 桥接、控制链路和端到端规划启动 |
| 8 | 选择相机（可选） | Camera View 显示 CARLA 画面 |
| 9 | Routing Editing 下发路线 | 底部 `Routing` 按钮高亮 |
| 10 | 观察行驶 | 主视图出现红色路线，主车沿路线行驶 |

## 3. 操作步骤

### 步骤 1：启动 CARLA

在宿主机的 Apollo 工程目录执行：

```bash
docker start carla_1_0_server
docker ps --filter name=carla_1_0_server
```

`STATUS` 为 `Up` 表示容器已启动。首次使用还没有这个容器时，不要用 `docker start`，改为：

```bash
modules/carla_cosim/scripts/start_carla.sh --gpu 0
```

只有一张显卡时必须指定 `--gpu 0`，脚本默认使用 GPU 1。

![启动 CARLA 容器](images/step1_docker_start.jpg)

### 步骤 2：进入开发容器并确认 profile

```bash
aem enter
aem profile use nuscenes_e2e
```

提示符变为 `apollo@in-dev-docker:/apollo_workspace$` 后，再执行后续命令。`CarlaCosim` 只注册在 `nuscenes_e2e` 的 Vehicle Test 模式中；profile 不对时，模块列表里不会出现它。

![进入开发容器](images/step2_aem_enter.jpg)

### 步骤 3：获取 Apollo 高精地图

先获取 CARLA Town10HD 转换后的 Apollo 高精地图：

```bash
buildtool map get carla_town10hd
```

地图会安装到 `data/map_data/carla_town10hd`，DreamView+ 中显示为 `Carla Town10hd`。

### 步骤 4：启动 DreamView+

```bash
aem bootstrap start --plus
```

日志出现 `dreamview is started at http://localhost:8888` 表示启动成功。

![DreamView+ 启动日志](images/step3_bootstrap_1.jpg)

![DreamView+ 启动完成](images/step3_bootstrap_2.jpg)

### 步骤 5：打开 DreamView+

浏览器访问 `http://localhost:8888`。页面显示 `Websocket Connect` 成功，并完成 `Proto Parsing` 后进入主界面。从另一台机器访问时，把 `localhost` 换成宿主机 IP，端口仍是 `8888`。

![DreamView+ 加载页面](images/step4_dreamview_home.jpg)

进入主界面后，如果 **Modules** 中没有 `CarlaCosim`，回到容器内编译并重启：

```bash
buildtool build -p modules/carla_cosim
aem bootstrap restart --plus
```

### 步骤 6：设置模式和地图

打开左侧 **Mode Settings**，按界面上的名称设置：

| 界面项 | 选择 |
| --- | --- |
| Mode | `Vehicle Test` |
| Operations | `Auto_Drive` |
| Current Resources | `Carla Town10hd` |
| Enviroment Resources / HDMap | `Carla Town10hd` |

HDMap 列表里的 `Borregas Ave` 和 `Demo` 与当前 CARLA 场景不匹配，不要选择。列表中没有 `Carla Town10hd` 时，确认 `buildtool map get carla_town10hd` 已成功，再刷新页面。

![模式与地图](images/step5_mode_resources.jpg)

### 步骤 7：启动模块

在 **Modules** 中勾选：

| 模块 | 作用 |
| --- | --- |
| `CarlaCosim` | 连接 CARLA，发布相机、激光雷达、定位、底盘和 TF，并订阅控制指令 |
| `Transform` | 发布各坐标系之间的静态变换 |
| `Control` | 根据规划结果生成控制指令 |
| `e2e` | 端到端规划，根据路线生成行驶轨迹 |

`Canbus`、`Planning`、`Prediction` 和实车传感器驱动在这条链路里不用勾选。`ExternalCmd` 只有使用外部指令时才需要。

勾选后左下角应为 `RUNNING`。`CarlaCosim` 拉起的是 `/apollo/modules/carla_cosim/dag/sensor.dag`：它不会发布 `/clock`，主车要收到控制指令后才会移动。

DreamView+ 勾选这些模块时，实际执行的是：

```bash
mainboard -d /apollo/modules/carla_cosim/dag/sensor.dag
mainboard -d /apollo/modules/transform/dag/static_transform.dag
mainboard -d /apollo/modules/control/control_component/dag/control.dag
mainboard -d /apollo/modules/e2e/dag/e2e.dag
```

四个进程需要同时运行。不打开 DreamView+ 时，在容器内直接执行上面的命令也能拉起同一条链路。

![启动协同仿真模块](images/step6_modules.jpg)

### 步骤 8：查看 CARLA 画面（可选）

在右侧 **Camera View** 中选择话题：

| 话题 | 画面 |
| --- | --- |
| `/apollo/sensor/camera/chase/image` | 车后追车视角 |
| `/apollo/sensor/camera/front/image` | 前视 |
| `/apollo/sensor/camera/right_front/image` | 右前 |
| `/apollo/sensor/camera/left_front/image` | 左前 |
| `/apollo/sensor/camera/rear/image` | 后视 |
| `/apollo/sensor/camera/left_rear/image` | 左后 |
| `/apollo/sensor/camera/right_rear/image` | 右后 |

能看到画面，说明 CARLA 到 Apollo 的传感器链路已经打通。

![选择相机话题](images/step7_camera_view_1.jpg)

![追车视角](images/step7_camera_view_2.jpg)

### 步骤 9：下发路线

1. 点击主视图上方的 **Routing Editing**，地图会进入全屏编辑。
2. 在车道上单击添加路径点，至少包含起点和终点。长按并拖动可以调整点的朝向。
3. 点击右上角 **Save Editing**。

![添加路径点](images/step8_waypoints.jpg)

保存成功后，左下角的 **Routing** 按钮高亮。此时主视图不一定立即画出红色路线，路线会在主车开始跟踪后显示。

![路线已下发](images/step8_route_saved.jpg)

### 步骤 10：确认自动行驶

主车沿路线行驶后，主视图显示红色轨迹。右侧 Vehicle Dashboard 显示 `AUTO`、车速、档位、刹车、油门和转向；Camera View 同步显示 CARLA 画面。

![主车沿路线行驶](images/step9_autodrive_1.jpg)

![行驶中的车辆状态](images/step9_autodrive_2.jpg)

## 4. 停止

在 Apollo 容器内停止 DreamView+，再回到宿主机停止 CARLA：

```bash
aem bootstrap stop --plus
exit
docker stop carla_1_0_server
```

## 5. 常见问题

**模块列表没有 `CarlaCosim`**

先确认容器内执行过 `aem profile use nuscenes_e2e`。profile 正确后仍然没有，执行 `buildtool build -p modules/carla_cosim`，再执行 `aem bootstrap restart --plus`。

**Camera View 没有画面**

先看 CARLA 是否在运行：`docker ps --filter name=carla_1_0_server`。再看 Apollo 是否连到同一端口。默认都是 `2000`；CARLA 改用其他端口时，启动桥接前设置相同的 `CARLA_PORT`，或修改 `modules/carla_cosim/conf/common.pb.txt` 的 `port`。

**有相机画面，但车不动**

确认 `CarlaCosim`、`Transform`、`Control`、`e2e` 都已勾选，Operations 为 `Auto_Drive`，并且 **Routing** 按钮高亮。这条链路不依赖单独勾选 `Canbus` 或 `Planning`。

**下拉框没有追车视角**

追车相机由 `modules/carla_cosim/conf/sensor.pb.txt` 的 `publish_chase_camera` 控制。确认它为 `true` 后，重新勾选 `CarlaCosim`。

**页面打不开**

确认启动日志包含 `dreamview is started`。远程访问时使用宿主机 IP，并检查防火墙是否放行 `8888`。

**想换成障碍物或锁步仿真**

本文勾选 `CarlaCosim` 时固定启动 `sensor.dag`。障碍物、锁步和 Compass 演示要改用其他 DAG，见 [modules/carla_cosim/dag/README.md](../../../../modules/carla_cosim/dag/README.md)。
