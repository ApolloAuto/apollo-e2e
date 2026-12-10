# CARLA Co-simulation DAGs

本目录中的 DAG 都由 `mainboard -d` 启动。先启动 CARLA Server，再按使用场景选择一个 DAG。

CARLA Server 的安装和启动见
[CARLA 联合仿真安装](../../docs/应用实践/开发调试教程/CARLA联合仿真/Carla安装.md)。

## 先看结论

| 使用场景 | DAG |
| --- | --- |
| 运行已集成的实时 Compass 演示 | `carla_cosim_compass.dag` |
| 使用标准 Apollo Planning/Control 做锁步闭环 | `obstacle_lockstep.dag` |
| 使用 Compass Planning/Control 做锁步闭环 | `compass_lockstep.dag` |
| 给外部 Apollo 系统提供相机和激光雷达数据 | `sensor.dag` |
| 给外部 Apollo 系统提供 CARLA 障碍物和交通灯 | `obstacle.dag` |
| 兼容旧脚本或做单组件调试 | `carla_cosim.dag` |

要开箱即用的 Compass 演示，用 `carla_cosim_compass.dag`（需要先构建
`modules/compass`）；只使用标准 Apollo 时，从 `sensor.dag` 或
`obstacle_lockstep.dag` 开始。

`obstacle.dag`、`obstacle_lockstep.dag` 和 `compass_lockstep.dag` 会发布交通灯，
需要 `/apollo/modules/map/data/carla_town10hd/base_map.txt`。该目录来自工作区的
`data/map_data/carla_town10hd`；单独发布源码时 `data/` 不会随仓库提供，需要另行准备地图，
或修改 `modules/carla_cosim/conf/common.pb.txt` 的 `map_file`。

## 启动后的现象

| DAG | 启动后的现象 |
| --- | --- |
| `carla_cosim_compass.dag` | 主车自动沿路线行驶（`start_carla.sh --window` 时能直接看到）；六路相机、追车图、原始雷达、planning frame、可行驶路面和真值都有 |
| `obstacle_lockstep.dag` | 先发 `/clock` 并在起点等待，每步收到匹配的 `/apollo/planning` 和 `/apollo/control` 才推进；没有外部规划控制时画面停在原地 |
| `compass_lockstep.dag` | 发 `/clock`、planning frame、地图路面和信号灯；默认没有背景车辆和行人，等 Compass 规划控制才动 |
| `sensor.dag` | 六路相机、追车图、原始雷达、定位、底盘和 TF 持续输出；没有 `/clock`，收到 `/apollo/control` 才动 |
| `obstacle.dag` | 发障碍物和信号灯（另有定位/底盘/TF），没有图像和点云；收到 `/apollo/control` 才动 |
| `carla_cosim.dag` | 现象接近 `sensor.dag`，额外发 planning frame、真值和可行驶路面；DAG 里没有执行器，车不会自己动 |

## 启动示例

```bash
mainboard -d /apollo/modules/carla_cosim/dag/carla_cosim_compass.dag
```

更换场景时只替换 DAG 路径，例如：

```bash
mainboard -d /apollo/modules/carla_cosim/dag/obstacle_lockstep.dag
```

## DAG 说明

### `carla_cosim_compass.dag`

推荐作为日常 Compass 入口。该 DAG 启动三个组件：

- `CarlaCosimComponent`，读取 `conf/compass.pb.txt`。
- `CarlaExecutorComponent`，读取 `/carla/compass/planning_frame`。
- `RollingLidarMapComponent`，读取 `/apollo/sensor/lidar/carla/PointCloud2`。

使用 `sensor` 模式和 `STREAM` 方式运行。发布六路相机、追车相机、原始激光雷达、Compass 规划帧、可行驶路面、定位、底盘和 TF，适合启动一套完整的实时 Compass 演示。

启动后主车会自动起步，沿默认 250 m 路线以约 8 m/s 行驶（用 `start_carla.sh --window`
启动 CARLA 时能直接看到）；Cyber 上同时有六路相机（front、right_front、left_front、
rear、left_rear、right_rear）、追车图、原始雷达、planning frame、可行驶路面和真值。
该 DAG 依赖 `modules/compass` 的两个组件库，库缺失时 mainboard 会启动失败。

```bash
mainboard -d /apollo/modules/carla_cosim/dag/carla_cosim_compass.dag
```

### `sensor.dag`

只启动 CARLA 桥接组件，读取 `conf/sensor.pb.txt`。

发布六路相机、追车相机、原始激光雷达、定位、底盘和 TF，订阅 `/apollo/control`。适合由开发者另外启动 Apollo 感知、预测、Planning 和 Control。

启动后 CARLA 里会生成主车，并默认尝试生成 10 辆背景车和 15 个行人，Cyber 上持续出现
六路相机、追车图、原始雷达、定位、底盘和 TF；没有 `/clock`，也没有障碍物和信号灯。
如果没有其他模块发布 `/apollo/control`，主车会保持制动不动。

```bash
mainboard -d /apollo/modules/carla_cosim/dag/sensor.dag
```

### `obstacle.dag`

只启动 CARLA 桥接组件，读取 `conf/obstacle.pb.txt`。

将 CARLA Actor 几何作为障碍物，将 CARLA 信号灯状态作为 Apollo 交通灯输入，同时发布定位、底盘和 TF，并订阅 `/apollo/control`。使用实时 `STREAM` 方式，不发布相机、激光雷达或 Compass 规划帧。

启动后没有图像和点云，Cyber 上只有 `/apollo/perception/obstacles`、
`/apollo/perception/traffic_light`、定位、底盘和 TF；主车同样要收到 `/apollo/control`
才会移动，适合只验证规划控制对障碍物和红绿灯的反应。

```bash
mainboard -d /apollo/modules/carla_cosim/dag/obstacle.dag
```

### `obstacle_lockstep.dag`

只启动 CARLA 桥接组件，读取 `conf/obstacle_lockstep.pb.txt`。

发布 `/clock`、障碍物、交通灯、定位、底盘和 TF，订阅 `/apollo/planning` 和 `/apollo/control`。该 DAG 适合标准 Apollo Planning/Control 锁步闭环，但不会启动 Planning 或 Control 本身，相关 DAG 必须另行启动。

启动后先发 `/clock` 并在起点等待，每个仿真步都要收到时间戳匹配的 `/apollo/planning`
和 `/apollo/control` 才继续；没有外部 Planning/Control 时，CARLA 画面会停在原地。

```bash
mainboard -d /apollo/modules/carla_cosim/dag/obstacle_lockstep.dag
```

### `compass_lockstep.dag`

只启动 CARLA 桥接组件，读取 `conf/compass_lockstep.pb.txt`。

发布 `/clock`、Compass 规划帧、基于车道地图的可行驶路面和交通灯，订阅 `/apollo/planning` 和 `/apollo/control`。该模式不发布 RGB 相机和原始激光雷达。Compass Planning/Control 组件必须另行启动。

启动后主车单独出现在地图上（默认不生成背景车辆和行人），Cyber 上有 `/clock`、
planning frame、地图路面和信号灯；没有 Compass 规划控制输出 `/apollo/planning`、
`/apollo/control` 时同样停在原地。

```bash
mainboard -d /apollo/modules/carla_cosim/dag/compass_lockstep.dag
```

### `carla_cosim.dag`

兼容旧启动方式和单组件调试。配置入口是 `modules/carla_cosim/carla_cosim_config.pb.txt`，继承公共配置并使用 `sensor` 模式。新的传感器场景应优先选择 `sensor.dag`。

现象接近 `sensor.dag`，但默认还会发 `/carla/compass/planning_frame`、
`/carla/ground_truth/obstacles` 和 `/apollo/sensor/lidar/traversable_cloud_map`；
DAG 里没有 Compass 执行器，主车不会自己动。

```bash
mainboard -d /apollo/modules/carla_cosim/dag/carla_cosim.dag
```

## 最容易混淆的两点

`sensor.dag`、`obstacle.dag`、`obstacle_lockstep.dag` 和 `compass_lockstep.dag` 只启动 CARLA 桥接组件，不负责启动 Apollo 或其他 Planning/Control DAG。

`carla_cosim_compass.dag` 包含 Compass Executor 和 Rolling Lidar Map，但它仍不是一套完整的 Apollo 自动驾驶 DAG。需要标准 Apollo 规划控制时使用 `obstacle_lockstep.dag`，并另行启动对应模块。

每个 DAG 的组件、库和目标配置文件可通过以下命令核对：

```bash
rg 'module_library|class_name|config_file_path' /apollo/modules/carla_cosim/dag/*.dag
```
