# carla_cosim

CARLA 与 Apollo 的 C++ 桥接模块。它连接 CARLA Server，发布相机、激光雷达、定位、底盘、
TF、障碍物真值和交通灯，并可以把 `/apollo/control` 转换后写回 CARLA 车辆，形成
感知—规划—控制闭环。

- 推进方式：`STREAM` 按实时节奏推进，`LOCKSTEP` 由 `/clock` 驱动并等待规划控制结果。
- 驾驶来源：`APOLLO` 使用外部 Apollo 规划和底盘控制，`AUTOPILOT` 使用 CARLA 自带控制。
- 传感器与真值：六路相机、原始激光雷达、定位/底盘/TF、障碍物、交通灯和可行驶路面。

## 启动

先启动 CARLA Server：

```bash
modules/carla_cosim/scripts/start_carla.sh --gpu 0
```

再按场景选择一个 DAG：

```bash
mainboard -d /apollo/modules/carla_cosim/dag/sensor.dag
```

各 DAG 的用途、启动后的现象和锁步行为见 [dag/README.md](dag/README.md)。

## 配置

公共配置在 `conf/common.pb.txt`，各模式通过 `base_config_file` 继承它。常用项：

- `port`：CARLA RPC 端口，默认 `2000`；也可用 `CARLA_PORT` 临时覆盖。
- `traffic_manager_port`：Traffic Manager 端口，默认 `8000`；环境变量为 `CARLA_TM_PORT`。
- `execution`：`STREAM` 或 `LOCKSTEP`。
- `driver`：`APOLLO` 或 `AUTOPILOT`。
- `publish_cameras`、`publish_raw_lidar`、`publish_tf`、`publish_perception`、
  `publish_traffic_lights`：控制各类通道的发布。

交通灯类 DAG 需要 `/apollo/modules/map/data/carla_town10hd/base_map.txt`。该目录来自
工作区的 `data/map_data/carla_town10hd`；单独发布源码时 `data/` 不随仓库提供，需要另行
准备地图，或修改 `conf/common.pb.txt` 的 `map_file`。

完整安装步骤见
[CARLA 联合仿真安装](../docs/应用实践/开发调试教程/CARLA联合仿真/Carla安装.md)。
