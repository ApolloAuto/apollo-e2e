# ADVersa-Plan planner（`AdversaPlanner` / `AdversaCarlaPlanner`）

> **致谢**：DiT 规划模型和采样流程来自 ADVersa-Plan：
> *ADVersa-Plan: Abductive Real-Crash Elicitation for Egocentric Safe Planning*.
> Lei-lei Li, Yibo Yuan, Xu Zhang, Haojie Wei, Haitao Qian, Hao-wen Wang,
> Liting Jiang, Xuefeng Jiang, Ke Wang, Junbin Xiao, Jianwu Fang.
> arXiv:2612.03231v1, 2026.
> [K2026AI/ADVersa_Plan](https://github.com/K2026AI/ADVersa_Plan)。
> 权重用上游 Model Zoo 的 `planner_r50.ckpt`，由 `export_null.py` 导出为 ONNX。
> 上游还基于 Drive-JEPA、V-JEPA 2 和 SUV。感谢以上作者的工作。

在 Apollo 进程内用 TensorRT 跑发布版 **Null** 模型（16 层 DiT、5 步 DDIM、
opset 17）。`planner_r50.ckpt` 已包含视觉编码器；带 CMVP、Qwen、记忆更新和
测试时适配的 Reflection 模式有独立推理流程，不在本插件里。

两个插件类共用同一套权重，区别只在**采样入口和输出处理**：

| 类 | 配置 / DAG | 用途 |
| --- | --- | --- |
| `AdversaPlanner` | `conf/adversa_config.pb.txt` / `dag/adversa.dag` | 独立入口，沿用 CPU 参考的 8 个原始位姿，输出到 `/apollo/e2e/adversa/planning` |
| `AdversaCarlaPlanner` | `conf/adversa_carla.pb.txt` / `dag/adversa_carla.dag` | CARLA 闭环，复现 `risk_dit_model.py` 在 CUDA 上的采样，输出到 `/apollo/planning` |

自车规划模型没有目标检测头，所以同前缀下的 obstacles / prediction 频道没有模型检测目标。

## 1. 文件

```text
planners/adversa/
  adversa_planner.cc        两个插件类
  carla_trajectory.{h,cc}   后处理关闭时的 17 点 iLQR 参考
  carla_trajectory_test.cc  数值等价回归
  export_null.py            从 ckpt 导出两个 ONNX
  model/
    context.onnx            编码一帧图像 + 车辆状态 → context / condition
    step_seeded.onnx        复用同一份 DiT 权重做一次去噪 → result
    adversa.pb.txt          上面的 context 图
    adversa_step.pb.txt     上面的去噪图
  BUILD, plugins.xml, README.md
```

导出用 PyTorch 2.6 的传统 ONNX exporter。导出图同时保留 CPU seed-0 和 CUDA seed-0
两种初始噪声；独立入口用 CPU 参考值，CARLA 入口用 CUDA 值。
目标机用 GPU 0 构建两个 FP32 engine，**模型目录必须可写**。

```bash
python modules/e2e/planners/adversa/export_null.py \
  <ADVersa_Plan 仓库> <weights/planner_r50.ckpt> modules/e2e/planners/adversa/model
buildtool build -p modules/e2e --gpu -j 8
```

## 2. 张量

| 张量 | 含义 |
| --- | --- |
| `camera [1,3,2,256,512]` | 前视 RGB，先旧后新，按采样时间找 0.5 秒前的帧，起步时复用最早可用帧。独立入口用 1920×1080、上下各裁 28 行；CARLA nuScenes 相机用原生 704×396、上下各裁 10 行。裁完缩放到 512×256、转 `[0,1]`，图内做 ImageNet 归一化 |
| `status [1,8]` | 前四位是命令，左转/直行/右转分别是下标 0/1/2。独立入口给自车 `vx, vy, ax, ay`；CARLA 入口按 HUGSIM 的标量状态给底盘车速和实测纵向加速度，`vy`、`ay` 为 0 |
| `context [1,145,256]` / `condition [1,256]` | context 图的两个输出，去噪时复用 |
| `actions [1,8,3]` / `index [1]` / `use_cuda_seed [1]` | 当前 8 个位姿、去噪步下标、是否用 CUDA 种子 |
| `result [1,8,3]` | 第 5 步输出：8 个未来位姿，相对时间 0.5~4 秒，都相对当前后轴。`x` 前、`y` 左，航向逆时针为正，距离米、角度弧度 |

## 3. `enable_postprocessing` 的两种模式

在 `conf/adversa_carla.pb.txt` 里改这个开关，重启规划的 `mainboard` 生效；
启动日志会打印实际值。两种模式都向 Control 的 `/apollo/planning` 发布。

| 值 | CARLA 怎么生成轨迹 |
| --- | --- |
| `true`（CARLA 默认） | 模型给 8 个路径点，低速起步时插件检查短暂的车后前缀。公共转换器读取所有保留的点，结合车道、地图和终点规划路径与速度，输出 81 个控制参考点（0~4 秒，每 0.05 秒一个）。第 4 秒的位置由规划后的路径和速度共同决定 |
| `false` | 插件取全部 8 个模型点的 `x/y`，补上当前后轴原点，按 0.25 秒插值得到 17 个状态参考，按相邻位移求航向。iLQR 从实测车速和前轮角出发，用当前车辆轴距和转向限幅，生成含速度、加速度和曲率的 4 秒轨迹。D 挡下速度下限为零。公共输出层把结果变换到世界坐标，不再做车道或终点修正 |

这对应发布版 HUGSIM 的 Null 推理入口与重采样控制器
（`ADVersa_Plan-main/hugsim/rcp_hugsim_planner.py`、`run_resampled_controller.py`，
需自行准备上游仓库）。上游直接执行每次求解的首个控制量，Apollo 向 Control 发布本次求解的状态序列。

无路由停车、手动 STOP、倒车保护和有效性检查在两种模式下都生效。
这个开关不改变 ONNX/TensorRT 推理和必要的输出解码，主要改变轨迹和目标车速。

要核对 CARLA 当帧实际使用的 8 个预测，在启动命令前加
`GLOG_vmodule=adversa_planner=4`：日志的 `cmd_lsr` 按左、直、右排列，
`raw_flu` 是拟合前的输出。

## 4. 数值等价性

由 `carla_trajectory_test.cc` 覆盖：同一批固定输入下，插件输出的 8 个原始位姿与
PyTorch FP32 参考一致；C++ 与 Python 的 iLQR 在同样车辆参数下给出一致的首个控制量；
起步、左转、右转、全反向各有对应用例。**改插件或 iLQR 后跑这个用例，不要靠回放目测。**

## 5. 跑起来

独立入口（隔离回放，不接控制、不接车）：

```bash
APOLLO_ONNX_TRT_OPT_LEVEL=0 APOLLO_ONNX_TRT_WORKSPACE_MB=2048 \
  APOLLO_ONNX_TRT_FORCE_FP32=1 APOLLO_ONNX_TRT_NO_TF32=1 \
  mainboard -d modules/e2e/dag/adversa.dag
```

前视输入是 `/apollo/sensor/camera/front/image`，类型 `apollo.drivers.Image`。
部分录包里的 `front/image/compressed` 是 `CompressedImage`，回放前要解码或转成 `Image`。
组件还读 `/apollo/localization/pose`、`/apollo/canbus/chassis` 和规划指令。

CARLA 实时闭环需要 CARLA 桥和 Control 同时运行。以 `sensor.dag` 和 Audi TT 为例：

```bash
# 终端 1：CARLA 桥，发布相机、定位、底盘和 TF
mainboard -d /apollo/carla_cosim/dag/sensor.dag

# 终端 2：Control，使用匹配的车型 profile
mainboard -d /apollo/modules/control/control_component/dag/control.dag

# 终端 3：路由服务和 ADVersa
mainboard -d /apollo/modules/external_command/process_component/dag/external_command_process.dag \
          -d /apollo/modules/e2e/dag/adversa_carla.dag
```

车型 profile 要和桥的自车一致，例如 `sensor.dag` 用 `nuscenes_occ`，
`obstacle_lockstep.dag` 用 `carla_mkz`。

若路由服务已启动，只需保留 `-d .../adversa_carla.dag`。在 Dreamview 选 Town10HD 车道上的
终点并发送路由；日志里的 `Hold-stop cleared, was NO_ROUTING` 表示路由已匹配。
确认车辆是否跟踪轨迹，可同时看 `/apollo/planning` 首点的 `v/a`、后续点的 `v`
和 `/apollo/canbus/chassis` 的实测车速。

锁步闭环使用 `obstacle_lockstep.dag`：桥发布 `/clock`、障碍物和交通灯，ADVersa 发布
`/apollo/planning`，Control 发布 `/apollo/control`。所有进程使用同一个
`CYBER_DOMAIN_ID`，外部模块使用 `MODE_MOCK` 时钟：

```bash
# 终端 1：CARLA 桥
mainboard -d /apollo/carla_cosim/dag/obstacle_lockstep.dag

# 终端 2：路由服务
mainboard -d /apollo/modules/external_command/process_component/dag/external_command_process.dag

# 终端 3：Control
mainboard -d /apollo/modules/control/control_component/dag/control.dag

# 终端 4：ADVersa
mainboard -d /apollo/modules/e2e/dag/adversa_carla.dag
```

出生点、步长、仿真时长和背景交通在 `carla_cosim/conf/obstacle_lockstep.pb.txt` 里设置，
例如 `spawn_index: 10`、`fixed_delta_s: 0.02`、`max_sim_s: 15`、
`traffic_vehicles: 0`、`traffic_walkers: 0`。CARLA 端口用 `CARLA_PORT` 覆盖，
Traffic Manager 端口用 `CARLA_TM_PORT` 覆盖。

## 6. 已知边界

- 路口配置用 16 米前视和 25° 转角阈值；这与 VAD/FlowAD 的配置是分开的。
- 发布版 HUGSIM 默认还使用 BF16 自动混合精度，本插件的 FP32 对照测的是 FP32 路径。
- 关闭后处理的路径完全由模型 8 个点决定，不做车道或终点修正，偏离路由时靠
  `NO_ROUTING` 停车兜底。
- 独立入口保留 CPU 参考的 8 个原始位姿，不要拿它当 CARLA 闭环的实际控制参考。

## 相关

- 接口契约：[planner_api](../../docs/planner_api.md)
- 规划链路与两种模式：[planning](../../docs/planning.md)
- 接入新模型：[onboarding](../../docs/onboarding.md)
