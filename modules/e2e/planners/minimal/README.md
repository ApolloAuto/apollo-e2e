# MinimalPlanner：最小可用例子

`MinimalPlanner` 不做感知：它只读车速，用 ONNX 算两个轨迹点。存在的意义是
**在只有 GPU 和 Apollo 的情况下验证整条接入链路**：
Cyber 加载插件 → 建 engine → 填输入 → 推理 → 解码 → `E2EPlanOutput`。
相机同步、定位配对、路由和场景规则都不在这条链路里，那些要在组件里回放才验证得到。

第一个接入的模型从这里复制，接入流程见 [onboarding](../../docs/onboarding.md)。

## 1. 跑通

从工作区根目录：

```bash
buildtool build -p modules/e2e --gpu
bash modules/e2e/planners/minimal/run_smoke.sh
```

脚本把 ONNX 和模型配置复制到它打印出的临时目录，从**已安装**的插件索引加载插件，
起两个独立进程：

| 进程 | 做什么 |
| --- | --- |
| `cold` | `Init()` 用 TensorRT parser 读 ONNX，生成 `minimal.onnx.fp32.trt.engine` |
| `warm` | `Init()` 反序列化同一个 engine，并检查没有重新写 engine |

两个进程都会用 2 m/s 和 4 m/s 各调一次 `Step()`，检查轨迹点和 `ValidE2EPlanOutput()`。
以退出码为准，不要只看有没有打印 PASSED。

测试进程直接构造 `E2EObservation`，所以失败能定位到插件、TensorRT 或解码三处之一。
脚本用 `/opt/apollo/neo` 的已安装库，并在进程启动时预加载公共推理库。

## 2. 两个绑定

用 Python `onnx` 打印自己模型的输入输出（名字、dtype、每一维），再填进模型配置：

```bash
python3 - <<'PY'
import onnx
m = onnx.load("modules/e2e/planners/minimal/model/minimal.onnx")
onnx.checker.check_model(m)
print("opsets:", [(o.domain or "ai.onnx", o.version) for o in m.opset_import])
init = {t.name for t in m.graph.initializer}
for d, vs in (("in", [t for t in m.graph.input if t.name not in init]), ("out", m.graph.output)):
    for v in vs:
        t = v.type.tensor_type
        print(d, v.name, onnx.TensorProto.DataType.Name(t.elem_type),
              [x.dim_value if x.HasField("dim_value") else x.dim_param or "?" for x in t.shape.dim])
PY
```

| 方向 | 名字 / 类型 / 形状 | Apollo 里从哪来、到哪去 |
| --- | --- | --- |
| 输入 | `ego_speed` FLOAT `[1,1,1]` | `observation.chassis->speed_mps()` → `Blob("ego_speed")->mutable_cpu_data()[0]` |
| 输出 | `ego_waypoints` FLOAT `[1,2,2]` | `Synchronize()` 后读 `cpu_data()`，按 `[batch, waypoint, xy]` 解码到 `E2EPlanOutput.ego_plan` |

模型配置 `model/minimal.pb.txt`：每个 `shape:` 写一维，顺序与 ONNX 相同；
`proto_file` 和 `weight_file` 都写 ONNX 文件名；相对路径以**模型配置所在目录**为起点。
`framework: Onnx` 让公共后端在目标机建 engine（规则见 [inference](../../docs/inference.md)）。

## 3. 复制成自己的模型

```bash
cp -r modules/e2e/planners/minimal modules/e2e/planners/my_model
```

| 要改的地方 | 改成什么 |
| --- | --- |
| `BUILD` / `plugins.xml` | `.so` 名字、注册的类全名、`apollo::perception::camera::MyModelPlanner`、`BaseE2EModel` 基类、模型资源列表、smoke 可执行文件名 |
| `model/` | 自己的 ONNX 和 `my_model.pb.txt`，逐个核对名字、方向和每一维 |
| `minimal_planner.cc` `Init()` | 类名、文件末尾的注册宏；保留配置解析和 `CreateInferenceEngine(...)`，逐个查找并校验 Blob |
| `InputSpec()` | 相机数量、resize 尺寸、源图裁剪区域 |
| `Step()` 写输入 | 按 ONNX 的轴顺序和单位写入；输出增量要先累加再转坐标系 |
| `Step()` 读输出 | 按模型语义解码；ego 点用米、ego FLU 绝对位置、正的递增相对时间，至少两个点 |
| `minimal_smoke.cc` / `run_smoke.sh` | 类名、配置名、模型名、缓存名；用你自己的固定输入和参考输出替换断言 |

第一轮先把导出机保存的张量直接写进 Blob，逐个和原始模型输出对齐；
对齐之后再接真实 `E2EObservation` 的打包与解码。图像槽位、标定、输出坐标系的含义只能来自你的模型和训练代码，ONNX 检查只列静态结构。

## 4. 交给 E2EComponent

复制 `conf/e2e_config.pb.txt` 改这几处：

```protobuf
model_plugin: "MinimalPlanner"
camera_detection {
  camera_name: "CAM_BACK"   # 只用于 DataProvider 的传感器名，不影响触发相机的选择
  gpu_id: 0
  plugin_param {
    config_path: "<模型目录的绝对路径>"
    config_file: "minimal.pb.txt"
  }
  channel {
    input_camera_channel_name: "/apollo/sensor/camera/rear/image"
  }
}
```

组件用 `model_plugin` 建实例，把两个路径和 `gpu_id` 传给 `Init()`，
再检查 `InputSpec().num_cameras` 等于配置里的图像话题数。当前组件由
`/apollo/sensor/camera/rear/image` 触发。`MinimalPlanner` 声明一路相机，ONNX 只用车速。
其他模型把相机列表按训练时的槽位顺序排好，并按录包设定 chassis、定位和 routing 话题。

然后在复制的 DAG 里把 `config_file_path` 指向这份配置，
按 [onboarding](../../docs/onboarding.md) 第 5 节验收三路输出。

## 5. 排查

| 第一个失败点 | 先看什么 |
| --- | --- |
| `Cyber could not create MinimalPlanner` | 本次 build 是否已安装；`/opt/apollo/neo/share/cyber_plugin_index` 的索引、`plugins.xml` 路径、注册宏的全限定类名 |
| `engine init failed` / parser / binding 报错 | `cold` 日志里第一条 parser 错误；TensorRT 库版本、ONNX 算子与属性、动态 shape、dtype、名字不匹配 |
| 轨迹数值不对 | 用同一输入先比原始 Blob，再查坐标轴、单位、点顺序、是否需要累加 |
| 冷启动成功、热启动失败 | `warm` 日志的反序列化错误；是否同一张 GPU、同一模型、同一 TensorRT |
| Smoke 通过、回放没轨迹 | 触发相机话题、定位时间戳、底盘车速；再看组件日志区分 planner 失败和场景规则触发的停车 |
