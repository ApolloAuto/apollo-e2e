# 推理引擎：ONNX 怎么变成可用的 engine

planner 不直接开模型文件，统一通过 `engine/inference_engine.h`：

```cpp
auto engine = CreateInferenceEngine(model_info, model_root, gpu_id);
engine->Blob("img")->mutable_gpu_data();          // 显存里的张量
engine->Blob("timestamp")->mutable_cpu_data()[0] = t;
engine->Infer();
engine->Synchronize();                            // 读输出前必须同步
```

`ApolloInferenceEngine` 只是 `modules/perception/common/inference` 的一层薄封装：
配置里写 `framework: Onnx`，就会映射到 `SingleBatchInference`。
真正的 TensorRT 代码在
`modules/perception/common/inference/onnx/onnx_single_batch_infer.cc`。

## 1. 模型配置 `ModelParam`

`proto/model_param.proto`。最小例子（`planners/minimal/model/minimal.pb.txt`）：

```protobuf
info {
  name: "minimal"
  framework: Onnx
  proto_file { file: "minimal.onnx" }
  weight_file { file: "minimal.onnx" }
  inputs  { name: "ego_speed"     shape: 1 shape: 1 shape: 1 }
  outputs { name: "ego_waypoints" shape: 1 shape: 2 shape: 2 }
}
```

规则：

- `inputs/outputs` 的名字、顺序、每一维必须和 ONNX 完全一致，全静态 shape，batch 1
- 相对路径以**模型配置所在的目录**为起点
- `class_names` 的顺序决定解码时的类别下标，必须和训练一致
- `score_threshold` / `map_score_threshold` 是解码门限，不是发布门限
- `camera_projection` 给出"模型坐标系 → 源图（模型 resize 之前）"的 4×4 矩阵

## 2. engine 缓存

路径固定为 `<模型文件> + (.fp32|.fp16) + .trt.engine`，写在 ONNX 旁边——
**模型目录必须可写**。

需要删掉缓存重建的情况：

- ONNX 比缓存新
- 反序列化失败（常见是精度不匹配）
- 换 GPU、换 TensorRT 版本、改了 builder 参数

仓库里的 `.trt.engine` 都是某台机器的产物，不要当交付物，也不要提交。
交付 ONNX + 模型配置，engine 在目标机上生成。

## 3. 环境变量

| 变量 | 默认 | 作用 |
| --- | --- | --- |
| `APOLLO_ONNX_TRT_FORCE_FP32` | 组件启动时设为 `1` | 只有 `"1"` 算 FP32；**空串等价于 FP16**，所以组件会把空串重写成 `1` |
| `APOLLO_ONNX_TRT_WORKSPACE_MB` | 1024 | TensorRT 构建时允许占用的显存上限；FlowAD 用 8192 |
| `APOLLO_ONNX_TRT_OPT_LEVEL` | 未设 | builder 优化等级，诊断用；调低不保证关掉算子融合 |
| `APOLLO_ONNX_TRT_NO_TF32` | 未设 | 非 `"0"` 时关掉 TF32，做数值对照用 |
| `APOLLO_ONNX_TRT_CUDA_GRAPH` | 未设 | 非 `"0"` 时启用 CUDA Graph（首帧预热后捕获） |

组件的 FP32 策略（`e2e_component.cc:1096`）：没设 → 设为 `1`；设成空串 → 重写成 `1`；
其他值 → 尊重外部设置。**改精度必须删 `.trt.engine`**。

## 4. 绑定检查的边界

后端按名字、方向、绑定维度和**字节数**检查。这意味着元素总数相同的维度交换
（例如 `[1,3,256,512]` 与 `[1,512,256,3]`）能通过字节检查。
每一维的尺寸和 dtype 仍然要人工核对。

`Infer()` 返回 `true` **只表示调用已经发出去了**，不代表 GPU 算完；
TensorRT 入队失败由底层打日志。`Synchronize()` 检查流同步状态，
也不能单独证明入队成功。

## 5. 同步

- 图像张量走显存（`mutable_gpu_data`），CPU 侧的元数据走 `mutable_cpu_data`
- 读输出前必须 `Synchronize()`
- 现有实现用阻塞 CUDA event 等待，CPU 睡眠而不是忙等。这依赖
  `SingleBatchInference` 的阻塞流顺序；**换成非阻塞流后必须改成显式的流/event 交接**
- 时序状态可以直接在显存里从输出拷到输入，不必经过内存（FlowAD 的 10 对绑定就是这么做的）

## 6. 图像预处理

用 `planners/common/image_preprocess_gpu.h`，不要各写一份：CUDA 完成
uint8→float、ImageNet 归一化、HWC→CHW、补零，保持 RGB 顺序与 CPU 参考位级一致
（`e2e_image_preprocess_test` 比对 float 的位模式）。

`APOLLO_E2E_CPU_PREPROCESS=1` 切回 CPU 参考路径，只做 A/B。

## 7. 排障顺序

| 现象 | 先看什么 |
| --- | --- |
| 插件加载不到 | 本次 build 是否已安装；`/opt/apollo/neo/share/cyber_plugin_index` 里的索引、`plugins.xml` 路径、注册宏的全限定类名；`APOLLO_PLUGIN_INDEX_PATH` |
| `engine init failed` / parser 报错 | cold 日志的第一条 parser 错误；TensorRT 库版本、ONNX 算子与属性、动态 shape、dtype、名字不匹配 |
| 冷启动成功、热启动失败 | warm 日志的反序列化错误；是否同一张 GPU、同一模型、同一 TensorRT |
| `ForeignNode` / `illegal memory access` | **不要直接归因于显存不足**。历史上是 parser 在 builder 消费网络前就被销毁，网络引用了已释放的权重；现在 parser 的生命周期覆盖整个构建 |
| 输出数值不对 | 先用同一输入对比原始 Blob，再查坐标轴、单位、点顺序、是否需要累加 |
| 跑得好但很慢 | 把 `detail_enqueue`（CPU 侧提交）和 `detail_gpu_wait`（等 GPU）分开看，见 [../tools/README.md](../tools/README.md) |

## 8. FlowAD 特有

当前部署图保留了 5 个**真实按分数选择的 TopK**（K=300/600/67/50/10，K 以常量携带），
TensorRT 8.6 可以直接构建。**不要**再对它做静态 first-K 替换
（`onnx_export/flowad_replace_topk_static.py` 是非等价近似，现在默认报错）。

结构校验：`python3 modules/e2e/tools/check_flowad_model.py <onnx>`。
它只验证 19 入 21 出的名称/形状/类型与 5 个 TopK 的属性，
**结构通过不等于数值等价或召回达标**。
