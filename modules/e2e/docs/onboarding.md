# 接入并验收一个新模型

写给"要把一个新的 E2E ONNX 模型接进 Apollo"的人。读完这一篇你应该能：
放好文件、写插件、改配置、跑通验收。

接口细节看 [planner_api.md](planner_api.md)，推理细节看 [inference.md](inference.md)，
最完整的现成例子是 [FlowAD](../planners/flowad/README.md)。

## 1. 你要交付什么

两样东西，**engine 不在其中**：

1. **ONNX 文件**：全静态 shape，batch 1，算子在 TensorRT 8.6 支持范围内
2. **插件源码**：`planners/<name>/`，编译成 `lib<name>_model.so`

TensorRT engine 在目标机上生成（规则见 [inference.md](inference.md) 第 2 节）。

## 2. ONNX 硬性要求

- 全静态 shape，batch = 1，不能有动态维度（除非同时提供 TensorRT profile）
- 输入输出的**名字、顺序、每一维**都要能写进模型配置
- 类别顺序必须和训练一致，输出语义不能改
- 不要用未批准的 custom domain/算子来绕过 parser
- 保留真实的按分数选择 TopK，不要为了过 parser 换成固定前 K 条

导出后先做结构检查，再进 Apollo：

```bash
python3 -I modules/e2e/tools/check_flowad_model.py <你的模型>.onnx   # FlowAD 专用
```

其他模型至少用 `onnx.checker` 检查完整性，并打印输入输出。

## 3. 代码放哪

```text
planners/<name>/
  BUILD            apollo_plugin + apollo_package
  plugins.xml      注册插件类
  <name>_planner.{h,cc}    继承 BaseE2EModel，实现 4 个方法
  model/            ONNX + 模型配置（<name>.pb.txt）
  README.md         这个模型的张量、坐标系、注意事项
```

实现这 4 个方法（签名见 [planner_api.md](planner_api.md) 第 1 节）：

| 方法 | 要点 |
| --- | --- |
| `Init` | 读模型配置、建 engine、初始化时序状态 |
| `InputSpec` | 相机数、resize、裁剪 |
| `Step` | 打包 → 推理 → 同步 → 解码 → 填 `E2EPlanOutput` |
| `Name` | 日志用 |

三条硬边界：

- 模型特有的修正留在自己的 `Step()` 里，不要下沉到公共转换器
- 不要依赖别的 planner 的标定、时序状态或解码器（`check_architecture.py` 会检查）
- 不要在 `E2EComponent` 里按模型名加分支

## 4. 加插件和配置

`plugins.xml`：

```xml
<library path="modules/e2e/planners/<name>/lib<name>_model.so">
    <class type="apollo::perception::camera::<YourPlanner>"
           base_class="apollo::perception::camera::BaseE2EModel"></class>
</library>
```

`BUILD` 用 `apollo_plugin(name = "lib<name>_model.so", ...)` + `apollo_package()`，
依赖至少包含 `//modules/e2e/engine:apollo_e2e_engine`、
`//modules/e2e:apollo_e2e`、`//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base`。

组件配置（复制一份 `conf/e2e_config.pb.txt`）改三处：

```text
model_plugin: "<YourPlanner>"
camera_detection.plugin_param.config_path: "e2e/planners/<name>/model"
camera_detection.plugin_param.config_file: "<name>.pb.txt"
```

## 5. 验收检查清单

按顺序做，**每一步不通过不要进下一步**。

| # | 做什么 | 通过标准 |
| --- | --- | --- |
| 1 | `python3 -I modules/e2e/tools/check_architecture.py` | 打印 PASS |
| 2 | `buildtool build -p modules/e2e --gpu` | 编译链接通过 |
| 3 | 启动一次 mainboard（不接控制、不接车） | 日志有 `E2E planner=<你的名字>`，没有 engine 构建错误 |
| 4 | `bash modules/e2e/tools/run_offline_regressions.sh --gpu` | 每个测试打印 PASS，退出码 0 |
| 5 | 固定输入对照 | 同一批输入下，Apollo 的输出和训练侧参考一致（位姿、类别、轨迹点） |
| 6 | 隔离总线回放 | 见下 |

第 6 步：

```bash
CYBER_DOMAIN_ID=181 python3 -I modules/e2e/tools/replay_record.py <record> <日志文件>
```

必须确认三件事，缺一件都不算通过：

- `/apollo/planning` 有消息，且轨迹点有限、时间递增
- `/apollo/perception/obstacles` 和 `/apollo/prediction` 有消息
- planner 错误日志里没有未处理的失败

**"mainboard 启动成功"不等于模型跑通了。** 感知数量、轨迹点数、耗时都是场景相关指标，
不能只写"能跑起来"。

时序模型还要额外验证：首帧冷启动、连续帧、时间间隔超过 2 秒后的重置、推理失败后下一帧的重置。

## 6. 禁止事项

下面这些不接受：

- 在 TensorRT 9 或另一张 GPU 上生成 engine，然后声称 TensorRT 8.6 已验证
- 只放 `.onnx` 不实现 `BaseE2EModel`
- 只改 `conf/e2e_config.pb.txt`，不提供独立插件
- 在 `E2EComponent` 里按模型名分支
- 依赖另一个 planner 的 `prev_bev`、标定、时序状态或解码器
- 用动态 batch 或动态空间维度却不提供 profile
- 把未验证的 FP16 engine 当默认 engine
- 改真实 TopK、类别顺序或输出语义来绕过 parser
- 把旧 engine 改名当成新模型版本
- 只看 mainboard 启动成功，不检查输出频道
- 时序状态拷贝失败后继续复用半更新的状态
- 出现 NaN/Inf 后继续提交时序状态
- 把某个模型的固定标定、命令分支或直行修正放进公共代码

## 7. 排障顺序

```text
1. ldd       headers/runtime/parser 是否都是 TensorRT 8.6
2. ONNX      运行的文件是否就是交付的文件（比 hash）
3. checker   ONNX 是否完整
4. 输入输出   名字、shape、dtype 是否和模型配置一致
5. domain    是否有未批准的 custom domain
6. parser    日志里是否有明确的 parse error
7. binding   是否有动态维度或绑定缺失
8. 显存      只在前面都通过后才查这里
9. cache     删掉旧 engine 重新构建
10. planner  图像、标定、时序状态、解码、输出是否有限
11. replay   三路输出是否真的有消息
```

| 现象 | 优先检查 |
| --- | --- |
| `Inference plugin not found` | `plugins.xml`、插件索引、`.so` 路径、类名 |
| `ONNX parse failed` | opset、custom domain、动态 shape、TensorRT 版本 |
| `binding missing` | 模型配置里的名字是否和 ONNX 完全一致 |
| `has dynamic dimension` | 导出是否用了 dynamic axes |
| `blob size mismatch` | dtype、每一维的尺寸、模型配置的 shape |
| 冷启动失败 | parser 全量日志、空闲显存、workspace、算子支持 |
| 热启动失败 | engine 是否由同一 GPU/驱动/TensorRT 生成 |
| 轨迹方向错 | 坐标系换算、yaw 定义、命令分支下标、投影矩阵裁剪 |
| 连续帧抖动或崩溃 | 时序状态重置、时间戳、输出到输入的拷贝 |
| 有日志但没输出 | 回放 domain、相机/定位/路由话题、planner 是否真的执行了 |
