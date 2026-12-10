# 转 ONNX 工具

把训练侧的 PyTorch 模型变成 Apollo 能加载的 ONNX，以及导出后为了过 TensorRT 做的等价改写。
这些脚本**不参与运行时构建**（`buildtool` 不碰它们），只在准备模型资产时用。

## 先读这段：不要对当前模型跑

`flowad_stage2_fused.onnx` 已经在训练侧消掉了 TensorRT 不兼容的节点。
下面这些改写脚本是**早期导出**留下的，对现在这份模型跑会把图改坏。

| 脚本 | 干什么 | 现在还用吗 |
| --- | --- | --- |
| `flowad_fold_ifs.py` | 折叠形状已定的 `If` 节点。早期导出有 32 个分支 rank 不一致的 `If`，TRT 直接拒 | 否，训练侧已消除 |
| `flowad_fix_img_neck_resize.py` | 把 image-neck 动态 `Resize` 的 `sizes` 换成固定 scale | 否 |
| `flowad_replace_einsum.py` | 把 motion-plan 里一个 TRT 不支持的 `Einsum` 换成静态 Transpose/Reshape/MatMul | 否 |
| `flowad_replace_topk_static.py` | 把 5 个按分数选择的 `TopK` 换成固定前 K 条 | **非等价近似**，只能做隔离对照，默认报错 |
| `fuse_model.py` | 把相机投影、双线性采样和加权求和融合成 `FlowADSampleAggregate` 自定义算子（domain `apollo.flowad`） | 按需，属于 `flowad_trt` 的离线部分 |

`flowad_replace_topk_static.py` 会改掉检测 bank、地图和 motion 的分数选择，
不是算法修复。现在旧调用默认报错，只有显式加 `--allow-legacy-approximation`
才生成对照图，且不覆盖已有文件。

## 依赖

只有 `flowad_fold_ifs.py` 需要额外装包，`onnx` 够用；`--dump-conds` 重新推导
分支条件时才需要 `onnxruntime`。

```bash
pip3 install --target /tmp/onnxpkg -r modules/e2e/tools/onnx_export/flowad_fold_requirements.txt
PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python PYTHONPATH=/tmp/onnxpkg \
  python3 modules/e2e/tools/onnx_export/flowad_fold_ifs.py \
    --onnx flowad_stage2.onnx --conds flowad_stage2_conds.json \
    --out flowad_stage2_trt.onnx
```

其余脚本只依赖 `onnx` 和 `numpy`。

## 导出后的检查

改图脚本只保证结构能过 parser，**不保证数值等价**。每个中间产物都要留原件、
记 hash，用同一批输入重跑参考对比。

结构校验用 `../check_flowad_model.py`（19 入 21 出的名称/形状/类型与 5 个 TopK 属性）：

```bash
python3 modules/e2e/tools/check_flowad_model.py <onnx>
```

结构通过不等于数值等价或召回达标，最终以目标机 TensorRT FP32 冷构建、
缓存加载和隔离回放为准。