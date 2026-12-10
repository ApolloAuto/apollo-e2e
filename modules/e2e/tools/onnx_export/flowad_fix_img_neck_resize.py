#!/usr/bin/env python3
"""Replace image-neck dynamic Resize ``sizes`` shape tensors with fixed scales.

The exporter routes sizes through int64 Shape/Concat arithmetic. TensorRT 8.6
mis-analyzes that shape tensor and gives Resize outputs absurd dimensions,
which then causes the following FPN Add to fail broadcast validation. These
three FPN levels are fixed 2x nearest-neighbour upsample, so using float scales
is exactly equivalent and avoids the shape-tensor path.
"""
import onnx, sys
from onnx import numpy_helper
import numpy as np
src=sys.argv[1]; dst=sys.argv[2]
m=onnx.load(src,load_external_data=False)
used={x.name for x in m.graph.initializer}; count=0
for n in m.graph.node:
 if n.op_type!='Resize' or not n.name.startswith('/img_neck/Resize'): continue
 scale_name=n.name.replace('/','_')+'_fixed_scales'
 while scale_name in used: scale_name += '_x'
 used.add(scale_name)
 arr=np.asarray([1.,1.,2.,2.],dtype=np.float32)
 m.graph.initializer.append(numpy_helper.from_array(arr,scale_name))
 # Resize inputs are X, roi, scales, sizes. Keep an empty roi and replace
 # scales/sizes with fixed scales/empty sizes.
 while len(n.input)<4:n.input.append('')
 n.input[2]=scale_name; n.input[3]=''
 count+=1
onnx.checker.check_model(m);onnx.save(m,dst)
print('rewrote',count,'image-neck Resize nodes ->',dst)
