#!/usr/bin/env python3
"""Replace FlowAD's one motion-plan Einsum with static Transpose/Reshape/MatMul.

Equation ``abcij,jkab->abcik`` has A=[1,900,6,12,2], B=[2,2,1,900].
Transpose B to [a,b,j,k], reshape A to [a,b,c*i,j], batch MatMul, then
reshape the result back. This is algebraically identical and avoids the
TensorRT 8.6 Einsum builder path.
"""
import onnx,sys
from onnx import helper,numpy_helper
import numpy as np
src,dst=sys.argv[1:];m=onnx.load(src,load_external_data=False)
used={x for n in m.graph.node for x in list(n.input)+list(n.output)}|{x.name for x in m.graph.initializer}
new=[];changed=0
for n in m.graph.node:
 if n.op_type!='Einsum':new.append(n);continue
 eq=''
 for a in n.attribute:
  if a.name=='equation':eq=a.s.decode()
 if eq!='abcij,jkab->abcik':
  new.append(n);continue
 base=n.name.replace('/','_')
 def name(x):
  y=base+x
  while y in used:y+='_x'
  used.add(y);return y
 b_t=name('_B_transpose'); a_r=name('_A_reshape'); b_r=name('_B_reshape'); mm=name('_MatMul')
 shape_a=name('_shape_a');shape_b=name('_shape_b');shape_out=name('_shape_out')
 for nm,arr in ((shape_a,[1,900,72,2]),(shape_b,[1,900,2,2]),(shape_out,[1,900,6,12,2])):
  m.graph.initializer.append(numpy_helper.from_array(np.asarray(arr,dtype=np.int64),nm));used.add(nm)
 new.append(helper.make_node('Transpose',[n.input[1]],[b_t],name=base+'_Transpose',perm=[2,3,0,1]))
 new.append(helper.make_node('Reshape',[n.input[0],shape_a],[a_r],name=base+'_AReshape'))
 new.append(helper.make_node('Reshape',[b_t,shape_b],[b_r],name=base+'_BReshape'))
 new.append(helper.make_node('MatMul',[a_r,b_r],[mm],name=base+'_MatMul'))
 new.append(helper.make_node('Reshape',[mm,shape_out],list(n.output),name=base+'_OutReshape'))
 changed+=1

del m.graph.node[:];m.graph.node.extend(new);onnx.checker.check_model(m);onnx.save(m,dst);print('rewrote',changed,'Einsum')
