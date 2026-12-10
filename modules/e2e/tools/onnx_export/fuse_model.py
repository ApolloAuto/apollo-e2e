"""Fuse FlowAD camera projection, bilinear sampling, and weighted sums."""

import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np
import onnx
from onnx import helper, numpy_helper

PLUGIN = "FlowADSampleAggregate"
DOMAIN = "apollo.flowad"


def attrs(node):
    return {attr.name: helper.get_attribute_value(attr) for attr in node.attribute}


def fuse(model):
    graph = model.graph
    producer = {value: node for node in graph.node for value in node.output}
    constants = {value.name: value for value in graph.initializer}
    constants.update({node.output[0]: attrs(node)["value"] for node in graph.node
                      if node.op_type == "Constant" and "value" in attrs(node)})
    consumers = defaultdict(list)
    for node in graph.node:
        for value in node.input:
            consumers[value].append(node)
    graph_outputs = {value.name for value in graph.output}
    transposes = {}
    fused = {}
    removed = set()
    groups = defaultdict(list)
    for node in graph.node:
        if node.op_type == "GridSample":
            groups[node.name.rsplit("/", 1)[0]].append(node)
    if len(groups) != 12:
        raise ValueError(f"Expected 12 sampling groups, found {len(groups)}")

    def next_node(node, op):
        value = node.output[0]
        users = consumers[value]
        if value in graph_outputs or len(users) != 1 or users[0].op_type != op:
            raise ValueError(f"Expected sole {op} consumer of {value}")
        removed.add(node.name)
        return users[0]

    def array(name):
        return numpy_helper.to_array(constants[name]).tolist()

    for prefix, samples in groups.items():
        if (len(samples) != 4 or len({node.input[1] for node in samples}) != 1 or
            not prefix.startswith(("/det_head/", "/map_head/")) or
            any(attrs(node) != {"align_corners": 0, "mode": b"bilinear",
                                 "padding_mode": b"zeros"} for node in samples)):
            raise ValueError(f"Unexpected grid sampling at {prefix}")
        unsqueezes = [next_node(node, "Unsqueeze") for node in samples]
        if any(array(node.input[1]) != [1] for node in unsqueezes):
            raise ValueError(f"Unexpected level axis at {prefix}")
        concats = [next_node(node, "Concat") for node in unsqueezes]
        concat = concats[0]
        if (any(node.name != concat.name for node in concats) or
                attrs(concat) != {"axis": 1} or
                list(concat.input) != [node.output[0] for node in unsqueezes]):
            raise ValueError(f"Unexpected FPN level order at {prefix}")
        reshape = next_node(concat, "Reshape")
        transpose = next_node(reshape, "Transpose")
        split = next_node(transpose, "Reshape")
        mul = next_node(split, "Mul")
        if attrs(transpose) != {"perm": [0, 4, 1, 2, 5, 3]}:
            raise ValueError(f"Unexpected sample layout at {prefix}")
        cam_sum = next_node(mul, "ReduceSum")
        level_sum = next_node(cam_sum, "ReduceSum")
        flatten = next_node(level_sum, "Reshape")
        point_sum = next_node(flatten, "ReduceSum")
        if any(attrs(node) != {"keepdims": 0} or array(node.input[1]) != [2]
               for node in (cam_sum, level_sum, point_sum)):
            raise ValueError(f"Unexpected reduction axis at {prefix}")
        shape = array(split.input[1])
        if (len(shape) != 7 or shape[0] != 1 or shape[2:4] != [6, 4] or
                shape[-2:] != [8, 32] or
                array(reshape.input[1]) != [1, 6, 4, -1, shape[1], shape[4]] or
                array(flatten.input[1]) != [1, shape[1], shape[4], 256]):
            raise ValueError(f"Unexpected sampling dimensions at {prefix}: {shape}")
        weights = next(value for value in mul.input if value != split.output[0])
        if (producer[weights].op_type != "Unsqueeze" or
                array(producer[weights].input[1]) not in ([-1], [6])):
            raise ValueError(f"Unexpected weights layout at {prefix}")
        weights = producer[weights].input[0]
        new_nodes = []
        features = []
        for sample in samples:
            nchw = sample.input[0]
            if nchw not in transposes:
                nhwc = f"{nchw}_flowad_nhwc"
                transposes[nchw] = nhwc
                new_nodes.append(helper.make_node("Transpose", [nchw], [nhwc],
                                                  name=nhwc, perm=[0, 2, 3, 1]))
            features.append(transposes[nchw])
        new_nodes.append(helper.make_node(PLUGIN, [*features, samples[0].input[1], weights],
                                          list(point_sum.output), name=f"{prefix}/{PLUGIN}",
                                          domain=DOMAIN))
        fused[point_sum.name] = new_nodes
    nodes = []
    for node in graph.node:
        if node.name in fused:
            nodes.extend(fused[node.name])
        elif node.name not in removed:
            nodes.append(node)
    # Drop constants and shape expressions that were only used to unfold samples.
    needed = set(graph_outputs)
    live = []
    for node in reversed(nodes):
        if needed.intersection(node.output):
            live.append(node)
            needed.update(node.input)
    del graph.node[:]
    graph.node.extend(reversed(live))
    model.opset_import.append(helper.make_opsetid(DOMAIN, 1))
    onnx.checker.check_model(model)
    return model


def fuse_projection(model):
    graph = model.graph
    nodes = {node.name: node for node in graph.node}
    constants = {item.name: item for item in graph.initializer}
    for node in graph.node:
        if node.op_type != 'FlowADSampleAggregate':
            continue
        prefix = node.name.rsplit('/', 1)[0]
        assert node.input[4] == nodes[prefix+'/Reshape_4'].output[0]
        queries, points = (900, 13) if prefix.startswith('/det_head') else (100, 300)
        if prefix+'/Concat' in nodes:
            concat = nodes[prefix+'/Concat']
            assert concat.op_type == 'Concat'
            keypoints = concat.input[0]
        else:
            homogeneous = numpy_helper.to_array(constants[nodes[prefix+'/MatMul'].input[1]])
            assert homogeneous.shape == (1, 1, queries, points, 4, 1)
            assert (homogeneous[..., 3, 0] == 1).all()
            keypoints = prefix+'/keypoints'
            graph.initializer.append(numpy_helper.from_array(homogeneous.reshape(1, queries, points, 4)[...,:3].copy(), keypoints))
        node.op_type = 'FlowADProjectSampleAggregate'
        node.name = prefix+'/'+node.op_type
        node.input[4] = keypoints
        node.input.extend(['projection_mat', 'image_wh'])
        graph.value_info.append(helper.make_tensor_value_info(node.output[0], onnx.TensorProto.FLOAT, [1,queries,256]))
    needed = {output.name for output in graph.output}
    live = []
    for node in reversed(graph.node):
        if needed.intersection(node.output):
            live.append(node)
            needed.update(node.input)
    del graph.node[:]
    graph.node.extend(reversed(live))
    initializers = [constant for constant in graph.initializer if constant.name in needed]
    # The temporal queue always includes the current sample. A finite mask bias
    # avoids Inf intermediates and has zero exp weight for each masked entry.
    mask = nodes['/motion_plan_head/layers.0/attn/Where'].input[1]
    for tensor in initializers:
        if tensor.name == mask:
            assert np.isneginf(numpy_helper.to_array(tensor)).all()
            tensor.CopyFrom(numpy_helper.from_array(np.array(-1e9, np.float32), mask))
    if mask not in constants:
        constant = next(node for node in graph.node if mask in node.output)
        tensor = constant.attribute[0].t
        assert np.isneginf(numpy_helper.to_array(tensor)).all()
        tensor.CopyFrom(numpy_helper.from_array(np.array(-1e9, np.float32)))
    del graph.initializer[:]
    graph.initializer.extend(initializers)
    onnx.checker.check_model(model)
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.source.resolve() == args.output.resolve():
        parser.error("choose an output path distinct from the source")
    model = fuse_projection(fuse(onnx.load(args.source)))
    onnx.save(model, args.output)


if __name__ == "__main__":
    main()
