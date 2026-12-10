#!/usr/bin/env python3
"""Fold the shape-determined ``If`` nodes of ``flowad_stage2.onnx``.

Why this is needed
------------------
The stage-2 export was traced with Python-level branches inside the SparseDrive
blocks (``kps_generator``, ``det_head`` ...).  PyTorch turned each of them into
an ONNX ``If`` whose two branches return *different ranks* (e.g. ``Squeeze``
versus ``Identity``).  TensorRT 8.6 rejects such a node with::

    IIfConditionalOutputLayer inputs must have the same shape

Every one of those conditions is derived from tensor *shapes* only
(``Shape``/``Size``/``Gather``/``Equal`` chains over the static 704x256 input),
so the branch is a compile-time constant and can be inlined.

Usage
-----
  # 1. read the branch decisions once from a reference onnxruntime (CPU) run
  flowad_fold_ifs.py --onnx flowad_stage2.onnx --dump-conds flowad_stage2_conds.json

  # 2. produce the TensorRT-ready model (no onnxruntime needed)
  flowad_fold_ifs.py --onnx flowad_stage2.onnx \
                     --conds flowad_stage2_conds.json \
                     --out flowad_stage2_trt.onnx

Requires the ``onnx`` python package (``pip install onnx``; for ``--dump-conds``
also ``onnxruntime``).  On this workspace image the system protobuf ships
without the cpp extension, so run it with
``PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python PYTHONPATH=<pip --target dir>``.
The companion ``FlowAD_ONNX_IO_for_Apollo.md`` documents the tensor contract.
"""
import argparse
import json
import sys

import numpy as np
import onnx
from onnx import TensorProto, helper


def collect_if_nodes(graph, path=""):
    """Yield (graph, node_index, if_node, graph_path) for every If, recursively."""
    for index, node in enumerate(graph.node):
        if node.op_type == "If":
            yield graph, index, node, path
        for attr in node.attribute:
            for sub in attr.graphs:
                yield from collect_if_nodes(sub, "%s/%d/%s" % (path, index, attr.name))


def probe_conditions(model, feeds=None):
    """Run the original graph once and read every If condition value."""
    import onnxruntime as ort

    conds = {}
    probe_names = []
    for _, _, node, _ in collect_if_nodes(model.graph):
        probe = "probe_cond_%d" % len(probe_names)
        model.graph.node.append(helper.make_node("Identity", [node.input[0]], [probe]))
        model.graph.output.append(
            helper.make_tensor_value_info(probe, TensorProto.BOOL, [1])
        )
        probe_names.append((probe, node.input[0], node.name))
    session = ort.InferenceSession(
        model.SerializeToString(), providers=["CPUExecutionProvider"]
    )
    if feeds is None:
        feeds = {}
        for inp in model.graph.input:
            dims = [d.dim_value for d in inp.type.tensor_type.shape.dim]
            dtype = helper.tensor_dtype_to_np_dtype(inp.type.tensor_type.elem_type)
            feeds[inp.name] = (
                np.zeros(dims, dtype=dtype)
                if not np.issubdtype(dtype, np.floating)
                else np.zeros(dims, dtype=np.float32)
            )
    outputs = dict(zip([o.name for o in session.get_outputs()],
                       session.run(None, feeds)))
    for probe, cond, name in probe_names:
        value = np.asarray(outputs[probe]).reshape(-1)
        if value.size != 1:
            raise SystemExit("probe %s is not a scalar: %s" % (probe, value))
        conds[name] = bool(value[0])
    return conds


def unique(used, candidate, suffix):
    name = candidate
    while name in used:
        name = "%s__%s" % (candidate, suffix)
        suffix += "_"
    used.add(name)
    return name


def inline_branch(if_node, branch, seen_names, uniquifier):
    """Return the nodes of ``branch`` renamed so they can live in the parent."""
    branch_outputs = [value_info.name for value_info in branch.output]
    inner = set()
    for node in branch.node:
        inner.update(node.output)
    inner.update(branch_outputs)
    rename = {}
    for index, out in enumerate(branch_outputs):
        if index < len(if_node.output) and if_node.output[index]:
            rename[out] = if_node.output[index]
    new_nodes = []
    for node in branch.node:
        copied = onnx.NodeProto()
        copied.CopyFrom(node)
        copied.name = unique(seen_names, "%s__%s" % (if_node.name, node.name),
                             uniquifier)
        for index, out in enumerate(copied.output):
            if out in rename:
                copied.output[index] = rename[out]
            else:
                copied.output[index] = unique(seen_names, out, uniquifier)
                rename[out] = copied.output[index]
        for index, inp in enumerate(copied.input):
            if inp in rename:
                copied.input[index] = rename[inp]
        new_nodes.append(copied)
    return new_nodes


def fold_graph(graph, conds, seen_names, uniquifier, stats):
    nodes = []
    for node in graph.node:
        if node.op_type != "If":
            nodes.append(node)
            continue
        if node.name not in conds:
            print("WARNING: no recorded condition for %s, keeping the If node"
                  % node.name, file=sys.stderr)
            stats["kept"] += 1
            nodes.append(node)
            continue
        branches = {attr.name: attr.g for attr in node.attribute}
        taken = branches["then_branch" if conds[node.name] else "else_branch"]
        # A nested If inside the taken branch is folded the same way.
        inner_graph = onnx.GraphProto()
        inner_graph.CopyFrom(taken)
        fold_graph(inner_graph, conds, seen_names, uniquifier, stats)
        nodes.extend(inline_branch(node, inner_graph, seen_names, uniquifier))
        stats["folded"] += 1
        stats["branches"][node.name] = bool(conds[node.name])
    del graph.node[:]
    graph.node.extend(nodes)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--onnx", required=True, help="source model")
    parser.add_argument("--out", help="folded model; defaults to <onnx>_trt.onnx")
    parser.add_argument("--conds", help="JSON with If-node name -> bool decisions")
    parser.add_argument("--dump-conds", help="run onnxruntime once and write the JSON here")
    args = parser.parse_args()

    model = onnx.load(args.onnx)
    if args.dump_conds:
        conds = probe_conditions(model)
        with open(args.dump_conds, "w") as handle:
            json.dump(conds, handle, indent=1, sort_keys=True)
        print("wrote %d If decisions to %s" % (len(conds), args.dump_conds))
        return
    if not args.conds:
        raise SystemExit("need --conds (recorded decisions) or --dump-conds")
    with open(args.conds) as handle:
        conds = json.load(handle)

    seen = set()
    for node in model.graph.node:
        seen.update(node.output)
    stats = {"folded": 0, "kept": 0, "branches": {}}
    fold_graph(model.graph, conds, seen, "in", stats)
    onnx.checker.check_model(model)
    out = args.out or args.onnx.replace(".onnx", "_trt.onnx")
    onnx.save(model, out)
    print("folded %d If nodes (%d kept) -> %s" % (stats["folded"], stats["kept"], out))


if __name__ == "__main__":
    main()
