#!/usr/bin/env python3
"""LEGACY experiment only: replace score-based TopK with first-K slices.

This is NOT an equivalent graph conversion. It changes detection-bank, map and
motion query selection. The current packaged export already preserves real
TopK with constant initializer K inputs and does not need this workaround.
Use check_flowad_model.py to validate a deployment graph instead.
"""
import argparse
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("dst", type=Path)
    parser.add_argument("--allow-legacy-approximation", action="store_true",
                        help="acknowledge this changes the model; offline A/B only")
    args = parser.parse_args()
    if not args.allow_legacy_approximation:
        parser.error("first-K is not TopK. The current model needs no replacement; "
                     "use --allow-legacy-approximation only for an isolated legacy A/B")
    if args.dst.exists():
        parser.error("destination already exists; choose a new experiment file")
    print("WARNING: generating a non-equivalent first-K model; NOT for deployment",
          file=sys.stderr)

    import numpy as np
    import onnx
    from onnx import helper, numpy_helper

    model = onnx.load(str(args.src))
    initializers = {x.name: x for x in model.graph.initializer}
    producers = {o: n for n in model.graph.node for o in n.output}
    used = set(initializers) | set(producers)

    def unique(name):
        while name in used:
            name += "_x"
        used.add(name)
        return name

    def k_value(node):
        tensor = initializers.get(node.input[1])
        if tensor is None:
            producer = producers.get(node.input[1])
            if producer is not None and producer.op_type == "Constant":
                tensor = next((a.t for a in producer.attribute if a.name == "value"), None)
        if tensor is None:
            raise ValueError("no constant K for " + node.name)
        return int(np.asarray(numpy_helper.to_array(tensor)).reshape(-1)[0])

    nodes = []
    changed = 0
    for node in model.graph.node:
        if node.op_type != "TopK":
            nodes.append(node)
            continue
        attrs = {a.name: helper.get_attribute_value(a) for a in node.attribute}
        if attrs.get("axis", -1) != 1:
            raise ValueError("legacy approximation only supports axis=1: " + node.name)
        k = k_value(node)
        base = node.name.replace("/", "_")
        names = []
        for suffix, values in (("starts", [0]), ("ends", [k]),
                               ("axes", [1]), ("steps", [1])):
            name = unique(base + "_slice_" + suffix)
            model.graph.initializer.append(numpy_helper.from_array(
                np.asarray(values, dtype=np.int64), name))
            names.append(name)
        nodes.append(helper.make_node("Slice", [node.input[0], *names],
                                      [node.output[0]], name=base + "_Slice"))
        nodes.append(helper.make_node(
            "Constant", [], [node.output[1]], name=base + "_Indices",
            value=numpy_helper.from_array(np.arange(k, dtype=np.int64).reshape(1, k))))
        changed += 1
    if changed == 0:
        raise ValueError("source has no TopK nodes to replace")
    del model.graph.node[:]
    model.graph.node.extend(nodes)
    onnx.checker.check_model(model)
    onnx.save(model, str(args.dst))
    print(f"LEGACY approximation: replaced {changed} TopK nodes")


if __name__ == "__main__":
    main()
