#!/usr/bin/env python3
"""Check the current FlowAD stage-2 ONNX deployment contract (no inference).

Requires onnx/numpy. Rejects the legacy first-K graph, missing or misconfigured
TopK nodes, dynamic I/O, and unsupported export control flow. This is a
structural guard, not a claim of numerical equivalence or detection quality.
"""
import argparse
import hashlib
from pathlib import Path

import numpy as np
import onnx
from onnx import helper, numpy_helper


# These are model-version contracts, not tunable detector thresholds.
TOPK = {
    "/det_head/TopK": 300,
    "/det_head/TopK_1": 600,
    "/map_head/TopK": 67,
    "/motion_plan_head/TopK": 50,
    "/motion_plan_head/TopK_1": 10,
}
INPUTS = {
    "img": (1, 6, 3, 256, 704), "projection_mat": (1, 6, 4, 4),
    "image_wh": (1, 6, 2), "timestamp": (1,), "ego_pose": (1, 18),
    "T_global": (1, 4, 4), "T_global_inv": (1, 4, 4),
    "prev_timestamp": (1,), "prev_T_global": (1, 4, 4),
    "cached_feature": (1, 600, 256), "cached_anchor": (1, 600, 11),
    "prev_bank_confidence": (1, 600), "ins_feat_queue": (4, 1, 900, 256),
    "ins_anchor_queue": (4, 1, 900, 11), "ins_period": (1, 900),
    "ego_feat_queue": (4, 1, 1, 256), "ego_anchor_queue": (4, 1, 1, 11),
    "ego_period": (1, 1), "prev_ego_status": (1, 10),
}
OUTPUTS = {
    "det_cls": (1, 900, 10), "det_reg": (1, 900, 11),
    "det_quality": (1, 900, 2), "map_cls": (1, 100, 3), "map_pts": (1, 100, 40),
    "motion_cls": (1, 900, 6), "motion_reg": (1, 900, 6, 12, 2),
    "plan_cls": (1, 1, 18), "plan_reg": (1, 1, 18, 6, 2),
    "plan_status": (1, 1, 10), "cached_feature_out": (1, 600, 256),
    "cached_anchor_out": (1, 600, 11), "bank_confidence_out": (1, 600),
    "ins_feat_queue_out": (4, 1, 900, 256),
    "ins_anchor_queue_out": (4, 1, 900, 11), "ins_period_out": (1, 900),
    "ego_feat_queue_out": (4, 1, 1, 256), "ego_anchor_queue_out": (4, 1, 1, 11),
    "ego_period_out": (1, 1), "prev_ego_status_out": (1, 1, 10),
    "prev_confidence_out": (1, 900),
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def validate(model):
    """Validate this deployment version; no weights or nodes are modified."""
    graph = model.graph
    for entries, expected, kind in ((graph.input, INPUTS, "input"),
                                    (graph.output, OUTPUTS, "output")):
        require(len(entries) == len(expected) and
                {x.name for x in entries} == set(expected),
                f"unexpected {kind} names/count")
        for entry in entries:
            tensor = entry.type.tensor_type
            shape = tuple(d.dim_value if d.HasField("dim_value") else None
                          for d in tensor.shape.dim)
            require(shape == expected[entry.name],
                    f"{entry.name}: expected {expected[entry.name]}, got {shape}")
            dtype = (onnx.TensorProto.INT64 if entry.name in
                     {"ins_period", "ego_period", "ins_period_out", "ego_period_out"}
                     else onnx.TensorProto.FLOAT)
            require(tensor.elem_type == dtype, f"{entry.name}: wrong ONNX dtype")

    initializers = {x.name: x for x in graph.initializer}
    producers = {o: n for n in graph.node for o in n.output}
    found = {}
    for node in graph.node:
        require(node.op_type not in {"If", "Loop", "Scan", "NonZero", "Einsum"},
                f"unsupported deployment export node: {node.name} ({node.op_type})")
        if node.op_type == "Resize":
            require(len(node.input) < 4 or not node.input[3],
                    f"{node.name}: Resize must use constant scales, not sizes")
        if node.op_type != "TopK":
            continue
        require(node.name in TOPK and node.name not in found,
                f"unexpected/duplicate TopK: {node.name}")
        attrs = {a.name: helper.get_attribute_value(a) for a in node.attribute}
        require(attrs.get("axis", -1) == 1 and attrs.get("largest", 1) == 1 and
                attrs.get("sorted", 1) == 1, f"{node.name}: wrong TopK attributes")
        require(len(node.input) == 2 and node.input[1] in initializers,
                f"{node.name}: K must be a constant initializer for TRT 8.6")
        k = numpy_helper.to_array(initializers[node.input[1]])
        require(k.shape == (1,) and k.dtype == np.int64 and
                int(k[0]) == TOPK[node.name], f"{node.name}: wrong K")
        producer = producers.get(node.input[0])
        require(node.input[0] not in initializers and
                (producer is None or producer.op_type != "Constant"),
                f"{node.name}: scores must be data-dependent, not constant")
        found[node.name] = int(k[0])
    require(found == TOPK,
            "missing real score-based TopK; legacy first-K/Slice models are rejected")
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    args = parser.parse_args()
    model = onnx.load(str(args.model))
    try:
        found = validate(model)
    except ValueError as error:
        parser.exit(1, f"FAIL: {error}\n")
    digest = hashlib.sha256()
    with args.model.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    print(f"PASS: {args.model} (19 inputs, 21 outputs, 5 real TopK)")
    print("TopK K: " + ", ".join(f"{name}={k}" for name, k in found.items()))
    print("SHA256: " + digest.hexdigest())
    print("Structural check only; numerical parity and real-scene recall need separate tests.")


if __name__ == "__main__":
    main()
