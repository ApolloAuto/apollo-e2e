#!/usr/bin/env python3
"""Regenerate the checked-in, static FP32 smoke model."""

from pathlib import Path

import onnx
from onnx import TensorProto, helper


def main():
    speed = helper.make_tensor_value_info(
        "ego_speed", TensorProto.FLOAT, [1, 1, 1]
    )
    waypoints = helper.make_tensor_value_info(
        "ego_waypoints", TensorProto.FLOAT, [1, 2, 2]
    )
    # One (x, y) scale pair per waypoint.
    scales = helper.make_tensor(
        "scales", TensorProto.FLOAT, [1, 2, 2], [0.5, 0.125, 1.0, 0.25]
    )
    graph = helper.make_graph(
        [helper.make_node("Mul", ["ego_speed", "scales"], ["ego_waypoints"])],
        "apollo_e2e_minimal",
        [speed],
        [waypoints],
        [scales],
    )
    model = helper.make_model(
        graph,
        producer_name="apollo-e2e",
        opset_imports=[helper.make_opsetid("", 13)],
        ir_version=8,
    )
    onnx.checker.check_model(model)
    onnx.save(model, Path(__file__).with_name("minimal.onnx"))


if __name__ == "__main__":
    main()
