#!/usr/bin/env python3
"""Unit tests for the structural guard; no weights, inference or control."""
import importlib.util
from pathlib import Path
import unittest

import numpy as np
import onnx
from onnx import helper, numpy_helper

_spec = importlib.util.spec_from_file_location(
    "check_flowad_model", Path(__file__).with_name("check_flowad_model.py"))
check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check)


def contract_model():
    # A minimal structural fixture, not an executable FlowAD network. Node
    # arithmetic is covered by inference tests, not this contract guard.
    def entry(name, shape):
        dtype = (onnx.TensorProto.INT64 if name in
                 {"ins_period", "ego_period", "ins_period_out", "ego_period_out"}
                 else onnx.TensorProto.FLOAT)
        return helper.make_tensor_value_info(name, dtype, shape)

    nodes, constants = [], []
    for i, (name, k) in enumerate(check.TOPK.items()):
        key = f"k{i}"
        constants.append(numpy_helper.from_array(np.array([k], dtype=np.int64), key))
        nodes.append(helper.make_node("TopK", ["timestamp", key],
                                      [f"values{i}", f"indices{i}"], name=name,
                                      axis=1, largest=1, sorted=1))
    return helper.make_model(helper.make_graph(
        nodes, "contract-only", [entry(n, s) for n, s in check.INPUTS.items()],
        [entry(n, s) for n, s in check.OUTPUTS.items()], constants))


class ModelContractTest(unittest.TestCase):
    def test_current_contract(self):
        self.assertEqual(check.validate(contract_model()), check.TOPK)

    def test_first_k_slice_rejected(self):
        model = contract_model()
        model.graph.node[0].op_type = "Slice"
        with self.assertRaisesRegex(ValueError, "missing real"):
            check.validate(model)

    def test_wrong_k_rejected(self):
        model = contract_model()
        model.graph.initializer[0].CopyFrom(numpy_helper.from_array(
            np.array([299], dtype=np.int64), "k0"))
        with self.assertRaisesRegex(ValueError, "wrong K"):
            check.validate(model)

    def test_constant_node_k_rejected(self):
        model = contract_model()
        tensor = model.graph.initializer.pop()
        model.graph.node.append(helper.make_node(
            "Constant", [], [tensor.name], value=tensor))
        with self.assertRaisesRegex(ValueError, "K must be a constant initializer"):
            check.validate(model)

    def test_constant_scores_rejected(self):
        model = contract_model()
        model.graph.node.append(helper.make_node(
            "Constant", [], ["scores"],
            value=numpy_helper.from_array(np.zeros((1, 900), dtype=np.float32))))
        model.graph.node[0].input[0] = "scores"
        with self.assertRaisesRegex(ValueError, "data-dependent"):
            check.validate(model)

    def test_wrong_axis_rejected(self):
        model = contract_model()
        for attr in model.graph.node[0].attribute:
            if attr.name == "axis":
                attr.i = 0
        with self.assertRaisesRegex(ValueError, "wrong TopK attributes"):
            check.validate(model)

    def test_symbolic_io_rejected(self):
        model = contract_model()
        model.graph.input[0].type.tensor_type.shape.dim[0].dim_param = "batch"
        with self.assertRaisesRegex(ValueError, "expected"):
            check.validate(model)

    def test_wrong_period_dtype_rejected(self):
        model = contract_model()
        for entry in model.graph.input:
            if entry.name == "ins_period":
                entry.type.tensor_type.elem_type = onnx.TensorProto.FLOAT
        with self.assertRaisesRegex(ValueError, "wrong ONNX dtype"):
            check.validate(model)


if __name__ == "__main__":
    unittest.main()
