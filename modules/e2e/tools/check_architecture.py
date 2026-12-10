#!/usr/bin/env python3
"""Static guards for e2e plugin ownership and dependency direction (stdlib only)."""
import ast
from pathlib import Path
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def rules(path):
    result = {}
    for statement in ast.parse(path.read_text()).body:
        if not isinstance(statement, ast.Expr) or not isinstance(statement.value, ast.Call):
            continue
        call = statement.value
        if not isinstance(call.func, ast.Name) or not call.func.id.startswith("apollo_"):
            continue
        fields = {kw.arg: kw.value for kw in call.keywords}
        if "name" in fields:
            result[ast.literal_eval(fields["name"])] = fields
    return result


def dependencies(path, target):
    return ast.literal_eval(rules(path)[target].get("deps", ast.List(elts=[])))


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def main():
    component_deps = dependencies(ROOT / "BUILD", "libe2e_component.so")
    require(not any("/planners/" in dep or "/engine:" in dep or "/inference:" in dep
                    for dep in component_deps),
            "component must not link model or inference implementation targets")
    classes = {}
    for path in sorted(ROOT.glob("**/plugins.xml")):
        library = ET.parse(path).getroot()
        for entry in library.findall("class"):
            key = (entry.attrib["type"], entry.attrib["base_class"])
            require(key not in classes, f"duplicate plugin class: {key}")
            classes[key] = library.attrib["path"]
    expected = {
        "MultiCameraInput": ("BaseE2EInput", "pipeline/libe2e_pipeline.so"),
        "EgoTrajectoryOutput": ("BaseE2EOutput", "pipeline/libe2e_pipeline.so"),
        "FlowADPlanner": ("BaseE2EModel", "planners/flowad/libflowad_model.so"),
        "E2EPlanner": ("BaseE2EModel", "planners/vad/libvad_model.so"),
        "MinimalPlanner": ("BaseE2EModel", "planners/minimal/libminimal_model.so"),
        "AdversaPlanner": ("BaseE2EModel", "planners/adversa/libadversa_model.so"),
        "AdversaCarlaPlanner": (
            "BaseE2EModel", "planners/adversa/libadversa_model.so"),
    }
    prefix = "apollo::perception::camera::"
    for cls, (base, owner) in expected.items():
        require(classes.get((prefix + cls, prefix + base)) == "modules/e2e/" + owner,
                f"wrong plugin owner for {cls}")
    for model, other in (("flowad", "vad"), ("vad", "flowad")):
        deps = dependencies(ROOT / f"planners/{model}/BUILD", f"lib{model}_model.so")
        require(not any(f"/planners/{other}" in dep for dep in deps),
                f"{model} must not depend on {other}")
    for path in (ROOT / "pipeline").glob("*.h"):
        require("CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN" not in path.read_text(),
                f"plugin registration in reusable header: {path.name}")
    for name in ("multi_camera_input.cc", "ego_trajectory_output.cc"):
        text = (ROOT / "pipeline" / name).read_text()
        require("CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN" not in text,
                f"stage implementation must not register plugins: {name}")
        require("planners/vad/" not in text and "planners/flowad/" not in text,
                f"generic stage includes a concrete model: {name}")
    component = (ROOT / "e2e_component.cc").read_text()
    require('"FlowADPlanner"' not in component and '"E2EPlanner"' not in component,
            "component dispatches on a concrete model name")
    require("input_->Process" not in component and "AttachModel" not in component
            and "LoadE2EPlugin<BaseE2EInput>" not in component
            and "LoadE2EPlugin<BaseE2EOutput>" not in component,
            "component must call the planner as one lifecycle, not staged plugins")
    require("planner_ptr_->Step(" in component and
            "planner_ptr_->Infer(" not in component and
            "planner_ptr_->PackInputs(" not in component,
            "runtime must invoke a single planner Step")
    interface = (ROOT / "e2e_interface_base/base_e2e_model.h").read_text()
    require("virtual bool Infer(" not in interface and
            "virtual bool PackInputs(" not in interface,
            "split model lifecycle leaked into the public planner interface")
    for model in ("vad", "flowad"):
        model_text = "\n".join(
            path.read_text()
            for path in (ROOT / "planners" / model).rglob("*.cc")
        )
        require("::Step(" in model_text,
                f"{model} planner must own a complete Step lifecycle")
    # FlowAD's own lifecycle is split by ownership. The planner orchestrates;
    # calibration, packing, state and decode are not allowed to grow back into
    # it, and none of them may reach into the VAD package.
    flowad = ROOT / "planners/flowad"
    units = {
        "decoder": "flowad_decoder",
        "e2e_base": "flowad_planner",
        "inference": "flowad_model_config",
        "input": "flowad_input",
        "state": "flowad_temporal_state",
    }
    for directory, unit in units.items():
        require((flowad / directory / f"{unit}.cc").is_file() and
                (flowad / directory / f"{unit}.h").is_file(),
                f"flowad ownership unit is missing: {directory}/{unit}")
    require((flowad / "inference/flowad_spec.h").is_file(),
            "flowad tensor contract must live under inference/")
    flowad_readme = (flowad / "README.md").read_text()
    require("flowad_stage2" in flowad_readme and ".trt.engine" in flowad_readme,
            "flowad README must explain its model assets")
    flowad_config = (ROOT / "data/flowad.pb.txt").read_text()
    model_files = dict(re.findall(
        r'(proto_file|weight_file)\s*\{\s*file:\s*"([^"]+)"\s*\}', flowad_config))
    model_file = model_files.get("proto_file")
    require(model_file in {"flowad_stage2.onnx", "flowad_stage2_fused.onnx"} and
            model_files.get("weight_file") == model_file and
            (flowad / "model" / model_file).is_file(),
            "FlowAD model config must select a packaged stage2 graph")
    model_config = (flowad / "inference/flowad_model_config.cc").read_text()
    require("model_param_.info().proto_file().file()" in model_config and
            not re.search(r'"[^"\n]+\.onnx"', model_config),
            "FlowAD model resolver must use the configured graph filename")
    planner_header = (flowad / "e2e_base/flowad_planner.h").read_text()
    for owned in ("PackImages", "PackMetadata", "DecodeObjects", "DecodePlan",
                  "ResetTemporalState", "CopyTemporalStateToInputs"):
        require(owned not in planner_header,
                f"flowad planner header still owns {owned}")
    planner_source = (flowad / "e2e_base/flowad_planner.cc").read_text()
    for marker, owner in (("400.8668212890625", "calibration"),
                          ("APOLLO_FLOWAD_ONNX", "model config"),
                          ("cudaMemset", "temporal state reset"),
                          ("cudaMemcpy", "temporal state feedback"),
                          ("det_cls", "decoder"),
                          ("plan_reg", "decoder")):
        require(marker not in planner_source,
                f"flowad planner embeds {owner} detail: {marker}")
    for path in flowad.rglob("*"):
        if path.suffix in (".cc", ".h"):
            text = path.read_text()
            require("planners/vad/" not in text,
                    f"flowad unit includes the vad package: {path.name}")
            require("prev_bev" not in text and "has_prev_canbus_pose_" not in text,
                    f"flowad unit reuses VAD lifecycle state: {path.name}")
    print("PASS: model ownership, single planner lifecycle and shared runtime boundaries")


if __name__ == "__main__":
    main()
