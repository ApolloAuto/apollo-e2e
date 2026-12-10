load("//tools:apollo_package.bzl", "apollo_cc_binary", "apollo_package", "apollo_plugin")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

# model/ is its own package (cyberfile.xml e2e-model-flowad) and installs its
# own data; do not glob it from here.

apollo_plugin(
    name = "libflowad_model.so",
    srcs = [
        "decoder/flowad_decoder.cc",
        "e2e_base/flowad_planner.cc",
        "inference/flowad_model_config.cc",
        "input/flowad_input.cc",
        "state/flowad_temporal_state.cc",
    ],
    hdrs = [
        "decoder/flowad_decoder.h",
        "e2e_base/flowad_planner.h",
        "inference/flowad_model_config.h",
        "inference/flowad_spec.h",
        "input/flowad_input.h",
        "input/flowad_rig_calibration.h",
        "state/flowad_temporal_state.h",
    ],
    copts = ["-DMODULE_NAME=\\\"e2e\\\"", "-DUSE_GPU=1"],
    description = ":plugins.xml",
    deps = [
        "//cyber",
        "//modules/e2e:apollo_e2e",
        "//modules/e2e/engine:apollo_e2e_engine",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/planners/common:image_preprocess_gpu",
        "//modules/e2e/proto:model_param_cc_proto",
        "//modules/e2e/tools/flowad_trt:project_sampling",
        "//modules/perception/common/inference:apollo_perception_common_inference",
        "//modules/perception/common/proto:model_info_cc_proto",
        "@opencv//:imgcodecs",
        "@opencv//:imgproc",
    ],
)

apollo_cc_binary(
    name = "e2e_flowad_input_test",
    srcs = [
        "input/flowad_input.cc",
        "input/flowad_input.h",
        "input/flowad_rig_calibration.h",
        "inference/flowad_spec.h",
        "state/flowad_temporal_state.cc",
        "state/flowad_temporal_state.h",
        "tests/flowad_input_test.cc",
    ],
    copts = ["-DMODULE_NAME=\\\"e2e\\\"", "-DUSE_GPU=1"],
    deps = [
        "//cyber",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/engine:apollo_e2e_engine_interface",
        "//modules/e2e/planners/common:image_preprocess_gpu",
        "//modules/perception/common/base:apollo_perception_common_base",
        "//modules/perception/common/camera:apollo_perception_common_camera",
        # blob.h includes model_info.pb.h via the state unit.
        "//modules/perception/common/proto:model_info_cc_proto",
    ],
)

apollo_cc_binary(
    name = "e2e_flowad_decoder_test",
    srcs = [
        "decoder/flowad_decoder.cc",
        "decoder/flowad_decoder.h",
        "inference/flowad_spec.h",
        "tests/flowad_decoder_test.cc",
    ],
    copts = ["-DMODULE_NAME=\\\"e2e\\\"", "-DUSE_GPU=1"],
    deps = [
        "//cyber",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/engine:apollo_e2e_engine_interface",
        "//modules/perception/common/base:apollo_perception_common_base",
        "//modules/perception/common/proto:model_info_cc_proto",
    ],
)

apollo_package()

cpplint()
