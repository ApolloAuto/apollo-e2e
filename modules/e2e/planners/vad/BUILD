load("//tools:apollo_package.bzl", "apollo_package", "apollo_plugin")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

# model/ is its own package (cyberfile.xml e2e-model-vad) and installs its
# own data; do not glob it from here.

apollo_plugin(
    name = "libvad_model.so",
    srcs = [
        "e2e_base/e2e.cc",
        "inference/e2e_inference.cc",
        "input/vad_input.cc",
        "trajectory/vad_trajectory_output.cc",
    ],
    hdrs = [
        "e2e_base/e2e.h",
        "inference/e2e_inference.h",
        "input/vad_input.h",
        "trajectory/vad_trajectory_output.h",
    ],
    copts = ["-DMODULE_NAME=\\\"e2e\\\"", "-DUSE_GPU=1"],
    description = ":plugins.xml",
    deps = [
        "//modules/e2e/engine:apollo_e2e_engine",
        "//modules/e2e/pipeline:pipeline_stages",
        "//modules/e2e/planners/common:image_preprocess_gpu",
        "//cyber",
        "//modules/e2e:apollo_e2e",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/proto:model_param_cc_proto",
        "//modules/perception/common/inference:apollo_perception_common_inference",
        "//modules/perception/common/proto:model_info_cc_proto",
        "@opencv//:imgcodecs",
        "@opencv//:imgproc",
    ],
)

apollo_package()

cpplint()
