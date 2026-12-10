load("//tools:apollo_package.bzl", "apollo_cc_library", "apollo_package")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

# Only model packages link this backend; the orchestration component and
# common pipeline depend on interfaces, not inference implementations.
apollo_cc_library(
    name = "apollo_e2e_engine",
    srcs = ["inference_engine.cc"],
    hdrs = ["inference_engine.h"],
    copts = ["-DMODULE_NAME=\\\"e2e\\\""],
    deps = [
        "//cyber",
        "//modules/perception/common/base:apollo_perception_common_base",
        "//modules/perception/common/inference:apollo_perception_common_inference",
        "//modules/perception/common/proto:model_info_cc_proto",
    ],
)

# Header-only interface for algorithm tests: decoding must not pull the
# TensorRT/libtorch backend just to provide a fake engine.
apollo_cc_library(
    name = "apollo_e2e_engine_interface",
    hdrs = ["inference_engine.h"],
    deps = [
        "//modules/perception/common/base:apollo_perception_common_base",
        "//modules/perception/common/proto:model_info_cc_proto",
    ],
)

apollo_package()

cpplint()
