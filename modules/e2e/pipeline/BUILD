load("//tools:apollo_package.bzl", "apollo_cc_binary", "apollo_cc_library", "apollo_package", "apollo_plugin")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "plan_contract",
    hdrs = ["plan_contract.h"],
    deps = ["//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base"],
)

# Reusable implementations do not register plugins or link a model backend.
apollo_cc_library(
    name = "pipeline_stages",
    srcs = ["multi_camera_input.cc", "ego_trajectory_output.cc"],
    hdrs = ["multi_camera_input.h", "ego_trajectory_output.h"],
    copts = ["-DMODULE_NAME=\\\"e2e\\\""],
    deps = [
        ":plan_contract",
        "//cyber",
        "//modules/e2e:e2e_planning_converter",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/perception/common/camera:apollo_perception_common_camera",
    ],
)

apollo_cc_library(
    name = "pipeline_config",
    hdrs = ["pipeline_config.h"],
    deps = ["//modules/e2e/proto:e2e_planner_cc_proto"],
)

apollo_plugin(
    name = "libe2e_pipeline.so",
    srcs = ["plugin_registration.cc"],
    description = ":plugins.xml",
    deps = [":pipeline_stages"],
)

apollo_cc_binary(
    name = "e2e_pipeline_test",
    srcs = ["pipeline_test.cc"],
    deps = [":pipeline_stages", ":pipeline_config", ":plan_contract"],
)

apollo_package()

cpplint()
