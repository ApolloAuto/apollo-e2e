load("//tools:apollo_package.bzl", "apollo_package", "apollo_plugin")

package(default_visibility = ["//visibility:public"])

# model/ is its own package (cyberfile.xml e2e-model-adversa) and installs its
# own data; do not glob it from here.

cc_library(
    name = "carla_trajectory",
    srcs = ["carla_trajectory.cc"],
    hdrs = ["carla_trajectory.h"],
    deps = [
        "//modules/common_msgs/basic_msgs:pnc_point_cc_proto",
        "@eigen",
    ],
)

cc_test(
    name = "carla_trajectory_test",
    size = "small",
    srcs = ["carla_trajectory_test.cc"],
    deps = [
        ":carla_trajectory",
        "@com_google_googletest//:gtest_main",
    ],
)

apollo_plugin(
    name = "libadversa_model.so",
    srcs = ["adversa_planner.cc"],
    description = ":plugins.xml",
    deps = [
        ":carla_trajectory",
        "//cyber",
        "//modules/common/configs:vehicle_config_helper",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/engine:apollo_e2e_engine",
        "//modules/e2e/pipeline:plan_contract",
        "//modules/e2e/proto:model_param_cc_proto",
        "//modules/perception/common:perception_common_util",
        "//modules/perception/common/camera:apollo_perception_common_camera",
        "@opencv//:imgproc",
    ],
)

apollo_package()
