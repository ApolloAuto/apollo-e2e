load("//tools:apollo_package.bzl", "apollo_cc_binary", "apollo_cc_library", "apollo_cc_test", "apollo_component", "apollo_package")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

PERCEPTION_COPTS = ['-DMODULE_NAME=\\"e2e\\"']

filegroup(
    name = "e2e_files",
    srcs = glob([
        "conf/**",
        "dag/**",
        "data/**",
    ]),
)

apollo_component(
    name = "libe2e_component.so",
    srcs = ["e2e_component.cc",],
    hdrs = ["e2e_component.h",],
    copts = PERCEPTION_COPTS,
    deps = [
        ":apollo_e2e",
        "//modules/e2e/pipeline:pipeline_config",
        "//modules/e2e/pipeline:pipeline_stages",
        "//modules/e2e/pipeline:plan_contract",
        "//modules/common/configs:vehicle_config_helper",
        "//modules/common/math",
        "//cyber",
        "//modules/common_msgs/planning_msgs:planning_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_command_proto",
        "//modules/common_msgs/planning_msgs:pad_msg_proto",
        "//modules/common_msgs/routing_msgs:routing_cc_proto",
        "@opencv//:imgcodecs",
        "@opencv//:imgproc",
        "@opencv//:calib3d",
    ],
)

apollo_cc_library(
    name = "apollo_e2e",
    srcs = [
        "scene/e2e_scene_guard.cc",
        "util/e2e_map.cc",
        "util/e2e_util.cc",
        "util/e2e_training_style_vis.cc",
    ],
    copts = PERCEPTION_COPTS,
    hdrs = [
        "scene/e2e_scene_guard.h",
        "util/e2e_map.h",
        "util/e2e_util.h",
        "util/e2e_training_style_vis.h",
        "util/e2e_safety_terminal_log.h",
        "util/e2e_object_tracker.h",
        "util/e2e_object_transform.h",
    ],
    deps = [
        ":e2e_planning_converter",
        "//cyber",
        "//modules/common_msgs/basic_msgs:pnc_point_cc_proto",
        "//modules/common_msgs/chassis_msgs:chassis_cc_proto",
        "//modules/common_msgs/localization_msgs:localization_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_command_proto",
        "//modules/common_msgs/planning_msgs:pad_msg_proto",
        "//modules/common_msgs/routing_msgs:routing_cc_proto",
        "//modules/common_msgs/prediction_msgs:prediction_obstacle_proto",
        "//modules/common_msgs/sensor_msgs:sensor_image_cc_proto",
        "//modules/map:apollo_map",
        "//modules/perception/common:perception_common_util",
        "//modules/perception/common/base:apollo_perception_common_base",
        "//modules/perception/common/camera:apollo_perception_common_camera",
        "//modules/perception/common/lib:apollo_perception_common_lib",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/perception/common/onboard:apollo_perception_common_onboard",
        "//modules/perception/common/proto:model_info_cc_proto",
        "//modules/perception/common/proto:model_process_cc_proto",
        "//modules/perception/common/interface:base_obstacle_detector",
        "//modules/e2e/proto:model_param_cc_proto",
        "//modules/e2e/proto:e2e_planner_cc_proto",
        "@com_google_protobuf//:protobuf",
        "@eigen",
        "@opencv//:imgcodecs",
        "@opencv//:imgproc",
        "@opencv//:calib3d",
    ],
)

apollo_component(
    name = "libbrake_limiter_component.so",
    srcs = ["brake_limiter_component.cc"],
    hdrs = ["brake_limiter_component.h"],
    copts = PERCEPTION_COPTS,
    deps = [
        "//cyber",
        "//modules/common_msgs/control_msgs:control_cmd_proto",
    ],
)

# Keep converter regressions independent of model/inference backends.
apollo_cc_library(
    name = "e2e_planning_converter",
    srcs = ["util/e2e_planning_converter.cc", "util/route_lane_change.cc"],
    hdrs = ["util/e2e_planning_converter.h", "util/route_lane_change.h"],
    copts = PERCEPTION_COPTS,
    deps = [
        "//cyber",
        "//modules/map:apollo_map",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/perception/common/base:apollo_perception_common_base",
        "//modules/common_msgs/planning_msgs:planning_cc_proto",
        "@eigen",
    ],
)

# Offline deterministic regression executable (no model/GPU required).
apollo_cc_binary(
    name = "e2e_converter_regression_test",
    srcs = ["util/e2e_planning_converter_test.cc"],
    deps = [
        ":e2e_planning_converter",
        "//modules/map:apollo_map",
    ],
)

apollo_cc_binary(
    name = "e2e_eval_time",
    srcs = ["tools/eval_time.cc"],
    deps = [
        "//cyber/record:cyber_record",
        "//modules/common_msgs/perception_msgs:perception_obstacle_proto",
        "//modules/common_msgs/localization_msgs:localization_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_cc_proto",
    ],
)

apollo_cc_binary(
    name = "e2e_object_tracker_test",
    srcs = ["util/e2e_object_tracker_test.cc", "util/e2e_object_tracker.h"],
    deps = [
        "//cyber",
        "//modules/perception/common/base:apollo_perception_common_base",
        "@eigen",
        "@com_google_googletest//:gtest",
    ],
)

# Sensor->world mapping contract: headings and velocities are vectors, not
# positions. No model, replay or control required.
apollo_cc_binary(
    name = "e2e_object_transform_test",
    srcs = [
        "util/e2e_object_transform_test.cc",
        "util/e2e_object_transform.h",
    ],
    deps = [
        "//modules/perception/common/base:apollo_perception_common_base",
        "@eigen",
        "@com_google_googletest//:gtest",
    ],
)

apollo_package()

cpplint()