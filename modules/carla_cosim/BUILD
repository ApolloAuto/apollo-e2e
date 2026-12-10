load(
    "//tools:apollo_package.bzl",
    "apollo_component",
    "apollo_package",
)
load("//tools/proto:proto.bzl", "proto_library")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "carla_cosim_runtime_data",
    srcs = ["carla_cosim_config.pb.txt"] + glob(["conf/*.pb.txt", "dag/*"]),
)

proto_library(
    name = "carla_cosim_config_proto",
    srcs = ["carla_cosim_config.proto"],
)

proto_library(
    name = "carla_planning_frame_proto",
    srcs = ["carla_planning_frame.proto"],
    deps = [
        "//modules/common_msgs/basic_msgs:geometry_proto",
        "//modules/common_msgs/chassis_msgs:chassis_proto",
        "//modules/common_msgs/localization_msgs:localization_proto",
        "//modules/common_msgs/perception_msgs:perception_obstacle_proto",
        "//modules/common_msgs/perception_msgs:traffic_light_detection_proto",
        "//modules/common_msgs/sensor_msgs:pointcloud_proto",
    ],
)

apollo_component(
    name = "libcarla_cosim_component.so",
    srcs = glob(["*.cc"], exclude = ["*_test.cc"]),
    hdrs = glob(["*.h"]),
    copts = [
        "-std=c++17",
        "-DMODULE_NAME=\\\"carla_cosim\\\"",
    ],
    deps = [
        ":carla_cosim_config_proto",
        "//cyber",
        "//cyber/proto:clock_cc_proto",
        "//modules/common_msgs/basic_msgs:geometry_cc_proto",
        "//modules/common_msgs/chassis_msgs:chassis_cc_proto",
        "//modules/common_msgs/control_msgs:control_cmd_cc_proto",
        "//modules/common_msgs/external_command_msgs:command_status_cc_proto",
        "//modules/common_msgs/external_command_msgs:lane_follow_command_cc_proto",
        "//modules/common_msgs/localization_msgs:localization_cc_proto",
        "//modules/common_msgs/perception_msgs:perception_obstacle_cc_proto",
        "//modules/common_msgs/perception_msgs:traffic_light_detection_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_command_cc_proto",
        "//modules/common_msgs/routing_msgs:routing_cc_proto",
        "//modules/common_msgs/sensor_msgs:pointcloud_cc_proto",
        "//modules/common_msgs/sensor_msgs:sensor_image_cc_proto",
        "//modules/common_msgs/transform_msgs:transform_cc_proto",
        ":carla_planning_frame_proto",
        "@carla_client//:carla_client",
    ],
)

apollo_package()
