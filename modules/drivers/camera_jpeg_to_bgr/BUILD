load("//tools:apollo_package.bzl", "apollo_package", "apollo_cc_library", "apollo_cc_test", "apollo_component")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

CAMERA_JPEG_TO_BGR_COPTS = ['-DMODULE_NAME=\\"camera_jpeg_to_bgr\\"']

apollo_component(
    name = "libcamera_jpeg_to_bgr_component.so",
    srcs = ["jpeg_to_bgr_component.cc"],
    hdrs = ["jpeg_to_bgr_component.h"],
    copts = CAMERA_JPEG_TO_BGR_COPTS,
    deps = [
        ":camera_set_barrier",
        ":image_wire",
        "//cyber",
        "//modules/common_msgs/basic_msgs:error_code_cc_proto",
        "//modules/common_msgs/basic_msgs:header_cc_proto",
        "//modules/drivers/camera_jpeg_to_bgr/proto:config_cc_proto",
        "//modules/common_msgs/sensor_msgs:sensor_image_cc_proto",
        "@opencv//:core",
        "@opencv//:highgui",
        "@opencv//:imgcodecs",
        "@opencv//:imgproc",
    ],
)

apollo_cc_library(
    name = "camera_set_barrier",
    hdrs = ["camera_set_barrier.h"],
)

apollo_cc_test(
    name = "camera_set_barrier_test",
    size = "small",
    srcs = ["camera_set_barrier_test.cc"],
    deps = [
        ":camera_set_barrier",
        "@com_google_googletest//:gtest_main",
    ],
)

apollo_cc_library(
    name = "image_wire",
    hdrs = ["image_wire.h"],
    deps = ["//modules/common_msgs/sensor_msgs:sensor_image_cc_proto"],
)

apollo_cc_test(
    name = "image_wire_test",
    size = "small",
    srcs = ["image_wire_test.cc"],
    deps = [
        ":image_wire",
        "//modules/common_msgs/sensor_msgs:sensor_image_cc_proto",
        "@com_google_googletest//:gtest_main",
        "@opencv//:core",
        "@opencv//:imgcodecs",
    ],
)

filegroup(
    name = "runtime_data",
    srcs = glob([
        "conf/*.txt",
        "dag/*.dag",
        "launch/*.launch",
    ]),
)

apollo_package()
cpplint()
