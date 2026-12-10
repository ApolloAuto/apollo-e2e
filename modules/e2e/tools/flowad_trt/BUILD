load("//tools:apollo_package.bzl", "apollo_package")
load("//third_party/gpus:common.bzl", "gpu_library")

gpu_library(
    name = "project_sampling",
    srcs = ["project_sampling.cu"],
    # TensorRT discovers the creator through its static registrar.
    alwayslink = True,
    linkstatic = True,
    mandatory = False,
    visibility = ["//modules/e2e/planners/flowad:__pkg__"],
    deps = [
        "@local_config_cuda//cuda:cudart",
        "@local_config_tensorrt//:tensorrt",
    ],
)

apollo_package()
