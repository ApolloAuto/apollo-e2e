load("//tools:apollo_package.bzl", "apollo_cc_binary", "apollo_package")
load("//third_party/gpus:common.bzl", "gpu_library")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

# Model-independent image normalization shared by VAD and FlowAD.
gpu_library(
    name = "image_preprocess_gpu",
    srcs = ["image_preprocess_gpu.cu"],
    hdrs = ["image_preprocess_gpu.h"],
    deps = ["@local_config_cuda//cuda:cudart"],
)

apollo_cc_binary(
    name = "e2e_image_preprocess_test",
    srcs = ["image_preprocess_gpu_test.cc"],
    deps = [":image_preprocess_gpu", "@local_config_cuda//cuda:cudart"],
)

apollo_package()

cpplint()
