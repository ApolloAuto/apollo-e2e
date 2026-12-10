load("//tools:cpplint.bzl", "cpplint")
load("//tools:apollo_package.bzl", "apollo_cc_library", "apollo_cc_test", "apollo_package")

package(default_visibility = ["//visibility:public"])

apollo_cc_library(
    name = "cyber_metrics",
    srcs = ["metrics.cc"],
    hdrs = ["metrics.h"],
)

apollo_cc_test(
    name = "metrics_test",
    size = "small",
    srcs = ["metrics_test.cc"],
    deps = [
        ":cyber_metrics",
        "@com_google_googletest//:gtest_main",
    ],
)

apollo_package()

cpplint()
