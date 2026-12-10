load("//tools:apollo_package.bzl", "apollo_cc_binary", "apollo_package", "apollo_plugin")
load("//tools:cpplint.bzl", "cpplint")

package(default_visibility = ["//visibility:public"])

# model/ is its own package (cyberfile.xml e2e-model-minimal) and installs its
# own data; do not glob it from here.

apollo_plugin(
    name = "libminimal_model.so",
    srcs = ["minimal_planner.cc"],
    description = ":plugins.xml",
    deps = [
        "//cyber",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/engine:apollo_e2e_engine",
        "//modules/e2e/pipeline:plan_contract",
        "//modules/e2e/proto:model_param_cc_proto",
        "//modules/perception/common:perception_common_util",
    ],
)

# No dependency on :libminimal_model.so. Cyber discovers it at runtime.
apollo_cc_binary(
    name = "e2e_minimal_smoke",
    srcs = ["minimal_smoke.cc"],
    deps = [
        "//cyber",
        "//modules/e2e/e2e_interface_base:apollo_e2e_e2e_interface_base",
        "//modules/e2e/pipeline:plan_contract",
    ],
)

apollo_package()

cpplint()
