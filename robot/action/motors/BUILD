load("@rules_cc//cc:defs.bzl", "cc_library", "cc_test")

cc_library(
    name = "position_units",
    hdrs = ["position_units.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "motor_capabilities",
    srcs = [
        "motor_capabilities.cc",
        "sts3215_capabilities.cc",
        "sts3215_capabilities.h",
    ],
    hdrs = ["motor_capabilities.h"],
    implementation_deps = [
        ":position_units",
        "//robot/board/factory:board_resolver",
        "//robot/board/factory:motor_channel_validation",
        "//robot/board/feetech_bus:feetech_bus_config",
        "//utils:status_macros",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//config/proto:physical_layout_cc_proto",
        "//robot/action/proto:action_cc_proto",
        "//robot/board/proto:board_cc_proto",
        "@abseil-cpp//absl/status:status",
        "@abseil-cpp//absl/status:statusor",
        "@protobuf",
    ],
)

cc_test(
    name = "motor_capabilities_test",
    srcs = ["motor_capabilities_test.cc"],
    deps = [
        ":motor_capabilities",
        "//config/proto:physical_layout_cc_proto",
        "//robot/action/proto:action_cc_proto",
        "//robot/board/proto:board_cc_proto",
        "@abseil-cpp//absl/status:status",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "position_units_test",
    srcs = ["position_units_test.cc"],
    deps = [
        ":position_units",
        "@googletest//:gtest_main",
    ],
)
