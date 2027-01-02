load("@rules_cc//cc:defs.bzl", "cc_library", "cc_test")

cc_library(
    name = "position_command_gate",
    srcs = ["position_command_gate.cc"],
    hdrs = ["position_command_gate.h"],
    visibility = ["//visibility:public"],
    deps = ["//robot/action/proto:action_packet_cc_proto"],
)

cc_library(
    name = "position_group",
    srcs = ["position_group.cc"],
    hdrs = ["position_group.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//robot/action/factory:action_factory",
        "//robot/action/interfaces:actuator_interface",
        "//robot/action/proto:action_cc_proto",
        "//robot/action/proto:action_packet_cc_proto",
        "//robot/board/factory:board_factory",
        "//robot/board/interfaces:board_interfaces",
        "//robot/board/proto:board_cc_proto",
        "//utils:status_macros",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/strings",
    ],
)

cc_test(
    name = "position_group_test",
    srcs = ["position_group_test.cc"],
    deps = [
        ":position_command_gate",
        ":position_group",
        "//robot/board/feetech_bus:feetech_test_utils",
        "//robot/comm/factory:comm_factory",
        "@googletest//:gtest_main",
    ],
)
