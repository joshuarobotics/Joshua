load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")
load("@rules_pkg//pkg:deb.bzl", "pkg_deb")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_test")
load("//:system_ros2_rules.bzl", "ros2_cpp_binary")

ros2_cpp_binary(
    name = "joshua-ros2-control-smoke",
    srcs = ["plugin_smoke.cc"],
    deps = [
        "@ros2_deps//:hardware_interface",
        "@ros2_deps//:pluginlib",
    ],
)

pkg_tar(
    name = "control_files",
    srcs = [":joshua-ros2-control-smoke"],
    extension = "tar.gz",
    mode = "0755",
    package_dir = "usr/bin",
)

pkg_deb(
    name = "ros2_control_pkg",
    architecture = select({
        "//:cpu_aarch64": "arm64",
        "//:cpu_x86_64": "amd64",
    }),
    data = ":control_files",
    depends = [
        "ros-jazzy-ros2-control (>= 4)",
        "ros-jazzy-ros2-control (<< 5)",
        "ros-jazzy-pluginlib (>= 5)",
        "ros-jazzy-pluginlib (<< 6)",
    ],
    description = "Joshua ROS 2 Jazzy control dependencies and mock hardware discovery check",
    distribution = "noble",
    maintainer = "Joshua contributors",
    package = "joshua-ros2-control",
    package_file_name = "joshua-ros2-control.deb",
    version_file = "//:VERSION",
)

py_test(
    name = "package_metadata_test",
    srcs = ["package_metadata_test.py"],
    args = ["$(rootpath :ros2_control_pkg)"],
    data = [":ros2_control_pkg"],
)

cc_library(
    name = "mapping",
    srcs = ["mapping.cc"],
    hdrs = ["mapping.h"],
    linkopts = ["-ltinyxml2"],
    deps = [
        "//config:validation",
        "//config/proto:config_cc_proto",
        "//robot/action/motors/drivers:sts3215_units",
        "//robot/board/factory:board_resolver",
        "//utils:status_macros",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/status:statusor",
        "@abseil-cpp//absl/strings",
        "@re2",
        "@ros2_deps//:hardware_interface",
    ],
)

cc_binary(
    name = "map_joint_control",
    srcs = ["map_main.cc"],
    deps = [
        ":mapping",
        "//config:config_utils",
        "//utils:status_macros",
        "@abseil-cpp//absl/cleanup",
        "@abseil-cpp//absl/status",
    ],
)

py_test(
    name = "map_main_test",
    srcs = ["map_main_test.py"],
    args = ["$(rootpath :map_joint_control)"],
    data = [
        "testdata/arm.pbtxt",
        "testdata/arm.urdf",
        ":map_joint_control",
    ],
)

cc_test(
    name = "mapping_test",
    srcs = ["mapping_test.cc"],
    data = [
        "testdata/arm.pbtxt",
        "testdata/arm.urdf",
    ],
    deps = [
        ":mapping",
        "//config:config_utils",
        "@googletest//:gtest_main",
        "@ros2_deps//:hardware_interface",
        "@ros2_deps//:rclcpp",
    ],
)
