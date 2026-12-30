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
