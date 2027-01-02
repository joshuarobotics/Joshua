load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")
load("@rules_pkg//pkg:deb.bzl", "pkg_deb")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_library", "py_test")
load("@rules_python//python/config_settings:transition.bzl", versioned_py_test = "py_test")
load("//:system_ros2_rules.bzl", "ros2_cpp_binary")

ros2_cpp_binary(
    name = "joshua-ros2-control-smoke",
    srcs = ["plugin_smoke.cc"],
    deps = [
        "@ros2_deps//:hardware_interface",
        "@ros2_deps//:pluginlib",
    ],
)

genrule(
    name = "plugin_manifest",
    srcs = [
        "package.xml.in",
        "//:VERSION",
    ],
    outs = ["package.xml"],
    cmd = """sed "s/@VERSION@/$$(cat $(location //:VERSION))/" $(location package.xml.in) > $@""",
)

pkg_tar(
    name = "control_files",
    empty_files = ["opt/ros/jazzy/share/ament_index/resource_index/packages/joshua_control"],
    extension = "tar.gz",
    files = {
        ":joshua-ros2-control-smoke": "usr/bin/joshua-ros2-control-smoke",
        ":libjoshua_board_system.so": "opt/ros/jazzy/lib/libjoshua_board_system.so",
        ":plugin_manifest": "opt/ros/jazzy/share/joshua_control/package.xml",
        ":map_joint_control": "usr/lib/joshua/control/map_joint_control",
        "activate.py": "usr/lib/joshua/control/activate",
        "manager.py": "usr/lib/joshua/control/manager",
        "joshua_control.xml": "opt/ros/jazzy/share/joshua_control/joshua_control.xml",
        "plugin_index": "opt/ros/jazzy/share/ament_index/resource_index/hardware_interface__pluginlib__plugin/joshua_control",
        "controller_index": "opt/ros/jazzy/share/ament_index/resource_index/controller_interface__pluginlib__plugin/joshua_control",
    },
    mode = "0644",
    modes = {
        "usr/bin/joshua-ros2-control-smoke": "0755",
        "usr/lib/joshua/control/map_joint_control": "0755",
        "usr/lib/joshua/control/manager": "0755",
        "usr/lib/joshua/control/activate": "0755",
    },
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
        "ros-jazzy-hardware-interface (>= 4.50.0)",
        "ros-jazzy-hardware-interface (<< 5)",
        "ros-jazzy-controller-interface (>= 4)",
        "ros-jazzy-controller-interface (<< 5)",
        "ros-jazzy-pluginlib (>= 5)",
        "ros-jazzy-pluginlib (<< 6)",
        "ros-jazzy-joint-state-broadcaster (>= 4)",
        "ros-jazzy-joint-state-broadcaster (<< 5)",
        "ros-jazzy-forward-command-controller (>= 4)",
        "ros-jazzy-forward-command-controller (<< 5)",
        "ros-jazzy-controller-manager-msgs",
        "ros-jazzy-pal-statistics",
        "ros-jazzy-rclpy",
        "ros-jazzy-sensor-msgs",
        "ros-jazzy-std-msgs",
    ],
    description = "Joshua ROS 2 Jazzy board system and hardware discovery check",
    distribution = "noble",
    maintainer = "Joshua contributors",
    package = "joshua-ros2-control",
    package_file_name = "joshua-ros2-control.deb",
    version_file = "//:VERSION",
)

cc_binary(
    name = "installed_board_test",
    testonly = True,
    srcs = ["installed_board_test.cc"],
    deps = [
        "@googletest//:gtest_main",
        "@ros2_deps//:hardware_interface",
        "@ros2_deps//:rclcpp",
    ],
)

py_library(
    name = "mock_timing",
    testonly = True,
    srcs = ["mock_timing.py"],
    deps = ["//utils:cycle_timing"],
)

py_test(
    name = "activate_test",
    srcs = [
        "activate.py",
        "activate_test.py",
    ],
    deps = ["//ros2/utils:ros_python_paths_py"],
)

cc_binary(
    name = "test_model_bindings",
    testonly = True,
    srcs = ["test_model_bindings.cc"],
    deps = [
        "//config:config_utils",
        "//config:validation",
        "//config/proto:physical_layout_cc_proto",
        "@protobuf",
    ],
)

versioned_py_test(
    name = "model_equivalence_test",
    srcs = ["model_equivalence_test.py"],
    args = [
        "$(rootpath //tools/model:usd_to_urdf)",
        "$(rootpath :test_model_bindings)",
    ],
    data = [
        "testdata/arm.pbtxt",
        "testdata/arm.urdf",
        "testdata/dual_arm.pbtxt",
        "testdata/dual_arm.urdf",
        ":test_model_bindings",
        "//tools/model:testdata/arm.usda",
        "//tools/model:testdata/dual_arm.usda",
        "//tools/model:usd_to_urdf",
    ],
    python_version = "3.12",
    deps = ["@joshua_pip_openusd//usd_core"],
)

py_test(
    name = "launch_test",
    srcs = ["launch_test.py"],
    args = [
        "$(rootpath :ros2_control_pkg)",
        "$(rootpath //launcher:joshua_main)",
        "$(rootpath //tools/model:usd_to_urdf)",
        "$(rootpath //tools/model:testdata/arm.usda)",
        "$(rootpath //tools/model:testdata/dual_arm.usda)",
    ],
    data = [
        "testdata/arm.pbtxt",
        "testdata/arm.urdf",
        "testdata/dual_arm.pbtxt",
        "testdata/dual_arm.urdf",
        ":ros2_control_pkg",
        "//launcher:joshua_main",
        "//tools/model:testdata/arm.usda",
        "//tools/model:testdata/dual_arm.usda",
        "//tools/model:usd_to_urdf",
    ],
    deps = [
        ":mock_timing",
        "//robot/action/proto:action_packet_py_proto",
        "//ros2/utils:ros_python_paths_py",
    ],
)

py_test(
    name = "package_metadata_test",
    srcs = ["package_metadata_test.py"],
    args = [
        "$(rootpath :ros2_control_pkg)",
        "$(rootpath :installed_board_test)",
    ],
    data = [
        "testdata/arm.pbtxt",
        "testdata/arm.urdf",
        ":installed_board_test",
        ":ros2_control_pkg",
    ],
    deps = [":mock_timing"],
)

cc_library(
    name = "mapping",
    srcs = ["mapping.cc"],
    hdrs = ["mapping.h"],
    linkopts = ["-ltinyxml2"],
    deps = [
        "//config:validation",
        "//config/proto:config_cc_proto",
        "//utils:status_macros",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/status:statusor",
        "@abseil-cpp//absl/strings",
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
        "@ros2_deps//:rmw",
    ],
)

cc_library(
    name = "board_system",
    srcs = ["board_system.cc"],
    hdrs = ["board_system.h"],
    deps = [
        ":mapping",
        "//config:config_utils",
        "//config:validation",
        "//config/proto:config_cc_proto",
        "//robot/action:position_group",
        "//robot/board/factory:board_resolver",
        "//utils:status_macros",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/strings",
        "@ros2_deps//:hardware_interface",
    ],
)

cc_binary(
    name = "libjoshua_board_system.so",
    srcs = [
        "board_system_plugin.cc",
        "position_controller.cc",
    ],
    linkopts = ["-Wl,-z,defs"],
    linkshared = True,
    linkstatic = True,
    deps = [
        ":board_system",
        "//robot/action:position_command_gate",
        "//robot/action/proto:action_packet_cc_proto",
        "@ros2_deps//:controller_interface",
        "@ros2_deps//:pluginlib",
        "@ros2_deps//:std_msgs",
    ],
)

cc_test(
    name = "board_system_test",
    srcs = ["board_system_test.cc"],
    data = [
        "testdata/arm.pbtxt",
        "testdata/arm.urdf",
    ],
    deps = [
        ":board_system",
        ":mapping",
        "//config:config_utils",
        "//robot/action/motors:position_units",
        "//robot/board/feetech_bus:feetech_protocol",
        "//robot/board/feetech_bus:feetech_test_utils",
        "//robot/comm/factory:comm_factory",
        "@googletest//:gtest_main",
        "@protobuf",
        "@ros2_deps//:hardware_interface",
    ],
)
