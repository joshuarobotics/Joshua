load("@rules_python//python:defs.bzl", "py_test")
load("@rules_python//python/config_settings:transition.bzl", "py_binary")

exports_files(
    [
        "testdata/arm.usda",
        "testdata/dual_arm.usda",
    ],
    visibility = ["//ros2/control:__pkg__"],
)

py_binary(
    name = "usd_to_urdf",
    srcs = ["usd_to_urdf.py"],
    python_version = "3.12",
    visibility = ["//visibility:public"],
    deps = ["@joshua_pip_openusd//usd_core"],
)

py_test(
    name = "usd_to_urdf_test",
    srcs = ["usd_to_urdf_test.py"],
    args = ["$(rootpath :usd_to_urdf)"],
    data = [
        "testdata/arm.usda",
        ":usd_to_urdf",
    ],
)
