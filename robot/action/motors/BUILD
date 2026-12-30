load("@rules_cc//cc:defs.bzl", "cc_library", "cc_test")

cc_library(
    name = "position_units",
    hdrs = ["position_units.h"],
    visibility = ["//visibility:public"],
)

cc_test(
    name = "position_units_test",
    srcs = ["position_units_test.cc"],
    deps = [
        ":position_units",
        "@googletest//:gtest_main",
    ],
)
