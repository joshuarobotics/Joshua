#!/usr/bin/env bash
set -euo pipefail

for package in ros2_control hardware_interface controller_interface controller_manager; do
  if [[ -e "/opt/ros/$ROS_DISTRO/share/$package/package.xml" ]]; then
    echo "Core $ROS_DISTRO image unexpectedly includes $package" >&2
    exit 1
  fi
done

boundary='let backend = //ros2/control/...:* + @ros2_deps//:hardware_interface + @ros2_deps//:pluginlib in
  let core = (//...:* + @ros2_deps//:all) except $backend in
  (deps($core, 1) intersect $backend) union filter("^//ros2/control[/:]", buildfiles($core))'

leaks=$(bazel query --noimplicit_deps "$boundary")
if [[ -n "$leaks" ]]; then
  echo "Targets outside //ros2/control/... depend on the control backend:" >&2
  echo "$leaks" >&2
  exit 1
fi

fixture=$(mktemp -d)
trap 'rm -rf "$fixture"' EXIT
mkdir -p "$fixture/invalid_consumer" "$fixture/ros2/control/fixture"
touch "$fixture/ros2/control/fixture/BUILD"
echo 'NAME = "invalid_consumer"' > "$fixture/ros2/control/fixture/params.bzl"
cat > "$fixture/invalid_consumer/BUILD" <<'BUILD'
load("//ros2/control/fixture:params.bzl", "NAME")

filegroup(
    name = NAME,
    srcs = [
        "//ros2/control:ros2_control_pkg",
        "//ros2/control:plugin_smoke.cc",
        "@ros2_deps//:hardware_interface",
        "@ros2_deps//:pluginlib",
    ],
)
BUILD

leaks=$(bazel query --noimplicit_deps --package_path="%workspace%:$fixture" "$boundary")
grep -Fxq '//ros2/control/fixture:params.bzl' <<<"$leaks"
grep -Fxq '//ros2/control:ros2_control_pkg' <<<"$leaks"
grep -Fxq '//ros2/control:plugin_smoke.cc' <<<"$leaks"
grep -Fxq '@ros2_deps//:hardware_interface' <<<"$leaks"
grep -Fxq '@ros2_deps//:pluginlib' <<<"$leaks"
