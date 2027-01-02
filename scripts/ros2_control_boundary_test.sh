#!/usr/bin/env bash
set -euo pipefail

for package in ros2_control hardware_interface controller_interface controller_manager; do
  if [[ -e "/opt/ros/$ROS_DISTRO/share/$package/package.xml" ]]; then
    echo "Core $ROS_DISTRO image unexpectedly includes $package" >&2
    exit 1
  fi
done

boundary_query=(
  bazel query --implicit_deps
  'let backend = //ros2/control/...:* + @ros2_deps//:hardware_interface + @ros2_deps//:controller_interface + @ros2_deps//:pluginlib in
  let core = (//...:* + @ros2_deps//:all) except $backend in
  (deps($core, 1) intersect $backend) union filter("^//ros2/control[/:]", buildfiles($core))'
)

leaks=$("${boundary_query[@]}")
if [[ -n "$leaks" ]]; then
  echo "Targets outside //ros2/control/... depend on the control backend:" >&2
  echo "$leaks" >&2
  exit 1
fi

fixture=$(mktemp -d)
trap 'rm -rf "$fixture"' EXIT
mkdir -p "$fixture/invalid_consumer" "$fixture/ros2/control/fixture"
echo 'exports_files(["params.yaml"])' > "$fixture/ros2/control/fixture/BUILD"
touch "$fixture/ros2/control/fixture/params.yaml"
echo 'NAME = "invalid_consumer"' > "$fixture/ros2/control/fixture/params.bzl"
cat > "$fixture/invalid_consumer/consumer.bzl" <<'BZL'
def _consumer_impl(ctx):
    return [DefaultInfo(files = depset([ctx.file._params]))]

consumer = rule(
    implementation = _consumer_impl,
    attrs = {
        "_params": attr.label(
            default = "//ros2/control/fixture:params.yaml",
            allow_single_file = True,
        ),
    },
)
BZL
cat > "$fixture/invalid_consumer/BUILD" <<'BUILD'
load("//ros2/control/fixture:params.bzl", "NAME")
load(":consumer.bzl", "consumer")

consumer(name = "implicit_consumer")

filegroup(
    name = NAME,
    srcs = [
        "//ros2/control:ros2_control_pkg",
        "//ros2/control:plugin_smoke.cc",
        "@ros2_deps//:hardware_interface",
        "@ros2_deps//:controller_interface",
        "@ros2_deps//:pluginlib",
    ],
)
BUILD

leaks=$("${boundary_query[@]}" --package_path="%workspace%:$fixture")
for target in \
  //ros2/control/fixture:params.yaml \
  //ros2/control/fixture:params.bzl \
  //ros2/control:ros2_control_pkg \
  //ros2/control:plugin_smoke.cc \
  @ros2_deps//:hardware_interface \
  @ros2_deps//:controller_interface \
  @ros2_deps//:pluginlib; do
  if ! grep -Fxq "$target" <<<"$leaks"; then
    echo "Boundary check missed forbidden dependency $target" >&2
    exit 1
  fi
done
