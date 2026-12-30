#!/usr/bin/env bash
set -euo pipefail

arch=${1:-x86}
case "$arch" in
  x86) expected=amd64; config=x86-base ;;
  arm64) expected=arm64; config=control-arm64 ;;
  *) echo "Usage: $0 [x86|arm64]" >&2; exit 2 ;;
esac

service="build-control-u24-$arch"
docker compose run --rm "$service" bazel test --config=u24 --config="$config" \
  --@rules_python//python/config_settings:python_version=3.12 //ros2/control/...
TARGET=//ros2/control:ros2_control_pkg docker compose run --rm "$service"
image=$(docker compose config --images "$service")
package="$PWD/dist/u24/$arch/joshua-ros2-control.deb"

docker run --rm --network none -i --mount "type=bind,src=$package,dst=/tmp/control.deb,readonly" \
  --mount "type=bind,src=$PWD/ros2/control/testdata,dst=/tmp/testdata,readonly" \
  "$image" bash -seu -- "$expected" <<'TEST'
test "$(dpkg-deb -f /tmp/control.deb Architecture)" = "$1"
dpkg -i /tmp/control.deb
dpkg-query -W ros-jazzy-{ros2-control,controller-manager,hardware-interface,pluginlib,joint-state-broadcaster,forward-command-controller}
for executable in manager activate map_joint_control; do
  test -x "/usr/lib/joshua/control/$executable"
done
test -x /opt/ros/jazzy/lib/controller_manager/ros2_control_node
/usr/lib/joshua/control/map_joint_control /tmp/testdata/arm.pbtxt /tmp/testdata/arm.urdf /tmp/generated
test -s /tmp/generated/robot.urdf
test -s /tmp/generated/controllers.yaml
loaded=$(joshua-ros2-control-smoke)
echo "$loaded"
grep -Fq 'Loaded mock_components/GenericSystem from /opt/ros/jazzy/lib/libmock_components.so' <<<"$loaded"
grep -Fq 'Loaded joshua_control/BoardSystem from /opt/ros/jazzy/lib/libjoshua_board_system.so' <<<"$loaded"

prefix=$(mktemp -d)
mkdir -p "$prefix/share/ament_index/resource_index/packages"
touch "$prefix/share/ament_index/resource_index/packages/hardware_interface"
if error=$(AMENT_PREFIX_PATH="$prefix" joshua-ros2-control-smoke 2>&1); then
  echo "Unexpectedly loaded the mock without its plugin registration" >&2
  exit 1
else
  status=$?
fi
echo "Expected failure without the plugin registration: $error"
test "$status" = 1
grep -Fq 'mock_components/GenericSystem' <<<"$error"
grep -Fq 'hardware_interface::SystemInterface' <<<"$error"
grep -Fq 'AMENT_PREFIX_PATH' <<<"$error"
TEST
