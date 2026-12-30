#!/usr/bin/env bash
set -euo pipefail

export JOSHUA_CONTROL_CONFIG="$1"
"$(dirname "$0")/map_joint_control" "$1" "$2" "$3/generated"
printf R >&"$JOSHUA_READY_FD"
exec {JOSHUA_READY_FD}>&-
unset JOSHUA_READY_FD
exec /opt/ros/jazzy/lib/controller_manager/ros2_control_node --ros-args \
    --params-file "$3/generated/controllers.yaml" \
    -r "robot_description:=/${3##*/}/robot_description"
