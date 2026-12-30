#!/usr/bin/python3
import errno
import os
import socket
import subprocess
import sys
from pathlib import Path

from rclpy.context import Context


def main(preset, model, directory):
    with Context() as context:
        domain = context.get_domain_id()
    guard = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        guard.bind(f"\0joshua.controller_manager.{domain}")
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            sys.exit("Expected one /controller_manager in this ROS domain")
        raise

    os.environ["JOSHUA_CONTROL_CONFIG"] = preset
    mapper = Path(__file__).with_name("map_joint_control")
    generated = directory / "generated"
    subprocess.run([mapper, preset, model, generated], check=True)
    ready = int(os.environ.pop("JOSHUA_READY_FD"))
    guard.set_inheritable(True)
    os.write(ready, b"R")
    os.close(ready)
    manager = "/opt/ros/jazzy/lib/controller_manager/ros2_control_node"
    os.execv(
        manager,
        [
            manager,
            "--ros-args",
            "--params-file",
            generated / "controllers.yaml",
            "-r",
            f"robot_description:=/{directory.name}/robot_description",
        ],
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], Path(sys.argv[3]))
