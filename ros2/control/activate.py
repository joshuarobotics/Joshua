#!/usr/bin/python3
import math
import os
import sys
import time
from pathlib import Path
from xml.etree import ElementTree

import rclpy
from controller_manager_msgs.srv import (
    ConfigureController,
    LoadController,
    SwitchController,
)
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import parameter_dict_from_yaml_file
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def require_single_manager(node):
    if node.get_node_names_and_namespaces().count(("controller_manager", "/")) != 1:
        raise RuntimeError("Expected one /controller_manager in this ROS domain")


def start_controller(node, name, before_switch=None):
    for service, path in (
        (LoadController, "load_controller"),
        (ConfigureController, "configure_controller"),
        (SwitchController, "switch_controller"),
    ):
        client = node.create_client(service, f"/controller_manager/{path}")
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"Unavailable service {path} for {name}")
        request = service.Request()
        if service == SwitchController:
            request.activate_controllers = [name]
            request.strictness = request.STRICT
            request.timeout.sec = 5
            if before_switch:
                before_switch()
        else:
            request.name = name
        require_single_manager(node)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done():
            raise RuntimeError(f"Timed out calling {path} for {name}")
        if not future.result().ok:
            raise RuntimeError(f"Failed to {path} for {name}")


def activate(node, directory):
    description = (directory / "generated/robot.urdf").read_text()
    joints = {
        joint.attrib["name"]
        for joint in ElementTree.fromstring(description).findall(
            "{*}ros2_control/{*}joint"
        )
    }
    if not joints:
        raise RuntimeError("No control joints in generated robot description")
    parameters = parameter_dict_from_yaml_file(
        str(directory / "generated/controllers.yaml"),
        target_nodes=["controller_manager"],
    )
    rate = parameters["update_rate"].value.integer_value
    if rate <= 0:
        raise RuntimeError("Invalid controller manager update rate")
    max_gap = max(0.1, 3.0 / rate)
    publisher = node.create_publisher(
        String,
        f"/{directory.name}/robot_description",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    while rclpy.ok() and not any(
        sub.node_name == "controller_manager" and sub.node_namespace == "/"
        for sub in node.get_subscriptions_info_by_topic(publisher.topic_name)
    ):
        rclpy.spin_once(node, timeout_sec=0.1)
    if not rclpy.ok():
        return
    require_single_manager(node)
    publisher.publish(String(data=description))
    start_controller(node, "joint_state_broadcaster")
    last_received = None

    def require_fresh_feedback():
        if last_received is None or time.monotonic() - last_received > max_gap:
            raise RuntimeError("Stale joint feedback during controller startup")

    def sample(message):
        nonlocal last_received
        if last_received is not None:
            require_fresh_feedback()
        sources = node.get_publishers_info_by_topic("/joint_states")
        if (
            len(sources) == 1
            and sources[0].node_name == "joint_state_broadcaster"
            and sources[0].node_namespace == "/"
            and len(message.name) == len(message.position) == len(joints)
            and set(message.name) == joints
            and all(map(math.isfinite, message.position))
        ):
            last_received = time.monotonic()
        elif last_received is not None:
            raise RuntimeError("Invalid joint feedback during controller startup")

    def wait_for_new_feedback():
        previous = last_received
        while rclpy.ok() and last_received == previous:
            require_fresh_feedback()
            rclpy.spin_once(node, timeout_sec=0.05)
        if not rclpy.ok():
            raise ExternalShutdownException()
        require_fresh_feedback()

    node.create_subscription(JointState, "/joint_states", sample, 1)
    while last_received is None and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    if not rclpy.ok():
        return
    node.get_logger().info("Received first complete joint state")
    start_controller(node, "position_controller", before_switch=wait_for_new_feedback)
    wait_for_new_feedback()
    os.write(int(os.environ["JOSHUA_READY_FD"]), b"R")


if __name__ == "__main__":
    try:
        rclpy.init()
        activate(rclpy.create_node("joshua_control_startup"), Path(sys.argv[1]))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        if rclpy.ok():
            print(error, file=sys.stderr)
            sys.exit(1)
    finally:
        rclpy.try_shutdown()
