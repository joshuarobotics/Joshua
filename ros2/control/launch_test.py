import io
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock

from robot.action.proto.action_packet_pb2 import PositionCommand

from ros2.control.mock_timing import mock_timing_report
from ros2.utils.ros_python_paths import setup_import_paths

setup_import_paths()

import rclpy  # noqa: E402
from controller_manager_msgs.srv import (  # noqa: E402
    ConfigureController,
    ListControllers,
    ListHardwareComponents,
    ListHardwareInterfaces,
    LoadController,
    SetHardwareComponentState,
    SwitchController,
)
from diagnostic_msgs.msg import DiagnosticArray  # noqa: E402
from lifecycle_msgs.msg import State  # noqa: E402
from pal_statistics_msgs.msg import Statistics  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import UInt8MultiArray, UInt64  # noqa: E402

ARM = Path("ros2/control/testdata/arm").absolute()


def arm_at_target(states, wrist):
    return (
        bool(states)
        and abs(states[-1].get("wrist", math.nan) - wrist) < 1e-6
        and abs(states[-1].get("elbow", math.nan) - 1.25) < 1e-6
    )


class CommandSource:
    def __init__(self, node, controller="position_controller"):
        self.publisher = node.create_publisher(
            UInt8MultiArray, f"/{controller}/commands", 1
        )
        self.token = 0
        node.create_subscription(
            UInt64, f"/{controller}/command_token", self.receive, 1
        )

    def receive(self, message):
        self.token = message.data

    def send(self, positions, token=None):
        batch = PositionCommand(
            token=self.token if token is None else token, positions_rad=positions
        )
        self.publisher.publish(UInt8MultiArray(data=batch.SerializeToString()))


class ControlLaunchTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        subprocess.run(["dpkg-deb", "-x", sys.argv[1], self.root], check=True)
        self.backend = self.root / "usr/lib/joshua/control"
        self.prefix = self.root / "opt/ros/jazzy"
        self.ros_env = {
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "ROS_DOMAIN_ID": str(20 + os.getpid() % 70),
            "ROS_LOG_DIR": str(self.root / "ros"),
        }
        self.env = dict(
            os.environ,
            AMENT_PREFIX_PATH=str(self.prefix) + ":" + os.environ["AMENT_PREFIX_PATH"],
            **self.ros_env,
        )
        self.log = self.root / "output"

    def start(
        self, *args, preset=ARM.with_suffix(".pbtxt"), model=ARM.with_suffix(".urdf")
    ):
        with self.log.open("w") as log:
            self.process = subprocess.Popen(
                [
                    Path(sys.argv[2]).absolute(),
                    "--config",
                    preset,
                    "--control_model",
                    model,
                    "--control_backend_dir",
                    self.backend,
                    *args,
                ],
                env=self.env,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        self.addCleanup(self.stop, self.process)

    def stop(self, process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                self.fail(self.log.read_text())

    def wait_for(self, text):
        deadline = time.monotonic() + 16
        while time.monotonic() < deadline:
            output = self.log.read_text()
            if text in output:
                return output
            if self.process.poll() is not None:
                break
            time.sleep(0.05)
        self.fail(f"Missing {text}: {self.log.read_text()}")

    def assert_reaped(self, expected=2):
        output = self.log.read_text()
        pids = re.findall(r"Joshua: joint_control\w* pid=(\d+) guardian=(\d+)", output)
        self.assertEqual(len(pids), expected, output)
        for pair in pids:
            for pid in pair:
                self.assertFalse(Path(f"/proc/{pid}").exists(), output)

    def call(self, service, path, **fields):
        if not path.startswith("/"):
            path = "/controller_manager/" + path
        client = self.node.create_client(service, path)
        self.assertTrue(client.wait_for_service(timeout_sec=5.0), path)
        future = client.call_async(service.Request(**fields))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.done(), path)
        return future.result()

    def observe_states(self, depth=10):
        os.environ.update(self.ros_env)
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.node = rclpy.create_node("control_launch_test")
        self.addCleanup(self.node.destroy_node)
        states = []
        self.node.create_subscription(
            JointState,
            "/joint_states",
            lambda msg: states.append(dict(zip(msg.name, msg.position))),
            depth,
        )
        return states

    def drive(self, commands, states, wrist):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            commands.send([wrist, 1.25])
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if arm_at_target(states, wrist):
                break
        else:
            self.fail(self.log.read_text())

    def next_token(self, commands):
        previous = commands.token
        deadline = time.monotonic() + 4
        while previous == commands.token and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertNotEqual(previous, commands.token, self.log.read_text())
        return commands.token

    def stage_model(self, source):
        prepared = self.root / "prepared.urdf"
        converter = [sys.argv[3], source, prepared]
        subprocess.run(converter, check=True)
        model = self.root / "staged.urdf"
        subprocess.run([*converter, "--stage", model], check=True)
        return model

    def test_prepared_usd_model_drives_mock_arm(self):
        model = self.stage_model(sys.argv[4])
        unsupported = self.root / "unsupported.urdf"
        unsupported.write_text(
            model.read_text().replace('version="1.0"', 'version="1.2"')
        )
        result = subprocess.run(
            [
                self.backend / "map_joint_control",
                ARM.with_suffix(".pbtxt"),
                unsupported,
                self.root / "rejected",
            ],
            env=self.env,
            text=True,
            capture_output=True,
        )
        self.assertNotEqual(result.returncode, 0, result.stderr)
        self.assertIn("version", result.stderr)
        self.assertFalse((self.root / "rejected").exists())
        states = self.observe_states()
        commands = CommandSource(self.node)
        self.start(model=model)
        self.wait_for("Node startup checks completed")
        self.drive(commands, states, 0.5)

    def drive_dual_arm(self, model):
        targets = {
            "right_elbow": 0.4,
            "left_shoulder": 1.2,
            "right_shoulder": 1.8,
            "left_elbow": 0.8,
        }
        states = self.observe_states()
        commands = CommandSource(self.node)
        self.start(preset=ARM.with_name("dual_arm.pbtxt"), model=model)
        self.wait_for("Node startup checks completed")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            commands.send(list(targets.values()))
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if states and all(
                abs(states[-1].get(name, math.nan) - value) < 1e-6
                for name, value in targets.items()
            ):
                return
        self.fail(
            f"Expected {targets}, last state {states[-1:]}: {self.log.read_text()}"
        )

    def test_dual_arm_from_prepared_usd(self):
        self.drive_dual_arm(self.stage_model(sys.argv[5]))

    def test_dual_arm_from_plain_urdf(self):
        self.drive_dual_arm(ARM.with_name("dual_arm.urdf"))

    def test_full_loop_claims_shutdown_and_restart(self):
        states = self.observe_states(depth=1)
        commands = CommandSource(self.node)
        self.start()
        log = self.wait_for("Node startup checks completed")
        self.assertLess(
            log.index("Received first complete joint state"),
            log.index("Activating controllers: [ position_controller ]"),
        )
        claims = {
            c.name: c.claimed_interfaces
            for c in self.call(ListControllers, "list_controllers").controller
            if c.state == "active"
        }
        self.assertEqual(
            set(claims), {"joint_state_broadcaster", "position_controller"}
        )
        self.assertCountEqual(
            claims["position_controller"], ["wrist/position", "elbow/position"]
        )
        self.drive(commands, states, 0.5)
        self.check_competing_claim()
        self.stop(self.process)
        self.assertEqual(self.process.returncode, 0, self.log.read_text())
        self.assert_reaped()
        deadline = time.monotonic() + 3
        while (
            commands.publisher.get_subscription_count() and time.monotonic() < deadline
        ):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertEqual(commands.publisher.get_subscription_count(), 0)
        commands.send([0.6, 1.1])
        slow = self.root / "slow.pbtxt"
        slow.write_text(
            ARM.with_suffix(".pbtxt")
            .read_text()
            .replace("update_rate_hz: 100", "update_rate_hz: 1")
        )
        self.start(preset=slow)
        self.wait_for("Received first complete joint state")
        deadline = time.monotonic() + 5
        while (
            not commands.publisher.get_subscription_count()
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertEqual(commands.publisher.get_subscription_count(), 1)
        commands.send([0.7, 1.2])
        controllers = self.call(ListControllers, "list_controllers").controller
        self.assertEqual(
            {c.name: c.state for c in controllers}["position_controller"], "inactive"
        )
        self.wait_for("Node startup checks completed")
        states.clear()
        deadline = time.monotonic() + 6
        while len(states) < 4 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreaterEqual(len(states), 4, self.log.read_text())
        for state in states[-3:]:
            self.assertAlmostEqual(state["wrist"], 0.0)
            self.assertAlmostEqual(state["elbow"], math.pi / 4)
        self.drive(commands, states, 0.8)
        self.stop(self.process)
        self.assertEqual(self.process.returncode, 0, self.log.read_text())
        self.assert_reaped()

    def check_competing_claim(self):
        extra = self.root / "extra.yaml"
        extra.write_text(
            "extra:\n  ros__parameters:\n"
            "    joints: [wrist]\n    interface_name: position\n"
        )
        values = [
            Parameter(
                "extra.type",
                value="forward_command_controller/ForwardCommandController",
            ),
            Parameter("extra.params_file", value=[str(extra)]),
        ]
        result = self.call(
            SetParameters,
            "set_parameters",
            parameters=[p.to_parameter_msg() for p in values],
        )
        self.assertTrue(all(r.successful for r in result.results), result)
        self.assertTrue(self.call(LoadController, "load_controller", name="extra").ok)
        self.assertTrue(
            self.call(ConfigureController, "configure_controller", name="extra").ok
        )
        self.assertFalse(
            self.call(
                SwitchController,
                "switch_controller",
                activate_controllers=["extra"],
                strictness=SwitchController.Request.STRICT,
            ).ok
        )

        self.assertTrue(
            self.call(
                SwitchController,
                "switch_controller",
                deactivate_controllers=["position_controller"],
                activate_controllers=["extra"],
                strictness=SwitchController.Request.STRICT,
            ).ok,
            self.log.read_text(),
        )
        overlap = self.call(
            SwitchController,
            "switch_controller",
            deactivate_controllers=["extra"],
            activate_controllers=["extra", "position_controller"],
            strictness=SwitchController.Request.BEST_EFFORT,
        )
        self.assertFalse(overlap.ok)
        self.assertIn("prepare command mode switch", overlap.message)
        self.assertEqual(self.hardware_states(), {"joshua_board_1": "active"})
        self.assertEqual(
            self.claims(), {"wrist/position": True, "elbow/position": False}
        )

    def hardware_states(self):
        components = self.call(
            ListHardwareComponents, "list_hardware_components"
        ).component
        return {c.name: c.state.label for c in components}

    def claims(self):
        interfaces = self.call(
            ListHardwareInterfaces, "list_hardware_interfaces"
        ).command_interfaces
        return {i.name: i.is_claimed for i in interfaces}

    def two_board_preset(self):
        preset = self.root / "two_boards.pbtxt"
        preset.write_text(
            ARM.with_suffix(".pbtxt")
            .read_text()
            .replace(
                "channels { index: 2",
                '} boards { name: "wrist_bus" board_type: MOCK channels { index: 2',
            )
            .replace('board_name: "arm_bus"', 'board_name: "wrist_bus"', 1)
        )
        return preset

    def start_two_boards(self):
        preset = self.two_board_preset()
        states = self.observe_states()
        commands = CommandSource(self.node)
        self.start(preset=preset)
        self.wait_for("Node startup checks completed")
        self.assertEqual(
            self.claims(), {"wrist/position": True, "elbow/position": True}
        )
        self.drive(commands, states, 0.5)
        return commands, states

    def test_silent_owner_expires_with_fresh_feedback_and_requires_rearm(self):
        preset = self.root / "timeout.pbtxt"
        preset.write_text(
            ARM.with_suffix(".pbtxt")
            .read_text()
            .replace(
                "update_rate_hz: 100", "update_rate_hz: 100 command_timeout_ms: 400"
            )
        )
        states = self.observe_states(depth=1)
        owner = CommandSource(self.node)
        competing = CommandSource(self.node)
        self.node.set_parameters([Parameter("use_sim_time", value=True)])
        self.assertEqual(self.node.get_clock().now().nanoseconds, 0)
        counts = []

        def sample(message):
            data = {s.name: s.value for s in message.statistics}
            if "joshua_board_1.command_batches" in data:
                counts.append(data["joshua_board_1.command_batches"])

        self.node.create_subscription(
            Statistics,
            "/controller_manager/introspection_data/full",
            sample,
            qos_profile_sensor_data,
        )
        self.start(preset=preset)
        self.wait_for("Node startup checks completed")
        paused = self.call(
            SetParameters,
            "/position_controller/set_parameters",
            parameters=[Parameter("use_sim_time", value=True).to_parameter_msg()],
        )
        self.assertTrue(paused.results[0].successful, paused)
        self.drive(owner, states, 0.5)
        old = self.next_token(owner)
        deadline = time.monotonic() + 0.9
        while time.monotonic() < deadline:
            competing.send([1.1, 1.25])
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertIn(
            "position_controller: command source expired", self.log.read_text()
        )
        self.assertEqual(self.node.get_clock().now().nanoseconds, 0)
        self.assertTrue(arm_at_target(states, 0.5))
        self.assertTrue(counts, self.log.read_text())
        self.assertGreater(counts[-1], 0)
        frozen = counts[-1]
        states.clear()
        counts.clear()
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            owner.send([0.9, 1.25])
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertGreater(len(states), 5)
        self.assertTrue(arm_at_target(states, 0.5))
        self.assertEqual(set(counts), {frozen})
        for change in ("deactivate_controllers", "activate_controllers"):
            self.assertTrue(
                self.call(
                    SwitchController,
                    "switch_controller",
                    strictness=SwitchController.Request.STRICT,
                    **{change: ["position_controller"]},
                ).ok,
                self.log.read_text(),
            )
        self.next_token(competing)
        owner.send([0.9, 1.25], old)
        states.clear()
        deadline = time.monotonic() + 1
        while len(states) < 5 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertTrue(arm_at_target(states, 0.5))
        self.drive(competing, states, 0.7)

    def test_disconnected_publisher_does_not_inhibit_an_independent_group(self):
        self.change_generated_parameters(
            """sed -i "s/joints: .*/joints: [wrist]/" "$3/controllers.yaml"
cat >> "$3/controllers.yaml" <<'YAML'
peer:
  ros__parameters:
    joints: [elbow]
    interface_name: position
    command_timeout_ms: 1000
YAML"""
        )
        states = self.observe_states(depth=1)
        wrist = CommandSource(self.node)
        peer = CommandSource(self.node, "peer")
        self.start(preset=self.two_board_preset())
        self.wait_for("Node startup checks completed")
        result = self.call(
            SetParameters,
            "set_parameters",
            parameters=[
                Parameter(
                    "peer.type", value="joshua_control/PositionController"
                ).to_parameter_msg()
            ],
        )
        self.assertTrue(result.results[0].successful)
        self.assertTrue(self.call(LoadController, "load_controller", name="peer").ok)
        self.assertTrue(
            self.call(ConfigureController, "configure_controller", name="peer").ok
        )
        self.assertTrue(
            self.call(
                SwitchController,
                "switch_controller",
                activate_controllers=["peer"],
                strictness=SwitchController.Request.STRICT,
            ).ok,
            self.log.read_text(),
        )
        deadline = time.monotonic() + 4
        while not arm_at_target(states, 0.5) and time.monotonic() < deadline:
            wrist.send([0.5])
            peer.send([1.25])
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertTrue(arm_at_target(states, 0.5), self.log.read_text())
        self.node.destroy_publisher(wrist.publisher)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            peer.send([1.25])
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if "position_controller: command source expired" in self.log.read_text():
                break
        self.assertIn(
            "position_controller: command source expired", self.log.read_text()
        )
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            peer.send([1.1])
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if abs(states[-1]["elbow"] - 1.1) < 1e-6:
                break
        self.assertAlmostEqual(states[-1]["wrist"], 0.5)
        self.assertAlmostEqual(states[-1]["elbow"], 1.1)

    def check_boards_withdrawn(self):
        deadline = time.monotonic() + 4
        expected = {"joshua_board_1": "unconfigured", "joshua_board_2": "unconfigured"}
        while time.monotonic() < deadline:
            if self.hardware_states() == expected:
                break
            time.sleep(0.05)
        self.assertEqual(self.hardware_states(), expected, self.log.read_text())
        self.assertEqual(
            self.claims(), {"wrist/position": False, "elbow/position": False}
        )
        self.assertFalse(
            self.call(
                SwitchController,
                "switch_controller",
                activate_controllers=["position_controller"],
                strictness=SwitchController.Request.STRICT,
            ).ok
        )

        return expected

    def test_removing_one_claimed_board_withdraws_the_other(self):
        self.start_two_boards()
        self.assertTrue(
            self.call(
                SetHardwareComponentState,
                "set_hardware_component_state",
                name="joshua_board_1",
                target_state=State(id=State.PRIMARY_STATE_UNCONFIGURED),
            ).ok,
            self.log.read_text(),
        )
        self.check_boards_withdrawn()
        self.assertEqual(
            self.log.read_text().count("disarming after a controller peer fault"), 1
        )

    def test_one_board_fault_withdraws_both_boards_from_the_shared_controller(self):
        commands, states = self.start_two_boards()
        self.next_token(commands)
        commands.send([1e-100, 1.0])
        self.wait_for("exceeds native float range")
        for board in self.check_boards_withdrawn():
            self.assertTrue(
                self.call(
                    SetHardwareComponentState,
                    "set_hardware_component_state",
                    name=board,
                    target_state=State(id=State.PRIMARY_STATE_ACTIVE),
                ).ok,
                self.log.read_text(),
            )
        self.assertEqual(
            self.claims(), {"wrist/position": False, "elbow/position": False}
        )
        self.assertTrue(
            self.call(
                SwitchController,
                "switch_controller",
                activate_controllers=["joint_state_broadcaster", "position_controller"],
                strictness=SwitchController.Request.STRICT,
            ).ok,
            self.log.read_text(),
        )
        self.drive(commands, states, 0.7)
        self.assertEqual(
            self.log.read_text().count("disarming after a controller peer fault"), 1
        )

    def print_timing(self, samples, diagnostics):
        report = mock_timing_report(samples, diagnostics, self.log.read_text())
        if report:
            print("CTRL-05 " + json.dumps(report, sort_keys=True), flush=True)
        return report

    def wait_for_timing_startup(self):
        try:
            self.wait_for("Node startup checks completed")
        except AssertionError:
            self.print_timing({}, {})
            raise

    def test_timing_failure_before_startup_reports_the_first_cycle(self):
        self.process = Mock()
        self.process.poll.return_value = 1
        self.log.write_text(
            "joshua_board_1 mock cycle failed: cycle=1 interval_us=0.000 "
            "duration_us=12500.000 rate_hz=100"
        )
        output = io.StringIO()
        with redirect_stdout(output), self.assertRaisesRegex(
            AssertionError, "Missing Node startup checks completed"
        ):
            self.wait_for_timing_startup()
        report = json.loads(output.getvalue().removeprefix("CTRL-05 "))
        self.assertTrue(report["terminal_fault"])
        self.assertEqual(report["missed_deadlines"], 1)
        self.assertIsNone(report["absolute_start_jitter_us"])

    def test_timing_without_update_rate_reports_missing_diagnostics(self):
        report = mock_timing_report({2: (10000, 10)}, {}, "")
        self.assertIn("update_rate", report["error"])
        self.assertEqual(report["samples"], 1)
        self.assertNotIn("missed_deadlines", report)

    def test_timing_requires_both_joints_at_target(self):
        self.assertTrue(arm_at_target([{"wrist": 0.5, "elbow": 1.25}], 0.5))
        self.assertFalse(arm_at_target([{"wrist": 0.5, "elbow": math.pi / 4}], 0.5))
        self.assertFalse(arm_at_target([{"wrist": math.nan, "elbow": 1.25}], 0.5))

    def test_mock_cycle_timing(self):
        states = self.observe_states()
        diagnostics = {}
        samples = {}

        def diagnostic(msg):
            for status in msg.status:
                if status.name.startswith("controller_manager:"):
                    diagnostics.update({kv.key: kv.value for kv in status.values})

        def measure(msg):
            if not arm_at_target(states, 0.5):
                return
            data = {s.name: s.value for s in msg.statistics}
            board = "joshua_board_1."
            cycle = data.get(board + "cycles", 0)
            if cycle > 1 and len(samples) < 200:
                samples[int(cycle)] = (
                    data[board + "interval_us"],
                    data[board + "duration_us"],
                )

        self.node.create_subscription(DiagnosticArray, "/diagnostics", diagnostic, 10)
        self.node.create_subscription(
            Statistics,
            "/controller_manager/introspection_data/full",
            measure,
            qos_profile_sensor_data,
        )
        commands = CommandSource(self.node)
        self.start()
        self.wait_for_timing_startup()
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            commands.send([0.5, 1.25])
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if len(samples) == 200 and "update_rate" in diagnostics:
                break
        report = self.print_timing(samples, diagnostics)
        output = self.log.read_text()
        self.assertIsNotNone(report, output)
        self.assertNotIn("error", report, output)
        self.assertFalse(report["terminal_fault"], output)
        self.assertEqual(len(samples), 200, output)
        self.assertEqual(len(report["manager"]), 5, output)
        self.assertGreater(report["duration_us"]["max"], 0)

    def test_controller_error_releases_claims_and_requires_explicit_restart(self):
        states = self.observe_states()
        commands = CommandSource(self.node)
        self.start()
        self.wait_for("Node startup checks completed")

        self.drive(commands, states, 0.5)
        self.next_token(commands)
        commands.send([0.1])
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            loaded = self.call(ListControllers, "list_controllers").controller
            controller = next(c for c in loaded if c.name == "position_controller")
            if controller.state == "inactive":
                break
            time.sleep(0.05)
        else:
            self.fail(self.log.read_text())

        self.assertEqual(
            self.claims(), {"wrist/position": False, "elbow/position": False}
        )
        states.clear()
        deadline = time.monotonic() + 3
        while len(states) < 20 and time.monotonic() < deadline:
            commands.send([0.3, 1.2])
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertGreaterEqual(len(states), 20, self.log.read_text())
        for state in states:
            self.assertAlmostEqual(state["wrist"], 0.5)
        self.assertTrue(
            self.call(
                SwitchController,
                "switch_controller",
                activate_controllers=["position_controller"],
                strictness=SwitchController.Request.STRICT,
            ).ok,
            self.log.read_text(),
        )
        self.assertEqual(
            self.claims(), {"wrist/position": True, "elbow/position": True}
        )
        self.drive(commands, states, 0.7)

    def test_manager_exit_fails_the_graph(self):
        self.start()
        output = self.wait_for("Node startup checks completed")
        pid = int(re.search(r"Joshua: joint_control pid=(\d+)", output)[1])
        os.kill(pid, signal.SIGKILL)
        self.assertNotEqual(self.process.wait(timeout=8), 0)
        self.assert_reaped()

    def test_duplicate_manager_rejected_before_loading_hardware(self):
        self.start()
        first_log = self.wait_for("Node startup checks completed")
        self.assertIn("Loading hardware", first_log)
        first = self.process
        pid = int(re.search(r"Joshua: joint_control pid=(\d+)", first_log)[1])
        self.log = self.root / "second"
        os.kill(pid, signal.SIGSTOP)
        try:
            self.start()
            self.wait_for("Expected one /controller_manager")
            self.assertNotEqual(self.process.wait(timeout=16), 0)
        finally:
            os.kill(pid, signal.SIGCONT)
        log = self.log.read_text()
        self.assertNotIn("Loading hardware", log)
        self.assertNotIn("joint_control_startup pid=", log)
        self.assertIsNone(first.poll())
        self.assert_reaped(expected=1)

    def test_managers_in_different_ros_domains_can_run_together(self):
        self.start()
        self.wait_for("Node startup checks completed")
        first = self.process
        self.log = self.root / "other_domain"
        self.env["ROS_DOMAIN_ID"] = str(int(self.env["ROS_DOMAIN_ID"]) + 1)
        self.start()
        self.wait_for("Node startup checks completed")
        self.assertIsNone(first.poll())

    def test_invalid_model_blocks_other_nodes_before_launch(self):
        preset = self.root / "mixed.pbtxt"
        preset.write_text(
            ARM.with_suffix(".pbtxt")
            .read_text()
            .replace(
                "robot {",
                "robot { trajectories { single_trajectories { "
                "node { id: 1 node_type: BOARD_PUBSUB } } }",
            )
        )
        model = self.root / "invalid.urdf"
        model.write_text(
            ARM.with_suffix(".urdf").read_text().replace('upper="1.6"', 'upper="1"')
        )
        self.start(preset=preset, model=model)
        self.assertNotEqual(self.process.wait(timeout=8), 0)
        log = self.log.read_text()
        self.assertIn("Operational limits exceed model bounds", log)
        self.assertNotIn("board_pubsub_1 pid=", log)
        self.assertNotIn("joint_control_startup pid=", log)

    def test_model_path_follows_symlink_before_parent_directory(self):
        directory = self.root / "version" / "models"
        directory.mkdir(parents=True)
        link = self.root / "current"
        link.symlink_to(directory)
        (directory.parent / "arm.urdf").write_text(ARM.with_suffix(".urdf").read_text())
        (self.root / "arm.urdf").write_text("<robot/>")
        self.start(model=link / ".." / "arm.urdf")
        self.wait_for("Node startup checks completed")

    def test_namespaced_model_and_control_process_observation(self):
        model = self.root / "namespaced.urdf"
        model.write_text(
            ARM.with_suffix(".urdf")
            .read_text()
            .replace("<robot ", '<robot xmlns="http://ros.org/urdf" ')
        )
        observation = self.root / "observation"
        observation.mkdir(mode=0o700)
        self.start("--observation_dir", observation, model=model)
        self.wait_for("Node startup checks completed")
        snapshot = observation / "snapshot.json"
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if snapshot.exists():
                status = json.loads(snapshot.read_text())
                if status["exits"]:
                    break
            time.sleep(0.05)
        else:
            self.fail(self.log.read_text())
        self.assertEqual(status["expected_process_count"], 2)
        self.assertEqual([p["node_type"] for p in status["processes"]], ["manager"])
        self.assertEqual([p["node_type"] for p in status["exits"]], ["activate"])

    def change_generated_parameters(self, edit):
        mapper = self.backend / "map_joint_control"
        mapper.rename(self.backend / "map_joint_control.real")
        mapper.write_text('#!/bin/bash\nset -eu\n"$0.real" "$@"\n' + edit + "\n")
        mapper.chmod(0o755)

    def test_source_replacement_after_mapping_does_not_change_the_board(self):
        preset = self.root / "source.pbtxt"
        preset.write_text(ARM.with_suffix(".pbtxt").read_text())
        self.env["ORIGINAL_PRESET"] = str(preset)
        self.change_generated_parameters(
            """test "$1" != "$ORIGINAL_PRESET"
test "$1" = "$JOSHUA_CONTROL_CONFIG"
test "$2" = "$(dirname "$1")/model.urdf"
sed -i 's/arm_bus/other_bus/g' "$ORIGINAL_PRESET"
echo "Snapshot $1" """
        )
        self.start(preset=preset)
        log = self.wait_for("Node startup checks completed")
        self.assertIn("other_bus", preset.read_text())
        snapshot = Path(re.search(r"Snapshot (\S+)", log)[1])
        self.assertIn("arm_bus", snapshot.read_text())
        self.stop(self.process)
        self.assertFalse(snapshot.parent.exists())

    def test_stale_feedback_during_startup_rolls_back(self):
        self.change_generated_parameters(
            """cat >> "$3/controllers.yaml" <<'YAML'
joint_state_broadcaster:
  ros__parameters:
    update_rate: 1
YAML"""
        )
        self.start()
        self.assertNotEqual(self.process.wait(timeout=18), 0)
        log = self.log.read_text()
        self.assertIn("Received first complete joint state", log)
        self.assertIn("Stale joint feedback", log)
        self.assertNotIn("Node startup checks completed", log)
        self.assertIn("Successful 'shutdown' of hardware", log)
        self.assert_reaped()

    def test_failed_controller_activation_rolls_back_broadcaster_and_hardware(self):
        self.change_generated_parameters(
            """sed -i 's/joints: .*/joints: [absent]/' "$3/controllers.yaml" """
        )
        self.start()
        self.assertNotEqual(self.process.wait(timeout=18), 0)
        log = self.log.read_text()
        self.assertIn("Received first complete joint state", log)
        self.assertIn("Failed to switch_controller for position_controller", log)
        self.assertNotIn("Node startup checks completed", log)
        self.assertIn("Deactivating controller 'joint_state_broadcaster'", log)
        self.assertIn("Successful 'shutdown' of hardware", log)
        self.assert_reaped()

    def test_partial_feedback_blocks_motion_and_allows_cancellation(self):
        self.change_generated_parameters(
            """cat >> "$3/controllers.yaml" <<'YAML'
joint_state_broadcaster:
  ros__parameters:
    joints: [wrist]
    interfaces: [position]
YAML"""
        )
        states = self.observe_states()
        self.start()
        deadline = time.monotonic() + 10
        while len(states) < 10 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreaterEqual(len(states), 10, self.log.read_text())
        self.assertTrue(all(set(state) == {"wrist"} for state in states))
        loaded = self.call(ListControllers, "list_controllers").controller
        self.assertEqual([c.name for c in loaded], ["joint_state_broadcaster"])
        self.stop(self.process)
        log = self.log.read_text()
        self.assertEqual(self.process.returncode, 0, log)
        self.assertNotIn("Received first complete joint state", log)
        self.assertNotIn("Node startup checks completed", log)
        self.assertIn("Successful 'shutdown' of hardware", log)
        self.assert_reaped()

    def test_missing_hardware_plugin_rolls_back(self):
        (self.prefix / "share/joshua_control/joshua_control.xml").unlink()
        self.start()
        self.assertNotEqual(self.process.wait(timeout=18), 0)
        self.assertNotIn("Node startup checks completed", self.log.read_text())
        self.assertIn("joshua_control/BoardSystem", self.log.read_text())
        self.assert_reaped()


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
