import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from ros2.utils.ros_python_paths import setup_import_paths

setup_import_paths()

from ros2.control import activate  # noqa: E402


class ActivationTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        generated = self.directory / "generated"
        generated.mkdir()
        (generated / "robot.urdf").write_text(
            '<robot><ros2_control><joint name="wrist"/><joint name="elbow"/>'
            "</ros2_control></robot>"
        )
        self.node = Mock()
        self.node.get_node_names_and_namespaces.return_value = [
            ("controller_manager", "/")
        ]
        self.node.get_subscriptions_info_by_topic.return_value = [
            SimpleNamespace(node_name="controller_manager", node_namespace="/")
        ]
        self.node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_name="joint_state_broadcaster", node_namespace="/")
        ]
        self.now = 0.0
        self.ready = Mock()
        self.switched = False
        self.silent = False

    def send(self, positions=(0.2, 0.1)):
        callback = self.node.create_subscription.call_args.args[2]
        callback(SimpleNamespace(name=["wrist", "elbow"], position=positions))

    def start(self, rate=100, during_service=None):
        (self.directory / "generated/controllers.yaml").write_text(
            f"controller_manager:\n  ros__parameters:\n    update_rate: {rate}\n"
        )

        def spin_once(node, timeout_sec):
            if self.silent:
                self.now += timeout_sec
            else:
                self.now += 1 / rate
                self.send()

        def spin_service(node, future, timeout_sec):
            if not self.node.create_subscription.called:
                return
            service = self.node.create_client.call_args.args[0]
            if service == activate.SwitchController:
                self.switched = True
            if during_service:
                during_service(service)

        with (
            patch.object(activate, "rclpy") as ros,
            patch.object(activate, "time") as clock,
            patch.object(activate, "os") as os,
        ):
            os.environ = {"JOSHUA_READY_FD": "3"}
            os.write = self.ready
            clock.monotonic.side_effect = lambda: self.now
            ros.ok.side_effect = lambda: self.now < 10
            ros.spin_once.side_effect = spin_once
            ros.spin_until_future_complete.side_effect = spin_service
            activate.activate(self.node, self.directory)

    def test_visible_duplicate_manager_blocks_description(self):
        self.node.get_node_names_and_namespaces.return_value = [
            ("controller_manager", "/"),
            ("controller_manager", "/"),
        ]
        with self.assertRaisesRegex(RuntimeError, "Expected one /controller_manager"):
            self.start()
        self.node.create_publisher.return_value.publish.assert_not_called()

    def test_invalid_feedback_during_configuration_prevents_switch(self):
        for positions in ((math.nan, 0.1), (0.2,)):
            with self.subTest(positions=positions):
                self.node.reset_mock()

                def configure(service):
                    if service == activate.ConfigureController:
                        self.send(positions)

                with self.assertRaisesRegex(RuntimeError, "Invalid joint feedback"):
                    self.start(during_service=configure)
                self.assertFalse(self.switched)
                self.ready.assert_not_called()

    def test_invalid_feedback_during_switch_prevents_readiness(self):
        def switch(service):
            if service == activate.SwitchController:
                self.send((0.2, math.inf))

        with self.assertRaisesRegex(RuntimeError, "Invalid joint feedback"):
            self.start(during_service=switch)
        self.ready.assert_not_called()

    def test_silence_before_switch_prevents_activation(self):
        def configure(service):
            if service == activate.ConfigureController:
                self.silent = True

        with self.assertRaisesRegex(RuntimeError, "Stale joint feedback"):
            self.start(during_service=configure)
        self.assertFalse(self.switched)
        self.ready.assert_not_called()

    def test_silence_after_switch_prevents_readiness(self):
        def switch(service):
            if service == activate.SwitchController:
                self.silent = True

        with self.assertRaisesRegex(RuntimeError, "Stale joint feedback"):
            self.start(during_service=switch)
        self.assertTrue(self.switched)
        self.ready.assert_not_called()

    def test_resumed_feedback_after_a_gap_cannot_mask_the_loss(self):
        def load(service):
            if service == activate.LoadController:
                self.now += 0.2
                self.send()

        with self.assertRaisesRegex(RuntimeError, "Stale joint feedback"):
            self.start(during_service=load)
        self.ready.assert_not_called()

    def test_fresh_feedback_at_low_rate_allows_readiness(self):
        self.start(rate=1)
        self.assertTrue(self.switched)
        self.ready.assert_called_once_with(3, b"R")


if __name__ == "__main__":
    unittest.main()
