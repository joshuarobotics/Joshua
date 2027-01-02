import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from ros2.control.mock_timing import mock_timing_report

REQUIRED = {
    "ros-jazzy-ros2-control (>= 4)",
    "ros-jazzy-ros2-control (<< 5)",
    "ros-jazzy-hardware-interface (>= 4.50.0)",
    "ros-jazzy-hardware-interface (<< 5)",
    "ros-jazzy-controller-interface (>= 4)",
    "ros-jazzy-controller-interface (<< 5)",
    "ros-jazzy-pluginlib (>= 5)",
    "ros-jazzy-pluginlib (<< 6)",
    "ros-jazzy-joint-state-broadcaster (>= 4)",
    "ros-jazzy-joint-state-broadcaster (<< 5)",
    "ros-jazzy-forward-command-controller (>= 4)",
    "ros-jazzy-forward-command-controller (<< 5)",
    "ros-jazzy-controller-manager-msgs",
    "ros-jazzy-pal-statistics",
    "ros-jazzy-rclpy",
    "ros-jazzy-sensor-msgs",
    "ros-jazzy-std-msgs",
}


def missing_dependencies(depends):
    return REQUIRED - {" ".join(term.split()) for term in depends.split(",")}


class PackageMetadataTest(unittest.TestCase):
    def test_installed_board_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            arm = Path("ros2/control/testdata/arm").absolute()
            preset = arm.with_suffix(".pbtxt")
            output = root / "generated"
            subprocess.run(["dpkg-deb", "-x", sys.argv[1], root], check=True)
            mapper = root / "usr/lib/joshua/control/map_joint_control"
            subprocess.run(
                [mapper, preset, arm.with_suffix(".urdf"), output], check=True
            )
            env = os.environ.copy()
            env["AMENT_PREFIX_PATH"] = (
                str(root / "opt/ros/jazzy") + ":" + env["AMENT_PREFIX_PATH"]
            )
            env["JOSHUA_CONTROL_CONFIG"] = str(preset)
            for index, fault in enumerate(
                ("partial", "overdue", "abandoned_stop", "deactivate_during_stop")
            ):
                result = subprocess.run(
                    [Path(sys.argv[2]).absolute(), f"--gtest_filter=*/{index}"],
                    cwd=output,
                    env=env,
                    text=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                )
                self.assertEqual(result.returncode, 0, result.stdout)
                self.assertIn("mock cycle failed", result.stdout)
                if fault in ("abandoned_stop", "deactivate_during_stop"):
                    self.assertIn("Controller stop did not complete", result.stdout)
                samples = {} if fault == "overdue" else {1: (10000, 10)}
                report = mock_timing_report(samples, {}, result.stdout)
                self.assertTrue(report["terminal_fault"])
                self.assertEqual(report["samples"], len(samples) + 1)
                self.assertEqual(report["missing_samples"], 0)
                if fault == "overdue":
                    self.assertIsNone(report["absolute_start_jitter_us"])
                    self.assertEqual(report["missed_deadlines"], 1)
                    self.assertGreaterEqual(report["duration_us"]["max"], 10000)

    def test_deb_requires_supported_major_versions(self):
        depends = subprocess.check_output(
            ["dpkg-deb", "--field", sys.argv[1], "Depends"], text=True
        )
        self.assertEqual(missing_dependencies(depends), set())

    def test_missing_or_optional_bounds_are_rejected(self):
        self.assertEqual(missing_dependencies(""), REQUIRED)
        for bound in REQUIRED:
            with self.subTest(bound=bound):
                others = REQUIRED - {bound}
                depends = ", ".join([*others, f"{bound} | alternative"])
                self.assertEqual(missing_dependencies(depends), {bound})


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
