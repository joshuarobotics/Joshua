import resource
import signal
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class MapMainTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.directory = self.root / "output"
        self.robot = self.directory / "robot.urdf"
        self.controllers = self.directory / "controllers.yaml"
        fixture = Path("ros2/control/testdata/arm")
        self.command = [
            sys.argv[1],
            fixture.with_suffix(".pbtxt"),
            fixture.with_suffix(".urdf"),
            self.directory,
        ]

    def assert_failure(self, message, **kwargs):
        result = subprocess.run(self.command, capture_output=True, text=True, **kwargs)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn(message, result.stderr)
        self.assertFalse(list(self.root.glob(".joint-control-*")))

    def test_never_replaces_existing_destinations(self):
        self.directory.mkdir()
        self.assert_failure("new output directory")
        self.robot.write_text("original")
        self.controllers.hardlink_to(self.robot)
        self.robot.chmod(0o444)
        self.assert_failure("new output directory")
        self.assertEqual(self.robot.read_text(), "original")
        self.assertTrue(self.controllers.samefile(self.robot))
        self.command[-1] = self.root / "link"
        self.command[-1].symlink_to(self.directory)
        self.assert_failure("new output directory")
        self.assertTrue(self.command[-1].is_symlink())

    def test_vendor_lookup_preserves_equals_in_board_name(self):
        preset = self.root / "vendor.pbtxt"
        preset.write_text(
            """
            robot {
              boards {
                name: "2nd arm=bus" board_type: FEETECH_BUS
                comm {
                  comm_type: SERIAL transport_type: MESSAGE
                  serial_config {
                    port: "/offline/vendor" baudrate: 1000000
                    message_adapter: CALLER_SIZED
                  }
                }
                channels { drive: SERVO_BUS_UART servo_bus { servo_id: 1 } }
              }
              joint_control {
                update_rate_hz: 100
                vendor_boards: "2nd arm=bus"
                joints {
                  actuator_name: "wrist" board_name: "2nd arm=bus"
                  motor_type: MOTOR_STS3215 operational_upper_limit: 2048
                  sts3215_config {}
                }
              }
            }
            """
        )
        self.command[1] = preset
        self.command.append("2nd arm=bus=vendor/Example")
        self.assert_failure("Unsupported vendor plugin")
        self.assertFalse(self.directory.exists())
        self.command[-1] = "2nd arm=bus=mock_components/GenericSystem"
        subprocess.run(self.command, check=True)
        self.assertIn(
            "<plugin>mock_components/GenericSystem</plugin>", self.robot.read_text()
        )
        self.assertNotIn("/offline/vendor", self.robot.read_text())
        self.command.append("2nd arm=bus=vendor/Other")
        self.assert_failure("unique")

    def test_staging_failure_leaves_no_partial_outputs(self):
        def limit_file_size():
            signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
            resource.setrlimit(resource.RLIMIT_FSIZE, (64, 64))

        self.assert_failure("Cannot stage", preexec_fn=limit_file_size)
        self.assertFalse(self.directory.exists())
        self.command[-1] = str(self.directory) + "/"
        subprocess.run(self.command, check=True)
        self.assertEqual(set(self.directory.iterdir()), {self.robot, self.controllers})

    def test_concurrent_writers_publish_one_consistent_pair(self):
        alternate = self.root / "alternate.pbtxt"
        alternate.write_text(
            self.command[1]
            .read_text()
            .replace("update_rate_hz: 100", "update_rate_hz: 250")
        )
        model = self.root / "alternate.urdf"
        model.write_text(self.command[2].read_text().replace("mock_arm", "other_arm"))
        other = [self.command[0], alternate, model, self.directory]
        with subprocess.Popen(self.command) as first, subprocess.Popen(other) as second:
            codes = [first.wait(), second.wait()]
        self.assertCountEqual(codes, [0, 1])
        name, rate = [("mock_arm", 100), ("other_arm", 250)][codes.index(0)]
        self.assertIn(f'<robot name="{name}"', self.robot.read_text())
        self.assertIn(f"update_rate: {rate}", self.controllers.read_text())
        self.assertEqual(list(self.root.glob(".joint-control-*")), [])


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
