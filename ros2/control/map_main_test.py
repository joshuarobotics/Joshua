import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class MapMainTest(unittest.TestCase):
    def test_rejects_hard_linked_outputs_before_overwriting_either_file(self):
        fixture = Path("ros2/control/testdata/arm")
        with tempfile.TemporaryDirectory() as directory:
            command = [
                sys.argv[1],
                fixture.with_suffix(".pbtxt"),
                fixture.with_suffix(".urdf"),
                directory,
            ]
            robot = Path(directory, "robot.urdf")
            controllers = Path(directory, "controllers.yaml")
            robot.write_text("original")
            controllers.hardlink_to(robot)
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 1)
            self.assertIn("distinct files", result.stderr)
            self.assertEqual(robot.read_text(), "original")
            self.assertEqual(controllers.read_text(), "original")

            controllers.unlink()
            subprocess.run(command, check=True)
            self.assertIn("<ros2_control", robot.read_text())
            self.assertIn("controller_manager:", controllers.read_text())
            subprocess.run(command, check=True)


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
