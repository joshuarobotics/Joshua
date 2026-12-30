import fcntl
import os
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
        self.directory = Path(directory.name)
        self.robot = self.directory / "robot.urdf"
        self.controllers = self.directory / "controllers.yaml"
        fixture = Path("ros2/control/testdata/arm")
        self.command = [
            sys.argv[1],
            fixture.with_suffix(".pbtxt"),
            fixture.with_suffix(".urdf"),
            self.directory,
        ]

    def assert_preserved(self, **kwargs):
        original = {path: path.read_bytes() for path in self.directory.iterdir()}
        result = subprocess.run(self.command, capture_output=True, text=True, **kwargs)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(
            {path: path.read_bytes() for path in self.directory.iterdir()}, original
        )
        return result.stderr

    def test_rejects_hard_linked_outputs_before_overwriting_either_file(self):
        self.robot.write_text("original")
        self.controllers.hardlink_to(self.robot)
        self.assertIn("distinct files", self.assert_preserved())

    def test_read_only_output_preserves_previous_pair_until_retry(self):
        self.robot.write_text("old model")
        self.controllers.write_text("old controllers")
        for path in (self.robot, self.controllers):
            with self.subTest(path=path):
                path.chmod(0o444)
                self.assertIn("read-only", self.assert_preserved())
                path.chmod(0o640)
        subprocess.run(self.command, check=True)
        self.assertIn("<ros2_control", self.robot.read_text())
        self.assertIn("controller_manager:", self.controllers.read_text())
        for path in (self.robot, self.controllers):
            self.assertEqual(path.stat().st_mode & 0o777, 0o640)
        self.assertEqual(set(self.directory.iterdir()), {self.robot, self.controllers})

    def test_staging_failure_leaves_no_partial_outputs(self):
        def limit_file_size():
            signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
            resource.setrlimit(resource.RLIMIT_FSIZE, (64, 64))

        self.assertIn("Cannot stage", self.assert_preserved(preexec_fn=limit_file_size))
        self.robot.write_text("old model")
        self.controllers.write_text("old controllers")
        self.assertIn("Cannot stage", self.assert_preserved(preexec_fn=limit_file_size))

    def test_concurrent_writer_cannot_interleave_publication(self):
        descriptor = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX)
            self.assertIn("Cannot lock", self.assert_preserved())
        finally:
            os.close(descriptor)
        subprocess.run(self.command, check=True)


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
