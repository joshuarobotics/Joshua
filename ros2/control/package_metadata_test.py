import subprocess
import sys
import unittest

REQUIRED = {
    "ros-jazzy-ros2-control (>= 4)",
    "ros-jazzy-ros2-control (<< 5)",
    "ros-jazzy-pluginlib (>= 5)",
    "ros-jazzy-pluginlib (<< 6)",
}


def missing_dependencies(depends):
    return REQUIRED - {" ".join(term.split()) for term in depends.split(",")}


class PackageMetadataTest(unittest.TestCase):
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
