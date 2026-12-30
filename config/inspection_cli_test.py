import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

BINARY = (
    Path(os.environ["TEST_SRCDIR"])
    / os.environ["TEST_WORKSPACE"]
    / "config/joshua_inspect_config"
)

PRESET = """
robot {
  boards { name: "legacy" board_type: MOCK channels { drive: SERVO_BUS_UART } }
  boards {
    name: "bus" board_type: MOCK
    channels { index: 3 drive: SERVO_BUS_UART }
    channels { index: 7 drive: SERVO_BUS_UART }
  }
  actions {
    single_actions {
      node { node_type: ACTUATOR_SUBSCRIBER }
      action_type: ACTUATOR
      actuator { actuator_name: "hand" board_name: "legacy" motor_type: MOTOR_STS3215 }
    }
  }
  joint_control {
    update_rate_hz: 100
    joints {
      actuator_name: "wrist" board_name: "bus" channel: 7
      motor_type: MOTOR_STS3215 operational_upper_limit: 2048 sts3215_config {}
    }
    joints {
      actuator_name: "elbow" board_name: "bus" channel: 3
      motor_type: MOTOR_STS3215 operational_upper_limit: 1024 sts3215_config {}
    }
  }
}
"""


class InspectionCliTest(unittest.TestCase):
    def inspect(self, preset, device_id=None, expected="OK"):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, "arm.pbtxt").write_text(preset)
            root = os.open(directory, os.O_DIRECTORY)
            try:
                result = subprocess.run(
                    [
                        BINARY,
                        "--config-root-fd",
                        str(root),
                        "--config",
                        "arm.pbtxt",
                        "--operation",
                        "describe_device" if device_id else "list_devices",
                    ]
                    + (["--device-id", device_id] if device_id else []),
                    pass_fds=(root,),
                    capture_output=True,
                    text=True,
                )
            finally:
                os.close(root)
        report = json.loads(result.stdout)
        self.assertEqual(report["status_code"], expected, report)
        self.assertEqual(result.returncode, 0 if expected == "OK" else 1)
        return report["data"]

    def test_inspects_legacy_and_coordinated_actuators(self):
        inventory = self.inspect(PRESET)
        self.assertEqual(inventory["omitted_devices"], 0)
        devices = {d["device_id"]: d for d in inventory["devices"]}
        self.assertEqual(
            list(devices),
            [
                "board:legacy",
                "board:bus",
                "actuator:hand",
                "actuator:wrist",
                "actuator:elbow",
            ],
        )
        self.assertEqual(
            devices["actuator:hand"]["configured"]["action_type"], "ACTUATOR"
        )
        for name, channel in (("wrist", 7), ("elbow", 3)):
            key = "actuator:" + name
            device = self.inspect(PRESET, key)["device"]
            self.assertEqual(device, devices[key])
            self.assertEqual(device["configured"]["actuator"]["channel"], channel)
            self.assertNotIn("node", device["configured"])
        self.assertEqual(self.inspect(PRESET, "actuator:missing", "NOT_FOUND"), {})

    def test_description_searches_past_inventory_limit(self):
        boards = "".join(
            f'boards {{ name: "extra{i}" board_type: MOCK }}' for i in range(126)
        )
        preset = PRESET.replace("robot {", "robot {" + boards)
        inventory = self.inspect(preset)
        self.assertEqual(len(inventory["devices"]), 128)
        self.assertEqual(inventory["omitted_devices"], 3)
        self.assertEqual(
            self.inspect(preset, "actuator:wrist")["device"]["name"], "wrist"
        )
        duplicate = preset.replace('extra1"', 'extra0"')
        self.assertEqual(
            self.inspect(duplicate, "board:extra0", "FAILED_PRECONDITION"), {}
        )


if __name__ == "__main__":
    unittest.main()
