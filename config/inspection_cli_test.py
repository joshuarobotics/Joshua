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
      id: 18446744073709551615 actuator_name: "Wrist #2" model_joint_name: "wrist"
      board_name: "bus" channel: 7
      motor_type: MOTOR_STS3215 operational_upper_limit: 2048 sts3215_config {}
    }
    joints {
      id: 101 actuator_name: "elbow" board_name: "bus" channel: 3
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
                "joint:18446744073709551615",
                "joint:101",
            ],
        )
        self.assertEqual(
            devices["actuator:hand"]["configured"]["action_type"], "ACTUATOR"
        )
        for identity, channel in (("18446744073709551615", 7), ("101", 3)):
            key = "joint:" + identity
            device = self.inspect(PRESET, key)["device"]
            self.assertEqual(device, devices[key])
            self.assertEqual(device["kind"], "actuator")
            self.assertEqual(device["configured"]["actuator"]["id"], identity)
            self.assertEqual(device["configured"]["actuator"]["channel"], channel)
            self.assertNotIn("node", device["configured"])
        self.assertEqual(self.inspect(PRESET, "actuator:missing", "NOT_FOUND"), {})

    def test_coordinated_joints_without_ids_use_their_names(self):
        preset = PRESET.replace("id: 18446744073709551615", "").replace(
            "id: 101", "id: 0"
        )
        devices = {d["device_id"]: d for d in self.inspect(preset)["devices"]}
        for name in ("Wrist #2", "elbow"):
            key = "actuator:" + name
            self.assertEqual(self.inspect(preset, key)["device"], devices[key])
        self.assertEqual(self.inspect(preset, "joint:0", "NOT_FOUND"), {})

    def test_coordinated_id_survives_rename_and_numeric_names(self):
        preset = PRESET.replace("Wrist #2", "101")
        key = "joint:18446744073709551615"
        device = self.inspect(preset, key)["device"]
        self.assertEqual(device["name"], "101")
        self.assertEqual(device["configured"]["actuator"]["model_joint_name"], "wrist")
        self.assertEqual(self.inspect(preset, "actuator:101")["device"], device)
        self.assertEqual(self.inspect(preset, "joint:101")["device"]["name"], "elbow")
        self.assertEqual(self.inspect(preset, "actuator:Wrist #2", "NOT_FOUND"), {})

    def test_inventory_length_limit_uses_the_reported_device_id(self):
        label = "腕" * 200
        preset = PRESET.replace("Wrist #2", label)
        key = "joint:18446744073709551615"
        for size, omitted in ((512, 0), (513, 1)):
            with self.subTest(size=size):
                name = "h" * (size - len("actuator:"))
                config = preset.replace('"hand"', f'"{name}"')
                inventory = self.inspect(config)
                devices = {d["device_id"]: d for d in inventory["devices"]}
                self.assertEqual(inventory["omitted_devices"], omitted)
                self.assertEqual(devices[key]["name"], label)
                self.assertEqual(self.inspect(config, key)["device"], devices[key])
                self.assertEqual("actuator:" + name in devices, size == 512)

    def test_description_searches_past_inventory_limit(self):
        boards = "".join(
            f'boards {{ name: "extra{i}" board_type: MOCK }}' for i in range(126)
        )
        preset = PRESET.replace("robot {", "robot {" + boards)
        inventory = self.inspect(preset)
        self.assertEqual(len(inventory["devices"]), 128)
        self.assertEqual(inventory["omitted_devices"], 3)
        self.assertEqual(
            self.inspect(preset, "joint:18446744073709551615")["device"]["name"],
            "Wrist #2",
        )
        duplicate = preset.replace('extra1"', 'extra0"')
        self.assertEqual(
            self.inspect(duplicate, "board:extra0", "FAILED_PRECONDITION"), {}
        )


if __name__ == "__main__":
    unittest.main()
