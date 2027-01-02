import math
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

TOLERANCE = 1e-6
AXES = {"X": Gf.Vec3d.XAxis(), "Y": Gf.Vec3d.YAxis(), "Z": Gf.Vec3d.ZAxis()}


def vector(value):
    return Gf.Vec3d(*map(float, value.split()))


def rotation(axis, radians):
    return Gf.Matrix4d().SetRotate(Gf.Rotation(axis, math.degrees(radians)))


def origin(joint):
    element = joint.find("origin")
    if element is None:
        return Gf.Matrix4d(1)
    frame = Gf.Matrix4d(1)
    for axis, angle in zip(AXES.values(), vector(element.get("rpy", "0 0 0"))):
        frame *= rotation(axis, angle)
    return frame.SetTranslateOnly(vector(element.get("xyz", "0 0 0")))


def urdf_pose(joints, tip, angles):
    incoming = {j.find("child").get("link"): j for j in joints.values()}
    pose = Gf.Matrix4d(1)
    while tip != "base":
        joint = incoming[tip]
        if joint.get("type") != "fixed":
            axis = vector(joint.find("axis").get("xyz"))
            pose *= rotation(axis, angles[joint.get("name")])
        pose *= origin(joint)
        tip = joint.find("parent").get("link")
    return pose


def usd_pose(stage, tip, angles):
    cache = UsdGeom.XformCache()
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    links = {}
    incoming = {}
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            links[prim.GetName()] = cache.GetLocalToWorldTransform(prim)
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            incoming[joint.GetBody1Rel().GetTargets()[0].name] = joint
    pose = links[tip]
    while tip != "base":
        joint = incoming[tip]
        revolute = UsdPhysics.RevoluteJoint(joint.GetPrim())
        if revolute:
            axis = links[tip].TransformDir(AXES[revolute.GetAxisAttr().Get()])
            pivot = links[tip].ExtractTranslation()
            pose *= Gf.Matrix4d().SetTranslate(-pivot)
            pose *= rotation(axis, angles[joint.GetPrim().GetName()])
            pose *= Gf.Matrix4d().SetTranslate(pivot)
        tip = joint.GetBody0Rel().GetTargets()[0].name
    pose *= links["base"].GetInverse()
    return pose.SetTranslateOnly(pose.ExtractTranslation() * meters)


def read_joints(path):
    return {j.get("name"): j for j in ET.parse(path).findall("joint")}


def bindings(preset, joints):
    layout = []
    for name, joint in joints.items():
        if joint.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        layout.append(
            f'links {{ name: "{name}" joint_type: {joint.get("type").upper()} '
            f'lower_limit: {limit.get("lower")} upper_limit: {limit.get("upper")} }}'
        )
    return subprocess.check_output(
        [sys.argv[2], preset, "\n".join(layout)], text=True
    ).splitlines()


class EquivalenceTest(unittest.TestCase):
    def compare_joints(self, reference, exported):
        self.assertEqual(reference.keys(), exported.keys())
        for name, joint in reference.items():
            actual = exported[name]
            self.assertEqual(joint.get("type"), actual.get("type"), name)
            for end in ("parent", "child"):
                self.assertEqual(joint.find(end).attrib, actual.find(end).attrib, name)
            self.assertTrue(Gf.IsClose(origin(joint), origin(actual), TOLERANCE), name)
            if joint.get("type") == "fixed":
                continue
            self.assertEqual(
                vector(joint.find("axis").get("xyz")),
                vector(actual.find("axis").get("xyz")),
                name,
            )
            for key in ("lower", "upper", "effort", "velocity"):
                self.assertAlmostEqual(
                    float(joint.find("limit").get(key)),
                    float(actual.find("limit").get(key)),
                    delta=TOLERANCE,
                    msg=f"{name} {key}",
                )

    def compare_robot(self, name, tips, expected):
        fixture = Path("ros2/control/testdata") / name
        source = Path("tools/model/testdata") / (name + ".usda")
        stage = Usd.Stage.Open(str(source))
        reference = read_joints(fixture.with_suffix(".urdf"))
        with tempfile.TemporaryDirectory() as directory:
            model = Path(directory) / "model.urdf"
            subprocess.run([sys.argv[1], source, model], check=True)
            exported = read_joints(model)
        self.compare_joints(reference, exported)
        preset = fixture.with_suffix(".pbtxt")
        resolved = bindings(preset, exported)
        self.assertEqual(resolved, bindings(preset, reference))
        self.assertEqual(len(resolved), len(expected))
        positions = {}
        for line, (joint, board, channel, lo, hi) in zip(resolved, expected):
            label, bus, index, lower, upper = line.split()
            self.assertEqual((label, bus, int(index)), (joint, board, channel))
            self.assertAlmostEqual(float(lower), lo)
            self.assertAlmostEqual(float(upper), hi)
            positions[joint] = (lo + hi) / 2
        poses = [positions]
        for joint, _, _, lo, hi in expected:
            poses.extend(
                [{**positions, joint: lo + 1e-5}, {**positions, joint: hi - 1e-5}]
            )
        poses.append(
            {
                j: lo + (hi - lo) * (i + 1) / (len(expected) + 1)
                for i, (j, _, _, lo, hi) in enumerate(expected)
            }
        )
        for angles in poses:
            for tip in tips:
                with self.subTest(tip=tip, angles=angles):
                    usd = usd_pose(stage, tip, angles)
                    for joints in (reference, exported):
                        self.assertTrue(
                            Gf.IsClose(usd, urdf_pose(joints, tip, angles), TOLERANCE)
                        )

    def test_single_arm(self):
        self.compare_robot(
            "arm",
            ["hand"],
            [
                ("wrist", "arm_bus", 2, 0, math.pi),
                ("elbow", "arm_bus", 1, math.pi / 4, math.pi / 2),
            ],
        )

    def test_dual_arm(self):
        self.compare_robot(
            "dual_arm",
            ["left_tip", "right_tip"],
            [
                ("right_elbow", "right_bus", 2, 0, math.pi / 2),
                ("left_shoulder", "left_bus", 1, 0, 3 * math.pi / 4),
                ("right_shoulder", "right_bus", 1, 0, 3 * math.pi / 4),
                ("left_elbow", "left_bus", 2, 0, math.pi / 2),
            ],
        )

    def test_matching_names_cannot_hide_wrong_parent_axis_or_units(self):
        path = Path("ros2/control/testdata/dual_arm.urdf")
        reference = read_joints(path)
        for tag, field, value in (
            ("parent", "link", "right_upper"),
            ("axis", "xyz", "0 -1 0"),
            ("origin", "xyz", "20 0 0"),
        ):
            with self.subTest(tag=tag):
                changed = read_joints(path)
                changed["left_elbow"].find(tag).set(field, value)
                with self.assertRaisesRegex(AssertionError, "left_elbow"):
                    self.compare_joints(reference, changed)


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
