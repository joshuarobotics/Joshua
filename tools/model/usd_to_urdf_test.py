import hashlib
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZipFile, ZipInfo, sizeFileHeader

ARM = Path("tools/model/testdata/arm.usda").read_text()


class ModelTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.source = Path(directory.name) / "arm.usda"
        self.model = self.source.with_suffix(".urdf")
        self.manifest = self.model.with_suffix(".urdf.json")

    def prepare(self, source=ARM, *args, error=None):
        self.source.write_text(source)
        result = subprocess.run(
            [sys.argv[1], self.source, self.model, *args],
            text=True,
            capture_output=True,
            timeout=10,
        )
        self.stdout = result.stdout
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
            return ET.parse(self.model).getroot()
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertRegex(result.stderr, error)

    def test_plain_arm(self):
        robot = self.prepare()
        self.assertIn("URDF 1.0 (links=3, joints=2)", self.stdout)
        self.assertIn(
            "Visuals, collisions, inertia and dynamics stay in USD", self.stdout
        )
        self.assertEqual(robot.attrib, {"name": "mock_arm", "version": "1.0"})
        self.assertIsNone(robot.find("ros2_control"))
        self.assertEqual(
            [link.get("name") for link in robot.findall("link")],
            ["base", "forearm", "hand"],
        )
        for name, parent, child, axis, upper in (
            ("elbow", "base", "forearm", "0 1 0", 1.6),
            ("wrist", "forearm", "hand", "0 0 1", 3.2),
        ):
            joint = robot.find(f"joint[@name='{name}']")
            self.assertEqual(joint.get("type"), "revolute")
            self.assertEqual(joint.find("parent").get("link"), parent)
            self.assertEqual(joint.find("child").get("link"), child)
            self.assertEqual(joint.find("axis").get("xyz"), axis)
            limit = joint.find("limit")
            self.assertAlmostEqual(float(limit.get("upper")), upper)
            self.assertEqual(float(limit.get("lower")), 0)
            self.assertEqual(float(limit.get("effort")), 1)
            self.assertEqual(float(limit.get("velocity")), 1)

    def test_centimeters_and_rotated_frame(self):
        source = ARM.replace("metersPerUnit = 1", "metersPerUnit = 0.01")
        source = source.replace(
            ') {}\n\n    def PhysicsRevoluteJoint "elbow"',
            ''')
    {
        double3 xformOp:translate = (10, -25, 6)
        float3 xformOp:rotateXYZ = (15, 20, -30)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
    }

    def PhysicsRevoluteJoint "elbow"''',
        )
        source = source.replace(
            'uniform token physics:axis = "Z"',
            """
        float3 physics:localPos0 = (10, -25, 6)
        quatf physics:localRot0 = (0.93724686, 0.16872216, 0.13302687, -0.27459973)
        uniform token physics:axis = "Z" """,
        )
        source = source.replace("lowerLimit = 0", "lowerLimit = -90").replace(
            "effort = 1", "effort = 2.5"
        )
        wrist = self.prepare(source).find("joint[@name='wrist']")
        origin = wrist.find("origin")
        self.assertEqual(
            list(map(float, origin.get("xyz").split())), [0.1, -0.25, 0.06]
        )
        for actual, degrees in zip(
            origin.get("rpy").split(), (15, 20, -30), strict=True
        ):
            self.assertAlmostEqual(float(actual), math.radians(degrees), places=6)
        self.assertAlmostEqual(float(wrist.find("limit").get("lower")), -math.pi / 2)
        self.assertEqual(float(wrist.find("limit").get("effort")), 2.5)

    def test_fixed_joint(self):
        source = (
            ARM.split('def PhysicsRevoluteJoint "wrist"')[0]
            + """
        def PhysicsFixedJoint "wrist" {
            rel physics:body0 = </mock_arm/forearm>
            rel physics:body1 = </mock_arm/hand>
        }
    }"""
        )
        wrist = self.prepare(source).find("joint[@name='wrist']")
        self.assertEqual(wrist.get("type"), "fixed")
        self.assertIsNone(wrist.find("limit"))

    def test_frame_agreement_is_independent_of_length_units(self):
        yaw = "(0.9999619230641713, 0, 0, 0.008726535498373935)"
        for scale, distance in ((1, 0.3501), (0.01, 35.01), (0.001, 350.1)):
            with self.subTest(meters_per_unit=scale):
                self.model = self.source.with_name(f"arm-{scale}.urdf")
                source = ARM.replace("metersPerUnit = 1", f"metersPerUnit = {scale}")
                source = source.replace(
                    ') {}\n\n    def PhysicsRevoluteJoint "elbow"',
                    f""") {{
        double3 xformOp:translate = ({distance}, 0, 0)
        quatf xformOp:orient = {yaw}
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
    }}
    def PhysicsRevoluteJoint "elbow"
""",
                ).replace(
                    "</mock_arm/hand>",
                    f"""</mock_arm/hand>
        point3f physics:localPos0 = ({distance}, 0, 0)
        quatf physics:localRot0 = {yaw}""",
                )
                origin = self.prepare(source).find("joint[@name='wrist']/origin")
                self.assertAlmostEqual(float(origin.get("xyz").split()[0]), 0.3501)
                self.assertAlmostEqual(
                    float(origin.get("rpy").split()[2]), math.radians(1)
                )
                for change in (
                    source.replace(
                        f"localPos0 = ({distance}",
                        f"localPos0 = ({distance + 0.0001 / scale}",
                    ),
                    source.replace(f"localRot0 = {yaw}", "localRot0 = (1,0,0,0)"),
                ):
                    self.prepare(change, "--check", error="wrist.*zero-pose")

    def test_child_frame_accepts_both_identity_signs_only(self):
        self.prepare()
        expected = self.model.read_bytes()
        for rotation, error in (
            ("(1,0,0,0)", None),
            ("(-1,0,0,0)", None),
            ("(0,1,0,0)", "wrist.*child frame"),
            ("(0,0,0,0)", "wrist.*child frame"),
        ):
            with self.subTest(rotation=rotation):
                source = ARM.replace(
                    "</mock_arm/hand>",
                    f"</mock_arm/hand>\n quatf physics:localRot1 = {rotation}",
                )
                self.model = self.source.with_name(rotation + ".urdf")
                self.prepare(source, error=error)
                if error is None:
                    self.assertEqual(self.model.read_bytes(), expected)

    def test_external_joints_cannot_constrain_robot_links(self):
        external = """
def PhysicsFixedJoint "lock" {
    rel physics:body0 = </other/base>
    rel physics:body1 = </other/hand>
}
"""
        self.prepare(ARM + external)
        for body in ("base", "hand"):
            with self.subTest(body=body):
                destination = self.model.with_name(body + ".urdf")
                source = ARM + external.replace(f"/other/{body}", f"/mock_arm/{body}")
                self.prepare(
                    source, "--stage", destination, error="/lock.*external joint"
                )
                self.assertFalse(destination.exists())

    def test_instanced_constraint_prevents_staging(self):
        external = """
class Xform "Proto" {
    def PhysicsFixedJoint "lock" {
        rel physics:body1 = </other/hand>
    }
}
def Xform "external" (
    instanceable = true
    prepend inherits = </Proto>
) {}
"""
        self.prepare(ARM + external)
        source = ARM + external.replace("/other/hand", "/mock_arm/hand")
        destination = self.model.with_name("deploy.urdf")
        self.prepare(
            source, "--stage", destination, error="/external/lock.*external joint"
        )
        self.assertFalse(destination.exists())

    def test_wrong_axis_type_cannot_validate_an_existing_export(self):
        self.prepare()
        source = ARM.replace("token physics:axis", "string physics:axis")
        self.prepare(source, "--check", error="elbow.*physics:axis.*token")
        destination = self.model.with_name("deploy.urdf")
        self.prepare(source, "--stage", destination, error="elbow.*physics:axis.*token")
        self.assertFalse(destination.exists())

    def test_unresolved_link_and_ancestor_transforms(self):
        missing = 'uniform token[] xformOpOrder = ["xformOp:translate"]'
        visual = 'def Cube "visual" {\n' + missing + "\n}"
        self.prepare(ARM.replace(") {}", ") {\n" + visual + "\n}", 1))
        for source, prim in (
            (ARM.replace(") {}", ") {\n" + missing + "\n}", 1), "base"),
            (
                ARM.replace('def Xform "base"', missing + '\n def Xform "base"'),
                "mock_arm",
            ),
        ):
            with self.subTest(prim=prim):
                self.prepare(source, "--check", error=prim + ".*unresolved.*translate")

    def test_link_orientation_must_be_finite_and_nonzero(self):
        def source(rotation):
            return ARM.replace(
                ") {}",
                f""") {{
                quatf xformOp:orient:mount = {rotation}
                uniform token[] xformOpOrder = ["xformOp:orient:mount"]
            }}""",
                1,
            )

        self.prepare(source("(1,0,0,0)"))
        for rotation in ("(0,0,0,0)", "(nan,0,0,0)", "(1,inf,0,0)"):
            with self.subTest(rotation=rotation):
                destination = self.model.with_name(rotation + ".urdf")
                self.prepare(
                    source(rotation), "--stage", destination, error="base.*orient:mount"
                )
                self.assertFalse(destination.exists())

    def test_rigid_body_enabled_requires_a_static_boolean(self):
        def source(declaration):
            return ARM.replace(") {}", ") {\n" + declaration + "\n}", 1)

        self.prepare(source("bool physics:rigidBodyEnabled = true"))
        for declaration in (
            'string physics:rigidBodyEnabled = "false"',
            "bool physics:rigidBodyEnabled.connect = </mock_arm/off>",
            "bool physics:rigidBodyEnabled.timeSamples = {1: true}",
            "bool physics:rigidBodyEnabled = false",
        ):
            with self.subTest(declaration=declaration):
                self.prepare(
                    source(declaration), "--check", error="base.*rigidBodyEnabled"
                )

    def test_reset_and_inverse_transform_ops(self):
        source = ARM.replace(
            ") {}",
            """) {
                double3 xformOp:translate:pivot = (1, 2, 3)
                uniform token[] xformOpOrder = ["!resetXformStack!",
                    "xformOp:translate:pivot", "!invert!xformOp:translate:pivot"]
            }""",
            1,
        )
        self.prepare(source)
        self.prepare(source, "--check")

    def test_single_transform_sample_is_not_a_static_frame(self):
        source = ARM.replace(
            ") {}",
            """)
        {
            double3 xformOp:translate.timeSamples = {1: (1, 0, 0)}
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }""",
            1,
        )
        self.prepare(source, error="base.*animated transform")
        self.assertFalse(self.model.exists())

    def test_rejects_unrepresentable_models_before_creating_output(self):
        for before, after, reason in (
            ('upAxis = "Z"', "", "Z up"),
            ("metersPerUnit = 1", "", "metersPerUnit"),
            (
                "PhysicsRevoluteJoint",
                "PhysicsPrismaticJoint",
                "elbow.*PhysicsPrismaticJoint",
            ),
            ("custom double urdf:limit:effort = 1", "", "elbow.*effort"),
            ("custom double urdf:limit:velocity = 1", "", "elbow.*velocity"),
            ("effort = 1", "effort = inf", "elbow.*effort"),
            ("velocity = 1", "velocity = 0", "elbow.*velocity"),
            ("float physics:lowerLimit = 0", "", "elbow.*lowerLimit"),
            (
                "float physics:upperLimit",
                "double physics:upperLimit",
                "elbow.*upperLimit.*float",
            ),
            (
                'def PhysicsRevoluteJoint "elbow"',
                'def PhysicsRevoluteJoint "elbow" '
                '(prepend apiSchemas = ["PhysicsDriveAPI:angular"])',
                "elbow.*unsupported drive",
            ),
            ("lowerLimit = 0", "lowerLimit = -5e37", "elbow.*lowerLimit"),
            (
                "upperLimit = 91.673247",
                "upperLimit = 3.4028235e38",
                "elbow.*upperLimit",
            ),
            (
                'def Xform "base"',
                'def VendorJoint "lock" {\n rel physics:body1 = </mock_arm/hand>\n }'
                '\n def Xform "base"',
                "lock.*unsupported VendorJoint",
            ),
            (
                'def Xform "forearm"',
                'def PointInstancer "forearm"',
                "forearm.*instance",
            ),
            ("upperLimit = 183.346494", "upperLimit = -1", "wrist.*unordered"),
            (
                "physics:upperLimit = 183.346494",
                "physics:upperLimit.timeSamples = {1: 20}",
                "wrist.*non-static",
            ),
            (
                "</mock_arm/hand>",
                "[</mock_arm/base>, </mock_arm/hand>]",
                "wrist.*body1",
            ),
            ("</mock_arm/hand>", "</elsewhere>", "wrist.*body1"),
            ("</mock_arm/hand>", "</mock_arm/base>", "loop"),
            ("</mock_arm/hand>", "</mock_arm/forearm>", "wrist.*multiple parents"),
            (
                "</mock_arm/hand>",
                "</mock_arm/hand>\n float3 physics:localPos1 = (1,0,0)",
                "wrist.*child frame",
            ),
            (
                "</mock_arm/hand>",
                "</mock_arm/hand>\n float3 physics:localPos0 = (1,0,0)",
                "wrist.*zero-pose",
            ),
            (
                "</mock_arm/hand>",
                "</mock_arm/hand>\n quatf physics:localRot0 = None",
                "wrist.*localRot0",
            ),
            (
                "</mock_arm/hand>",
                "</mock_arm/hand>\n custom float vendor:velocityLimit = 1",
                "wrist.*vendor:velocityLimit",
            ),
            (
                'def Xform "base"',
                'def Scope "other" {\n def PhysicsFixedJoint "wrist" {}\n }\n'
                'def Xform "base"',
                "wrist.*duplicate",
            ),
        ):
            with self.subTest(reason=reason):
                self.model.unlink(missing_ok=True)
                self.prepare(ARM.replace(before, after), error=reason)
                self.assertFalse(self.model.exists())

    def test_check_detects_placeholders_and_source_changes(self):
        self.prepare()
        self.prepare(ARM, "--check")
        exported = self.model.read_text()
        self.prepare(error="File exists")
        for field in ("effort", "velocity"):
            self.model.write_text(
                exported.replace(f'{field}="1.0"', f'{field}="100000"')
            )
            self.prepare(ARM, "--check", error="stale")
        self.model.write_text(exported)
        self.prepare(ARM.replace("183.346494", "170"), "--check", error="stale")
        self.assertEqual(self.model.read_text(), exported)

    def test_stage_publishes_an_independent_verified_copy(self):
        self.prepare()
        exported = self.model.read_bytes()
        destination = self.model.with_name("deploy.urdf")
        self.prepare(ARM, "--stage", destination)
        self.assertIn(str(destination), self.stdout)
        self.assertEqual(destination.read_bytes(), exported)
        self.prepare(ARM, "--stage", destination, error="File exists")
        self.model.write_bytes(b"edited")
        self.assertEqual(destination.read_bytes(), exported)

    def test_stage_rechecks_layers_assets_variants_and_exporter_settings(self):
        layer = self.source.with_name("hand.usda")
        mesh = self.source.with_name("surface.png")
        mesh.write_bytes(b"first")
        shape = """#usda 1.0
def Xform "hand" {
    def Sphere "collision" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double radius = 1
        custom asset texture = @surface.png@
    }
}
"""
        layer.write_text(shape)
        source = ARM.replace(
            'def Xform "hand" (',
            """def Xform "hand" (
        prepend references = @hand.usda@</hand>
        prepend variantSets = "finish"
        variants = {string finish = "red"}""",
        ).replace(
            ') {}\n\n    def PhysicsRevoluteJoint "elbow"',
            ''') {
        variantSet "finish" = { "red" {} "blue" {} }
    }
    def PhysicsRevoluteJoint "elbow"''',
        )
        self.prepare(source)
        self.prepare(source, "--check")
        data = json.loads(self.manifest.read_bytes())
        self.assertEqual(data["root"], "/mock_arm")
        self.assertEqual(data["variants"]["/mock_arm/hand"], {"finish": "red"})
        self.assertEqual(set(data["layers"]), {"arm.usda", "hand.usda"})
        self.assertEqual(
            data["assets"]["surface.png"], hashlib.sha256(b"first").hexdigest()
        )
        self.assertEqual(
            data["urdf_sha256"], hashlib.sha256(self.model.read_bytes()).hexdigest()
        )
        self.assertEqual(data["exported_meshes"], {})
        destination = self.model.with_name("deploy.urdf")
        layer.write_text(shape.replace("radius = 1", "radius = 2"))
        self.prepare(source, "--stage", destination, error="stale.*layers.*hand.usda")
        layer.write_text(shape)
        mesh.write_bytes(b"second")
        self.prepare(source, "--stage", destination, error="stale.*assets.*surface.png")
        mesh.write_bytes(b"first")
        self.prepare(
            source.replace('= "red"', '= "blue"'), "--stage", destination, error="stale"
        )
        data["settings"]["urdf_version"] = "1.2"
        self.manifest.write_text(json.dumps(data))
        self.prepare(source, "--stage", destination, error="stale.*settings")
        self.assertFalse(destination.exists())
        self.manifest.write_text("{}")
        self.prepare(source, "--stage", destination, error="invalid manifest")
        self.manifest.unlink()
        self.prepare(source, "--stage", destination, error="No such file")
        self.assertFalse(destination.exists())

    def test_nested_reference_uses_the_stage_search_path(self):
        root = self.source.parent
        (root / "nested").mkdir()
        (root / "nested/hand.usda").write_text(
            """#usda 1.0
def Xform "hand" {
    def "collision" (prepend references = @collision.usda@</collision>) {}
}
"""
        )
        collision = root / "collision.usda"
        shape = '#usda 1.0\ndef Sphere "collision" {\n double radius = 1\n}'
        collision.write_text(shape)
        source = ARM.replace(
            'def Xform "hand" (',
            'def Xform "hand" (\n prepend references = @nested/hand.usda@</hand>',
        )
        self.prepare(source)
        self.prepare(source, "--check")
        collision.write_text(shape.replace("radius = 1", "radius = 2"))
        destination = root / "deploy.urdf"
        self.prepare(source, "--stage", destination, error="stale.*collision.usda")
        self.assertFalse(destination.exists())

    def test_overridden_asset_expressions_cannot_hide_a_dependency(self):
        root = self.source.parent
        source = ARM.replace(
            'upAxis = "Z"',
            'upAxis = "Z"\n expressionVariables = {string SHAPE = "selected.usda"}',
        ).replace(
            'def Xform "hand" (',
            'def Xform "hand" (\n prepend references = @hand.usda@</hand>',
        )
        for name in ("default.usda", "selected.usda"):
            (root / name).write_text('#usda 1.0\ndef Sphere "collision" {}')
        for dependency in (
            'def "collision" (prepend references = @`"${SHAPE}"`@</collision>) {}',
            'custom asset shape = @`"${SHAPE}"`@',
        ):
            with self.subTest(dependency=dependency):
                (root / "hand.usda").write_text(
                    '#usda 1.0\n(expressionVariables = {string SHAPE = "default.usda"})'
                    '\ndef Xform "hand" {\n' + dependency + "\n}"
                )
                self.prepare(source, error="hand.usda.*expression")
                self.assertFalse(self.model.exists())
                self.assertFalse(self.manifest.exists())

    def test_package_member_changes_invalidate_the_archive(self):
        root = self.source.parent
        package = root / "hand.usdz"

        def write_package(texture):
            hand = (
                b'#usda 1.0\ndef Xform "hand" {\n custom asset texture = @tex.png@\n}'
            )
            with ZipFile(package, "w") as archive:
                for name, data in (("hand.usda", hand), ("tex.png", texture)):
                    entry = ZipInfo(name)
                    offset = archive.fp.tell() + sizeFileHeader + len(name) + 4
                    padding = -offset % 64
                    entry.extra = struct.pack("<HH", 0x1986, padding) + bytes(padding)
                    archive.writestr(entry, data)

        write_package(b"first")
        source = ARM.replace(
            'def Xform "hand" (',
            'def Xform "hand" (\n prepend references = @hand.usdz@</hand>',
        )
        self.prepare(source)
        data = json.loads(self.manifest.read_bytes())
        self.assertEqual(
            data["layers"]["hand.usdz"],
            hashlib.sha256(package.read_bytes()).hexdigest(),
        )
        self.prepare(source, "--stage", root / "valid.urdf")
        write_package(b"second")
        destination = root / "stale.urdf"
        self.prepare(source, "--stage", destination, error="stale.*hand.usdz")
        self.assertFalse(destination.exists())

    def test_unresolved_asset_prevents_preparation(self):
        source = ARM.replace(
            'def Xform "base"',
            'custom asset texture = @missing.png@\n def Xform "base"',
        )
        self.prepare(source, error="unresolved USD assets.*missing.png")
        self.assertFalse(self.model.exists())
        self.assertFalse(self.manifest.exists())

    def test_failed_publish_preserves_existing_files(self):
        self.model.write_bytes(b"unrelated")
        self.prepare(error="File exists")
        self.assertFalse(self.manifest.exists())
        self.assertEqual(self.model.read_bytes(), b"unrelated")
        self.model.unlink()
        self.manifest.write_bytes(b"unrelated")
        self.prepare(error="File exists")
        self.assertFalse(self.model.exists())
        self.assertEqual(self.manifest.read_bytes(), b"unrelated")

    def test_source_and_destination_follow_symlinks_before_parent_directory(self):
        self.prepare()
        root = self.source.parent
        (root / "v1/models").mkdir(parents=True)
        (root / "current").symlink_to("v1/models")
        self.source = root / "current/../arm.usda"
        changed = ARM.replace("91.673247", "60")
        self.prepare(changed, "--check", error="stale")
        destination = root / "current/../deploy.urdf"
        self.prepare(changed, "--stage", destination, error="stale")
        self.assertFalse(destination.exists())
        self.model = root / "current/../prepared.urdf"
        robot = self.prepare(changed)
        self.assertAlmostEqual(
            float(robot.find("joint/limit").get("upper")), math.pi / 3
        )
        self.prepare(changed, "--stage", destination)
        self.assertEqual(
            (root / "v1/deploy.urdf").read_bytes(), self.model.read_bytes()
        )
        self.assertFalse((root / "deploy.urdf").exists())

    def test_check_rejects_a_pipe_without_waiting_for_a_writer(self):
        os.mkfifo(self.model)
        self.prepare(ARM, "--check", error="regular file")
        self.model.unlink()
        self.prepare()
        self.manifest.unlink()
        os.mkfifo(self.manifest)
        self.prepare(ARM, "--check", error="regular file")

    def test_stage_rejects_missing_stale_or_invalid_inputs_without_fallback(self):
        destination = self.model.with_name("deploy.urdf")
        self.prepare(ARM, "--stage", destination, error="No such file")
        self.prepare()
        self.prepare(
            ARM.replace("183.346494", "170"), "--stage", destination, error="stale"
        )
        invalid = ARM.replace("custom double urdf:limit:velocity = 1", "")
        self.prepare(invalid, "--stage", destination, error="elbow.*velocity")
        self.model.write_bytes(self.model.read_bytes().replace(b"\n", b"\r\n"))
        self.prepare(ARM, "--stage", destination, error="stale")
        self.assertFalse(destination.exists())


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
