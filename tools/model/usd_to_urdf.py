import argparse
import hashlib
import json
import math
import os
import stat
import tempfile
import xml.etree.ElementTree as ET
from ctypes import c_float
from graphlib import CycleError, TopologicalSorter
from pathlib import Path

from pxr import Ar, Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdUtils

USD_PHYSICS_SENTINEL_LIMIT = c_float(0.5e38).value
TRANSLATION_TOLERANCE_M = 1e-6
ROTATION_MATRIX_TOLERANCE = 1e-5
AXES = {"X": "1 0 0", "Y": "0 1 0", "Z": "0 0 1"}
BODY_FIELDS = ("physics:body0", "physics:body1")
JOINT_FIELDS = {
    *BODY_FIELDS,
    "physics:localPos0",
    "physics:localPos1",
    "physics:localRot0",
    "physics:localRot1",
    "physics:jointEnabled",
}
REVOLUTE_FIELDS = {
    "physics:axis",
    "physics:lowerLimit",
    "physics:upperLimit",
    "urdf:limit:effort",
    "urdf:limit:velocity",
}


def require(condition, prim, message):
    if not condition:
        raise ValueError(f"{prim.GetPath()}: {message}")


def numbers(values):
    return " ".join(format(v or 0, ".15g") for v in values)


def write_limits(element, prim):
    revolute = UsdPhysics.RevoluteJoint(prim)
    axis = revolute.GetAxisAttr().Get()
    require(axis in AXES, prim, f"unsupported axis {axis}")
    ET.SubElement(element, "axis", xyz=AXES[axis])
    limits = {}
    for name in ("lower", "upper", "effort", "velocity"):
        angular = name in ("lower", "upper")
        key = f"physics:{name}Limit" if angular else f"urdf:limit:{name}"
        value = prim.GetAttribute(key).Get()
        require(
            isinstance(value, float) and math.isfinite(value),
            prim,
            f"missing or invalid {key}",
        )
        if angular:
            require(abs(value) < USD_PHYSICS_SENTINEL_LIMIT, prim, f"disabled {key}")
        else:
            require(value > 0, prim, f"expected positive {key}")
        limits[name] = math.radians(value) if angular else value
    require(limits["lower"] < limits["upper"], prim, "unordered position limits")
    ET.SubElement(element, "limit", {k: str(v) for k, v in limits.items()})


def write_origin(element, joint, parent, child, meters):
    prim = joint.GetPrim()
    position = Gf.Vec3d(joint.GetLocalPos0Attr().Get())
    rotation = Gf.Quatd(joint.GetLocalRot0Attr().Get())
    require(
        math.isclose(rotation.GetLength(), 1, abs_tol=1e-6), prim, "invalid localRot0"
    )
    require(
        joint.GetLocalPos1Attr().Get() == Gf.Vec3f(0)
        and joint.GetLocalRot1Attr().Get() in (Gf.Quatf(1), Gf.Quatf(-1)),
        prim,
        "joint must coincide with child frame",
    )
    origin = (
        Gf.Matrix4d().SetRotate(rotation.GetNormalized()).SetTranslateOnly(position)
    )
    expected = origin * parent
    delta_m = (expected.ExtractTranslation() - child.ExtractTranslation()) * meters
    require(
        delta_m.GetLength() <= TRANSLATION_TOLERANCE_M
        and Gf.IsClose(
            expected.ExtractRotationMatrix(),
            child.ExtractRotationMatrix(),
            ROTATION_MATRIX_TOLERANCE,
        ),
        prim,
        "inconsistent zero-pose frames",
    )
    rpy = origin.ExtractRotation().Decompose(
        Gf.Vec3d.ZAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.XAxis()
    )
    xyz = position * meters
    require(all(map(math.isfinite, xyz)), prim, "invalid translation")
    ET.SubElement(
        element,
        "origin",
        xyz=numbers(xyz),
        rpy=numbers(map(math.radians, reversed(rpy))),
    )


def validate_static_attribute(attr):
    prim = attr.GetPrim()
    if attr.GetNamespace() == "physics":
        expected = attr.GetTypeName()
        for spec in attr.GetPropertyStack():
            require(
                isinstance(spec, Sdf.AttributeSpec)
                and spec.typeName.type == expected.type,
                prim,
                f"{attr.GetName()} requires {expected}",
            )
    require(
        not attr.GetNumTimeSamples() and not attr.GetConnections(),
        prim,
        f"non-static {attr.GetName()}",
    )
    require(attr.Get() is not None, prim, f"blocked {attr.GetName()}")


def write_joint(robot, prim, links, parents, meters):
    joint = UsdPhysics.Joint(prim)
    revolute = prim.IsA(UsdPhysics.RevoluteJoint)
    require(
        revolute or prim.IsA(UsdPhysics.FixedJoint),
        prim,
        f"unsupported {prim.GetTypeName()}",
    )
    require(not prim.HasAPI(UsdPhysics.DriveAPI), prim, "unsupported drive")
    fields = JOINT_FIELDS | REVOLUTE_FIELDS if revolute else JOINT_FIELDS
    for prop in prim.GetAuthoredProperties():
        require(prop.GetName() in fields, prim, f"unsupported {prop.GetName()}")
        if isinstance(prop, Usd.Attribute):
            validate_static_attribute(prop)
    require(joint.GetJointEnabledAttr().Get(), prim, "disabled joint")

    def body(rel):
        paths = rel.GetTargets()
        require(
            len(paths) == 1 and paths[0] in links,
            prim,
            f"{rel.GetName()} must target one robot link",
        )
        return paths[0]

    parent, child = body(joint.GetBody0Rel()), body(joint.GetBody1Rel())
    require(child not in parents, prim, f"multiple parents for {child}")
    parents[child] = [parent]
    element = ET.SubElement(
        robot, "joint", name=prim.GetName(), type="revolute" if revolute else "fixed"
    )
    ET.SubElement(element, "parent", link=parent.name)
    ET.SubElement(element, "child", link=child.name)
    write_origin(element, joint, links[parent], links[child], meters)
    if revolute:
        write_limits(element, prim)


def validate_external_joint(prim, root_path):
    for field in BODY_FIELDS:
        rel = prim.GetRelationship(field)
        if rel:
            for target in rel.GetForwardedTargets():
                require(
                    not target.HasPrefix(root_path),
                    prim,
                    f"external joint targets {target}",
                )


def validate_link_transforms(prim, checked):
    while prim and prim not in checked:
        checked.add(prim)
        xform = UsdGeom.Xformable(prim)
        if xform:
            ops = {op.GetOpName(): op for op in xform.GetOrderedXformOps()}
            for name in reversed(xform.GetXformOpOrderAttr().Get() or []):
                if name == "!resetXformStack!":
                    return
                op = ops.get(name)
                require(op, prim, f"unresolved transform {name}")
                attr = op.GetAttr()
                require(not attr.GetNumTimeSamples(), prim, "animated transform")
                value = attr.Get()
                require(
                    value is not None and not attr.GetConnections(),
                    prim,
                    f"unresolved transform {name}",
                )
                if op.GetOpType() == UsdGeom.XformOp.TypeOrient:
                    require(
                        isinstance(value, (Gf.Quath, Gf.Quatf, Gf.Quatd))
                        and 0 < value.GetLength() < math.inf,
                        prim,
                        f"invalid quaternion for {name}",
                    )
        prim = prim.GetParent()


def convert(stage):
    root = stage.GetDefaultPrim()
    if not root or not root.HasAPI(UsdPhysics.ArticulationRootAPI):
        raise ValueError("expected a default prim with PhysicsArticulationRootAPI")
    require(not stage.GetCompositionErrors(), root, "USD composition failed")
    require(
        stage.HasAuthoredMetadata("upAxis") and UsdGeom.GetStageUpAxis(stage) == "Z",
        root,
        "expected Z up",
    )
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    require(
        UsdGeom.StageHasAuthoredMetersPerUnit(stage)
        and math.isfinite(meters)
        and meters > 0,
        root,
        "invalid metersPerUnit",
    )
    robot = ET.Element("robot", name=root.GetName(), version="1.0")
    links = {}
    joints = {}
    names = set()
    cache = UsdGeom.XformCache()
    checked_frames = set()
    root_path = root.GetPath()
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.GetPath().HasPrefix(root_path):
            validate_external_joint(prim, root_path)
            continue
        require(
            not prim.IsInstance() and not prim.IsA(UsdGeom.PointInstancer),
            prim,
            "instances are unsupported",
        )
        require(
            prim == root or not prim.HasAPI(UsdPhysics.ArticulationRootAPI),
            prim,
            "nested articulation",
        )
        if prim.IsA(UsdPhysics.Joint) or any(
            prim.HasRelationship(field) for field in BODY_FIELDS
        ):
            require(prim.GetName() not in joints, prim, "duplicate joint name")
            joints[prim.GetName()] = prim
            continue
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            validate_link_transforms(prim, checked_frames)
            require(prim.GetName() not in names, prim, "duplicate link name")
            enabled = UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr()
            validate_static_attribute(enabled)
            require(enabled.Get() is True, prim, "expected physics:rigidBodyEnabled")
            names.add(prim.GetName())
            transform = cache.GetLocalToWorldTransform(prim)
            require(
                Gf.IsClose(transform, transform.RemoveScaleShear(), 1e-6)
                and transform.GetDeterminant() > 0,
                prim,
                "non-rigid transform",
            )
            links[prim.GetPath()] = transform
            ET.SubElement(robot, "link", name=prim.GetName())

    parents = {}
    for joint in joints.values():
        write_joint(robot, joint, links, parents, meters)
    try:
        TopologicalSorter(parents).prepare()
    except CycleError as error:
        raise ValueError(f"kinematic loop at {error.args[1][0]}") from error
    roots = links.keys() - parents.keys()
    require(
        joints and len(roots) == 1,
        root,
        f"expected a single connected tree, roots {roots}",
    )
    ET.indent(robot)
    return robot


def open_regular_file(path):
    if not stat.S_ISREG(os.stat(path).st_mode):
        raise ValueError(f"{path} must be a regular file")
    return open(path, "rb")


def file_hash(path):
    with open_regular_file(path) as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def model_manifest(scene, robot, model):
    def validate_dependency(layer, dependency):
        if Sdf.VariableExpression.IsExpression(dependency.rawAssetPath):
            raise ValueError(
                f"{layer.identifier}: unsupported asset expression "
                f"{dependency.rawAssetPath}"
            )
        return dependency

    def local_file(path):
        if Ar.IsPackageRelativePath(path):
            return Ar.SplitPackageRelativePathOuter(path)[0]
        return path

    source = Path(scene.GetRootLayer().realPath)
    with Ar.ResolverContextBinder(scene.GetPathResolverContext()):
        layers, assets, missing = UsdUtils.ComputeAllDependencies(
            str(source), validate_dependency
        )
    if missing:
        raise ValueError(f"unresolved USD assets: {', '.join(map(str, missing))}")
    layer_files = {local_file(layer.realPath) for layer in layers}
    asset_files = {local_file(path) for path in assets} - layer_files

    def hashes(paths):
        return {os.path.relpath(p, source.parent): file_hash(p) for p in paths}

    return {
        "source": source.name,
        "layers": hashes(layer_files),
        "assets": hashes(asset_files),
        "root": str(scene.GetDefaultPrim().GetPath()),
        "variants": {
            str(prim.GetPath()): prim.GetVariantSets().GetAllVariantSelections()
            for prim in scene.Traverse()
            if prim.HasVariantSets()
        },
        "exporter_sha256": file_hash(__file__),
        "openusd": list(Usd.GetVersion()),
        "settings": {
            "urdf_version": robot.get("version"),
            "meters_per_unit": UsdGeom.GetStageMetersPerUnit(scene),
            "up_axis": UsdGeom.GetStageUpAxis(scene),
        },
        "urdf_sha256": hashlib.sha256(model).hexdigest(),
        "exported_meshes": {},
    }


def verify_manifest(record, manifest):
    with open_regular_file(record) as file:
        previous = json.load(file)
    if not isinstance(previous, dict) or previous.keys() != manifest.keys():
        raise ValueError(f"{record} has an invalid manifest")
    for key, value in manifest.items():
        if previous[key] == value:
            continue
        if key in ("layers", "assets") and isinstance(previous[key], dict):
            for path in sorted(value.keys() | previous[key].keys()):
                if previous[key].get(path) != value.get(path):
                    raise ValueError(f"{record} is stale: {key} changed at {path}")
        raise ValueError(f"{record} is stale: {key} changed")


def verify_prepared(output, model, source):
    with open_regular_file(output) as prepared:
        if prepared.read(len(model) + 1) != model:
            raise ValueError(f"{output} is stale or differs from {source}")


def prepare(source, output, check=False, stage=None):
    source = source.parent.resolve(strict=True) / source.name
    scene = Usd.Stage.Open(str(source))
    robot = convert(scene)
    model = ET.tostring(robot, encoding="utf-8") + b"\n"
    manifest = model_manifest(scene, robot, model)
    record = output.with_name(output.name + ".json")
    if check or stage is not None:
        verify_prepared(output, model, source)
        verify_manifest(record, manifest)
    if check:
        return
    destination = stage or output
    with tempfile.TemporaryDirectory(
        dir=destination.parent.resolve(strict=True)
    ) as directory:
        staged = Path(directory) / "model.urdf"
        staged.write_bytes(model)
        if stage is None:
            metadata = Path(directory) / "manifest.json"
            metadata.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
            record.hardlink_to(metadata)
        try:
            destination.hardlink_to(staged)
        except OSError:
            if stage is None and record.samefile(metadata):
                record.unlink()
            raise
    print(
        f"{destination}: URDF {robot.get('version')} "
        f"(links={len(robot.findall('link'))}, joints={len(robot.findall('joint'))}). "
        "Kinematics and limits only. "
        "Visuals, collisions, inertia and dynamics stay in USD."
    )


def main():
    parser = argparse.ArgumentParser(
        description="Prepare a plain URDF 1.0 and its .json manifest from USD Physics"
    )
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path, help="prepared URDF path")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--check",
        action="store_true",
        help="check the export and manifest against the current source and assets",
    )
    mode.add_argument(
        "--stage",
        type=Path,
        metavar="DESTINATION",
        help="verify the export against its source and write a new deployment copy",
    )
    args = parser.parse_args()
    try:
        prepare(args.source, args.output, args.check, args.stage)
    except (OSError, ValueError, Tf.ErrorException) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
