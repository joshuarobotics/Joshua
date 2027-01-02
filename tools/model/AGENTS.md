# Offline robot models

Follow the [tools contract](../AGENTS.md) and [shared guidelines](../../AGENTS.md#coding-guidelines).

[usd_to_urdf](usd_to_urdf.py) reads the default robot from an OpenUSD stage and
writes a plain URDF 1.0 kinematic tree. Keep geometry in USD. The tool reads
no preset and opens no device. Hardware bindings, operational limits, command
order and update rate stay in the protobuf preset. The [Jazzy mapper](../../ros2/AGENTS.md#offline-jazzy-joint-mapping)
validates the preset against the URDF and adds controller settings and hardware
declarations. A different backend can consume the original USD directly.

## Prepare the two-joint mock

Use the [authored model](testdata/arm.usda) with the existing
[mock preset](../../ros2/control/testdata/arm.pbtxt). Run from the repository
root on x86-64. The first build downloads the pinned wheel through Bazel.
Once cached, generation and staging work offline. Use a new path for each
output. The tool writes complete files and refuses to replace a destination.
It resolves parent directories before opening or publishing a file, so a
symlink followed by `..` selects the same directory as a local file read.
Supply a regular file for the prepared URDF.
Each successful write reports the link and joint counts and what stays in USD.

```bash
docker compose build test-u24 build-control-u24-x86
docker compose run --rm -T test-u24 bash -ec '
  mkdir -p /workspace/dist/model
  source_model=/workspace/tools/model/testdata/arm.usda
  prepared=/workspace/dist/model/prepared.urdf
  bazel run --config=u24 --config=x86-base \
    --@rules_python//python/config_settings:python_version=3.12 \
    //tools/model:usd_to_urdf -- "$source_model" "$prepared"'
```

Keep `prepared.urdf.json` beside `prepared.urdf` on the preparation host.
The manifest records the robot root, selected variants, OpenUSD version,
export settings and SHA-256 hashes of the exporter, URDF, source layer,
referenced layers and assets. Paths are relative to the source directory.
Dependency lookup uses the stage's search paths. The manifest hashes each
local USDZ archive once, including its embedded layers and assets. Use
literal asset paths. The tool rejects path expressions because layer-local
variables can select a different file during dependency discovery.
The exporter uses local files. It exports no meshes and makes no collision
or dynamics approximation. Geometry and inertias remain in USD.

At deployment, use `--stage DESTINATION`. The tool recomputes the manifest
and compares the prepared URDF byte for byte with a fresh export. Changing
a referenced file, even a collision shape omitted from the URDF, invalidates
the preparation. A missing manifest also fails. Regenerate older exports to
a new path. Use `--check` for the same checks without writing. Keep all inputs
stable during preparation and staging. The manifest detects stale inputs and
does not authenticate the author. Only the verified URDF goes to the launcher.

The following commands stage the model before running the packaged Jazzy
mapper and launcher. The launcher takes only the **plain** staged URDF and
cannot recheck the USD. The example runs only the mock.
Use Ctrl+C to stop. For direct URDF input keep using
[the original launch command](../../ros2/AGENTS.md#launch-coordinated-joint-control).

```bash
TARGET=//ros2/control:ros2_control_pkg docker compose run --rm build-control-u24-x86 &&
docker compose run --rm -T test-u24 bazel run --config=u24 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.12 \
  //tools/model:usd_to_urdf -- /workspace/tools/model/testdata/arm.usda \
  /workspace/dist/model/prepared.urdf --stage /workspace/dist/model/arm.urdf &&
docker compose run --rm build-control-u24-x86 bash -ec '
  dpkg -i dist/u24/x86/joshua-ros2-control.deb
  preset=/workspace/ros2/control/testdata/arm.pbtxt
  model=/workspace/dist/model/arm.urdf
  /usr/lib/joshua/control/map_joint_control "$preset" "$model" /tmp/mapped
  bazel run --config=u24 --config=x86-base \
    --@rules_python//python/config_settings:python_version=3.12 \
    //launcher:joshua_main -- --config "$preset" --control_model "$model"'
```

## Supported USD Physics subset

- Use one default prim with `PhysicsArticulationRootAPI`, explicit Z up and
  a finite positive `metersPerUnit`. The tool uses the composed default
  configuration. Flatten instances and point instancers in the robot first.
  The tool checks external instances for joints targeting the robot. Every
  transform operation on a link or its inherited frame must resolve to a
  static value. Active orientation quaternions must be finite and nonzero.
- Each enabled rigid body supplies one link. Omit `physics:rigidBodyEnabled`
  or set it to a static boolean `true`. Link names and joint names must
  each be unique within the robot. Names come from the prim, without its
  parent path. Use one connected tree. Declare every joint that targets the
  robot under its default prim. The root link defines the base frame.
  Stage placement, visuals, collisions, inertias and dynamics stay in USD.
- Use enabled fixed or bounded revolute joints. Bind `physics:body0` to
  the parent and `physics:body1` to the child directly. The child frame must
  coincide with the joint frame. Either quaternion sign represents the same
  identity rotation. The parent anchor and rotation must agree
  with the authored zero pose. The maximum position error is 1e-6 m across
  all stage units. Rotation matrix entries may differ by up to 1e-5 to
  account for single-precision quaternion rounding. The output uses meters
  and roll, pitch and yaw in radians.
- Revolute axes use X, Y or Z in the joint frame. USD lower and upper limits
  are degrees. Supply positive finite `urdf:limit:effort` in N·m and
  `urdf:limit:velocity` in rad/s as custom floating-point attributes.
  These explicit SI values are required because a USD Physics revolute joint
  alone does not supply both limits. Never infer a missing bound from a
  controller setting. The converter rejects other authored joint properties,
  including competing limits, drives and mimic relationships.
- Use the USD Physics storage types for joint attributes, including `token`
  for the axis and `float` for angular limits. The Python values alone can
  hide an incompatible declaration. The pinned [OpenUSD bound](https://github.com/PixarAnimationStudios/OpenUSD/blob/v26.11/pxr/usd/usdPhysics/parseDesc.h#L24)
  is a single-precision value. Either bound reaching the corresponding
  [disabled limit](https://github.com/PixarAnimationStudios/OpenUSD/blob/v26.11/pxr/usd/usdPhysics/parseUtils.cpp#L1319-L1329)
  makes the revolute joint unsupported.

## Verification

```bash
docker compose run --rm -T test-u22 bazel test --config=u22 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.10 //tools/model:usd_to_urdf_test
docker compose run --rm -T test-u24 bazel test --config=u24 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.12 //tools/model:usd_to_urdf_test
./scripts/ros2_control_package_test.sh
```

The converter and offline equivalence test use Python 3.12 and the isolated
[OpenUSD wheel](requirements.lock). See [third-party notices](../../THIRD_PARTY_NOTICES.md#openusd-model-preparation).
[CLI tests](usd_to_urdf_test.py) exercise valid and invalid models in both
core images. The [Jazzy launch test](../../ros2/control/launch_test.py) rejects
URDF 1.2 through the packaged mapper and drives the mock with the staged 1.0 export.

## Model equivalence

The [offline test](../../ros2/control/model_equivalence_test.py) runs in the
core image without ros2_control. It uses the original arm and a
[dual arm](testdata/dual_arm.usda) with rotated shoulders and fixed tool
offsets in centimeters. Each has one preset and a separately authored URDF
in [the control fixtures](../../ros2/control/testdata). The test reads the
staged URDF back and compares it with OpenUSD's typed physics descriptors.
It rotates rigid bodies around their world-space joint axes and independently
evaluates URDF origins and axes along the chain to the base. At the
operational midpoint, near each limit and at a combined pose, each translation
component must agree within 1e-6 m and each rotation matrix entry within 1e-6.
The same absolute tolerance applies to limits in radians, rad/s and N·m.

```bash
docker compose run --rm -T test-u24 bazel test --config=u24 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.12 \
  --jobs=2 --local_test_jobs=1 //ros2/control:model_equivalence_test
```

The [binding test executable](../../ros2/control/test_model_bindings.cc) uses
`config::ValidateAndResolveJointMapping` with joint names, types and position
bounds from each file. `PhysicalLayout` is sufficient for this step. Branches,
parent links, axes, frame transforms and end-effector poses require the
original hierarchy. The Jazzy launch tests check both URDF paths with
distinct targets across two mock boards and compare feedback by joint name.
