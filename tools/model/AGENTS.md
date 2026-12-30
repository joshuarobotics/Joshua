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
Once cached, generation and checking work offline. Use a new output path.
The tool stages a complete file and refuses to replace an existing destination.

```bash
docker compose build test-u24 build-control-u24-x86
docker compose run --rm -T test-u24 bash -ec '
  mkdir -p /workspace/dist/model
  source_model=/workspace/tools/model/testdata/arm.usda
  model=/workspace/dist/model/arm.urdf
  bazel run --config=u24 --config=x86-base \
    --@rules_python//python/config_settings:python_version=3.12 \
    //tools/model:usd_to_urdf -- "$source_model" "$model"
  bazel-bin/tools/model/usd_to_urdf --check "$source_model" "$model"'
```

Before deployment run `--check` with the current source and the exact prepared
file. It compares the file to a fresh export, including names, origins, limits
and format version. A changed kinematic tree, a substituted placeholder or
even manual reformatting fails the check. If it fails, regenerate to a new
path. A change to omitted geometry alone does not invalidate the tree.
The deployed launcher consumes only the chosen URDF and cannot check a USD
source it does not have.

For Jazzy, run the packaged mapper offline to inspect its output, then pass
the **plain** prepared model to the launcher. The example runs only the mock.
Use Ctrl+C to stop. For direct URDF input keep using
[the original launch command](../../ros2/AGENTS.md#launch-coordinated-joint-control).

```bash
TARGET=//ros2/control:ros2_control_pkg docker compose run --rm build-control-u24-x86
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
  configuration. Flatten instances first. Use static rigid transforms.
- Each enabled rigid body supplies one link. Link names and joint names must
  each be unique within the robot. Names come from the prim, without its
  parent path. Use one connected tree. The root link defines the base frame.
  Stage placement, visuals, collisions, inertias and dynamics stay in USD.
- Use enabled fixed or bounded revolute joints. Bind `physics:body0` to
  the parent and `physics:body1` to the child directly. The child frame must
  coincide with the joint frame. The parent anchor and rotation must agree
  with the authored zero pose. Translations become meters and rotations
  become URDF roll, pitch and yaw in radians.
- Revolute axes use X, Y or Z in the joint frame. USD lower and upper limits
  are degrees. Supply positive finite `urdf:limit:effort` in N·m and
  `urdf:limit:velocity` in rad/s as custom floating-point attributes.
  These explicit SI values are required because a USD Physics revolute joint
  alone does not supply both limits. Never infer a missing bound from a
  controller setting. The converter rejects other authored joint properties,
  including competing limits, drives and mimic relationships.

## Verification

```bash
docker compose run --rm -T test-u22 bazel test --config=u22 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.10 //tools/model:usd_to_urdf_test
docker compose run --rm -T test-u24 bazel test --config=u24 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.12 //tools/model:usd_to_urdf_test
./scripts/ros2_control_package_test.sh
```

Only the conversion executable selects Python 3.12 and the isolated
[OpenUSD wheel](requirements.lock). See [third-party notices](../../THIRD_PARTY_NOTICES.md#openusd-model-preparation).
[CLI tests](usd_to_urdf_test.py) exercise valid and invalid models in both
core images. The [Jazzy launch test](../../ros2/control/launch_test.py) rejects
URDF 1.2 through the packaged mapper and drives the mock with the 1.0 export.
