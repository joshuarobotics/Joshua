# Actions

Follow [robot/AGENTS.md](../AGENTS.md), the repository instructions, and shared
coding guidelines. This file owns
the local architecture contract and rules for `robot/action/`.

## Architecture contract

Drivers own motor semantics: command combinations, unit conversion, calibration,
operational limits, and actuator-specific enable/disable behavior. Use board
interfaces/channels resolved by ActionFactory and BoardFactory. Do not depend on
Serial, SOEM, concrete transports, ROS callbacks, or MCP.

Add sibling driver implementations behind ActionInterface and the existing
factory registration table. Keep robot values in protobuf configuration. Preserve
explicit field presence, normalized/native/SI position meaning, invalid-command
rejection before writes, and runtime errors. Shared field validation must not
claim support for a driver-specific command combination.

For an already validated binding on an open board, `ActionFactory::CreateMotor`
opens the channel and initializes the registered actuator. The caller owns
the board lifetime. Coordinated callers use `CheckJointCommand` to preflight
every target before sending any, `ReadPositionRadians` for SI feedback and
`EnableAtPresentPosition` for measured activation. On failure, preserve
the channel's `ABORTED` status for unconfirmed rollback or a failed
hold read that requires a restart. Callers disable
only previously activated motors. Unsupported drivers return an error.
The STS3215 driver shares these checks with `SetAction`
and keeps the ordinary `SetTorque` policy below.

[ControlGate](interfaces/control_gate.h) owns ordinary disable and latched
stop. Normal disable releases the actuator and preserves an existing
interlock. Only explicit recovery can acknowledge a completed stop. See the
[ROS control lifecycle](../../ros2/AGENTS.md#shared-control-lifecycle).

Use the [rotary position scales](motors/position_units.h) for conversions
between radians and fixed angular units. The STS3215 command, feedback
and validation paths use the same 4096 ticks per revolution. The stepper
driver converts radians to degrees before applying the configured steps
per degree and gear ratio. Device limits and gearing stay outside the scale.

[`ResolveMotorCapabilities`](motors/motor_capabilities.h) checks motor/drive
compatibility and dispatches by motor type for coordinated control. To support
another motor, add its hardware-free resolver beside
[STS3215](motors/sts3215_capabilities.cc), include it in
`//robot/action/motors:motor_capabilities`
and [dispatch to it](motors/motor_capabilities.cc). Return the model joint
type, command and state interfaces and limits in interface units. Registering
a runtime driver alone leaves coordinated control unsupported. Keep driver
construction, transports, ROS and backend implementation choices out of this
target. [Config validation](../../config/AGENTS.md#coordinated-joint-mapping)
owns mapping, model checks and resource ownership.

Keep legacy single-action checks separate from coordinated requirements.
Both paths share calibration and hold constraints. Only coordinated STS3215
joints require whole-tick operational limits and an explicit motor config.

Stepper and STS3215 position limits are inclusive. Both drivers compare
the original command with limits in its declared units before sending
speed or position targets. This preserves exact endpoints and rejects
adjacent out-of-range commands without a rounding tolerance.

STS3215 idle calibration can be outside the ordinary command range. Initialization
and idle commands reject non-finite values and values outside the single-turn
hardware range of 0–4095 ticks before sending a target.

For STS3215, `hold_position_on_enable: true` requests a measured-position
hold on explicit enable. The driver supplies its operational limits and configured
`move_speed` on each hold enable. The channel restores that speed under the bus
lock, replacing any speed staged before disable. This setting requires a
Feetech bus, single-turn limits and positive configured speed. Omitting it
retains the existing torque-register enable.
The [board contract](../board/AGENTS.md#feetech-write-recovery) describes
the register checks and failure handling.

## Verification

Exercise supported and rejected bindings with
`//robot/action/motors:motor_capabilities_test` and the hardware-free validator
dependency check in `//config:validation_cli_test`.

Use factory-backed mock channels and existing motor/factory tests. Check supported
and rejected payloads, units/limits, multiple actuators, enable policy, failure
returns, and teardown. Run affected `//robot/action/...` targets in Docker;
software results do not prove physical completion or stopping.

## Actions

Motor drivers translate configured actuator commands into board-channel operations.
Interfaces, protobuf packets, factories, and drivers live here; board protocol
and byte transport live in their sibling layers. The [contract](AGENTS.md) owns
implementation and test rules.

This code can move physical actuators. Follow the root
[hardware authorization rules](../../AGENTS.md#hardware-safety--read-this-first).
