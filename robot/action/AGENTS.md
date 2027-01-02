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

## Coordinated position control

[PositionGroup](position_group.h) owns an exclusive board session for the
validated joints on one Joshua board. Provide bindings in command order
and the period from the validated update rate. The caller serializes
lifecycle calls and read/write cycles. Only an explicit arm after opening
the session and reading complete feedback admits commands. Physical
activation requires measured hold, including after a normal disarm.
A mock starts at the model's configured initial positions.

Read all positions in radians before publishing any. Each sample admits at
most one batch. Check every target with its driver before sending the first.
The deadline runs from read entry to the end of the batch, for one update
period. Check after each feedback read, before each target and after the
final write. On expiry skip the remaining exchanges and attempt disable. Use
`std::chrono::steady_clock` because a paused or jumping RobotTime or ROS
clock must never extend this local deadline. This measures host elapsed time,
not the device's sample timestamp. A blocked call can overrun. No independent
watchdog runs while the process or its scheduler is stopped.

On invalid data, an expired batch or a failed exchange, inhibit the group
and attempt to disable enabled motors in reverse order. A control engine
can call `Inhibit` with a failure status to latch an externally detected
fault, including after a successful disarm. A completed write
does not imply motion, and an attempted disable does not prove stopping.
The group reports attempts for the motors it enabled. A failed hold after
the first goal write reports the channel's separate rollback result.
Disarming preserves a fault. After an unconfirmed disable, repeated
stop requests return an error without sending another packet.
Close the session, reacquire it with fresh feedback and explicitly arm to
recover. A failed physical read, an aborted hold, unconfirmed disable or
failed teardown requires a runtime restart.
Follow the [board recovery procedure](../board/AGENTS.md#feetech-write-recovery).

## Position command admission

One [PositionCommandGate](position_command_gate.h) covers the ordered
command batch for one coordinated group, which can span several boards.
The control engine owns the gate for one explicit activation, separately
from each board's `PositionGroup`. Create it only after claiming the
interfaces with healthy feedback. Start with a new nonzero token range
on each activation, including process restarts. Serialize updates and
submissions. The first valid batch selects one publisher identity for
this activation. A replacement publisher needs a new activation.

Each control update issues one token while waiting or accepting commands.
The producer echoes a recently issued token with a new complete, finite
[PositionCommand](proto/action_packet.proto) in radians. The engine accepts
each token at most once, in increasing order. Missing and evicted tokens,
other publishers, duplicates and old activations cannot refresh a target.
A malformed position batch from the owner with a valid token invalidates
the group. An intentional hold needs repeated fresh authorization even if
every position stays the same.

The gate times each token locally using `std::chrono::steady_clock` so
RobotTime pauses, jumps and failures cannot extend authorization. No clock
synchronization with the source is needed. The deadline is the token's
issue time plus the [configured timeout](../../config/AGENTS.md#coordinated-joint-mapping).
Transport and queueing consume that budget. No targets are available before
the first valid batch. Only an active gate permits sending targets. Check
expiry before admission and on every control update, including cycles with
fresh feedback and no incoming messages. Expiry latches for the activation.
It inhibits new position writes without selecting a physical stop or torque
policy. In-flight operations and earlier targets on a device can persist.
The control loop must run for this check to execute.

## Verification

Every control engine must pass `//robot/action:position_group_test` and
`//utils:cycle_timing_test` without ros2_control. Also test the engine's
own translation of claims, cancellation, faults, rearm and lifecycle
rollback. The Jazzy equivalents are described in the
[adapter contract](../../ros2/AGENTS.md#joshua-boardsystem-lifecycle).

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
