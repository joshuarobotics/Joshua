# Boards

Follow [robot/AGENTS.md](../AGENTS.md), the repository instructions, and shared
coding guidelines. This file owns
the local architecture contract and rules for `robot/board/`.

## Architecture contract

Boards own protocol codecs, device/channel mapping, shared sessions, acquisition
coordinator caches, and board-level safety/recovery. BoardFactory owns configured
instance resolution and caching. Consume CommFactory's transport interfaces;
keep NIC/serial workers and raw I/O below this boundary. Motor semantics belong
in action drivers and ROS orchestration belongs in component nodes.

Reuse the common JoshuaWire engine and portable firmware contract when adding a
board. One connection has one session/coordinator and receive consumer. Preserve
request correlation, session/boot identity, command uncertainty, resource claims,
and deliberate recovery. Cancellation does not retract bytes already sent, and
an acknowledgment does not establish physical stopping.

## Selection and channel contract

Motor, board, communication, and drive are independent configuration axes:
`Actuator.motor_type`, `Board.board_type`, `Board.comm`, and `Channel.drive`.
ActionFactory and PerceptionFactory resolve named boards/channels through the
shared BoardFactory; ValidateMotorChannel rejects incompatible motor/drive pairs.
One board instance and communication lease serve compatible local consumers.

For a lifecycle that owns the entire board, `BoardFactory::OpenExclusive`
reserves its name and serial device identity against other factory users.
Release all drivers and channels before `ReleaseExclusive` tears down that
session. The reservation is local to the factory cache. Validate external
bus ownership in the preset before opening any board.

BoardInterface owns initialization, channel lookup, and teardown. BoardChannel
owns enable/disable, native-unit target operations, and feedback. Motor drivers
own conversion into those native units. Binary torque-enable registers use
Enable/Disable; a genuine continuous torque target uses `TargetMode::kTorque`.
Unsupported modes return an explicit error instead of reinterpreting their meaning.

For Joshua-owned STEP/DIR firmware, GPIO pins, polarity, pulse width, and limits
come from host protobuf configuration. Firmware advertises supported channel
slots and validates resource claims; discovery cannot establish physical wiring.
Board identity is distinct from transport peripherals and actuator drive hardware.

## Feetech write recovery

Configuration validation and board initialization both call
[`ValidateFeetechBusConfig`](feetech_bus/feetech_bus_config.cc) before
creating a transport. The serial port, baud rate and caller-sized message
settings must be valid even for an unused board. Each bus requires at least one `SERVO_BUS_UART`
channel. Channel indices and servo IDs must each be unique on the bus.
Servo IDs range from 1 through 253. Zero is unset in Joshua.
`move_time_ms` must fit the unsigned 16-bit millisecond register.

At identification, read each servo's status-return level (register 8). Level 1
writes must consume and validate the acknowledgment before releasing the bus.
Level 0 writes are send-only. When disabling a measured hold on a level 0
servo, read the torque register under the same lock and require zero.
Missing or nonzero readback faults the bus. Ordinary level 0 torque commands
retain their send-only behavior. Never retry a write automatically.

The measured STS3215 hold requires at least 20 bytes per serial transfer.
Reading back position, time and speed takes an 8-byte request and a 12-byte
reply. Check this budget before opening a configured hold session and reject
direct hold requests on an undersized bus before sending any packets.

An explicit STS3215 position-hold enable serializes the entire operation on the
shared bus. It checks the servo model, position mode, native limits, torque,
velocity and position. The entire configured operational range must fit
inside the servo's angle registers. If either end exceeds them, enable
fails before the first goal write. The first goal write uses the measured tick and may
itself energize the servo. Read back the goal and stationary position before
explicit torque enable, then verify again if an enable write was needed. On
failure after attempting the first goal write, the channel owns the single
disable attempt for that servo. Return `ABORTED` if rollback is unconfirmed
or a failed hold read has retired the bus, including during preflight.
Preflight failures leave the servo untouched. A register discrepancy
can be detected only after the device responds. These checks bound the host
command, while physical displacement depends on firmware, telemetry and load.

A failed ordinary feedback read blocks a subsequent position-hold enable until
the runtime restarts. Ordinary feedback can still be retried. An uncertain
write or failed read during position-hold enable faults the whole board. Reject motion, enable and feedback
so a late reply cannot confirm a later command. Torque disable may still send
best-effort bytes and must report the outcome as unconfirmed. To recover, secure
the mechanism, inspect the link, close all consumers and restart the runtime.
Host `recover` cannot clear this fault. Restart after an external reply-policy
change. See the [vendor protocol](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SCS.cpp)
and [register map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).

## Verification

Use fake transports and existing factory, session, coordinator, and native
host/firmware tests. Check malformed/mismatched replies, shared ownership,
timeouts, reset/ESTOP/recovery, telemetry freshness, and rollback when affected.
Run affected `//robot/board/...` targets in Docker; no firmware flashing is needed.

## Boards

Boards adapt configured channels and device protocols to transport capabilities.
The factory resolves and shares board instances; interfaces define what action
and perception consumers can use. See [AGENTS.md](AGENTS.md) for the architecture
contract and [JoshuaWire](joshua_wire/AGENTS.md) for the shared engine.

Boards open real communication links and can enable motors. Follow the root
[hardware authorization rules](../../AGENTS.md#hardware-safety--read-this-first).

## Directory navigation

- [joshua_wire/](joshua_wire/AGENTS.md)
