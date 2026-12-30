# Architecture

Joshua is a config-driven robotics stack: one protobuf text config defines hardware, AI policy, and operation mode; the launcher builds and runs the matching ROS 2 nodes.

![Project Joshua core concept](../assets/images/joshua_summary.png)

A representative preset: [`config/config_preset/so100/teleoperate.pbtxt`](../config/config_preset/so100/teleoperate.pbtxt).

## Directory contracts

Each linked `AGENTS.md` is the authoritative local rule and architecture contract.
This page maps owners; it does not maintain a second copy of their dependency,
initialization, or lifecycle rules. Shared design principles live in
[root coding guidelines](../AGENTS.md#coding-guidelines).

| Area | Authoritative contract |
| --- | --- |
| Protobuf schemas, presets, and validation | [config/AGENTS.md](../config/AGENTS.md) |
| Shared robot-layer invariants | [robot/AGENTS.md](../robot/AGENTS.md) |
| Motor semantics and command conversion | [robot/action/AGENTS.md](../robot/action/AGENTS.md) |
| Sensor I/O and backend cancellation | [robot/perception/AGENTS.md](../robot/perception/AGENTS.md) |
| Board protocols, channels, and coordinators | [robot/board/AGENTS.md](../robot/board/AGENTS.md) |
| Transport capabilities and physical connection ownership | [robot/comm/AGENTS.md](../robot/comm/AGENTS.md) |
| Component nodes, acquisition scheduling, callbacks, and real-node tests | [ros2/AGENTS.md](../ros2/AGENTS.md) |
| Graph processes, readiness, rollback, and shutdown | [launcher/AGENTS.md](../launcher/AGENTS.md) |
| Shared clocks and process failure boundaries | [utils/AGENTS.md](../utils/AGENTS.md) |
| Agents, policy execution and model adapters | [ai/AGENTS.md](../ai/AGENTS.md) |
| Simulators and backend environments | [simulation/AGENTS.md](../simulation/AGENTS.md) |
| Firmware adapters and portable protocol code | [firmware/AGENTS.md](../firmware/AGENTS.md) |
| Optional camera-head demo | [demos/decisions_tracking/AGENTS.md](../demos/decisions_tracking/AGENTS.md) |
| Developer tools and recording | [tools/AGENTS.md](../tools/AGENTS.md) |
| Standalone Xbox controller input | [tools/teleop/xbox_controller/AGENTS.md](../tools/teleop/xbox_controller/AGENTS.md) |
| Read-only MCP adapters and observation boundaries | [tools/mcp/AGENTS.md](../tools/mcp/AGENTS.md) |
| Container tasks, setup, and artifact preparation | [scripts/AGENTS.md](../scripts/AGENTS.md) |
| Hardware catalog data, validation specifications and evidence | [docs/hardware_catalog/AGENTS.md](hardware_catalog/AGENTS.md) |
| Documentation ownership | [docs/AGENTS.md](AGENTS.md) |

## Configuration layer (Protobuf)

All static configuration uses Protocol Buffers:

| Proto | Role |
|-------|------|
| `config.proto` | Top-level structure: `General`, `Robot`, `Ai` |
| `robot.proto` | Hardware: actions and perceptions |
| `ai.proto` | AI policies and model parameters |
| `action.proto` | Actuators, interfaces, operational parameters |
| `perception.proto` | Cameras, encoders, and other sensors |

Presets live under `config/config_preset/`. The launcher reads a `.pbtxt` file and instantiates the corresponding node graph.

## Runtime data layer (Protobuf + ROS 2)

At runtime Joshua uses protobuf packets internally and standard ROS 2 messages at the graph boundary.

### Internal packets

**`action_packet.proto`** — action commands:

- `joint`: named motion command with optional position, velocity, effort, explicit position encoding, independent velocity/effort units, and source metadata
- `preset`: middle position, idle, teardown, and torque enable/disable

**`perception_packet.proto`** — unified perception:

- Images (dimensions, encoding, raw bytes)
- Position (position, velocity)
- Generic sensor arrays with labels
- Point clouds (reserved for LiDAR/radar)

### Data flow

```
Hardware Interface → Protobuf Packets → ROS 2 Publishers → ROS 2 Messages
      → ROS 2 Subscribers → Protobuf Packets → Hardware Interface
```

### Design goals

- **Type safety** — protobuf at hardware boundaries
- **Performance** — efficient serialize/deserialize on hot paths
- **Compatibility** — ROS 2 types for ecosystem tools
- **Extensibility** — new sensors and action types without breaking the core
- **Modularity** — clear split between config, runtime packets, and ROS 2 topics

## Process runtime

The C++ `JOSHUA_MAIN` entrypoint macro delegates to a shared exception guard.
`JoshuaInit(config)` installs process services, starting with RobotTime; it does
not install a catch that survives an ordinary function return. ROS adapters own
their executor and node lifetime, and worker/destructor boundaries report
failures through the ROS-independent runtime utility.

The launcher owns one `NodeManager` in `launcher/node_manager/node_manager.h/.cc`.
It loads the config, resolves executables, and owns each job's guardian,
application PID, process group, readiness channels, exit history, and shutdown
sequence. ROS nodes share that manager and one registry of plain
node records. Robot drivers and ROS objects remain inside their application
process. See the [node manager guide](../launcher/node_manager/AGENTS.md) for the
Linux ownership contract and [ROS runtime guide](../ros2/AGENTS.md#process-runtime-and-failure-handling)
for startup, cancellation, and cleanup.

## Perception ownership

The camera, lidar, position and composed bus nodes own their per-sensor state and
optional acquisition workers in their complete `.cc` implementations. Factories
select drivers and resolve shared board/transport handles. Blocking sensors use
one guarded worker per sensor with latest-sample fan-out; scalar streams read the
existing coordinator cache without another worker. Audio preserves chunk streaming.
Shared helpers validate and convert caller-owned samples without a generic node
or an additional acquisition owner. See [ROS observation lifecycle and tests](../ros2/AGENTS.md#observation-readiness)
for cancellation, rollback, clocks and the uninterruptible-camera process fallback.

## Hardware topology and latency budgets

The normative topology and qualification rules live in
[robot/AGENTS.md](../robot/AGENTS.md#hardware-topology-and-latency-budgets).

## Component integration with ros2_control

Joshua has selected `ros2_control` on Jazzy as its first optional control backend.
Starting with one version of the hardware and controller APIs keeps the
integration and qualification work focused. Core Joshua supports both
Humble and Jazzy without installing `ros2_control`.

This is a design decision for new integrations. Existing presets keep their
current execution paths. See [supported components](SUPPORTED_COMPONENTS.md)
for implemented capabilities and [epic #215](https://github.com/joshuarobotics/Joshua/issues/215)
for outstanding work.

### Replacing the control backend

Keep two changes independent. A compatible device swap must preserve the
controller's contract. A backend swap, including a future native Joshua
engine, must preserve the robot definition, Joshua drivers and protocols,
application code, policy semantics and simulation behavior.

The backend depends on Joshua interfaces. Core libraries must build without
backend headers or libraries. Keep backend dependencies, plugin names,
generated ROS declarations, controller parameters, lifecycle translations
and startup commands together in the integration. Derive declarations from
the validated preset. A backend choice or its settings can change without
redefining joints, channels, units, capabilities, rates or limits.

Use the existing [action](../robot/action/AGENTS.md), board, [policy](../ai/AGENTS.md)
and [simulation](../simulation/AGENTS.md) interfaces. Keep command admission,
fault latching and explicit recovery testable independently of ROS lifecycle
callbacks. Extend an existing contract when a concrete integration needs it.
Run one control scheduler. Replacing it requires a new backend and its own
qualification. Vendor plugins tied to one engine require a compatible
replacement or an explicit unsupported-device error before opening a bus.

### Ownership at the hardware boundary

| Responsibility | Owner |
| --- | --- |
| Robot setup | Joshua validates the protobuf configuration before opening devices. Derive ROS hardware declarations from the same mapping and check them against the robot description. |
| Process lifecycle | The [launcher](../launcher/AGENTS.md) supervises processes, readiness, rollback and shutdown. |
| Control cycle | The selected backend owns scheduling and interface claims. With ros2_control, Controller Manager schedules reads, updates and writes. Resource Manager loads plugins and arbitrates claims. |
| Device access | A Joshua adapter delegates to [board sessions](../robot/board/AGENTS.md), or a vendor plugin owns the connection directly. Choose one owner per physical bus. |
| Policy execution | Joshua owns observation order, freshness, inference and action limits. The controller submits validated commands through claimed interfaces. |

For example, a Feetech chain can expose several joints through one Joshua
`SystemInterface`. Each joint maps to a channel on the shared board. If a
vendor plugin owns a DYNAMIXEL adapter, Joshua must not also start a driver
on that port, even under a different device alias. A controller's claim on
a joint cannot detect a second process opening the same serial device.

Keep protocol code independent of ROS plugins. Camera and audio publishers
can retain their existing acquisition paths. Preserve sample timestamps and
[clock domains](ROBOT_TIME.md) across the adapter. Physical timeouts must
advance even while simulation is paused. A controller deactivation or a
failed write cannot establish whether a device stopped.

### Reviewing a change

Reference the stable work ID and #215 in each implementation PR. Close only
the corresponding work issue. Describe which files and settings would change
if the backend were removed. Show that core builds and affected behavior
tests pass without ros2_control, then test the adapter separately with it
installed. Identify backend-specific devices and gaps in the evidence.
Document changes to resource ownership, timing, failure handling and
compatibility in the affected directory contract.
Keep delivery status in the epic and record physical test evidence in the
[hardware catalog](hardware_catalog/AGENTS.md).

## Related documentation

The data collection and simulation links below describe the migration from older
presets. The robot launcher no longer runs recording or simulation jobs. Inference
uses the Bazel interpreter directly.


- [Xbox controller tool](../tools/teleop/xbox_controller/AGENTS.md) — standalone
  operator input, device ownership, ROS payload, and build/run commands
- [Getting started](GETTING_STARTED.md) — install and first run
- [ai/AGENTS.md](../ai/AGENTS.md) — agents, policy execution and model adapters
- [ai/train/AGENTS.md](../ai/train/AGENTS.md) — data collection (DataStore)
- [simulation/AGENTS.md](../simulation/AGENTS.md) — MuJoCo and Isaac Sim backends
- [ros2/AGENTS.md](../ros2/AGENTS.md) — ROS 2 type resolver utilities
- [launcher/node_manager/AGENTS.md](../launcher/node_manager/AGENTS.md) — node lifecycle and process ownership
