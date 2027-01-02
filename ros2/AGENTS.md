# ROS 2

Follow the repository [AGENTS.md](../AGENTS.md) and
[coding guidelines](../AGENTS.md#coding-guidelines). This file owns the rules and architecture
contract for `ros2/`; child directories inherit it unless they add local rules.

## Architecture contract

Component nodes own their ROS configuration, callbacks, publication state, and
component lifecycle. They use the existing factories for hardware and the shared
node runner for process setup, executors, error boundaries, and cleanup.
Factories, board/transport owners, and drivers retain their existing contracts;
ROS adapters do not open a second connection to a shared bus. Component nodes
may host multiple configured devices and outputs.

Dependencies flow from nodes to configuration, robot interfaces/factories, and
ROS utilities. Hardware implementations remain under `robot/`. Reuse topics,
services, actions, QoS, diagnostics, logging, and rosbag2 before adding parallel
infrastructure. Keep sensor-specific behavior in its component node or driver.

## Jazzy ros2_control plugin discovery

Keep `ros2_control` dependencies in `//ros2/control/...`. Adapters consume
Joshua's validated configuration and hardware, policy and simulation
interfaces. Keep ROS plugin classes, controller parameters and lifecycle
translation inside the adapter. Replacing the engine must preserve the
robot definition, command semantics, fault handling and shared bus ownership.
Record any vendor plugin that would need replacement.

Only this subtree can depend on the Bazel `hardware_interface`, `controller_interface` and
`pluginlib` targets. The [boundary test](../scripts/ros2_control_boundary_test.sh)
checks the core images, explicit and implicit Bazel dependencies, and Starlark
loads from outside the adapter. Review runtime lookups and configuration separately.

The optional [control package](control/BUILD) depends on the upstream
`ros-jazzy-ros2-control` 4.x metapackage (including Controller Manager and
`hardware_interface`) and `ros-jazzy-pluginlib` 5.x. The board adapter requires
`hardware_interface` 4.50.0 or later in the 4.x series for the lifecycle API.
The [metadata test](control/package_metadata_test.py)
requires both version bounds for each dependency in the built Debian package.
The [package test](../scripts/ros2_control_package_test.sh) prints the
resolved Debian revisions. The versions tested on amd64 and arm64
were ros2_control 4.50.0 and pluginlib 5.4.6. Rebuild with the matching
Jazzy environment when updating these dependencies.

The [smoke executable](control/plugin_smoke.cc) uses pluginlib to construct
`mock_components/GenericSystem` and `joshua_control/BoardSystem` as
`hardware_interface::SystemInterface` instances. It never initializes or activates
hardware, reads a preset, or starts `ros2_control_node`. The control package
is separate from the launcher and the hardware drivers. Existing presets on
both ROS distributions keep their current execution paths.

The [Docker entrypoint](../docker/entrypoint.sh) sources
`/opt/ros/jazzy/setup.bash`. For each prefix in `AMENT_PREFIX_PATH`, pluginlib
uses the ament resource index under `share/ament_index/resource_index/`.
In the Jazzy prefix, `hardware_interface__pluginlib__plugin/hardware_interface`
points to `share/hardware_interface/mock_components_plugin_description.xml`.
The declared library resolves to `lib/libmock_components.so`. The
`joshua_control` entry in the same index points to
`share/joshua_control/joshua_control.xml` and loads
`lib/libjoshua_board_system.so`. Keep the sourced
`LD_LIBRARY_PATH`, including `/opt/ros/jazzy/lib` and the vendor library
directories, for its dependencies. See the [build and smoke commands](../scripts/AGENTS.md#jazzy-control-package).

## Offline Jazzy joint mapping

For OpenUSD robots, [prepare and check a plain URDF 1.0](../tools/model/AGENTS.md#prepare-the-two-joint-mock)
before deployment. The mapper and launcher accept the same URDF input path
for prepared models and directly authored files. Neither requires OpenUSD.

[MapJointControl](control/mapping.h) combines a [validated joint group](../config/AGENTS.md#coordinated-joint-mapping)
and a supplied URDF. Use a plain robot description without existing
`ros2_control` blocks. Each controlled joint must be a non-mimic revolute
joint with exactly one `<limit>` element specifying both bounds. Other joints
follow normal URDF rules. The mapper imports controlled joint metadata into
`PhysicalLayout` and passes it to `config::ValidateAndResolveJointMapping`.
The renderer receives the resolved mapping, URDF document and explicit
vendor plugin choices. Board and channel lookup stays in Joshua validation.

Generate both artifacts from the [mock preset](control/testdata/arm.pbtxt)
and [model](control/testdata/arm.urdf) from the repository root. Choose a
**new** output directory on each run. The example uses `dist/ctrl02`.
The CLI stages both files beside the destination and publishes them in one
Linux directory rename. If the destination already exists, even as an empty
directory or a symlink, generation fails and leaves it intact.

```bash
docker compose build build-control-u24-x86
docker compose run --rm build-control-u24-x86 bazel run \
  --config=u24 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.12 \
  //ros2/control:map_joint_control -- \
  /workspace/ros2/control/testdata/arm.pbtxt \
  /workspace/ros2/control/testdata/arm.urdf /workspace/dist/ctrl02
```

`robot.urdf` adds one system per referenced board. The adapter numbers the
systems `joshua_board_1`, `joshua_board_2` and so on in order of first use.
These short ROS names can change when the group is reordered. Use the exact
`board_name` parameter and joint `channel` for the hardware binding.
The URDF and controller YAML use the resolved model joint names. In the
example, `Wrist (Motor #2)` explicitly selects `wrist`, while `elbow` uses
its own name. Neither joint needs a numeric actuator ID.

Each joint exports position commands and state in radians. Command limits
come from the validated mapping. A controlled joint may have at most one
URDF `safety_controller`. Its soft limits must overlap the operational
range. Each mock joint starts at the lower end of that overlap or at the
operational lower limit when there are no soft limits. Physical systems
supply their own measured positions.

| Bus owner | Hardware declaration |
|---|---|
| Joshua mock or Feetech | `joshua_control/BoardSystem` referencing the preset by `board_name` |
| External | Explicit offline test double only. Append `BOARD=mock_components/GenericSystem` for each entry in `vendor_boards`. |

For example, quote `'arm=left=mock_components/GenericSystem'` for a vendor
board named `arm=left`. The CLI splits at the last equals sign. Missing,
duplicate, extra or unsupported plugin selections fail. The external mock
reserves the configured bus during validation and emits no serial endpoint
or servo settings. It rejects nonzero `post_open_settle_ms`, explicit
`io_policy`, enabled `hold_position_on_enable` and nonzero `move_speed`,
`idle_position` or `move_time_ms`. A physical vendor plugin needs its own
translation for device parameters, units and limits in this adapter.

`controllers.yaml` sets the Controller Manager rate in Hz and declares the
[joint state broadcaster](https://control.ros.org/jazzy/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html)
and [Joshua position controller](control/position_controller.cc).
The controller gets the resolved command timeout and joint order from
the preset. Regenerate both files after editing the preset or model.
Older generated files selecting the upstream forward controller bypass
source expiration and must be regenerated.

The generator checks the description with the Jazzy parser. It does not
load plugins, probe devices or launch the manager. Regenerate older mock
descriptions that used `mock_components/GenericSystem` for Joshua boards.

## Joshua BoardSystem lifecycle

The process loading [BoardSystem](control/board_system.cc) must set
`JOSHUA_CONTROL_CONFIG` to the absolute path of the same pbtxt used for
generation. Keep the preset unchanged for the life of the process. The
description carries no file path or serial endpoint. Each instance reads
its preset at initialization and checks the board owner, ordered joints,
channels, limits and position interfaces against the description before I/O.
Only synchronous, Joshua-owned boards are supported.

Configure opens a [Joshua position group](../robot/action/AGENTS.md#coordinated-position-control)
and publishes a complete board sample in radians. The mock initializes from
the generated state values. Hardware activation permits feedback. Only a
command mode switch covering all position interfaces on the active board
arms the group. The standard Controller Manager performs this switch.
Direct Resource Manager clients must claim the handles and prepare each
start before performing it. Both calls must specify the same set of local
starts within one activation. Keep hardware lifecycle changes outside
the entire prepare/perform sequence. Perform the stop before returning a
command handle. Returning the loan alone leaves the adapter unaware of
the release and a staged target can still be sent.

Two starts for the same interface are rejected before arming, including
in a best-effort switch. A restart can stop and
start the same interface once. A physical STS3215 uses measured hold with
`move_speed` in 1–32767 regardless of the legacy torque-enable option.

A switch on any of the board's joints clears the entire pending batch.
A stop that releases a claim disarms the group, including on controller
update failure with the generated controller.
Check actual ownership with `list_hardware_interfaces`. After a controller
error, `list_controllers` can still list old claims. To resume, explicitly
start the controller and supply a fresh batch. All unset (NaN) values
send no new target. A partial batch, stale read or driver rejection
returns a hardware error. The group owns the deadline, stop attempts
and fault latch. The adapter reports the affected board, clears pending
commands and releases the session on lifecycle error. Follow the
[group recovery rules](../robot/action/AGENTS.md#coordinated-position-control).
A hardware restart requires a new controller switch.

The generated configuration has no fallback controllers. Avoid custom
fallback chains on Joshua boards. If a fallback switch is rejected,
Jazzy can return all command handles without delivering the stop to the
adapter, leaving the group armed even when no controller holds a claim.

For planned shutdown, stop the controller through Controller Manager
before terminating the process. Jazzy 4.50 can release controller handles
before hardware shutdown without a stop switch. A batch staged by the
last update can still reach the board during that interval.

Controller Manager can perform a mode switch on a service thread during
a read or write. Each adapter serializes these callbacks with activation,
deactivation and cleanup under its own mutex. A switch can wait for
synchronous I/O, and measured enable can delay the next cycle.
Jazzy can skip a stopping controller's update before performing the
switch. One complete batch can finish during stop preparation, even
when the controller stages its command just after preparation. On the
first write or the write immediately after that complete batch, the
adapter discards a partial batch and disarms if every missing command
belongs to a stopping interface. An empty write ends this allowance.
The switch must release the missing joints before the next write or
hardware deactivation. Switching other joints cannot satisfy that
requirement or rearm the group. If the stop remains incomplete,
the adapter latches the failure in the position group. A deactivation
request at that point returns `FAILURE` so the next read or write can
report the fault and Resource Manager can withdraw the interfaces.
Releasing and reclaiming interfaces or cycling hardware activation
cannot clear it. Clean up the session, reconfigure,
activate, then explicitly switch the controller and send a fresh command.
A timed-out request cannot excuse later partial batches.

The generated position controller spans all coordinated boards in the
process's single `JOSHUA_CONTROL_CONFIG`. Jazzy can withdraw a failed
board's interfaces before the controller releases its other claims,
skipping the remaining stop callbacks. Multi-board adapters therefore
share a fault flag and number their preparations in callback order.
Jazzy 4.50 visits participating systems in the same order for prepare
and perform. It can abandon preparation without a cancellation callback.
When a start runs, any earlier start still pending was skipped and expires.
Taking that unclaimed board offline leaves an independent controller
running. A withdrawal during preparation invalidates the pending switch.
Attempting a stale start, withdrawing a board still due to start after a
peer has started, or withdrawing a claimed board sets the fault flag. Stop the
controller before planned maintenance. An inactive board rejects starts
during preparation. A peer checks the flag on the next read, write or
mode switch, clears commands, attempts disable and returns an error to
Resource Manager.

Each position group validates only its own board's batch. The first board
can send a valid target before a second board rejects an invalid target
in the same cycle. The shared flag propagates the failure on subsequent
callbacks. It provides no atomic execution across boards and cannot recall
completed or in-flight writes. Reconfigure the affected boards before
restarting the controllers. A new session never clears an old session's
fault. The adapter uses this flag because Jazzy 4.50's hardware group
can repeatedly report the same error after all boards are unconfigured.

Run `./scripts/ros2_control_package_test.sh` for the parser, fake bus,
packaged Resource Manager and Controller Manager tests. These exercise
software decisions. No synchronous call guarantees a physical stop.

## Mock timing report

Run the packaged two-joint mock with a held position command and print
the `CTRL-05` JSON report from the launch test:

```bash
docker compose run --rm build-control-u24-x86 bazel test \
  --config=u24 --config=x86-base \
  --@rules_python//python/config_settings:python_version=3.12 \
  --jobs=2 --local_test_jobs=1 --nocache_test_results --test_output=all \
  //ros2/control:launch_test
```

[The test](control/launch_test.py) records 200 distinct cycles while both
mock joints report their target positions. Controller Manager supplies
the rate and phase summaries on `/diagnostics`. Those summaries have their own sampling
window. If samples arrive without a rate or terminal fault record, the
test reports the sample count and missing rate before failing.
On mock boards, four scalars on the existing
`/controller_manager/introspection_data/full` stream supply cycle count,
read start interval, read entry to write completion duration and the
running count of successful command batches. The time measurements use
`std::chrono::steady_clock` for local profiling across clock jumps and
pauses. Duration includes controller updates between the callbacks and
excludes the manager's surrounding work. Missing telemetry is reported
separately. A failing mock read or write logs its final cycle because
Resource Manager can remove the interfaces before the next introspection
publication. [The report](control/mock_timing.py) merges this record by
cycle number and prints the partial results before the test fails, even
if the launcher has not reported successful startup.
Only the first write following a read completes a sample. A failure on
the first read or write contributes duration and deadline counts even
when there is no earlier read to measure jitter against. The jitter
summary is null if no interval is available.
No samples are buffered or sorted by the plugin.

[The shared calculation](../utils/cycle_timing.py) reports microseconds,
nearest-rank p99, maximum and mean. Absolute start jitter is the absolute
difference between the measured read start interval and the nominal
period. A cycle taking at least one period misses its deadline. Skipped
periods count additional whole periods between starts. No performance
threshold or device timing guarantee follows from this mock run.

## Launch coordinated joint control

Build the [optional Jazzy package](../scripts/AGENTS.md#jazzy-control-package)
and run this two-joint mock inside the matching image. The installation
lasts for this container only. Use a separate ROS domain for each robot.

```bash
TARGET=//ros2/control:ros2_control_pkg docker compose run --rm build-control-u24-x86
docker compose run --rm build-control-u24-x86 bash -ec '
  dpkg -i dist/u24/x86/joshua-ros2-control.deb
  bazel run --config=u24 --config=x86-base \
    --@rules_python//python/config_settings:python_version=3.12 \
    //launcher:joshua_main -- \
    --config /workspace/ros2/control/testdata/arm.pbtxt \
    --control_model /workspace/ros2/control/testdata/arm.urdf'
```

[NodeManager](../launcher/node_manager/AGENTS.md#coordinated-joint-control)
supervises both processes. [The manager command](control/manager.py)
reserves one Joshua Controller Manager per ROS domain in the local Linux
network namespace. It binds an abstract Unix socket before mapping and
passes the descriptor through `exec`. The socket carries no traffic and
the kernel releases the name on exit, including after a crash. This blocks
concurrent local launches even before ROS discovery sees the first manager.

The manager uses NodeManager's private copies of the validated preset and model to
generate the description and controller parameters. It exports that same
preset as `JOSHUA_CONTROL_CONFIG` for BoardSystem. The first readiness
signal confirms mapping and releases the other jobs before the manager
executes Jazzy's `ros2_control_node`. Hardware activation is still pending.
The upstream Controller Manager owns
read/update/write scheduling at the requested rate. Its steady clock runs
independently of Joshua's RobotTime. ROS joint-state stamps stay in the ROS
clock domain. These clocks provide no cross-domain timing guarantee.

[Startup](control/activate.py) waits for the manager to subscribe on a
per-launch topic and checks that exactly one `/controller_manager` is
visible before publishing the generated description. External managers and
other network namespaces do not share the reservation. Discovery is
asynchronous, so use separate ROS domains for separate robots.
It activates the joint state broadcaster first and waits
for a complete, finite position sample on `/joint_states` with the expected
joint names and a single broadcaster. From that point, invalid feedback
or a reception gap longer than three configured update periods or 100 ms,
whichever is greater, fails startup and triggers graph rollback. The floor
allows for local service and callback scheduling at high rates. The helper
uses monotonic receipt time so a paused or jumping ROS clock cannot extend
this deadline. It waits for another valid sample after configuration, just
before the strict position controller switch, and again after success.
Only then does it send the second readiness signal to NodeManager and exit.
This measures callback reception during startup. It cannot verify when the
device acquired the data or monitor feedback after the helper exits.

### Sending authorized position commands

The standard forward controller can replay a target indefinitely after
publisher silence. The generated `joshua_control/PositionController` runs
the [shared admission rules](../robot/action/AGENTS.md#position-command-admission)
inside Controller Manager's existing update loop. Its plugin is registered
in the `controller_interface` index and shares the board plugin library.
Use one joint state broadcaster in the domain.

Migrate publishers from bare `Float64MultiArray` messages as follows.

1. Subscribe to `/position_controller/command_token` as
   `std_msgs/msg/UInt64`. Use the latest token when producing a new
   command. Treat it as opaque. The controller offers one per update
   through a nonblocking realtime publisher. Skipped tokens are fine.
2. Publish a `std_msgs/msg/UInt8MultiArray` on
   `/position_controller/commands`. Leave the layout empty. Set `data`
   to a serialized [PositionCommand](../robot/action/proto/action_packet.proto)
   with that token and the full `positions_rad` array in preset order
   (wrist then elbow on the mock). See [CommandSource](control/launch_test.py).
   Renew an intentional hold with fresh tokens. A relay must never
   automatically attach fresh tokens to cached policy output.
3. Keep the same publisher. The first accepted batch binds its middleware
   publisher GID until deactivation. A disconnected or silent owner expires
   the same way. Tokens and publisher identity prevent accidental replay
   and competing commands within a trusted ROS domain. They do not
   authenticate sources or establish the age of upstream observations.

After expiry, the controller logs the group name and reason once and
retains claims while issuing no more position writes or tokens. The
board adapter clears each consumed batch. Feedback continues and the
last measured position can stay unchanged. The mock's `command_batches`
counter distinguishes this from repeated writes. Other independent groups
continue operating. Expiry requests no change in torque and gives no
physical stop guarantee. Hardware faults retain their existing response.

For recovery use Controller Manager's strict switch service to deactivate,
then activate the affected controller with healthy hardware. The new
activation requires fresh feedback and a fresh command with a new token.
Deactivation and activation retain the board-specific disarm and measured
hold semantics above. Changing the controller plugin outside the generated
configuration requires equivalent admission checks.

The mock is the tested configuration. Starting the position controller
can enable torque on a physical board. Follow the
[hardware rules](../AGENTS.md#hardware-safety--read-this-first). The offline
vendor test double has no runtime binding here.

## Component source layout and shared utilities

- Keep each managed component node's complete class and implementation in one
  canonical `.cc`, with a direct include of `ros2/node_runner.h` and a
  `JOSHUA_MAIN` entrypoint calling `ros2_utils::RunNode<Component>(...)`.
  Build that source directly with `ros2_cpp_binary`.
- Do not create node headers, forwarding main files, node inheritance for reuse,
  or a generic node that hides a component's behavior. Existing split nodes
  migrate when their implementation is changed.
- Focused shared utilities may have headers and libraries when multiple callers
  need a stable contract and no existing utility owns it. State the concrete
  callers and responsibility in the PR. This exception does not allow moving a
  node class to a header or adding another executor, driver owner, or runtime.
  [ActuatorCommands](utils/actuator_commands.h) shares command handling between
  the standalone and mixed nodes on their caller-owned ROS node.

## Initialization, acquisition, and shutdown

A change that moves acquisition to a worker must meet the
[perception backend contract](../robot/perception/AGENTS.md#perception-backend-contract)
before starting that worker. The component owns acquisition scheduling and
sample state where the driver does not already provide a cache. Reuse the
coordinator cache for MCU scalars; preserve audio's chunk flow. Each physical
source has one acquisition owner shared by its configured output topics.

Name one owner for each driver's initialization, recovery, and teardown. Report
whether an initialization error aborts startup or leaves a registered unhealthy
source for bounded retry; camera recovery must reapply the configured settings.
A factory must not silently initialize a driver that the node initializes again.

Choose and test the scheduling contract explicitly. The baseline is the target
branch's behavior at the recorded commit. At `a1eef5dc`, each camera and position output
read in its own RobotTime callback. The node now shares one RobotTime-scheduled
acquisition at the maximum configured output rate.
For example, 10 Hz and 30 Hz outputs can produce 40 read attempts versus 30
shared acquisitions per second. State sample sharing, skipped periods,
RobotTime pause/jump behavior, and timestamp/freshness clock domains separately.
Publication must retain the [RobotTime contract](../docs/ROBOT_TIME.md).

Use `joshua::StartWorker` and ensure completed member records or rollback guards
own cleanup if a later device, timer, or worker fails to construct. The destructor
of an incompletely constructed node does not run. Reserve worker storage before
starting threads and install join guards before any later throwing operation.
Normal shutdown stops admission, requests supported read cancellation, joins
workers, then releases drivers and shared resources in owner order. Never detach
a worker that can still access node memory.

## Hardware-free real-node tests

Compile the actual `.cc` in a narrowly visible, `testonly` target with only the
entrypoint excluded. Tests include that implementation, inject a test source or
use factory-backed mock boards/PTYs, and execute real callbacks in a ROS executor.
Do not create a production node library or duplicate the implementation for tests.
See [camera_publisher_test.cc](camera_publisher_test.cc),
[actuator_subscriber_test.cc](actuator_subscriber_test.cc), and the test-source
targets in [BUILD](BUILD).

Keep [board_pubsub_stop_test.cc](board_pubsub_stop_test.cc)'s actual stop-service tests and the
[PTY mixed-binding test](../robot/board/joshua_wire/mixed_binding_test.cc).
New acquisition code needs a controlled blocked read while health/stop callbacks
remain responsive, cancellation and join within a declared deadline, stale/error
reporting, clock pause/jump and multi-rate cases, and rollback when a later source
or worker creation fails. Test the cancellation contract itself; moving I/O off
the executor is not evidence of bounded teardown. Unsupported cancellation needs
a separate supervised-process escalation test, with its limitation stated.
Use [perception_nodes_test.cc](perception_nodes_test.cc) for acquisition and
rollback, and [perception_shutdown_test.cc](perception_shutdown_test.cc) for
supervised shutdown during a stuck capture.

Run changed targets and the canonical test services from the root instructions.
No real camera, serial port, NIC, or physical actuator is needed for these tests.

ROS 2 Nodes and Utilities
-------------------------

Implementation rules, node source layout, acquisition/lifecycle contracts, and
the real-node testing pattern live in [AGENTS.md](AGENTS.md).

`utils/actuator_commands.h/.cc` shares command handling between the standalone
actuator and shared board nodes. Both nodes derive directly from `rclcpp::Node`.
One utility instance retains every actuator and subscription matching its node ID.

Process runtime and failure handling
------------------------------------

Managed C++ node entrypoints use `JOSHUA_MAIN(argc, argv)` from
`utils/joshua_runtime.h`. The macro generates a guarded `main()` and delegates
the written body to an ordinary function. It covers argument parsing, clock and
node initialization, and callbacks executed by the node's executor. Direct
`RunNode<T>()` calls use the same guard; nested runners reuse the outer boundary.

```cpp
JOSHUA_MAIN(argc, argv) {
  return ros2_utils::RunNode<PositionPublisher>(argc, argv, "position_publisher");
}
```

`RunNode<T>()` validates the config, calls `JoshuaInit(config)` to install the
process clock, constructs the node, registers its executor, and notifies the
launcher of readiness. A finite executor wait also observes worker failures.
Nodes that request multiple executor threads keep ROS callback-group scheduling
and guard each executor worker. This keeps MCU stop callbacks concurrent with
ordinary work while reporting worker exceptions through the process runtime.
`rclcpp` handles shutdown signals through its handler thread; the shutdown
callback requests cancellation of ordinary serial waits.

On exit the runner cancels ordinary work, releases executor/node resources,
tears down the board cache, releases communication resources and their workers,
and shuts down the ROS context. If ROS already received a shutdown signal its
context may have stopped first. Cleanup catches and reports failures while
continuing to other resources. It cannot make a throwing C++ destructor safe
from outside that destructor; device destructors use the shared `RunCleanup()`
boundary themselves.

Use `joshua::StartWorker(name, callback)` for owned worker threads, and join them
from their owner. A worker exception reports failure and requests process
shutdown; it never escapes the thread entrypoint. Unexpected callback/clock
exceptions propagate to the process guard. Expected device errors continue
through status returns. A cleanup failure preserves a nonzero process result.
Diagnostics do not depend on RobotTime.

Cleanup scopes allow best-effort stop commands after ordinary waits have been
cancelled. Serial commands use steady elapsed deadlines; a hung device can
require the launcher's bounded SIGTERM/SIGKILL escalation. Teardown
is an attempt, not an acknowledgement that a device physically stopped.

Standalone Xbox input publishing lives under
[tools/teleop/xbox_controller/](../tools/teleop/xbox_controller/AGENTS.md). See
[`NodeManager`](../launcher/node_manager/AGENTS.md) for process ownership and
readiness limitations.

Inference message types
-----------------------
`resolve_message_class_from_enum` in [the resolver](ros2_type_resolver.py)
maps a configured type to its ROS message class. Extend `ROS2_TYPE_MAPPING`
alongside the enum and check that the observation decoder supports the payload.

Position publishing
-------------------
`position_publisher.cc` is the standalone node for `POSITION_PUBLISHER` entries.
It reads sensors and publishes their values using the configured message type.
`actuator_subscriber` only receives action commands and executes them; it does not
host sensor publishers. Use `BOARD_PUBSUB` for commands and board-backed feedback
on one bus, including mixed JoshuaWire scalar/actuator setups.

## Shared board runtime

[`BoardPubSub`](board_pubsub.cc) runs actuator commands and board-backed position
or scalar feedback in one process. See the [configuration and migration
guide](../config/AGENTS.md#shared-board-runtime). The [mixed Teensy
preset](../config/config_preset/example/teensy_mixed_scalar.pbtxt) declares real hardware.

Position, camera, lidar and audio publisher callbacks use
`utils/robot_timer.h` with double-second RobotTime deadlines. The executor polls
those deadlines; a paused RobotTime pauses publication. Missed periods are
skipped. Camera and lidar publication callbacks read the latest sample. See
[publisher timers](../docs/ROBOT_TIME.md#publisher-timers) for clock-jump behavior.
The old `encoder_publisher` executable and `ENCODER_PUBLISHER` node type have
been removed; use `POSITION_PUBLISHER` for standalone position sensors. Topic
names and Float32 position values are unchanged.

Typed position and actuator messages
------------------------------------

The nodes select **compiled C++ message types** using `ros2_data_type`. Fixed
conversions and the typed publisher/subscriber factories live in
`utils/packet_parser.cc`. There are no field paths, runtime introspection,
message templates, or changes to the config schema. `position_publisher.cc`
contains the complete node, with no separate position-publisher header.

| Message type | Fixed contract |
|---|---|
| FLOAT32, FLOAT64, signed/unsigned 8/16/32/64-bit integers, BYTE, CHAR | `data` contains one native-unit value. |
| Corresponding numeric MULTI_ARRAY types | Exactly one contiguous value in `data`; no joint-index inference. |
| JOINT_STATE | Publisher emits one named joint's position in radians with host receipt Unix time. Subscriber selects `actuator_name` from `name` regardless of array order. |
| BOOL | Subscription only: torque-enable gate for STS3215 or stepper drivers. |
| Other types (Image, Pose, String, etc.) | Rejected: no defined position/command conversion. |

For a different scalar wire type, change only the enum:

```text
publishers {
  ros2_data_type: FLOAT64
  topic: "elbow/position"
  publish_rate_hz: 30
}
subscriptions {
  ros2_data_type: FLOAT64
  topic: "elbow/position"
}
```

Scalar/array command topics retain `/<actuator_name>/position`, `/speed`, or
`/torque`. Current drivers do not implement `/dc`; validation rejects it.
The actuator node interprets scalar/array positions as native units and JointState
as SI. Subscriptions contain only topic and message type, not actuator encoding.
Normalized scalar producers must convert before publishing.
Both endpoints must use the same wire type; Float32 and Float64 do not match.

JointState command topics use `config.topic()` directly and can have any valid ROS
topic name. The message's `name` array selects `actuator_name`; no synthetic
`/position` topic is constructed. Names must be nonempty and unique. Each numeric
array must be empty or match the names array, all supplied values must be finite,
and at least one of position, velocity, or effort must be present.

The decoder emits `ActionPacket.joint`, retaining optional double-valued
position, velocity, and effort in SI units (rad, rad/s, N*m for revolute joints;
m, m/s, N for prismatic joints). An omitted value is distinct from zero. It also
preserves the selected joint name, `header.frame_id`, and the source timestamp in
`ActionPacket.timestamp` as double RobotTime seconds. Nanoseconds must be below
1e9; zero and negative source times are retained within double precision.
Metadata alone does not schedule execution or trigger coordinate transforms.
Source-age enforcement is opt-in through the control policy described below;
its ROS clock relationship must be established separately.

`ActionPacket.joint` is the motion payload for every actuator. Optional position,
velocity, and effort distinguish omission from zero. `position_encoding` selects
`POSITION_NATIVE` (default), `POSITION_SI`, `POSITION_NORMALIZED_ZERO_ONE`, or
`POSITION_NORMALIZED_MINUS_ONE_ONE`. The separate `units` field applies only to
velocity and effort: NATIVE preserves existing driver settings; SI means physical
velocity and effort. JointState sets SI position encoding and SI velocity/effort
units explicitly, preserving joint name, frame, timestamp, and supplied fields.

STS3215 and stepper support native position/velocity combinations and SI
position-only commands (radians converted to ticks/degrees). They reject effort;
use presets to enable/disable torque. The legacy TI demo motor driver is retired;
AM243 examples use the stepper driver over JoshuaWire. Drivers validate the entire payload before writes. Channel failures are returned; a
multi-field command is not a transactional hardware operation.

Scalar topics retain native values: `/position` maps to position, `/speed` and
`/velocity` to velocity, `/effort` to effort. Legacy `/torque` on STS3215/stepper
maps to enable/disable presets. `/dc` remains unsupported by runtime motor drivers. The standalone Pybricks tool defines
native effort as duty percent and requires it to be sent alone.

Normalized positions map through configured operational limits once, then become
POSITION_NATIVE before driver execution. Nonfinite/out-of-range input and invalid
limits are rejected, never clamped. Native and SI positions are left for drivers.
Position encoding does not normalize velocity or effort.
Header metadata does not imply scheduling, clock synchronization, or transforms.

Position feedback still publishes one named position per sensor (using
`sensor_name`), converted to radians with the original RobotTime acquisition
timestamp. It does not fabricate velocity or effort. Use an aggregator for
synchronized multi-joint feedback.
Device zero references are retained; URDF offsets and mechanical calibration
are not inferred.

Camera and lidar publishers also preserve packet timestamps in double seconds.
ROS conversion checks range and rounds the fractional seconds to nanoseconds; see
[robot time](../docs/ROBOT_TIME.md#acquisition-timestamps-and-ros-conversion).

Hardware and downstream constraints
----------------------------------

The shared C++ runner (`RunNode<T>` in `node_runner.h`) loads and validates the
full config before constructing a node, including when launched directly without
`NodeManager`. Position and actuator constructors rely on that shared check.
Config validation rejects invalid subscription settings before hardware
initialization. JointState field and driver capability checks run on each command.
Conversions reject non-finite values, overflow, underflow to zero, fractional integer feedback, and integer commands that lose precision
when converted to the internal float API. Float64 input still rounds to float;
a wider ROS type does not add sensor or driver precision. Driver limits and
board-level range checks continue to apply. Teardown runs once per actuator,
even when it has several subscriptions.

| Boundary | Mitigation / next step |
|---|---|
| Legacy packets and drivers use float | Scalars retain checked conversion to float. JointCommand preserves double precision until checked driver conversion; hardware precision is unchanged. |
| Hardware units and register widths vary | Retain device validation and native quantization. Implement JointCommand conversion and capability checks in each driver; reject unsupported fields before writes. |
| STS3215/stepper torque is enable/disable | Never map JointState physical effort to these gates. Reject effort; Bool remains restricted to enable gates. |
| Inference still produces FLOAT32; trajectory supports FLOAT32 and JOINT_STATE | JointState waypoints require SI values and preserve optional fields. Driver capabilities still apply; changing the wire type does not add velocity/effort control. |
| Dataset message types/shapes can change | Update dataset/model expectations and keep topic types stable during recording. |
| Multiple command sources can target a device | Configured source IDs share the actuator control gate; independent publishers on one source topic still require external coordination. |

Tests cover typed pub/sub, conversion failures, named-joint selection and units,
and shared runner validation. No hardware is required.

## Camera publishing

`CAMERA_PUBLISHER` keeps configured image topics registered when a camera is
temporarily unavailable at startup. It retries initialization with a one-second
backoff measured by `joshua::RobotTime()` and reads frames only after
initialization succeeds. Clock corrections can shorten or extend the retry wait.
A capture failure closes the failed session and uses the same initialization
path to reopen it, reapplying the configured pixel format, dimensions, and FPS.
Invalid camera syntax fails preflight; invalid arguments from a backend remain
visible in observation health without repeated opens. The shared
config validator and OpenCV driver both check the required four-character pixel
format before opening a device.

Each camera worker owns capture and retry. Unexpected acquisition exceptions
propagate through `joshua::StartWorker()` and trigger process shutdown.

The OpenCV backend uses two capture buffers so the next frame can remain queued
while the previous one is read. The
[Sunplus 1080p preset](../config/config_preset/example/sunplus_spca2281_1080p.pbtxt)
requests 1920x1080 MJPG at 30 FPS. Use an optimized Bazel build (`-c opt`) when
qualifying frame rate and measure received frames; the configured rate alone
does not establish delivered performance.

`//ros2:camera_publisher_test` verifies startup recovery, retry backoff, frame
delivery and timestamps, shared acquisition across topics, exception reporting, and
reinitialization after read failures using fake camera sources and a virtual
retry clock. It opens no physical devices.

## C++ node logging

C++ nodes and utilities use `JOSHUA_LOG(INFO) << message` (also DEBUG, WARNING,
ERROR and FATAL). The wrapper preserves the call site's file, line and function,
and uses the actual ROS logger name, including node remapping. Configure via:

```protobuf
general { ros2_log_mode: ROS2_LOG_BOTH }
```

BOTH is the protobuf default: glog writes to stderr and ROS writes to `/rosout`
and its configured file logger. ROS console output is disabled process-wide in
this mode, including ROS library console diagnostics, to avoid duplicate output.
`ROS2_LOG_ROS` uses normal ROS destinations; `ROS2_LOG_GLOG` uses glog for Joshua
messages. ROS output flags such as disabling rosout remain honored.

ROS severity settings filter the ROS destination; glog minloglevel filters glog,
and DEBUG additionally requires glog verbosity >= 1 for that destination. FATAL
always terminates the process after logging, regardless of backend. Startup and
post-shutdown messages fall back to glog because ROS routing is unavailable.

The mode covers Joshua C++ node logs, not Python loggers or direct driver/library
LOG calls. The latter remain glog. A returned status carries no source location;
returned errors are logged at the node boundary with topic context. Drivers preserve
the failure details in their status rather than also logging the same error.
Destructor cleanup failures are logged locally when no caller can receive a status.
Standalone C++ utilities have no config input and use BOTH. The logging context
is process-wide, matching Joshua's one-node-per-process launcher; component
composition would require per-node contexts.

## Audio publishing

`AUDIO_PUBLISHER` owns ALSA microphones configured through `alsa_audio_config`.
See `config/config_preset/example/publish_audio.pbtxt`. This preset opens real
hardware; select the microphone explicitly (for example
`plughw:CARD=Webcam,DEV=0`) before launching it. Docker needs `/dev/snd` access.
The images install `libasound2-dev`; deployed packages need the ALSA runtime.

Each `std_msgs/msg/UInt8MultiArray.data` contains one serialized
`robot.perception.PerceptionPacket` with the `audio` oneof. Layout is empty.
Decode with the generated perception_packet proto. Audio is interleaved `s16le`,
and its length is `frames * channels * 2`. Sample rate, channels, frame count,
source name, sequence, and discontinuity are carried with every chunk.
`timestamp` estimates the first sample's configured RobotTime in seconds from unread
ALSA frames. It is not a hardware timestamp or a synchronization guarantee.

The source sample rate and `frames_per_chunk` determine publication cadence;
leave `publish_rate_hz` unset (zero). One source read fans out to all configured
topics. Reads are nonblocking and incomplete chunks accumulate. On capture
failure the partial chunk is discarded and the device is reopened. The first
chunk after startup/recovery sets `discontinuity`; sequence IDs increase across
recovery but reset on process restart. Consumers must reset windows on either
signal, sequence gaps, or stale input. A stalled source logs an error, never
fabricates silence. Keep subscription QoS compatible with the preset.

`capture_buffer_duration_ms` requests an ALSA buffer of 1..1000 ms; omitting it
preserves the 200 ms default. Polling uses the **negotiated** buffer and period,
since hardware may choose a different capacity. The timer aims for half a chunk
duration, batching tiny chunks at a preferred minimum of 1 ms, but never waits
longer than one negotiated period or half the buffer duration. The buffer limit
overrides that preferred minimum. This reserves headroom for delayed callbacks;
it is not a real-time scheduling guarantee.

Each callback can drain a buffer's worth of packets plus one partial packet,
then yields even if a plugin continuously supplies data. Short reads continue
until the current packet completes or ALSA has no more data. Large chunks thus
accumulate across polls, while small chunks have a budget proportional to their
required throughput. After reopening, the publisher refreshes the timer from the
newly negotiated buffer. Device failures use a one-second retry backoff; pending
chunks keep normal polling. Sustained outages are reported after two seconds,
with subsequent warnings at most once per second.

Use `//robot/perception/audio:alsa_audio_test` for a hardware-free ALSA null
plugin check. Config validation checks format bounds and duplicate device strings;
ALSA aliases for the same physical device cannot be detected statically.
`//robot/perception/audio:audio_capture_test` uses a finite fake PCM buffer and
virtual time to cover large and tiny chunks, short reads, delayed polls, changed
buffer sizes after recovery, and bounded work for always-ready sources.

## Shared control lifecycle

All ROS actuators start disabled. Enable deliberately through the torque topic
or `~/<actuator>/enable`. Each actuator also exposes `disable`, `stop`, `recover`, and
`select_<source_id>` as Trigger services under the same private path. One
`ControlGate` admits motion from the selected source. Use separate JointState
topics for multiple producers. Source selection requires disabled state.
Source IDs identify configured topics and provide no publisher authentication.

Only accepted motion renews the steady-clock lease. The watchdog checks expiry
every 10 ms, and the gate checks again at command admission. A paused or backward
RobotTime cannot extend command authority. When input-age checking is configured, reject zero, future,
expired, repeated and pre-selection or pre-recovery stamps in the receiver's
ROS clock domain. See [control policy settings](../config/AGENTS.md#control-policy).

Use `disable` to finish a normal movement. It uses the same transition as
a torque-disable command. A later enable may start another movement if
the gate is clear. Disabling preserves any pending or latched stop, fault
or expired lease. Use `stop` for a latched operator stop.

A stop, fault or lease expiry requires explicit recovery and enable. On shared
boards, `~/estop` has a separate callback group and executor thread. It
interlocks all gates without waiting for command I/O, then dispatches board stops concurrently. Each board
falls back to channel disables if its stop is unavailable or unacknowledged.
Recovery waits for all pending stops. Host recovery cannot clear firmware
latches. Recovery never replays commands. Physical stopping requires independent verification.

On orderly standalone shutdown, an enabled actuator with a live lease and no
pending stop may park at its configured idle position. A parking failure triggers
torque disable. Disabled, expired, stopped and faulted actuators take the
disable-only path, as do construction rollback, runtime failure and shared-board
shutdown. Release boards after actuator shutdown and sensor cleanup.

## Observation readiness

Each camera, lidar and position source takes one initial reading. One worker
per physical source serves all outputs at the highest configured rate. Acquisition
and native publication use independent RobotTime deadlines. A blocked read can
leave at most one read pending. Pauses and backward jumps wait for the current
deadline, forward jumps skip missed periods, and a clock failure propagates.
Shutdown wakes the worker even while RobotTime is paused.

Board scalar outputs read the coordinator cache directly. Their wall-time
publication continues during RobotTime pauses so consumers can see invalid or
stale readings. Health updates every 50 ms and receipt age uses steady time so
a stalled sensor remains observable. Native camera, lidar and position outputs
pause when unusable. Scalar packets retain the sample with `usable=false`.

Cancel all sources before joining their workers. For OpenCV, an already blocked
capture can require NodeManager's process escalation. Keep bounded backend I/O
within the supervisor's grace periods. See the [backend cancellation and recovery
contract](../robot/perception/AGENTS.md#perception-backend-contract).

## Sample identity, clocks and recording

Camera, lidar, position and board observation outputs publish `/metadata` and
`/status` as serialized `PerceptionPacket` messages in `UInt8MultiArray`, plus
a short `/health` String. Audio keeps its separate chunk stream. The metadata
companion preserves the source packet timestamp. For atomic pairing of payload
and metadata, select packet output. Scalar outputs already carry both.

Preserve the source instance, sequence, discontinuity and original receipt
times across cached reads. Scalar `sequence_id` is the device acquisition
sequence, while `sample_metadata.sequence` counts distinct samples within the
source instance. A new instance, acquisition error or device/session/subscription
change marks the next distinct sample as discontinuous.

Keep device acquisition ticks and their clock identity separate from host
receipt time. Preserve an absent Unix receipt stamp if only steady time was
recorded. A host clock ID identifies its domain without establishing cross-host
synchronization. Image, cloud and JointState headers carry the driver's RobotTime
estimate converted to the ROS epoch. Camera exposure, lidar acquisition and
servo measurement times remain unknown. Scalar packets leave the top-level
timestamp unset without a device-to-ROS mapping. See the
[packet schema](../robot/perception/proto/perception_packet.proto) for field definitions.
