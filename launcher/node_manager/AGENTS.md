# Node Manager

Follow the repository [instructions](../../AGENTS.md) and applicable ancestor
`AGENTS.md` files before changing or running this subsystem.

`NodeManager` is the launcher's single owner for configured ROS node processes. It lives under `launcher/node_manager/`, alongside the launcher
entrypoints that use it, in `node_manager.h` and `node_manager.cc`.
Its optional passive observation helper lives in
[`runtime_observation.h`](runtime_observation.h) and
[`runtime_observation.cc`](runtime_observation.cc).

## Lifecycle

The launcher requires an explicit nonempty `--config PATH` (or `--config=PATH`).
Omitting it or passing an empty value exits with usage status 2 before constructing
the manager or initializing RobotTime. `--help` and `--version` remain available
without a config. Compose run services require the corresponding `CONFIG` variable.

The launcher constructs one manager, calls `Initialize()` to load and validate
its preset, and initializes RobotTime from `manager.config()`. `LaunchAllNodes()`
resolves every executable before starting the configured graph. `MonitorNodes()`
observes child exits and requests shutdown on an unexpected required-node exit.

After validation, `Initialize()` applies [ROS discovery settings](../../config/AGENTS.md#ros-2-discovery-across-computers)
before observation or child startup. The manager owns the generated profile and
restores the previous environment after shutdown. C++ runners reuse the profile
and Python processes inherit the same environment.

Simulation and data recording jobs are rejected before child processes start.

```cpp
launcher::NodeManager manager(config_path);
joshua::ThrowIfError(manager.Initialize());
JoshuaInit(manager.config());
joshua::ThrowIfError(manager.LaunchAllNodes());
joshua::ThrowIfError(manager.MonitorNodes());
```

The manager owns signal installation/restoration, executable and runfiles
resolution, spawning, readiness, polling, signaling, reaping, and exit history.
Private helper methods implement these steps in the same file. Each private
`NodeRecord` contains plain launch/status data and its control descriptors;
records do not have independent ownership behavior or wrapper classes.
`GetNodeStatus()` returns a copy of current state and retained exit records,
including node IDs/types and topic metadata. The API is used on the launcher
thread; one manager may own a launcher process at a time.

Configured nodes use the launcher's runfiles tree, which Bazel
refreshes when building the launcher. A child's standalone `.runfiles` tree may
be stale and is only used when launcher runfiles are unavailable.

`StartProcess(LaunchSpec)` also registers explicitly supplied jobs, including
the hardware-free test child. `Initialize()` and graph configuration are only
available before any job is registered. Processes are never automatically
restarted, and a trajectory process may complete successfully without failing
the remaining graph.

For [shared board configurations](../../config/AGENTS.md#shared-board-runtime),
NodeManager launches one `ros2/board_pubsub` process per configured node ID.

## Coordinated joint control

Pass `--control_model PATH` together with a preset declaring
`robot.joint_control`. A missing model or backend fails before spawning any
jobs. Existing presets without this field need neither. The launcher resolves
`--control_backend_dir` (default `/usr/lib/joshua/control`) and checks two
executables before launch. Use only a trusted installation.

| Job | Backend invocation | Completion |
| --- | --- | --- |
| `joint_control` | `manager PRESET MODEL DIRECTORY` | Sends `R` on `JOSHUA_READY_FD` after mapping succeeds, before executing the long-lived Controller Manager |
| `joint_control_startup` | `activate DIRECTORY` | Sends `R` on `JOSHUA_READY_FD` after controller admission and fresh feedback, then exits successfully |

For coordinated control, NodeManager serializes the validated protobuf to
`preset.pbtxt` and copies the resolved model to `model.urdf` in a private
directory. The mapper, hardware plugin and other configured nodes receive
the same preset. Relative paths inside the preset keep their launch working
directory. Observation retains the original path. NodeManager removes the
directory and generated files after shutdown. Launches without coordinated
control continue to pass the original path to children.

The first signal releases the remaining jobs to start. Hardware activation
and feedback validation belong to the
[backend](../../ros2/AGENTS.md#launch-coordinated-joint-control) and can
still fail. Graph readiness requires the second signal and all other
required jobs to pass their startup checks. Both stages share the 30-second
deadline, rollback and process group rules. Passive observation counts both
control jobs and retains the successful activation exit.

## Process ownership

Each job is `launcher → guardian → application → descendants`. The existing
guardian behavior is retained: it reports the actual application PID and wait
status, stays alive after application exit to reserve the process group, and
kills its group if its launcher dies. The application PID and guardian/group
PID are distinct fields in `NodeStatus`.

The manager enables Linux subreaping and reaps only owned process groups;
unrelated child processes are not consumed through `waitpid(-1)`. Descendants
must remain in their assigned process group. Processes that detach with
`setsid()` or change groups are outside this ownership contract. Abrupt launcher
death forces termination and cannot run application teardown.

All node records remain available after reaping. They retain startup state,
readiness, application exit code/signal, expected exit, forced shutdown,
errors, and reaping status. Only the manager signals or reaps its jobs.

## Readiness and shutdown

Managed C++ nodes send one byte through `JOSHUA_READY_FD` after configuration,
RobotTime setup, node construction, and executor registration. The shared Python
node runner sends the same notification after construction; it does not implement
RobotTime. The startup channel is closed after notification. Readiness means the
node was constructed, not that a lazy sensor produced its first valid sample.

Inference does not use this protocol. Its record reports
executable startup separately and never claims application readiness. The graph
has a 30-second readiness budget for nodes using the protocol. Exec and
readiness failures roll back partial graph startup.

Signal handlers only set a flag. Normal control flow performs shutdown and
returns a status to the guarded launcher, without deep `exit()` calls. The
default policy gives SIGINT three seconds and SIGTERM two seconds, followed by
SIGKILL and a one-second reaping window. `ShutdownPolicy` allows callers to
supply explicit grace periods. `Shutdown()` is idempotent and closes the job's
control channels after reaping while retaining its status record.
Nonzero application exit codes remain failures during requested shutdown;
shutdown attempts to stop and reap every job before returning the retained failure.
Expected shutdown signals continue to follow the shutdown policy.

OS process grace periods use host elapsed time so shutdown remains available
when RobotTime fails or pauses. Serial transaction deadlines use steady elapsed
time, independently of RobotTime.
OS tasks that cannot be reaped within the kill window are reported as a shutdown
failure.

## Configuration and tests

`config::ValidateConfig` remains a separate pure validation library; it does
not construct drivers, open devices, or launch nodes. `Initialize()` and the
C++ ROS runner call it before creating node-owned hardware resources. Factories
retain their own defensive construction checks.

`node_manager_test.cc` exercises the manager. `node_manager_test_child.cc` is a
**test-only executable** that simulates readiness, failures, finite completion,
stalled processes, and descendants; it is not launched by normal robot presets.
The Bazel targets are `//launcher/node_manager:node_manager` and
`//launcher/node_manager:node_manager_test`. Run tests only when validation is requested.

`//launcher/node_manager:runtime_observation_test` covers observation preflight.
The test-only `//launcher/node_manager:observation_fixture` supplies synthetic ROS
messages and process facts to the MCP integration tests without creating drivers.

## Optional passive observation

The launcher accepts `--observation_dir` and optional `--observe_sensor` flags.
NodeManager validates the selection and acquires an exclusive lease on an
existing private directory before launching children. It starts a private ROS
context after all forks, without installing global ROS signal handlers.
Process monitoring runs before bounded observation work; initialization,
callbacks, graph queries and snapshot publication failures stay contained.

Snapshots describe the launcher's loaded config, process facts, retained exits,
bounded partial `/rosout` logs and one explicitly selected POSITION/JOINT_STATE
stream. Log names do not prove runtime association. Feedback requires the sole
expected publisher endpoint and actual message publisher GID, and cached data
is invalidated when the endpoint set changes. Receipt freshness does not prove
acquisition freshness or physical readiness. Simulation observation is
unsupported. The [MCP guide](../../tools/mcp/AGENTS.md#optional-runtime-observations)
documents directory permissions, clock domain, fields and limitations. MCP is
an optional reader; NodeManager remains the runtime owner.
