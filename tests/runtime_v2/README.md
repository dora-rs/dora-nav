# runtime_v2 offline tests on another host

The offline suites (`pytest tests/runtime_v2`) and the builds they use take every host path from the environment.
Each variable falls back to the Orin path that P4A/P4B were accepted with, so an Orin run that sets nothing is
unchanged. An empty variable counts as unset, and a value must be an absolute path. When the Hunter checkout, the
nodes' interpreter or the site map is missing, the tests that need it skip and name the variable to set. Likewise, a
test that needs a native test build skips and names the target when it is not built: `libsensor_ray_cast.so` and
`source_values_probe` in `build-execution-v2`, `execution_chain_probe` in `build-sdk-contract`.
`tests/execution_v2/test_composed.py` runs only under `tools/sdk/build_execution_v2_tests.sh` (stage 11, which sets
`DORA_EXEC_V2_MANIFEST`), and `tests/sdk_execution/test_runtime.py` only with `DORA_SDK_CLI` and `DORA_SDK_PYTHON`
set. Run acceptance suites with `-rs` so that skips are listed.

| Variable | What | Orin default |
|---|---|---|
| `DORA_SDK_ROOT` | open-robot-stack SDK checkout | `/home/nvidia/.codex/worktrees/123c/open-robot-stack` |
| `DORA_SDK_PYTHON` | the SDK's Python 3.11 | `/home/nvidia/.codex/worktrees/123c/open-robot-stack/.venv/sdk311/bin/python` |
| `DORA_NODE_PYTHON` | Python 3.11 with `dora-rs==1.2.0` for the graphs' Python nodes | `/home/nvidia/.codex/worktrees/123c/open-robot-stack/.venv/nav311/bin/python` |
| `DORA_HUNTER_ROOT` | hunter-se-dora-node checkout | `/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1` |
| `DORA_HUNTER_PYTHON` | the Hunter package's test Python | `/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python` |
| `DORA_P4B_SITE_MAP` | a copy of the P4B site map (`map.pcd`, `map.pgm`, `map.yaml`) | `map.source_dir` in `fixtures/p4b-v1.json` |
| `DORA_TRACER_ROOT` | a Tracer Mini package checkout (tracer-mini-dora-node) | the in-tree stand-in `tests/execution_v2/packages/tracer_mini_standin` |

The first five are the names that the P4 runtime runner `tools/sdk/test_runtime_v2.py` requires explicitly; its
`tracer` profile also requires `DORA_TRACER_ROOT` (the stand-in has no chassis node, so it cannot run).
`tools/sdk/build_source_tests.sh` also follows `DORA_HUNTER_ROOT` and `DORA_HUNTER_PYTHON`, unless
`DORA_HUNTER_P1_ROOT` or `DORA_HUNTER_P1_PYTHON` is set. The interpreters do not follow `DORA_SDK_ROOT`, because a
checkout need not hold its own `.venv`. The tests' defaults live only in `env_paths.py`. `DORA_P4B_SITE_MAP` changes
where the map is read from, not the fixture: `prepare_site` still checks every file against the hashes frozen in
`p4b-v1.json`.

The CMake builds take `-D<NAME>`, else the environment's `<NAME>`, else the Orin default
(`tests/cmake/nav_host_path.cmake`). In `tests/execution_v2` those are `DORA_ROOT` (the Dora C prefix) and
`NAV_TEST_PYTHON` (the interpreter that runs the `runtime_v2_routes` CTest script; when it is unset,
`DORA_NODE_PYTHON` is used). In `tests/source_provenance` they are `NAV_DEPENDENCY_PREFIX` and `DORA_ROOT`. The
first configure of a build directory caches each value. A later configure keeps it, and warns when the environment
now names another value. To change a value, pass `-D<NAME>=...` or remove the directory's `CMakeCache.txt`.

Two tests measure the p99 of a LiDAR tick against the design's 30 ms. A slower host can run them with an explicit
budget, for example `NAV_TEST_P99_BUDGET_MS=35`, for a diagnostic run only. Unlike the paths, an empty value is an
error, not unset. The run warns when the budget is not 30 ms, and its summary names every budget used, `-q` included: `LiDAR tick p99 budget used: 35 ms (...)`. The P4
runtime harness itself needs pidfd, so it runs only on Orin.

`tools/conformance/tests/test_make_sim_map.py` runs `dora`. It skips when `dora list` reaches no coordinator, and
never starts one.

## Package robots

`graph.py` prepares one offline /2 graph per package robot, a `GraphRobot`. Nothing in it runs Dora.

| | `HUNTER_SE` (P4A; the default) | `TRACER_MINI` |
|---|---|---|
| call | `prepare_graph(dir, paths, scenario)` | `prepare_graph(dir, paths, scenario, robot=TRACER_MINI)` |
| package checkout | `paths['hunter_root']` (`DORA_HUNTER_ROOT`) | `paths['tracer_root']`, from `env_paths.tracer_root()`: `DORA_TRACER_ROOT`, else the in-tree stand-in `tests/execution_v2/packages/tracer_mini_standin` |
| robot profile | `robots/agilex_hunter_se/robot.yaml` | `robots/agilex_tracer_mini/robot.yaml` |
| fixture | `fixtures/p4a-v1.json` | `fixtures/tracer-mini-v1.json` |
| sensor doubles | `rslidar`, `imu` | `livox`: the lidar (source `livox`) and its IMU (source `livox_imu`, the yaw_motion role), both in `livox_frame` |
| planner | hybrid A* with its runtime test hooks | the production grid A* (`build-execution-v2/astar/astar_planner_dora_node`), which has no replan input |
| routes | straight, curve, reverse, cusp, final_heading | straight, curve, final_heading; `max_reverse` is 0, so reverse and cusp are refused |
| chassis config | `gen/hunter-wrapper.json`, `gen/hunter-faults.json` | `gen/chassis-wrapper.json`, `gen/chassis-faults.json` |

The Hunter graph is byte-identical to the P4A graph. The source doubles still import the nav-source/1 participant from
the Hunter package, so the Tracer graph also needs `paths['hunter_root']`. The stand-in package has the robot and driver
descriptions but no chassis node: its graph prepares and validates, and qualifies its routes (`qualify_routes`, the grid
A* in `route_probe`), but it cannot run.

### The chassis node: `tests/runtime_v2/node.py` of the package

The graph's `chassis` node runs `<DORA_NODE_PYTHON> -m tests.runtime_v2.node --config gen/<wrapper>-wrapper.json
--faults gen/<wrapper>-faults.json` with `PYTHONPATH=<package root>` and `restart_policy: never`. The Hunter's
`hunter-se-dora-node/tests/runtime_v2/node.py` with `plant.py` is the reference implementation. A package's node
meets the following contract.

**Entry.** `run_fixture(config_path, fault_path, *, node_factory=None, clock=None, record=None)` runs the package's
unchanged production driver runtime with the `execution` config. `node_factory` is `dora.Node` by default. Offline
tests pass their own `node_factory`, `clock` (`monotonic_ns()` and `boot_id`) and `record`. `__main__` parses
`--config` and `--faults` and exits with the return value of `run_fixture`. The node refuses to start unless
`execution.authority.simulated` and `plant.simulated` are both true.

**Ports.** The inputs are those of the production graph:
- `cmd_vel` from cmd_gate.
- `arm` and `estop` from navcmd.
- `source_control`.
- `feedback_imu`, the IMU node's `imu_execution` (`livox/imu_execution` on the Tracer).
- `tick`, `dora/timer/millis/10`, which is the plant's clock.

The outputs are the production `state`, `odom` and `source_reply`, plus `plant_truth`.

**Config** (`--config`):
- `execution`: the driver's nav-exec/2 config exactly as the /2 render gives it. Its keys are `authority`, `feedback`,
  `clock`, `imu`, `max_frames_per_tick`, `simulation_transport` and `source_binding`.
- `plant`: described below.
- `trace_path`: the JSONL event file. The node creates it exclusively.
- `fault_trigger`: the path of the driver fault trigger.
- `trace_limit_bytes`: 1 byte to 256 MiB. Past it, the node writes one `{"kind":"trace_incomplete","reason":"capacity"}`
  line and records nothing more.

**Plant** (`plant`):
- `run_id`, `simulated` (true), `pose` `{x, y, yaw}` (the start) and `battery_v`.
- `system_period_ns` and `linear_period_ns`: the periods of the system-state and motion-state feedback frames. On the
  Tracer they are 200 ms (5 Hz) and 20 ms.
- `truth_period_ns`: the `plant_truth` period.
- `tick_timeout_ns`: a gap between two plant advances longer than this makes the plant invalid (`plant_tick_gap`). It
  then moves no more, sends no feedback frames and refuses nonzero frames.
- `substep_ns`: the integration step, at most 10 ms.
- `realtime_offset_ns`: synthetic realtime is monotonic time plus this offset, fed through the production clock mapper.
- `kinematics`: `differential` on a differential base, which the plant moves as a unicycle by the linear and angular
  velocity of the last motion frame the driver wrote. A zero frame stops it. The Hunter's bicycle plant has
  `wheelbase` and `track_width` instead and no `kinematics` key.
- The control mode: the plant takes the driver's control-mode frame (AgileX 0x421) and reports that mode in its
  system-state frames from its next sample on. The driver arms only on a system sample, stamped after that frame,
  that shows CAN mode. A plant that ignores the frame can never arm. One that always reports CAN mode voids the check.
- `heading_disturbance` `{goal, within_m, yaw_delta}`: final_heading route only. Once the plant is within `within_m` of
  `goal`, it adds `yaw_delta` to its heading, once, and records `plant_disturbance`.

The plant is fed only by frames the driver actually writes. It has no command or authority input.

**`plant_truth`.** Every `truth_period_ns` the node sends a JSON object as a uint8 array:

```
{"schema":"test.plant_truth/v1","run_id","boot_id","seq":"<n>","source_timestamp":{"clock_domain":<boot_id>,
 "value_ns":"<monotonic>","uncertainty_ns":"0"},"simulated":true,"valid","reason","pose":{"x","y","yaw"},"v","yaw_rate"}
```

`seq` increases by 1 per sample. The doubles take every pose and rate from it. The `livox` IMU emits one sample per
truth sample, so `truth_period_ns` is the IMU rate: 10 ms in `tracer-mini-v1`. `test_stop_window` O8 covers the 200 Hz
Mid-360 IMU and the 5 Hz system rate with 500 ns timestamp uncertainty and 5 ms period drift. A 190 ms `window_ns`
gives stop evidence within 500 ms of the barrier (worst 401 ms). A window of one whole system period (P4A's 200 ms) needs
a third system sample, about 600 ms after the barrier. `tracer-mini-v1` and the example profile therefore use 190 ms
(user ruling 2026-12-09).

**Trace** (`trace_path`). `evidence.py`, `faults.py` and `cases.py` read `send`, `authority_transition`,
`plant_disturbance`, `intentional_drop` and `trace_incomplete`. The other events are diagnostics:
- `receive` `{at_ns, port, wire_hex}` for every input except `tick`.
- `output` `{at_ns, port, wire_hex}` for every output.
- `lifecycle` for every non-INPUT event.
- `send` `{at_ns, can_id, data_hex, permit, generation, ticket}` for every frame written to the plant. `can_id` is
  an integer. `permit` is the driver's permission, `{kind, message}`, where `kind` is `motion`, `zero` or `arm`. A
  `motion` permit's `message` carries `valid_until_ns`, `hard_deadline_ns`, `task_id`, `backend_goal_id`,
  `control_epoch` and `fence_seq`. The evidence decodes `can_id` 0x111 (8 bytes) as four big-endian int16 values:
  linear mm/s, angular 0.001 rad/s, lateral, and steering 0.001 rad. A nonzero frame without a `motion` permit, a
  frame of another length or a missing permit field fails the case (`trace_incomplete`).
- `authority_transition` `{at_ns, previous, current, reason, mechanism}`. `mechanism` is `health_deadline` when the
  authority expired at its health deadline.
- `late_command`.
- `sample` `{role, seq, at_ns, valid}`.
- `plant_disturbance` and `plant_invalid`.
- `intentional_drop`, `intentional_delay` and `deliver_delayed` for faults.

**Faults.** The graph writes `--faults` as `{}`. The allowed keys are `drop_fence_operation`, `delay_fence_operation`,
`delay_fence_ns` and `drop_ack_operation`. The runner's driver faults use `fault_trigger`. The node reads the file
when the first revoke or retire `cmd_vel` arrives after the file appears. The file must be exactly
`{"action":"drop_fence"}` or `{"action":"drop_ack"}`. The first retire from then on, which may be that same message,
arms the action for its `operation_id`. `drop_fence` drops that retire once. `drop_ack` drops, once, the `state` feedback whose
`authorization.last_fence` acknowledges that operation.

### The runtime runner's `tracer` profile

`tools/sdk/test_runtime_v2.py --profile tracer` runs the Tracer graph in real Dora, as `p4a` runs the Hunter's. It
needs `DORA_TRACER_ROOT`, a Tracer package with the node above, as well as the other `DORA_*` paths. The other
profiles don't read it.
- **Matrix** (`cases.py`, 75 attempts): the forward routes `straight`, `curve` and `final_heading`, 10 times each.
  Then the P4A faults 3 times each, except `reset_with_cached_planner`: its path hold is a hybrid A* test hook.
  `matrix.prepare_for('tracer')` is `prepare_graph(..., robot=TRACER_MINI)`; graph recovery after a node fault
  prepares the same robot. The Tracer manifest carries `profile: tracer` and `robot`; the P4A manifest names neither.
- **Freeze** (`matrix.source_hashes`): the P4A roots, which include the Hunter's (the source doubles run its
  participant), plus the package's `robots`, `tracer_mini_node` and `tests/runtime_v2`, its `tests/__init__.py` (the
  node runs as `tests.runtime_v2.node`) and `dora_nav_package.yaml` (the Layout reads its `requires`).
- **Truth** (`evidence.normalized_event`, `truth_node`): `plant_truth` as received by the robot's IMU double,
  `GraphRobot.truth_node`: `livox` on the Tracer, `imu` on the Hunter.
- **Routes** (`cases.differential_route_errors`): a differential base never steers or replans. On `curve`, the task
  must turn while it drives: one actuator send with v > 0 and a nonzero yaw rate. On `final_heading`, it must turn
  in place (v 0, a nonzero yaw rate) at or after the plant's disturbance. `motion_send` carries the yaw rate from the
  0x111 angular field.
- **O8** (`cases.O8_STOP_EVIDENCE_NS`, `evidence.fence_availability`): the driver feedback completing the stop evidence
  of every verified fence of an attempt must be published within 500 ms of its barrier, the later of the fence ack
  and its receipt. The publication time (the chassis node's `output`, recorded just before its send) is a lower bound
  on the gate's receipt: the gate's trace has no sequence to correlate, so the chassis-to-gate transit is not counted. The
  gateway reads a latched fence again and again (reconcile, every rearm and gateway restart), so a read's
  `confirmed_at` is when it was read, seconds later on a latched fence. Availability is instead the first chassis
  feedback publication of the fence's binding (graph, gate and driver instance) in which every role has a newer valid
  sample of the run the gate reported at its first read, and `low(end) - high(start) >= window_ns`, which is
  `StopWindow::evidence`'s condition and `test_stop_window`'s `first_evidence_ns`. It includes the plant's stopping
  time (none on the Tracer: its plant has no `accel_limits`). A fence without its availability, or available only
  after its first read, fails. The Tracer's report lists one latency per fence as `stop_evidence_ns`. The Hunter's
  evaluation and report are unchanged (`collect_evidence(stop_availability=False)`).
