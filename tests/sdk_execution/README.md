# SDK execution software contract fixture

This directory contains synthetic timing and feedback values. It connects no
chassis driver, radio, CAN bus or robot router. It does not establish physical
stopping distance/time, hardware emergency-stop behavior, or AIEP conformance.

The runtime test launches an isolated `dora run` graph with actual nav_command,
goal_resume and cmd_gate nodes. A constant tracker deliberately continues
sending oversized commands after cancellation. A separate lease issuer sends
one renewal and exits. The gate must cap the commands, expire the lease on its
own timer, output zero and reject resurrection. A synthetic world reports
simulated source-stamped feedback; its origin is preserved through read_state.
The lease-issuer test deliberately uses a faulty tracker. `prepare(...,
planner=True)` additionally builds a graph with the real A* global planner and
RPP controller over an empty synthetic map; `sim_world.py` supplies the same
source-stamped synthetic localization/chassis feedback in the standard pose
shape. The SDK repository's cross-process suite exercises arrival through that
graph, and gateway death through the persistent-tracker graph. Both retain the
simulation label and enforce the configured deadlines without retrying motion.

Prerequisites are a matching Dora CLI, C SDK and Python node binding. The tested
dependency build is Dora source `668e59f2bbae38378f7e3d06226881ff37caabf6`
(version 1.1.0), built in isolated directories. A pre-existing 1.0 CLI or 0.2
Python node binding must not be substituted. No global installation is needed.

```bash
DORA_ROOT=/path/to/matching/dora/c-sdk bash tools/sdk/build_contract_tests.sh
DORA_SDK_CLI=/path/to/matching/dora \
DORA_SDK_PYTHON=/path/to/isolated/python \
/path/to/isolated/python -m pytest tests/sdk_execution/test_runtime.py -q
```

`profile.yaml` requires every threshold explicitly and disables goal_resume with
`max_resumes: 0`. The fixture renderer applies the opt-in execution port overlay
and runs the regular safety wiring checks. Test files, socket ports and config
credentials are temporary. The process group is stopped at teardown; `--stop-after`
also bounds a failed test. Keep `dora.log`, `velocity.jsonl` and `result.json` when
diagnosing a failure. The time margin in the assertion is a software scheduling
allowance, not a promise about a physical robot.

SDK rearm currently authorizes the final gate. This simulation explicitly starts
its synthetic driver enabled. A real integration must supply and validate its
physical arming/local-reset procedure and watchdog; a delayed SDK reset reply
must not be translated blindly into an unscoped hardware arm command.

Arrival returns the goal, map-frame final pose, actual source timestamp, configured
tolerances and decision time captured by RPP; the SDK journal persists this result.
Later live poses are not used to reconstruct historical arrival.
