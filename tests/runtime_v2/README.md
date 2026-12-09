# runtime_v2 offline tests on another host

The offline suites (`pytest tests/runtime_v2`) and the builds they use take every host path from the environment.
Each variable falls back to the Orin path that P4A/P4B were accepted with, so an Orin run that sets nothing is
unchanged. An empty variable counts as unset, and a value must be an absolute path. When the Hunter checkout, the
nodes' interpreter or the site map is missing, the tests that need it skip and name the variable to set. Run
acceptance suites with `-rs` so that skips are listed.

| Variable | What | Orin default |
|---|---|---|
| `DORA_SDK_ROOT` | open-robot-stack SDK checkout | `/home/nvidia/.codex/worktrees/123c/open-robot-stack` |
| `DORA_SDK_PYTHON` | the SDK's Python 3.11 | `/home/nvidia/.codex/worktrees/123c/open-robot-stack/.venv/sdk311/bin/python` |
| `DORA_NODE_PYTHON` | Python 3.11 with dora-rs, for the graphs' Python nodes | `/home/nvidia/.codex/worktrees/123c/open-robot-stack/.venv/nav311/bin/python` |
| `DORA_HUNTER_ROOT` | hunter-se-dora-node checkout | `/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1` |
| `DORA_HUNTER_PYTHON` | the Hunter package's test Python | `/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python` |
| `DORA_P4B_SITE_MAP` | a copy of the P4B site map (`map.pcd`, `map.pgm`, `map.yaml`) | `map.source_dir` in `fixtures/p4b-v1.json` |

The first five are the names that the P4 runtime runner `tools/sdk/test_runtime_v2.py` requires explicitly.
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
