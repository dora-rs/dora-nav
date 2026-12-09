#!/usr/bin/env bash
set -euo pipefail
SOURCE_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
[[ $# == 2 && $1 == --task ]] || { echo 'usage: build_source_tests.sh --task 1..7|all' >&2; exit 2; }
SOURCE_TASK=$2
[[ $SOURCE_TASK == all ]] && SOURCE_TASK=7
[[ $SOURCE_TASK =~ ^[1-7]$ ]] || { echo "invalid source task: $SOURCE_TASK" >&2; exit 2; }
if (( SOURCE_TASK >= 7 )); then
  : "${DORA_SDK_ROOT:?explicit SDK worktree required}" "${DORA_SDK_PYTHON:?explicit SDK Python required}"
  [[ -d $DORA_SDK_ROOT && -x $DORA_SDK_PYTHON ]] || exit 2
  export DORA_NAV_SOURCE_RUN_ID=$(python3 -c 'import uuid; print(uuid.uuid4())')
  export DORA_NAV_SOURCE_STARTED_NS=$(python3 -c 'import time; print(time.time_ns())')
fi
SOURCE_BUILD="$SOURCE_ROOT/build-source-provenance"
(cd "$SOURCE_ROOT/contracts/test_vectors" && sha256sum --check source_basis_v1.json.sha256)
cmake -S "$SOURCE_ROOT/tests/source_provenance" -B "$SOURCE_BUILD" -DNAV_SOURCE_TASK="$SOURCE_TASK"
if [[ ${SOURCE_CLEAN_BUILD:-0} == 1 ]]; then
  cmake --build "$SOURCE_BUILD" --target clean
fi
cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_source_17 test_source_20
if (( SOURCE_TASK >= 2 )); then
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_sensor_sources test_wit_imu_dora wit_imu_dora_node test_rslidar_dora_node rslidar_dora_node
fi
if (( SOURCE_TASK >= 3 )); then
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_lio_source test_super_lio_dora super_lio_dora_node
fi
if (( SOURCE_TASK >= 4 )); then
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_hdl_source hdl_localization_dora_node test_hdl_localization_dora loc_refine_dora_node test_loc_refine_driver
fi
if (( SOURCE_TASK >= 5 )); then
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_fusion_source test_pose_fuser pose_fuser_node test_loc_trust_dora loc_trust_dora_node
fi
if (( SOURCE_TASK >= 6 )); then
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_execution_pose test_controller_ingress test_pure_pursuit_dora pure_pursuit_dora_node test_nav_costmap
fi
if (( SOURCE_TASK >= 7 )); then
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_source_pipeline
fi
ctest --test-dir "$SOURCE_BUILD" --output-on-failure --no-tests=error
if (( SOURCE_TASK >= 2 )); then
  # One Hunter checkout for the P1 IMU check and the pytest runs below (tests/runtime_v2/env_paths.py reads
  # DORA_HUNTER_ROOT): either name, else the Orin default.
  export DORA_HUNTER_ROOT="${DORA_HUNTER_ROOT:-${DORA_HUNTER_P1_ROOT:-/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1}}"
  export DORA_HUNTER_PYTHON="${DORA_HUNTER_PYTHON:-${DORA_HUNTER_P1_PYTHON:-/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python}}"
  export DORA_HUNTER_P1_ROOT="${DORA_HUNTER_P1_ROOT:-$DORA_HUNTER_ROOT}"
  export DORA_HUNTER_P1_PYTHON="${DORA_HUNTER_P1_PYTHON:-$DORA_HUNTER_PYTHON}"
  "$DORA_HUNTER_P1_PYTHON" \
    "$SOURCE_ROOT/tests/source_provenance/check_p1_imu.py" "$SOURCE_BUILD/imu_execution.json"
fi

if (( SOURCE_TASK >= 4 )); then
  PYTHONPATH="$SOURCE_ROOT/modules/interface/nav_command${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest -q "$SOURCE_ROOT/modules/interface/nav_command/test"
fi

if (( SOURCE_TASK >= 7 )); then
  python3 "$SOURCE_ROOT/tests/source_provenance/finalize_pipeline.py"
  export DORA_NAV_SOURCE_FIXTURE="$SOURCE_BUILD/artifacts/sensor_to_state.json"
  export DORA_NAV_SOURCE_MANIFEST="$SOURCE_BUILD/artifacts/manifest.json"
  export DORA_NAV_SOURCE_VECTORS="$SOURCE_ROOT/contracts/test_vectors/source_basis_v1.json"
  (cd "$DORA_SDK_ROOT/services/robot-gateway/tests/fixtures/nav_source" && sha256sum --check source_basis_v1.json.sha256)
  python3 -m pytest -q "$SOURCE_ROOT/tests/sdk_execution/test_source_vectors.py" "$SOURCE_ROOT/tools/profile/tests"
  "$DORA_SDK_PYTHON" -m pytest -q "$DORA_SDK_ROOT/services/robot-gateway/integration/source_pipeline/test_pipeline.py"
  # Deliberately exclude the opt-in test that starts a real Dora graph.
  "$DORA_SDK_PYTHON" -m pytest -q "$DORA_SDK_ROOT/services/robot-gateway/tests/execution" \
    --ignore="$DORA_SDK_ROOT/services/robot-gateway/tests/execution/test_nav_runtime.py"
fi
