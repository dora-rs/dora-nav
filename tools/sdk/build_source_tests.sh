#!/usr/bin/env bash
set -euo pipefail
SOURCE_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
[[ $# == 2 && $1 == --task ]] || { echo 'usage: build_source_tests.sh --task 1..7|all' >&2; exit 2; }
SOURCE_TASK=$2
[[ $SOURCE_TASK == 1 || $SOURCE_TASK == 2 || $SOURCE_TASK == 3 || $SOURCE_TASK == 4 || $SOURCE_TASK == 5 || $SOURCE_TASK == 6 ]] || { echo "Task $SOURCE_TASK has not been integrated; refusing a partial pass" >&2; exit 2; }
SOURCE_BUILD="$SOURCE_ROOT/build-source-provenance"
(cd "$SOURCE_ROOT/contracts/test_vectors" && sha256sum --check source_basis_v1.json.sha256)
cmake -S "$SOURCE_ROOT/tests/source_provenance" -B "$SOURCE_BUILD" -DNAV_SOURCE_TASK="$SOURCE_TASK"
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
  cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_execution_pose test_pure_pursuit_dora pure_pursuit_dora_node test_nav_costmap
fi
ctest --test-dir "$SOURCE_BUILD" --output-on-failure --no-tests=error
if (( SOURCE_TASK >= 2 )); then
  export DORA_HUNTER_P1_ROOT="${DORA_HUNTER_P1_ROOT:-/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1}"
  "${DORA_HUNTER_P1_PYTHON:-/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python}" \
    "$SOURCE_ROOT/tests/source_provenance/check_p1_imu.py" "$SOURCE_BUILD/imu_execution.json"
fi

if (( SOURCE_TASK >= 4 )); then
  PYTHONPATH="$SOURCE_ROOT/modules/interface/nav_command${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest -q "$SOURCE_ROOT/modules/interface/nav_command/test"
fi
