#!/usr/bin/env bash
set -euo pipefail
[[ $# == 2 && $1 == --stage ]] || { echo 'usage: build_execution_v2_tests.sh --stage 1..11|all' >&2; exit 2; }
EXEC_REQUEST=$2
EXEC_STAGE=$2
[[ $EXEC_STAGE == all ]] && EXEC_STAGE=11
[[ $EXEC_STAGE =~ ^([1-9]|10|11)$ ]] || exit 2
EXEC_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
if (( EXEC_STAGE >= 11 )); then
  : "${DORA_SDK_ROOT:?SDK checkout required}" "${DORA_SDK_PYTHON:?SDK interpreter required}"
  : "${DORA_HUNTER_ROOT:?Hunter checkout required}" "${DORA_HUNTER_PYTHON:?Hunter interpreter required}"
  export DORA_NAV_ROOT="$EXEC_ROOT"
  export DORA_EXEC_V2_ARTIFACT="$EXEC_ROOT/build-execution-v2/artifacts/$(python3 -c 'import uuid; print(uuid.uuid4())')"
  export DORA_EXEC_V2_MANIFEST="$DORA_EXEC_V2_ARTIFACT/manifest.json"
  python3 "$EXEC_ROOT/tools/sdk/sync_execution_v2.py" --check --sdk-root "$DORA_SDK_ROOT" --hunter-root "$DORA_HUNTER_ROOT"
else
  python3 "$EXEC_ROOT/tools/sdk/sync_execution_v2.py" --check
fi
(cd "$EXEC_ROOT/contracts/test_vectors" && sha256sum --check execution_v2.json.sha256)
cmake -S "$EXEC_ROOT/tests/execution_v2" -B "$EXEC_ROOT/build-execution-v2" -DNAV_EXEC_STAGE="$EXEC_STAGE"
cmake --build "$EXEC_ROOT/build-execution-v2" -j "${EXECUTION_JOBS:-2}"
ctest --test-dir "$EXEC_ROOT/build-execution-v2" --output-on-failure --no-tests=error

if (( EXEC_STAGE >= 11 )); then
  python3 "$EXEC_ROOT/tests/execution_v2/finalize_manifest.py" --create
  python3 -m pytest -q "$EXEC_ROOT/tests/execution_v2/test_composed.py"
  PYTHONPATH="$DORA_SDK_ROOT/services/robot-gateway${PYTHONPATH:+:$PYTHONPATH}" "$DORA_SDK_PYTHON" -m pytest -q "$DORA_SDK_ROOT/services/robot-gateway/integration/execution_v2/test_pipeline.py"
  python3 "$EXEC_ROOT/tests/execution_v2/finalize_manifest.py" --check
fi
if [[ $EXEC_REQUEST == all ]]; then
  (cd "$DORA_HUNTER_ROOT" && "$DORA_HUNTER_PYTHON" -m pytest -q tests)
  export DORA_HUNTER_P1_ROOT="$DORA_HUNTER_ROOT" DORA_HUNTER_P1_PYTHON="$DORA_HUNTER_PYTHON"
  bash "$EXEC_ROOT/tools/sdk/build_source_tests.sh" --task all
fi
