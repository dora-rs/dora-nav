#!/usr/bin/env bash
set -euo pipefail
[[ $# == 2 && $1 == --stage ]] || { echo 'usage: build_execution_v2_tests.sh --stage 1..11|all' >&2; exit 2; }
EXEC_STAGE=$2
[[ $EXEC_STAGE == all ]] && EXEC_STAGE=11
[[ $EXEC_STAGE =~ ^([1-9]|10|11)$ ]] || exit 2
EXEC_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
python3 "$EXEC_ROOT/tools/sdk/sync_execution_v2.py" --check
(cd "$EXEC_ROOT/contracts/test_vectors" && sha256sum --check execution_v2.json.sha256)
cmake -S "$EXEC_ROOT/tests/execution_v2" -B "$EXEC_ROOT/build-execution-v2" -DNAV_EXEC_STAGE="$EXEC_STAGE"
cmake --build "$EXEC_ROOT/build-execution-v2" -j "${EXECUTION_JOBS:-2}"
ctest --test-dir "$EXEC_ROOT/build-execution-v2" --output-on-failure --no-tests=error
