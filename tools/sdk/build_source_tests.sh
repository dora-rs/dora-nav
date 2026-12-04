#!/usr/bin/env bash
set -euo pipefail
SOURCE_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
[[ $# == 2 && $1 == --task ]] || { echo 'usage: build_source_tests.sh --task 1..7|all' >&2; exit 2; }
SOURCE_TASK=$2
[[ $SOURCE_TASK == 1 ]] || { echo "Task $SOURCE_TASK has not been integrated; refusing a partial pass" >&2; exit 2; }
SOURCE_BUILD="$SOURCE_ROOT/build-source-provenance"
(cd "$SOURCE_ROOT/contracts/test_vectors" && sha256sum --check source_basis_v1.json.sha256)
cmake -S "$SOURCE_ROOT/tests/source_provenance" -B "$SOURCE_BUILD"
cmake --build "$SOURCE_BUILD" -j "${SOURCE_JOBS:-2}" --target test_source_17 test_source_20
ctest --test-dir "$SOURCE_BUILD" --output-on-failure --no-tests=error
