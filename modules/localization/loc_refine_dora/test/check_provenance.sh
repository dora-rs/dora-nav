#!/usr/bin/env bash
# Reverse the documented test-only patch in a temporary copy, then compare the
# complete upstream file set byte for byte. Production source patches are not
# allowed. Exit 77 when the upstream repository is unavailable.
set -euo pipefail
R=${SUPERLIO_STACK:-$HOME/nvme/superlio/superlio_stack}; C=36bee3d
MODULE=$(cd "$(dirname "$0")/.." && pwd)
M=$MODULE/core; P=$MODULE/LOCAL_PATCHES.patch
git -C "$R" cat-file -e "$C^{commit}" 2>/dev/null || { echo "SKIP: $R at $C not available"; exit 77; }
[ -f "$P" ] || { echo "FAIL: LOCAL_PATCHES.patch missing"; exit 1; }
T=$(mktemp -d "${TMPDIR:-/tmp}/loc-refine-provenance.XXXXXX")
trap 'rm -rf "$T"' EXIT
cp -R "$M" "$T/core"
# Ignore any Git worktree containing TMPDIR or the caller's directory.
if ! paths=$(cd "$T/core" && GIT_CEILING_DIRECTORIES="$T" git apply --numstat "$P" | cut -f3); then
  echo "FAIL: invalid LOCAL_PATCHES.patch"; exit 1
fi
[ "$paths" = test/test_reloc_solver.cpp ] || { echo "FAIL: only the documented solver test patch is allowed"; exit 1; }
if ! (cd "$T/core" && GIT_CEILING_DIRECTORIES="$T" git apply --reverse --whitespace=nowarn "$P"); then
  echo "FAIL: cannot reverse LOCAL_PATCHES.patch"; exit 1
fi
fail=0; n=0
for f in include/superlio_loc_refine/{reloc_solver,scan_accumulator,reloc_fsm,pose_util}.hpp \
         src/{reloc_solver,scan_accumulator,reloc_fsm,reloc_bench}.cpp \
         test/{scene.hpp,test_pose_util.cpp,test_reloc_fsm.cpp,test_reloc_solver.cpp,test_scan_accumulator.cpp}; do
  n=$((n + 1))
  [ -f "$M/$f" ] || { echo "FAIL: core/$f missing"; fail=1; continue; }
  git -C "$R" show "$C:superlio_loc_refine/$f" | cmp -s - "$T/core/$f" || { echo "FAIL: core/$f differs from $C after reversing the documented patch"; fail=1; }
done
extra=$(cd "$M" && find . -type f | sed 's|^\./||' | grep -vxE "include/superlio_loc_refine/(reloc_solver|scan_accumulator|reloc_fsm|pose_util)\.hpp|src/(reloc_solver|scan_accumulator|reloc_fsm|reloc_bench)\.cpp|test/(scene\.hpp|test_(pose_util|reloc_fsm|reloc_solver|scan_accumulator)\.cpp)" || true)
[ -z "$extra" ] || { echo "FAIL: unexpected files in core/: $extra"; fail=1; }
echo "checked $n files against $C after reversing the documented test patch"; exit $fail
