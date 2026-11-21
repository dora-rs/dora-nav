#!/usr/bin/env bash
# loc_refine_core must equal superlio_stack's superlio_loc_refine at commit 36bee3d byte for byte (core/<path> =
# superlio_loc_refine/<path>), and every expected file must be present. Exit 77 (ctest SKIP) when the superlio_stack
# repository is not on this machine -- a skipped check is reported as skipped, not as passed.
R=${SUPERLIO_STACK:-$HOME/nvme/superlio/superlio_stack}; C=36bee3d; M=$(cd "$(dirname "$0")/.." && pwd)/core
git -C "$R" cat-file -e "$C^{commit}" 2>/dev/null || { echo "SKIP: $R at $C not available"; exit 77; }
fail=0; n=0
for f in include/superlio_loc_refine/{reloc_solver,scan_accumulator,reloc_fsm,pose_util}.hpp \
         src/{reloc_solver,scan_accumulator,reloc_fsm,reloc_bench}.cpp \
         test/{scene.hpp,test_pose_util.cpp,test_reloc_fsm.cpp,test_reloc_solver.cpp,test_scan_accumulator.cpp}; do
  n=$((n + 1))
  [ -f "$M/$f" ] || { echo "FAIL: core/$f missing"; fail=1; continue; }
  git -C "$R" show "$C:superlio_loc_refine/$f" | cmp -s - "$M/$f" || { echo "FAIL: core/$f differs from $C"; fail=1; }
done
extra=$(cd "$M" && find . -type f | sed 's|^\./||' | grep -vxE "include/superlio_loc_refine/(reloc_solver|scan_accumulator|reloc_fsm|pose_util)\.hpp|src/(reloc_solver|scan_accumulator|reloc_fsm|reloc_bench)\.cpp|test/(scene\.hpp|test_(pose_util|reloc_fsm|reloc_solver|scan_accumulator)\.cpp)")
[ -z "$extra" ] || { echo "FAIL: unexpected files in core/: $extra"; fail=1; }
echo "checked $n files against $C"; exit $fail
