#!/usr/bin/env bash
# The vendored core must equal upstream Super-LIO (SUPERLIO_SRC, default the 885e9b4 checkout on this Orin) byte for
# byte, except super_lio.h, whose diff may only swap ROSWrapper for DataWrapper (see PROVENANCE.md).
# Skips (exit 0 with a note) when the upstream checkout is not present (e.g. CI on another machine).
U=${SUPERLIO_SRC:-$HOME/nvme/superlio/src/super_lio/src}; M=$(cd "$(dirname "$0")/.." && pwd)/core
[ -d "$U" ] || { echo "SKIP: upstream $U not found"; exit 0; }
[ -d "$M" ] || { echo "FAIL: $M missing"; exit 1; }
fail=0; n=0
while IFS= read -r f; do
  rel=${f#$M/}; up=$U/$rel   # core/ mirrors upstream src/ (basic/..., super_lio/...)
  n=$((n + 1))
  if [ "$(basename $f)" = super_lio.h ]; then
    d=$(diff "$up" "$f" | grep -E '^[<>]' | grep -vE 'ROSWrapper|DataWrapper|ros/ROSWrapper.h|data_wrapper.h')
    [ -z "$d" ] || { echo "FAIL: unexpected change in $rel:"; echo "$d"; fail=1; }
  else
    cmp -s "$up" "$f" || { echo "FAIL: $rel differs from upstream"; fail=1; }
  fi
done < <(find "$M" -type f)
echo "checked $n files"; [ $n -gt 0 ] || fail=1; exit $fail
