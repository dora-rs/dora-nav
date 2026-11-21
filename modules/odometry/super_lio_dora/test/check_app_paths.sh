#!/usr/bin/env bash
# review I2: the live super_lio app must resolve every path from DORA_NAV/apps (dora runs nodes in the dataflow dir;
# livox_dora_driver opens ../modules/drivers/livox_driver/config/MID360_config.json relative to it).
A=$(cd "$(dirname "$0")/../../../.." && pwd)/apps; Y=$A/super_lio.yml; fail=0
[ -f "$Y" ] || { echo "FAIL: $Y missing"; exit 1; }
for p in $(grep -E '^\s*path:' "$Y" | awk '{print $2}') ../modules/drivers/livox_driver/config/MID360_config.json; do
  [ -e "$A/$p" ] || { echo "FAIL: $p does not resolve from apps/"; fail=1; }
done
grep -q "POINT_CLOUD_FORMAT: MID360" "$Y" || { echo "FAIL: driver must emit MID360"; fail=1; }
[ $fail = 0 ] && echo "all paths resolve"; exit $fail
