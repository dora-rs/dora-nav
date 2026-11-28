#!/usr/bin/env bash
# Plan 7 M5 + robot profile: install the dora-nav systemd user unit for one robot.
#   bash apps/common/install_autostart.sh <apps_dir> [--enable]      (default: installed, not enabled)
# <apps_dir> is the profile's apps_dir (a directory under apps/); it must hold a render (gen/bringup.env:
# python3 tools/profile/render.py --robot <robot> --site <site>). The unit names that robot, sets NAV_APPS_DIR and
# conflicts with bringup.conflicting_user_units. Put ROBOT= and SITE= in ~/.config/dora-nav/env.
# Needs a user systemd (the Orin). In a container without systemd, run autostart.sh / autostop.sh from the host's own
# service instead (e.g. docker exec), with the same environment.
# NAV_UNIT_DIR (default ~/.config/systemd/user) and NAV_UNIT_DRYRUN=1 (no systemctl) are for tests.
set -eu
SCRIPTS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
apps_dir=${1:-}
if [ -z "$apps_dir" ] || [[ $apps_dir == -* ]] || ! [[ $apps_dir =~ ^[A-Za-z0-9_][A-Za-z0-9_.-]*$ ]]; then
  echo "usage: install_autostart.sh <apps_dir> [--enable]" >&2; exit 2
fi
app=$SCRIPTS/../$apps_dir
env_file=$app/gen/bringup.env
if [ ! -f "$env_file" ]; then
  echo "install_autostart.sh: no $env_file -- render the profile first (tools/profile/render.py)" >&2; exit 2
fi
val() { sed -n "s/^$1=//p" "$env_file" | head -n 1 | sed "s/^'\(.*\)'\$/\1/"; }
robot_id=$(val ROBOT_ID); units=$(val CONFLICTING_USER_UNITS)
if [ "$(val APPS_DIR)" != "$apps_dir" ]; then
  echo "install_autostart.sh: $env_file is a render for apps_dir '$(val APPS_DIR)', not '$apps_dir'" >&2; exit 2
fi
conflicts=""
for u in $units; do conflicts="$conflicts $u.service"; done
conflicts=${conflicts# }
unit_dir=${NAV_UNIT_DIR:-$HOME/.config/systemd/user}
mkdir -p "$unit_dir"
line=""; [ -n "$conflicts" ] && line="Conflicts=$conflicts"
sed -e "s#@SCRIPTS@#$SCRIPTS#g" -e "s#@APPS_DIR@#$apps_dir#g" -e "s#@ROBOT_ID@#$robot_id#g" \
    -e "s#^@CONFLICTS@\$#$line#" "$SCRIPTS/dora-nav.service.in" > "$unit_dir/dora-nav.service"
echo "dora-nav.service for $robot_id (apps/$apps_dir) written to $unit_dir"
if [ "${NAV_UNIT_DRYRUN:-}" = 1 ]; then exit 0; fi
systemctl --user daemon-reload
if [ "${2:-}" = --enable ]; then
  for u in $units; do
    systemctl --user is-enabled --quiet "$u" 2>/dev/null && { echo "disable $u first (same lidar and chassis)"; exit 1; }
  done
  systemctl --user enable dora-nav && echo "dora-nav enabled: starts at boot (linger must be on: loginctl enable-linger $USER)"
else
  echo "dora-nav installed (not enabled): systemctl --user start dora-nav"
fi
