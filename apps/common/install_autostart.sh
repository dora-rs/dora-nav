#!/usr/bin/env bash
# Plan 7 M5 + robot profile: install the dora-nav systemd user unit for one robot.
#   bash apps/common/install_autostart.sh <apps_dir> [--workspace W [--package P]...] [--enable]
#                                                                    (default: installed, not enabled)
# <apps_dir> is the profile's apps_dir (a directory under apps/); it must hold a render (gen/bringup.env:
# python3 tools/profile/render.py --robot <robot> --site <site>). The unit names that robot, sets NAV_APPS_DIR and
# conflicts with bringup.conflicting_user_units. Put ROBOT= and SITE= in ~/.config/dora-nav/env.
# --workspace W (R2): boot from a workspace render instead: the render is W/apps/<apps_dir>/ (render.py --workspace W
# [--package P]...) and the unit also sets NAV_WORKSPACE=W (and NAV_PACKAGE=P, or P1:P2:... for several --package, in
# the order given), which autostart.sh / autostop.sh read.
# Without --workspace the unit is the in-tree one, byte for byte as before; reinstalling without it is the way back
# (rollback, apps/common/README.md). Absolute paths of letters, digits and _./+- only.
# Needs a user systemd (the Orin). In a container without systemd, run autostart.sh / autostop.sh from the host's own
# service instead (e.g. docker exec), with the same environment.
# NAV_UNIT_DIR (default ~/.config/systemd/user) and NAV_UNIT_DRYRUN=1 (no systemctl) are for tests.
set -eu
SCRIPTS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
usage="usage: install_autostart.sh <apps_dir> [--workspace W [--package P]...] [--enable]"
apps_dir=${1:-}
if [ -z "$apps_dir" ] || [[ $apps_dir == -* ]] || ! [[ $apps_dir =~ ^[A-Za-z0-9_][A-Za-z0-9_.-]*$ ]]; then
  echo "$usage" >&2; exit 2
fi
shift
enable="" workspace="" packages=()
while [ $# -gt 0 ]; do
  case $1 in
    --enable) enable=1 ;;
    --workspace|--package)
      [ $# -ge 2 ] || { echo "$usage" >&2; exit 2; }
      if ! [[ $2 =~ ^/[A-Za-z0-9_./+-]*$ ]]; then
        echo "install_autostart.sh: $1 $2: an absolute path of letters, digits and _./+- only" >&2; exit 2
      fi
      if [ "$1" = --workspace ]; then workspace=${2%/}; else packages+=("${2%/}"); fi
      shift ;;
    *) echo "$usage" >&2; exit 2 ;;
  esac
  shift
done
if [ ${#packages[@]} -gt 0 ] && [ -z "$workspace" ]; then
  echo "install_autostart.sh: --package needs --workspace (a package's render is in a workspace)" >&2; exit 2
fi
package="" package_args=""   # package: NAV_PACKAGE (P1:P2:...); package_args: the render hint's --package options
for p in ${packages[@]+"${packages[@]}"}; do
  if [ ! -f "$p/dora_nav_package.yaml" ]; then
    echo "install_autostart.sh: $p has no dora_nav_package.yaml (not a robot package)" >&2; exit 2
  fi
  if [[ ":$package:" == *":$p:"* ]]; then
    echo "install_autostart.sh: --package $p given twice" >&2; exit 2
  fi
  package=${package:+$package:}$p; package_args="$package_args --package $p"
done
if [ -n "$workspace" ]; then app=$workspace/apps/$apps_dir; else app=$SCRIPTS/../$apps_dir; fi
env_file=$app/gen/bringup.env
if [ ! -f "$env_file" ]; then
  echo "install_autostart.sh: no $env_file -- render the profile first (tools/profile/render.py${workspace:+ --workspace $workspace}$package_args)" >&2
  exit 2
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
ws_env=""   # @WORKSPACE_ENV@: the workspace lines, or the line goes (the in-tree unit stays as before)
[ -n "$workspace" ] && ws_env="Environment=NAV_WORKSPACE=$workspace"
[ -n "$package" ] && ws_env="$ws_env\nEnvironment=NAV_PACKAGE=$package"
if [ -n "$ws_env" ]; then ws_sed=(-e "s#^@WORKSPACE_ENV@\$#$ws_env#"); else ws_sed=(-e "/^@WORKSPACE_ENV@\$/d"); fi
sed -e "s#@SCRIPTS@#$SCRIPTS#g" -e "s#@APPS_DIR@#$apps_dir#g" -e "s#@ROBOT_ID@#$robot_id#g" \
    -e "s#^@CONFLICTS@\$#$line#" "${ws_sed[@]}" "$SCRIPTS/dora-nav.service.in" > "$unit_dir/dora-nav.service"
echo "dora-nav.service for $robot_id (${workspace:+workspace $workspace, }apps/$apps_dir) written to $unit_dir"
if [ "${NAV_UNIT_DRYRUN:-}" = 1 ]; then exit 0; fi
systemctl --user daemon-reload
if [ -n "$enable" ]; then
  for u in $units; do
    systemctl --user is-enabled --quiet "$u" 2>/dev/null && { echo "disable $u first (same lidar and chassis)"; exit 1; }
  done
  systemctl --user enable dora-nav && echo "dora-nav enabled: starts at boot (linger must be on: loginctl enable-linger $USER)"
else
  echo "dora-nav installed (not enabled): systemctl --user start dora-nav"
fi
