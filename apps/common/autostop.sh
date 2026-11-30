#!/usr/bin/env bash
# Plan 7 M5 + robot profile: stop the Dora navigation dataflow (nodes get Stop: the chassis node sends zeros + standby
# if armed), then dora destroy. ExecStop of the systemd user unit dora-nav. Shared by every robot (apps/common/);
# apps/tracer/autostop.sh is a wrapper. NAV_APPS_DIR (a name under apps/ or an absolute path) is the app directory
# autostart.sh started from (with NAV_WORKSPACE, a name means <workspace>/apps/<name>, as in autostart.sh);
# NAV_ENV_SH as in autostart.sh.
# The name is the one autostart.sh recorded in <app dir>/.started_name (the profile's dataflow_name). When that file
# is missing or unreadable, or does not hold one plain name (letters, digits, _ and -, not starting with -), it stops
# DATAFLOW_NAME from <app dir>/gen/bringup.env if that is one, else tracer-nav, saying so on stderr.
# Nothing here may keep `dora destroy` from running: no set -e, every failure before it is ignored.
# DORA_DRYRUN=1 (tests only): run dora as DORA_DRYRUN_DORA (the tests' recording stub) and do not read env.sh; refused
# without it, so a dry run never reaches the real dora.
set -u
SCRIPTS=$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd) || SCRIPTS=.
case ${NAV_APPS_DIR:-} in
  "") HERE=""; echo "dora-nav: NAV_APPS_DIR is not set -- no recorded name to read" >&2 ;;
  /*) HERE=$NAV_APPS_DIR ;;
  *)  if [ -n "${NAV_WORKSPACE:-}" ]; then HERE=$NAV_WORKSPACE/apps/$NAV_APPS_DIR; else HERE=$SCRIPTS/../$NAV_APPS_DIR; fi ;;
esac
if [ "${DORA_DRYRUN:-}" = 1 ]; then
  if [ -z "${DORA_DRYRUN_DORA:-}" ]; then
    echo "dora-nav: DORA_DRYRUN=1 needs DORA_DRYRUN_DORA (a stub dora) -- refusing" >&2; exit 2
  fi
  DORA=("$DORA_DRYRUN_DORA")
else
  set +u   # env.sh is not guaranteed to be -u clean; with -u an unbound variable there would end this script
  # shellcheck source=/dev/null
  source "${NAV_ENV_SH:-$HOME/dora-lab/env.sh}" >/dev/null 2>&1
  set -u
  DORA=(dora)
fi

re_name='^[A-Za-z0-9_][A-Za-z0-9_-]*$'
name=""
if [ -n "$HERE" ] && [ -e "$HERE/.started_name" ]; then
  recorded=$(head -c 256 "$HERE/.started_name" 2>/dev/null) || recorded=""
  if [[ $recorded =~ $re_name ]]; then
    name=$recorded
  else
    shown=$(printf '%s' "${recorded:0:64}" | tr -c 'A-Za-z0-9_./ -' '?')
    echo "dora-nav: $HERE/.started_name does not hold a dataflow name ('$shown')" >&2
  fi
fi
if [ -z "$name" ] && [ -n "$HERE" ] && [ -r "$HERE/gen/bringup.env" ]; then
  # only the one line, never sourced: autostop must not run anything from the render
  rendered=$(sed -n 's/^DATAFLOW_NAME=//p' "$HERE/gen/bringup.env" 2>/dev/null | head -n 1)
  if [[ $rendered =~ $re_name ]]; then
    name=$rendered
    echo "dora-nav: no recorded name -- using $name from $HERE/gen/bringup.env" >&2
  fi
fi
if [ -z "$name" ]; then
  name=tracer-nav
  echo "dora-nav: no recorded or rendered dataflow name -- falling back to tracer-nav" >&2
fi
echo "dora-nav: stopping $name"
"${DORA[@]}" stop --name "$name" --grace-duration 10s 2>&1 || true
"${DORA[@]}" destroy 2>&1 || true
