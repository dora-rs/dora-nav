#!/usr/bin/env bash
# Plan 7 M5 + robot profile: stop the Dora navigation dataflow (nodes get Stop: tracer_dora_node sends zeros + standby
# if armed), then dora destroy. ExecStop of the systemd user unit dora-nav.
# The name is the one autostart.sh recorded in .started_name next to this script (the profile's dataflow_name, from
# gen/bringup.env). When that file is missing or unreadable, or does not hold one plain name (letters, digits, _ and -,
# not starting with -), it stops tracer-nav, the Tracer's name, saying so on stderr.
# Nothing here may keep `dora destroy` from running: no set -e, every failure before it is ignored.
# DORA_DRYRUN=1 (tests only): run dora as DORA_DRYRUN_DORA (the tests' recording stub) and do not read env.sh; refused
# without it, so a dry run never reaches the real dora.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd) || HERE=.
if [ "${DORA_DRYRUN:-}" = 1 ]; then
  if [ -z "${DORA_DRYRUN_DORA:-}" ]; then
    echo "dora-nav: DORA_DRYRUN=1 needs DORA_DRYRUN_DORA (a stub dora) -- refusing" >&2; exit 2
  fi
  DORA=("$DORA_DRYRUN_DORA")
else
  set +u   # env.sh is not guaranteed to be -u clean; with -u an unbound variable there would end this script
  # shellcheck source=/dev/null
  source "$HOME/dora-lab/env.sh" >/dev/null 2>&1
  set -u
  DORA=(dora)
fi

name=tracer-nav
if [ -e "$HERE/.started_name" ]; then
  recorded=$(head -c 256 "$HERE/.started_name" 2>/dev/null) || recorded=""
  if [[ $recorded =~ ^[A-Za-z0-9_][A-Za-z0-9_-]*$ ]]; then
    name=$recorded
  else
    shown=$(printf '%s' "${recorded:0:64}" | tr -c 'A-Za-z0-9_./ -' '?')
    echo "dora-nav: $HERE/.started_name does not hold a dataflow name ('$shown') -- falling back to tracer-nav" >&2
  fi
fi
echo "dora-nav: stopping $name"
"${DORA[@]}" stop --name "$name" --grace-duration 10s 2>&1 || true
"${DORA[@]}" destroy 2>&1 || true
