#!/usr/bin/env bash
# Plan 7 M5 + robot profile: start the Dora navigation dataflow at boot (systemd user unit dora-nav, or by hand). The
# base stays UNARMED (design §4.5). Shared by every robot (apps/common/); apps/tracer/autostart.sh is a wrapper that
# keeps the Tracer's defaults. Environment (the unit's EnvironmentFile ~/.config/dora-nav/env, or the caller):
#   ROBOT, SITE     the robot and site profiles (required)
#   NAV_APPS_DIR    the app directory the profile renders into: a name under apps/ (the profile's apps_dir, e.g.
#                   hunter) or an absolute path (required)
#   NAV_ENV_SH      sourced before dora up (default $HOME/dora-lab/env.sh, the Orin's; inside the Xavier's container
#                   /home/demo/dora_nav_x/scripts/env.sh)
#   NAV_WORKSPACE   optional (R2): an absolute workspace outside this tree: render.py --workspace renders into
#                   <workspace>/apps/<apps_dir>/ (absolute node paths) and NAV_APPS_DIR as a name means that directory.
#                   Unset: the tree's apps/<apps_dir>/ as before
#   NAV_PACKAGE     optional (R2), only with NAV_WORKSPACE: an absolute robot package (dora_nav_package.yaml) whose
#                   robots/, sites/ and drivers render.py --package reads first (its manifest checked first); or several,
#                   ':'-separated as in PATH and searched in that order (render.py --package each), e.g. a robot package,
#                   a lidar driver package and a localization module package
# Steps (docs/ROBOT_PROFILE.md):
#   1. render ROBOT + SITE with tools/profile/render.py into the app directory: <dataflow>.gen.yml and
#      gen/ (node configs, bridge.json, bringup.env). render.py runs under `timeout -k 5 60`: a render that has not
#      ended after 60 s (SIGTERM, SIGKILL 5 s later) has failed. If the render fails, the last good render here is
#      used, saying so on stderr with its render id, but only when it is complete (gen/bringup.env's RENDER_ID equals
#      the dataflow banner's render id) and a render of robots/$ROBOT + sites/$SITE; otherwise nothing starts (exit 1);
#   2. source gen/bringup.env: the dataflow's name and file, the chassis node, what to wait for, the units to refuse;
#   3. refuse while one of those user units is active (same lidar / chassis); wait for the clock (no RTC battery: 1970
#      until NTP; without systemd, e.g. in a container, `timedatectl` cannot answer and only the year is checked), for
#      each lidar to answer a ping and for each chassis link to be UP;
#   4. dora up; record the dataflow name in .started_name (git-ignored; autostop.sh, the unit's ExecStop, stops that
#      name); start the dataflow (with the optional viz bridge, below). A render of a profile with
#      dora.zenoh_real_time_queue (gen/bringup.env ZENOH_OVERLAY=gen/zenoh-overlay.json5) exports
#      DORA_ZENOH_CONFIG_OVERLAY=<app directory>/gen/zenoh-overlay.json5 for dora up, then daemon_overlay.py checks that
#      the running daemon carries it: Dora takes it only from the daemon's environment (never from a node's env), and
#      dora up leaves a daemon that is already running as it is. Without it nothing starts (exit 1): stop that
#      daemon's dataflows (dora stop) and the daemon (dora destroy), then start again.
set -u
SCRIPTS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$SCRIPTS/../.." && pwd)
for v in ROBOT SITE NAV_APPS_DIR; do
  if [ -z "${!v:-}" ]; then
    echo "dora-nav: $v is not set (ROBOT, SITE and NAV_APPS_DIR, e.g. in ~/.config/dora-nav/env) -- not starting" >&2
    exit 2
  fi
done
# A workspace render (R2): NAV_WORKSPACE and each NAV_PACKAGE entry are absolute paths of plain characters (they go
# into render.py's arguments and the systemd unit); a package needs a workspace, since its renders never go into the
# tree. NAV_PACKAGE may list several packages, ':'-separated (an empty entry is an error, not "this directory").
WS=${NAV_WORKSPACE:-}; PKG=${NAV_PACKAGE:-}
if [ -n "$WS" ] && ! [[ $WS =~ ^/[A-Za-z0-9_./+-]*$ ]]; then
  echo "dora-nav: NAV_WORKSPACE='$WS' is not an absolute path of letters, digits and _./+- -- not starting" >&2; exit 2
fi
PKGS=()
if [ -n "$PKG" ]; then
  rest=$PKG
  while :; do
    PKGS+=("${rest%%:*}")
    [[ $rest == *:* ]] || break
    rest=${rest#*:}
  done
  for p in "${PKGS[@]}"; do
    if ! [[ $p =~ ^/[A-Za-z0-9_./+-]*$ ]]; then
      echo "dora-nav: NAV_PACKAGE entry '$p' is not an absolute path of letters, digits and _./+- -- not starting" >&2
      exit 2
    fi
  done
fi
if [ -n "$PKG" ] && [ -z "$WS" ]; then
  echo "dora-nav: NAV_PACKAGE needs NAV_WORKSPACE (a package's render goes into a workspace, never into the tree)" \
       "-- not starting" >&2; exit 2
fi
seen=" "
for p in ${PKG:+"${PKGS[@]}"}; do
  if [ ! -f "$p/dora_nav_package.yaml" ]; then
    echo "dora-nav: NAV_PACKAGE entry $p has no dora_nav_package.yaml (not a robot package) -- not starting" >&2; exit 2
  fi
  if [[ $seen == *" ${p%/} "* ]]; then
    echo "dora-nav: NAV_PACKAGE names $p twice -- not starting" >&2; exit 2
  fi
  seen="$seen${p%/} "
done
case $NAV_APPS_DIR in
  /*) HERE=$NAV_APPS_DIR ;;
  *)  if [ -n "$WS" ]; then HERE=$WS/apps/$NAV_APPS_DIR; else HERE=$REPO/apps/$NAV_APPS_DIR; fi ;;
esac
RENDER_ARGS=(--robot "$ROBOT" --site "$SITE" --repo "$REPO")
[ -n "$WS" ] && RENDER_ARGS+=(--workspace "$WS")
for p in ${PKG:+"${PKGS[@]}"}; do RENDER_ARGS+=(--package "$p"); done
if ! mkdir -p "$HERE" 2>/dev/null || ! HERE=$(cd "$HERE" && pwd); then
  echo "dora-nav: cannot use the app directory $HERE -- not starting" >&2; exit 2
fi
RENDER=$REPO/tools/profile/render.py
RENDER_TIMEOUT=60   # s; then SIGTERM, and SIGKILL 5 s later
# DORA_DRYRUN=1 (tests only): render with NAV_PROFILE_RENDER (the tests' stub render.py) instead of render.py, under
# NAV_PROFILE_RENDER_TIMEOUT s (if set) instead of 60; skip the unit check, the clock / lidar / link waits, env.sh and
# dora up (printing what was skipped); run every dora command with DORA_DRYRUN_DORA (the tests' recording stub)
# instead of dora. Refused without both stubs, so a dry run never reaches the real dora and never rewrites this
# directory's render.
if [ "${DORA_DRYRUN:-}" = 1 ]; then
  if [ -z "${DORA_DRYRUN_DORA:-}" ]; then
    echo "dora-nav: DORA_DRYRUN=1 needs DORA_DRYRUN_DORA (a stub dora) -- refusing" >&2; exit 2
  fi
  if [ -z "${NAV_PROFILE_RENDER:-}" ]; then
    echo "dora-nav: DORA_DRYRUN=1 needs NAV_PROFILE_RENDER (a stub render.py) -- refusing" >&2; exit 2
  fi
  RENDER=$NAV_PROFILE_RENDER
  if [ -n "${NAV_PROFILE_RENDER_TIMEOUT:-}" ]; then
    if [[ $NAV_PROFILE_RENDER_TIMEOUT =~ ^[1-9][0-9]{0,3}$ ]]; then   # not 0: `timeout 0` means no timeout
      RENDER_TIMEOUT=$NAV_PROFILE_RENDER_TIMEOUT
    else
      echo "dora-nav: NAV_PROFILE_RENDER_TIMEOUT='$NAV_PROFILE_RENDER_TIMEOUT' is not a whole number of seconds" \
           "(1..9999) -- using 60" >&2
    fi
  fi
else
  for v in NAV_PROFILE_RENDER NAV_PROFILE_RENDER_TIMEOUT; do
    [ -n "${!v:-}" ] && echo "dora-nav: $v is for tests (with DORA_DRYRUN=1) -- ignored" >&2
  done
fi
cd "$HERE"

# load_render: source gen/bringup.env, then check that it and the dataflow it names are one complete render (the same
# render id: render.py renames the dataflow first and bringup.env last) of robots/$ROBOT + sites/$SITE. On failure
# it returns 1 with the reason in $why.
load_render() {
  why=""
  unset ROBOT_ID DATAFLOW_NAME DATAFLOW_FILE APPS_DIR CHASSIS_NODE WAIT_PING WAIT_LINK CONFLICTING_USER_UNITS RENDER_ID \
        ZENOH_OVERLAY
  if [ ! -f gen/bringup.env ]; then why="no gen/bringup.env in $HERE"; return 1; fi
  # shellcheck source=/dev/null
  source gen/bringup.env
  local re_id='^[0-9a-f]{16}$' re_name='^[A-Za-z0-9_][A-Za-z0-9_.-]*$' re_file='^[A-Za-z0-9_][A-Za-z0-9_.-]*\.gen\.yml$'
  if ! [[ ${RENDER_ID:-} =~ $re_id && ${DATAFLOW_FILE:-} =~ $re_file && ${DATAFLOW_NAME:-} =~ $re_name \
          && -n ${CHASSIS_NODE:-} ]]; then
    why="gen/bringup.env lacks a valid RENDER_ID, DATAFLOW_FILE, DATAFLOW_NAME or CHASSIS_NODE"; return 1
  fi
  if [ ! -f "$DATAFLOW_FILE" ]; then why="no $DATAFLOW_FILE in $HERE"; return 1; fi
  local id head
  id=$(sed -n '/^nodes:/q; s/^# render id: \([0-9a-f]\{16\}\)$/\1/p' "$DATAFLOW_FILE")
  if [ "$id" != "$RENDER_ID" ]; then
    why="$DATAFLOW_FILE (render id ${id:-none}) and gen/bringup.env (render id $RENDER_ID) are not one render"
    return 1
  fi
  head=$(head -n 1 "$DATAFLOW_FILE")
  if [ "$head" != "# Generated by tools/profile/render.py from robots/$ROBOT/robot.yaml and sites/$SITE/site.yaml; do not edit." ]; then
    why="$DATAFLOW_FILE is not a render of robots/$ROBOT + sites/$SITE (${head:0:160})"
    return 1
  fi
  if [ -n "${ZENOH_OVERLAY:-}" ]; then      # robot profile dora.zenoh_real_time_queue: always this file of the render
    if [ "$ZENOH_OVERLAY" != gen/zenoh-overlay.json5 ]; then
      why="gen/bringup.env's ZENOH_OVERLAY='$ZENOH_OVERLAY' is not gen/zenoh-overlay.json5"; return 1
    fi
    if [ ! -f gen/zenoh-overlay.json5 ]; then
      why="no gen/zenoh-overlay.json5 in $HERE (gen/bringup.env names it)"; return 1
    fi
  fi
}

# 1. + 2. Render, then load the render (or the last good one). timeout exits 124 when the render ran out of time
# (SIGTERM ended it) and 137 when SIGKILL had to end it.
render_rc=0
render_out=$(timeout -k 5 "$RENDER_TIMEOUT" python3 "$RENDER" "${RENDER_ARGS[@]}" 2>&1) || render_rc=$?
if [ "$render_rc" = 0 ]; then
  echo "$render_out"
  made=$(sed -n 's/.*, render id \([0-9a-f]\{16\}\)$/\1/p' <<<"$render_out" | tail -n 1)
  if ! load_render; then
    echo "dora-nav: robots/$ROBOT + sites/$SITE rendered, but $why -- not starting (this autostart.sh starts the" \
         "render in $HERE: the profile's apps_dir must be $(basename "$HERE"))" >&2
    exit 1
  fi
  if [ "$RENDER_ID" != "$made" ]; then
    echo "dora-nav: render.py made render ${made:-(no render id)}, but $HERE holds render $RENDER_ID -- not" \
         "starting (this autostart.sh starts the render in $HERE: the profile's apps_dir must be $(basename "$HERE"))" >&2
    exit 1
  fi
else
  if [ "$render_rc" = 124 ] || [ "$render_rc" = 137 ]; then
    reason="render.py timed out after $RENDER_TIMEOUT s"
  else
    reason=$(grep -v '^[[:space:]]*$' <<<"$render_out" | tail -n 1)
    reason=${reason:-render.py exited $render_rc}
  fi
  if ! load_render; then
    echo "dora-nav: profile render failed ($reason) -- no usable last good render ($why): not starting" >&2
    exit 1
  fi
  # the file time comes from the clock of that render, which may have been before NTP (no RTC battery): the render id
  # is what names it
  echo "dora-nav: profile render failed ($reason) -- using the last good render $RENDER_ID for $ROBOT/$SITE" \
       "(file time $(date -r gen/bringup.env '+%Y-%m-%d %H:%M:%S'), may predate NTP)" >&2
fi

# 3. + 4. Units, waits, dora up (with the render's zenoh overlay, if any, for the daemon).
OVERLAY=${ZENOH_OVERLAY:+$HERE/$ZENOH_OVERLAY}
if [ "${DORA_DRYRUN:-}" != 1 ]; then
  for u in ${CONFLICTING_USER_UNITS:-}; do
    if systemctl --user is-active --quiet "$u"; then
      echo "dora-nav: the user unit $u is active (same lidar / chassis) -- refusing"; exit 1
    fi
  done
  echo "dora-nav: waiting for the clock"
  # shellcheck source=/dev/null
  source "$SCRIPTS/wait_clock.sh"
  wait_clock
  # Without ping (a container image without iputils, e.g. the Xavier's dnx) the lidar wait is skipped, said on stderr:
  # the lidar driver waits for its packets itself. Without ip the link's IFF_UP flag is read from /sys/class/net.
  for host in ${WAIT_PING:-}; do
    if ! command -v ping >/dev/null 2>&1; then
      echo "dora-nav: no ping here -- not waiting for the lidar $host" >&2; continue
    fi
    echo "dora-nav: waiting for the lidar $host"
    until ping -c1 -W1 "$host" >/dev/null 2>&1; do sleep 2; done
  done
  link_up() {
    if command -v ip >/dev/null 2>&1; then ip -br link show "$1" 2>/dev/null | grep -qw UP; return; fi
    local flags
    flags=$(cat "/sys/class/net/$1/flags" 2>/dev/null) && [[ $flags =~ ^0x[0-9a-fA-F]+$ ]] && (( flags & 1 ))
  }
  for link in ${WAIT_LINK:-}; do
    echo "dora-nav: waiting for $link"
    until link_up "$link"; do sleep 2; done
  done
  source "${NAV_ENV_SH:-$HOME/dora-lab/env.sh}" >/dev/null 2>&1
  export TMPDIR=${TMPDIR:-$HOME/nvme/dora-lab/tmp}
  [ -n "$OVERLAY" ] && export DORA_ZENOH_CONFIG_OVERLAY=$OVERLAY   # a daemon dora up starts inherits it
  dora up >/dev/null 2>&1 || true           # coordinator + daemon (already up is fine)
  for i in $(seq 1 20); do dora list >/dev/null 2>&1 && break; sleep 0.5; done
  if [ -n "$OVERLAY" ] && ! why=$(python3 "$SCRIPTS/daemon_overlay.py" "$OVERLAY" 2>&1); then
    echo "dora-nav: $why -- not starting: the robot profile's dora.zenoh_real_time_queue reaches the nodes only" \
         "through the Dora daemon's environment (stop that daemon's dataflows with dora stop and the daemon with" \
         "dora destroy, then start again)" >&2
    exit 1
  fi
  DORA=(dora)
else
  up_note=""
  [ -n "$OVERLAY" ] && up_note=" with DORA_ZENOH_CONFIG_OVERLAY=$OVERLAY, then daemon_overlay.py's check of the"\
" running daemon"
  echo "dora-nav: dry run, skipped: refuse while active: ${CONFLICTING_USER_UNITS:-none}; wait for the clock;" \
       "ping: ${WAIT_PING:-none}; link up: ${WAIT_LINK:-none}; dora up$up_note"
  DORA=("$DORA_DRYRUN_DORA")
fi

# The name autostop.sh (ExecStop) stops: written before the first dora start, renamed into place. autostop.sh accepts
# only letters, digits, _ and - (not first; render.py's names never start with -); without a usable record it stops
# the name in gen/bringup.env, then tracer-nav. If the name cannot be recorded, any older record goes too.
if ! [[ $DATAFLOW_NAME =~ ^[A-Za-z0-9_][A-Za-z0-9_-]*$ ]]; then
  echo "dora-nav: the dataflow name $DATAFLOW_NAME has a character other than A-Z a-z 0-9 _ -: autostop.sh will" \
       "not stop it" >&2
fi
if ! { printf '%s\n' "$DATAFLOW_NAME" > .started_name.tmp && mv -fT .started_name.tmp .started_name; } 2>/dev/null; then
  rm -f .started_name.tmp .started_name
  echo "dora-nav: cannot record the dataflow name in $HERE/.started_name -- autostop.sh will stop the name in" \
       "gen/bringup.env" >&2
fi

# Optional viz bridge (NAV_VIZ_BRIDGE = path of the dorobot-nav-bridge binary). The bridge must never keep the car
# from coming up, and Dora 1.1 fails the start of every node when one node stops before it subscribes (or when an
# input names a missing output), so each step falls back to the plain dataflow, saying why on stderr:
#   1. viz_overlay.py renders $VIZ_FILE (<dataflow name>.viz.yml next to the generated dataflow, git-ignored) with the
#      bridge node appended (its sources from gen/ports.json, its config gen/bridge.json unless
#      NAV_VIZ_BRIDGE_CONFIG is set); it checks the bridge's input sources, its paths and that `<bridge> --help` runs,
#      and prints the node count;
#   2. dora start $VIZ_FILE, without exec;
#   3. wait up to NAV_VIZ_START_WAIT s (default 20) until `dora list` shows $DATAFLOW_NAME Running with that many nodes
#      AND the bridge's Dora log has its "nav-bridge: started by Dora" line: the bridge prints it right after Dora's
#      init, which returns only once every node of the dataflow has subscribed. Otherwise stop it and start the plain
#      one.
VIZ_FILE=$DATAFLOW_NAME.viz.yml
viz_fallback() { echo "dora-nav: $* -- starting $DATAFLOW_FILE without the bridge" >&2; }
# "<uuid> <nodes>" of the Running dataflow in a `dora list` table (UUID Name Status Nodes CPU Memory); empty if none.
running_row() { awk -v name="$DATAFLOW_NAME" '$2 == name && $3 == "Running" && !found { print $1, $4; found = 1 }'; }
# Stop a dataflow that may be running (the viz dataflow that did not come up) and wait up to 15 s until none is.
stop_viz_dataflow() {
  "${DORA[@]}" stop --name "$DATAFLOW_NAME" --grace-duration 10s >/dev/null 2>&1 || true
  for _ in $(seq 1 15); do
    [ -z "$("${DORA[@]}" list 2>/dev/null | running_row)" ] && break
    sleep 1
  done
}
if [ -n "${NAV_VIZ_BRIDGE:-}" ]; then
  if ! nodes=$(CHASSIS_NODE=$CHASSIS_NODE python3 "$SCRIPTS/viz_overlay.py" "$DATAFLOW_FILE" "$SCRIPTS/viz_bridge.yml.in" \
                "$VIZ_FILE"); then
    rm -f "$VIZ_FILE"
    viz_fallback "viz bridge overlay failed"
  elif ! "${DORA[@]}" start "$VIZ_FILE" --name "$DATAFLOW_NAME" --detach; then
    viz_fallback "dora start $VIZ_FILE failed"
    stop_viz_dataflow  # it may have left a half-started dataflow behind
  else
    wait_s=${NAV_VIZ_START_WAIT:-20}
    if ! [[ $wait_s =~ ^[0-9]+$ ]]; then
      echo "dora-nav: NAV_VIZ_START_WAIT='$wait_s' is not a whole number of seconds -- using 20" >&2
      wait_s=20
    fi
    wait_s=$((10#$wait_s))  # no octal surprise from a leading zero
    deadline=$((SECONDS + wait_s))
    why="$DATAFLOW_NAME not Running with $nodes nodes within ${wait_s} s"
    up=""
    while :; do
      if listing=$("${DORA[@]}" list 2>/dev/null); then
        row=$(running_row <<<"$listing")
        if [ -z "$row" ]; then
          why="$DATAFLOW_NAME with the viz bridge is not Running (failed, finished or gone)"
          break
        fi
        read -r uuid count <<<"$row"
        if [ "$count" != "$nodes" ]; then
          why="$DATAFLOW_NAME Running with $count nodes, not $nodes, after ${wait_s} s"
        # "nav-bridge: robot ..." is the first line of a bridge built before the started-by-Dora line (also after init).
        elif grep -qsE 'nav-bridge: (started by Dora|robot )' "out/$uuid/log_viz_bridge.jsonl"; then
          up=1
          break
        else
          why="no start line from the bridge in out/$uuid/log_viz_bridge.jsonl after ${wait_s} s"
        fi
      fi
      [ "$SECONDS" -ge "$deadline" ] && break
      sleep 1
    done
    if [ -n "$up" ]; then
      echo "dora-nav: $DATAFLOW_NAME is Running with the viz bridge ($nodes nodes)"
      exit 0
    fi
    viz_fallback "$why"
    stop_viz_dataflow
  fi
fi
exec "${DORA[@]}" start "$DATAFLOW_FILE" --name "$DATAFLOW_NAME" --detach
