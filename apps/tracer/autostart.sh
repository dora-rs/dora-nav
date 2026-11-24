#!/usr/bin/env bash
# Plan 7 M5: start the Dora navigation dataflow on the Tracer at boot (systemd user unit dora-nav, or by hand). The base
# stays UNARMED (design §4.5). Waits for the clock (no RTC battery: 1970 until NTP), the lidar (as the ROS autostart)
# and the USB-CAN interface.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
LIDAR_IP=${LIDAR_IP:-192.168.2.158}
CAN_PORT=${CAN_PORT:-can_usb}
# DORA_DRYRUN=1 (tests only): skip the ROS-unit check, the clock / lidar / CAN waits, env.sh and dora up, and run
# every dora command with DORA_DRYRUN_DORA (the tests' recording stub) instead of dora; refused without it, so a dry
# run never reaches the real dora.
if [ "${DORA_DRYRUN:-}" != 1 ]; then
  for u in superlio-loc tracer-loc; do
    if systemctl --user is-active --quiet "$u"; then
      echo "dora-nav: the ROS autostart $u is active (same lidar and CAN) -- refusing"; exit 1
    fi
  done
  echo "dora-nav: waiting for the clock"
  until [ "$(date +%Y)" -ge 2026 ] && [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ]; do sleep 2; done
  echo "dora-nav: waiting for the lidar $LIDAR_IP"
  until ping -c1 -W1 "$LIDAR_IP" >/dev/null 2>&1; do sleep 2; done
  echo "dora-nav: waiting for $CAN_PORT"
  until ip -br link show "$CAN_PORT" 2>/dev/null | grep -qw UP; do sleep 2; done
  source "$HOME/dora-lab/env.sh" >/dev/null 2>&1
  export TMPDIR=${TMPDIR:-$HOME/nvme/dora-lab/tmp}
  dora up >/dev/null 2>&1 || true           # coordinator + daemon (already up is fine)
  for i in $(seq 1 20); do dora list >/dev/null 2>&1 && break; sleep 0.5; done
  DORA=(dora)
else
  if [ -z "${DORA_DRYRUN_DORA:-}" ]; then
    echo "dora-nav: DORA_DRYRUN=1 needs DORA_DRYRUN_DORA (a stub dora) -- refusing" >&2; exit 2
  fi
  DORA=("$DORA_DRYRUN_DORA")
fi
cd "$HERE"

# Optional viz bridge (NAV_VIZ_BRIDGE = path of the dorobot-nav-bridge binary). The bridge must never keep the car
# from coming up, and Dora 1.1 fails the start of every node when one node stops before it subscribes (or when an
# input names a missing output), so each step falls back to the plain dataflow, saying why on stderr:
#   1. viz_overlay.py renders tracer_nav.viz.yml (next to tracer_nav.yml, git-ignored) with the bridge node appended;
#      it checks the bridge's input sources, its paths and that `<bridge> --help` runs, and prints the node count;
#   2. dora start tracer_nav.viz.yml, without exec;
#   3. wait up to NAV_VIZ_START_WAIT s (default 20) until `dora list` shows tracer-nav Running with that many nodes
#      AND the bridge's Dora log has its "nav-bridge: started by Dora" line: the bridge prints it right after Dora's
#      init, which returns only once every node of the dataflow has subscribed. Otherwise stop it and start the plain
#      one.
viz_fallback() { echo "dora-nav: $* -- starting tracer_nav.yml without the bridge" >&2; }
# "<uuid> <nodes>" of the Running tracer-nav in a `dora list` table (UUID Name Status Nodes CPU Memory); empty if none.
running_row() { awk '$2 == "tracer-nav" && $3 == "Running" && !found { print $1, $4; found = 1 }'; }
# Stop a tracer-nav that may be running (the viz dataflow that did not come up) and wait up to 15 s until none is.
stop_viz_dataflow() {
  "${DORA[@]}" stop --name tracer-nav --grace-duration 10s >/dev/null 2>&1 || true
  for _ in $(seq 1 15); do
    [ -z "$("${DORA[@]}" list 2>/dev/null | running_row)" ] && break
    sleep 1
  done
}
if [ -n "${NAV_VIZ_BRIDGE:-}" ]; then
  if ! nodes=$(python3 "$HERE/viz_overlay.py" tracer_nav.yml viz_bridge.yml.in tracer_nav.viz.yml); then
    rm -f tracer_nav.viz.yml
    viz_fallback "viz bridge overlay failed"
  elif ! "${DORA[@]}" start tracer_nav.viz.yml --name tracer-nav --detach; then
    viz_fallback "dora start tracer_nav.viz.yml failed"
    stop_viz_dataflow  # it may have left a half-started tracer-nav behind
  else
    wait_s=${NAV_VIZ_START_WAIT:-20}
    if ! [[ $wait_s =~ ^[0-9]+$ ]]; then
      echo "dora-nav: NAV_VIZ_START_WAIT='$wait_s' is not a whole number of seconds -- using 20" >&2
      wait_s=20
    fi
    wait_s=$((10#$wait_s))  # no octal surprise from a leading zero
    deadline=$((SECONDS + wait_s))
    why="tracer-nav not Running with $nodes nodes within ${wait_s} s"
    up=""
    while :; do
      if listing=$("${DORA[@]}" list 2>/dev/null); then
        row=$(running_row <<<"$listing")
        if [ -z "$row" ]; then
          why="tracer-nav with the viz bridge is not Running (failed, finished or gone)"
          break
        fi
        read -r uuid count <<<"$row"
        if [ "$count" != "$nodes" ]; then
          why="tracer-nav Running with $count nodes, not $nodes, after ${wait_s} s"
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
      echo "dora-nav: tracer-nav is Running with the viz bridge ($nodes nodes)"
      exit 0
    fi
    viz_fallback "$why"
    stop_viz_dataflow
  fi
fi
exec "${DORA[@]}" start tracer_nav.yml --name tracer-nav --detach
