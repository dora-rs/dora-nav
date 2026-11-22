#!/usr/bin/env bash
# Plan 7 M5: start the Dora navigation dataflow on the Tracer at boot (systemd user unit dora-nav, or by hand). The base
# stays UNARMED (design §4.5). Waits for the clock (no RTC battery: 1970 until NTP), the lidar (as the ROS autostart)
# and the USB-CAN interface.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
LIDAR_IP=${LIDAR_IP:-192.168.2.158}
CAN_PORT=${CAN_PORT:-can_usb}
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
cd "$HERE"
exec dora start tracer_nav.yml --name tracer-nav --detach
