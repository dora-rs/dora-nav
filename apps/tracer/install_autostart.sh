#!/usr/bin/env bash
# Plan 7 M5: install the dora-nav systemd user unit. bash install_autostart.sh [--enable]   (default: installed, not enabled)
set -eu
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
mkdir -p "$HOME/.config/systemd/user"
sed "s#@APP_DIR@#$HERE#g" "$HERE/dora-nav.service.in" > "$HOME/.config/systemd/user/dora-nav.service"
systemctl --user daemon-reload
if [ "${1:-}" = --enable ]; then
  for u in superlio-loc tracer-loc; do systemctl --user is-enabled --quiet "$u" 2>/dev/null && { echo "disable $u first (same lidar and CAN)"; exit 1; }; done
  systemctl --user enable dora-nav && echo "dora-nav enabled: starts at boot (linger must be on: loginctl enable-linger $USER)"
else
  echo "dora-nav installed (not enabled): systemctl --user start dora-nav"
fi
