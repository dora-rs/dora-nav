#!/usr/bin/env bash
# The Tracer's entry point: apps/common/autostop.sh for this directory (the Orin's installed dora-nav.service runs
# this path as ExecStop).
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd) || HERE=.
export NAV_APPS_DIR=${NAV_APPS_DIR:-$HERE}
exec "$HERE/../common/autostop.sh" "$@"
