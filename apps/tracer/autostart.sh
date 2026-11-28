#!/usr/bin/env bash
# The Tracer's entry point: apps/common/autostart.sh with the Tracer's defaults (ROBOT tracer_mini, SITE
# garage_20261121, this directory). Kept because the Orin's installed dora-nav.service runs this path.
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export ROBOT=${ROBOT:-tracer_mini} SITE=${SITE:-garage_20261121} NAV_APPS_DIR=${NAV_APPS_DIR:-$HERE}
exec "$HERE/../common/autostart.sh" "$@"
