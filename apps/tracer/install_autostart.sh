#!/usr/bin/env bash
# The Tracer's unit: apps/common/install_autostart.sh tracer [--enable].
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exec "$HERE/../common/install_autostart.sh" tracer "$@"
