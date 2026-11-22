#!/usr/bin/env bash
# Plan 7 M5: stop the Dora navigation dataflow (nodes get Stop: tracer_dora_node sends zeros + standby if armed).
set -u
source "$HOME/dora-lab/env.sh" >/dev/null 2>&1
dora stop --name tracer-nav --grace-duration 10s 2>&1 || true
dora destroy 2>&1 || true
