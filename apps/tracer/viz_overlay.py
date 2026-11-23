#!/usr/bin/env python3
"""viz_overlay.py <base.yml> <overlay.yml.in> <out.yml>

Append the viz-bridge node (overlay text) to the `nodes:` list of the base dataflow. Text append only: every line of
the base is kept as is. Replaces @BRIDGE@ (env NAV_VIZ_BRIDGE, the dorobot-nav-bridge binary), @BRIDGE_CONFIG@ (env
NAV_VIZ_BRIDGE_CONFIG, default <binary dir>/../../config/tracer.json) and @DATAFLOW@ (absolute path of <out.yml>).
Exit 1 with one line on stderr on any problem; <out.yml> is then not left behind.
"""
import os
import re
import sys
import tempfile


def fail(msg):
    print(f"viz_overlay: {msg}", file=sys.stderr)
    sys.exit(1)


def main(argv):
    if len(argv) != 4:
        fail("usage: viz_overlay.py <base.yml> <overlay.yml.in> <out.yml>")
    base_p, ov_p, out_p = argv[1:]
    bridge = os.environ.get("NAV_VIZ_BRIDGE", "")
    if not bridge:
        fail("NAV_VIZ_BRIDGE is not set")
    bridge = os.path.abspath(bridge)
    if not (os.path.isfile(bridge) and os.access(bridge, os.X_OK)):
        fail(f"bridge binary not found or not executable: {bridge}")
    config = os.environ.get("NAV_VIZ_BRIDGE_CONFIG") or os.path.join(
        os.path.dirname(bridge), "..", "..", "config", "tracer.json")
    config = os.path.abspath(config)
    if not os.path.isfile(config):
        fail(f"bridge config not found: {config}")
    out_abs = os.path.abspath(out_p)
    values = {"@BRIDGE@": bridge, "@BRIDGE_CONFIG@": config, "@DATAFLOW@": out_abs}
    for k, v in values.items():
        if re.search(r'["\\\n]', v):
            fail(f"unsupported character in {k} value: {v!r}")
    try:
        base = open(base_p, encoding="utf-8").read()
        overlay = open(ov_p, encoding="utf-8").read()
    except OSError as e:
        fail(str(e))
    lines = base.splitlines()
    idx = [i for i, l in enumerate(lines) if re.match(r"nodes:\s*(#.*)?$", l)]
    if len(idx) != 1:
        fail("base dataflow needs exactly one top-level 'nodes:'")
    if any(re.match(r"[A-Za-z_]", l) for l in lines[idx[0] + 1:]):
        fail("'nodes:' is not the last top-level key of the base dataflow")
    if re.search(r"^\s*-\s*id:\s*viz_bridge\s*$", base, re.M):
        fail("base dataflow already has a viz_bridge node")
    for k, v in values.items():
        overlay = overlay.replace(k, v)
    if re.search(r"@[A-Z_]+@", overlay):
        fail("unreplaced placeholder in the overlay")
    if not re.search(r"^\s*-\s*id:\s*viz_bridge\s*$", overlay, re.M):
        fail("overlay has no viz_bridge node")
    text = base if base.endswith("\n") else base + "\n"
    text += overlay if overlay.endswith("\n") else overlay + "\n"
    d = os.path.dirname(out_abs)
    try:
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".viz-", suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, out_abs)
    except OSError as e:
        fail(str(e))


if __name__ == "__main__":
    main(sys.argv)
