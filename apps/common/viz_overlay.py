#!/usr/bin/env python3
"""viz_overlay.py <base.yml> <overlay.yml.in> <out.yml>

Append the viz-bridge node (overlay text) to the `nodes:` list of the base dataflow (autostart.sh: the generated
<dataflow_name>.gen.yml, written to <dataflow_name>.viz.yml). Text append only: every line of the base is kept as is.
Replaces @BRIDGE@ (env NAV_VIZ_BRIDGE, the dorobot-nav-bridge binary), @BRIDGE_CONFIG@ (env NAV_VIZ_BRIDGE_CONFIG,
default gen/bridge.json next to the base: the bridge config tools/profile/render.py writes) and @DATAFLOW@ (absolute
path of <out.yml>). The sources of the bridge's inputs are role ports: @PORT:<port>@ is the "<node>/<output>" that
gen/ports.json (next to the base, written by render.py: {"ports": {port: "<node>/<output>"}, "chassis": <node id>})
gives that port; a line with @PORT?:<port>@ (optional) is dropped when no module produces the port, one with
@PORT:<port>@ is refused then. @CHASSIS@ is the chassis node's id (ports.json "chassis").

Before it writes anything it refuses (exit 1, one line on stderr, <out.yml> not left behind):
- no gen/ports.json (a render that predates it: render again), or one that is not a port table;
- an @PORT:<port>@ without a producer in gen/ports.json;
- a substituted path with a character Dora would split or YAML would mangle (whitespace, quotes, backslashes, ...):
  Dora splits a node's `args` shell-style, so a config path with a space becomes two arguments;
- an input of the bridge whose source is not an output of a node of the base dataflow: Dora rejects the whole
  dataflow then (`dora/...` sources excepted);
- a bridge binary whose `--help` does not exit 0 with its usage within 5 s (missing, not executable, not the bridge).
On success it prints the number of nodes of <out.yml> on stdout (autostart.sh waits for that many).
"""
import os
import re
import subprocess
import sys
import tempfile

# Characters a substituted path may use: Dora's shell-style split of `args`, YAML double quotes and the template's
# @NAME@ placeholders leave these alone.
PORT_REF = re.compile(r"@PORT(\??):([A-Za-z0-9_.]+)@")
PORT_SRC = re.compile(r"[A-Za-z_][A-Za-z0-9_-]*/[A-Za-z_][A-Za-z0-9_-]*")  # "<node>/<output>" (ID_RE both)
PATH_OK = re.compile(r"[A-Za-z0-9_./+,:=%~-]+")
NODE_ID = re.compile(r"[A-Za-z_][A-Za-z0-9_-]*")    # a Dora node id (tools/profile render_dataflow.ID_RE)
HELP_TIMEOUT_S = 5


class Refused(Exception):
    pass


def fail(msg):
    print(f"viz_overlay: {msg}", file=sys.stderr)
    sys.exit(1)


def load_yaml(text, what):
    try:
        import yaml
    except ImportError:
        raise Refused("PyYAML is not available to this python3")
    try:
        return yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise Refused(f"{what} is not valid YAML: {e}".replace("\n", " "))


def node_list(doc, what):
    nodes = doc.get("nodes") if isinstance(doc, dict) else None
    if not isinstance(nodes, list) or not all(isinstance(n, dict) and "id" in n for n in nodes):
        raise Refused(f"{what} has no list of nodes with ids")
    return nodes


def outputs(base_text):
    """Every `node/output` of the base dataflow."""
    found = set()
    for node in node_list(load_yaml(base_text, "the base dataflow"), "the base dataflow"):
        for out in node.get("outputs") or []:
            found.add(f"{node['id']}/{out}")
    return found


def bridge_sources(overlay_text):
    """{input: source} of the viz_bridge node in the (rendered) overlay, a YAML list fragment."""
    nodes = load_yaml(overlay_text, "the overlay")
    nodes = node_list({"nodes": nodes}, "the overlay")
    bridges = [n for n in nodes if n.get("id") == "viz_bridge"]
    if len(bridges) != 1:
        raise Refused("the overlay needs exactly one viz_bridge node")
    sources = {}
    for name, value in (bridges[0].get("inputs") or {}).items():
        source = value.get("source") if isinstance(value, dict) else value
        if not isinstance(source, str):
            raise Refused(f"viz_bridge input {name} has no source")
        sources[name] = source
    if not sources:
        raise Refused("viz_bridge has no inputs")
    return sources


def missing_sources(base_text, overlay_text):
    """The bridge's `input: source` pairs whose source is not an output of the base (Dora timers excepted)."""
    have = outputs(base_text)
    return sorted(f"{name}: {src}" for name, src in bridge_sources(overlay_text).items()
                  if not src.startswith("dora/") and src not in have)


def check_path(name, value):
    if not PATH_OK.fullmatch(value):
        raise Refused(f"unsupported character in {name} value (allowed: letters, digits and _./+,:=%~-; Dora splits "
                      f"node args at spaces and quotes): {value!r}")


def check_bridge_runs(bridge):
    """`<bridge> --help` exits 0 and prints the bridge's usage, without Dora."""
    try:
        r = subprocess.run([bridge, "--help"], stdin=subprocess.DEVNULL, capture_output=True, text=True,
                           timeout=HELP_TIMEOUT_S)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise Refused(f"bridge does not run: {bridge} --help: {e}".replace("\n", " "))
    if r.returncode != 0 or not r.stdout.startswith("usage: dorobot-nav-bridge "):
        out = (r.stdout + r.stderr).strip().replace("\n", " ")[:200]
        raise Refused(f"bridge does not run: {bridge} --help exited {r.returncode}: {out!r}")


def read_ports(path):
    """(gen/ports.json's {port: "<node>/<output>"}, its chassis node id); Refused when it is missing or not a table."""
    if not os.path.isfile(path):
        raise Refused(f"port table not found: {path} (a render that predates gen/ports.json: run tools/profile/render.py "
                      "again)")
    try:
        import json
        with open(path, encoding="utf-8") as f:
            doc = json.load(f)
    except (OSError, ValueError) as e:
        raise Refused(f"{path} is not readable JSON (render again): {e}".replace("\n", " "))
    ports = doc.get("ports") if isinstance(doc, dict) else None
    chassis = doc.get("chassis") if isinstance(doc, dict) else None
    if (not isinstance(ports, dict) or not all(isinstance(v, str) and PORT_SRC.fullmatch(v) for v in ports.values())
            or not isinstance(chassis, str) or not NODE_ID.fullmatch(chassis)):
        raise Refused(f"{path} is not a port table {{\"ports\": {{port: \"node/output\"}}, \"chassis\": node}} "
                      "(render again)")
    return ports, chassis


def bind_ports(overlay, ports):
    """The overlay with every @PORT:<port>@ replaced by its producer; a line with an unproduced @PORT?:<port>@ dropped."""
    out = []
    for line in overlay.splitlines(keepends=True):
        refs = PORT_REF.findall(line)
        if any(opt and port not in ports for opt, port in refs):
            continue
        for opt, port in refs:
            if port not in ports:
                raise Refused(f"no module produces the port {port} the viz bridge needs (gen/ports.json)")
        out.append(PORT_REF.sub(lambda m: ports[m.group(2)], line))
    return "".join(out)


def render(base_p, ov_p, out_p, env):
    """The text of <out.yml> and its node count, or Refused."""
    bridge = env.get("NAV_VIZ_BRIDGE", "")
    if not bridge:
        raise Refused("NAV_VIZ_BRIDGE is not set")
    bridge = os.path.abspath(bridge)
    config = env.get("NAV_VIZ_BRIDGE_CONFIG") or os.path.join(os.path.dirname(os.path.abspath(base_p)), "gen",
                                                              "bridge.json")
    config = os.path.abspath(config)
    out_abs = os.path.abspath(out_p)
    values = {"@BRIDGE@": bridge, "@BRIDGE_CONFIG@": config, "@DATAFLOW@": out_abs}
    for k, v in values.items():
        check_path(k, v)
    ports, values["@CHASSIS@"] = read_ports(os.path.join(os.path.dirname(os.path.abspath(base_p)), "gen", "ports.json"))
    if not (os.path.isfile(bridge) and os.access(bridge, os.X_OK)):
        raise Refused(f"bridge binary not found or not executable: {bridge}")
    if not os.path.isfile(config):
        raise Refused(f"bridge config not found: {config}")
    try:
        base = open(base_p, encoding="utf-8").read()
        overlay = open(ov_p, encoding="utf-8").read()
    except OSError as e:
        raise Refused(str(e))
    lines = base.splitlines()
    idx = [i for i, l in enumerate(lines) if re.match(r"nodes:\s*(#.*)?$", l)]
    if len(idx) != 1:
        raise Refused("base dataflow needs exactly one top-level 'nodes:'")
    if any(re.match(r"[A-Za-z_]", l) for l in lines[idx[0] + 1:]):
        raise Refused("'nodes:' is not the last top-level key of the base dataflow")
    if re.search(r"^\s*-\s*id:\s*viz_bridge\s*$", base, re.M):
        raise Refused("base dataflow already has a viz_bridge node")
    overlay = bind_ports(overlay, ports)
    bad = re.search(r"@PORT[^@\n]*@?", overlay)
    if bad:
        raise Refused(f"malformed port placeholder in the overlay: {bad.group(0)!r} (expected @PORT:<port>@ or "
                      "@PORT?:<port>@, the port made of letters, digits, _ and .)")
    for k, v in values.items():
        overlay = overlay.replace(k, v)
    if re.search(r"@[A-Z_]+@", overlay):
        raise Refused("unreplaced placeholder in the overlay")
    missing = missing_sources(base, overlay)
    if missing:
        raise Refused(f"viz_bridge inputs without a matching output in {base_p}: {', '.join(missing)}")
    text = base if base.endswith("\n") else base + "\n"
    text += overlay if overlay.endswith("\n") else overlay + "\n"
    nodes = node_list(load_yaml(text, "the generated dataflow"), "the generated dataflow")
    ids = [n["id"] for n in nodes]
    if len(set(ids)) != len(ids):
        raise Refused("the generated dataflow has duplicate node ids")
    check_bridge_runs(bridge)
    return text, len(nodes)


def main(argv):
    if len(argv) != 4:
        fail("usage: viz_overlay.py <base.yml> <overlay.yml.in> <out.yml>")
    base_p, ov_p, out_p = argv[1:]
    try:
        text, count = render(base_p, ov_p, out_p, os.environ)
    except Refused as e:
        fail(str(e))
    out_abs = os.path.abspath(out_p)
    try:
        fd, tmp = tempfile.mkstemp(dir=os.path.dirname(out_abs), prefix=".viz-", suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, out_abs)
    except OSError as e:
        fail(str(e))
    print(count)


if __name__ == "__main__":
    main(sys.argv)
