"""Port wiring, type checks and the safety rules (docs/NAV_MODULES.md "安全规则", spec 7, 9).

collect_ports      role ports and sensor slot ports -> Port(source, type, module); one producer per port (rule 4)
resolve_inputs     a node's {port:} inputs -> "<node>/<output>" or {source, queue_size}; literal sources and timers
                   pass through untouched (they are not type-checked)
check_safety       the structural rules 1 and 2 on the final nodes
Errors read "<file>: <field path>: <reason>" (ProfileError)."""
from collections import namedtuple

from .schema import ProfileError
from .types import type_accepts

Port = namedtuple("Port", "source type module")   # source = "<node>/<output>"

DOC = "docs/NAV_MODULES.md"
# the protected sources, by the chassis input they may feed (rule 1) -- also the ones nobody else may consume (rule 2)
GATED = {"cmd_vel": "cmd_gate/cmd_vel", "arm": "navcmd/arm", "estop": "navcmd/estop"}
PROTECTED = frozenset(GATED.values())


def _fail(file, field, reason):
    raise ProfileError("%s: %s: %s" % (file, field, reason))


def collect_ports(modules, instances, bindings):
    """modules: the selected non-sensor modules (spine and chassis included); instances: sensor instance name ->
    its sensor Module; bindings: slot -> instance name. Sensor ports are `sensor.<slot>.<output>`; the imu slot
    only exposes the instance's `imu`."""
    ports = {}

    def add(name, src, typ, m):
        if name in ports:
            _fail(m["_file"], "provides.%s" % name,
                  "port already produced by module %r (%s) -- at most one producer per port (safety rule 4, %s)"
                  % (ports[name].module, _file_of(ports[name], modules, instances), DOC))
        ports[name] = Port(src, typ, m["module"])

    for m in modules:
        for name, e in (m.get("provides") or {}).items():
            add(name, e["from"], e["type"], m)
    for slot, inst in bindings.items():
        if inst not in instances:
            raise ProfileError("bindings.%s: no sensor instance %r" % (slot, inst))
        m = instances[inst]
        for out, e in (m.get("provides") or {}).items():
            if slot == "imu" and out != "imu":
                continue
            add("sensor.%s.%s" % (slot, out), e["from"], e["type"], m)
    return ports


def _file_of(port, modules, instances):
    for m in list(modules) + list(instances.values()):
        if m["module"] == port.module:
            return m["_file"]
    return "?"


def resolve_inputs(m, node, ports, flow):
    out = {}
    for name, v in (node.get("inputs") or {}).items():
        if not (isinstance(v, dict) and "port" in v):
            out[name] = v
            continue
        if "flows" in v and flow not in v["flows"]:
            continue
        at = "nodes.%s.inputs.%s" % (node["id"], name)
        p = ports.get(v["port"])
        if p is None:
            if v.get("optional"):
                continue
            _fail(m["_file"], at, "port %r has no producer in this pipeline (mark the input optional: true "
                  "if the module can run without it)" % v["port"])
        if not type_accepts(p.type, v["accepts"]):
            _fail(m["_file"], at, "port %r is produced as %s by module %r, but this input accepts only %s"
                  % (v["port"], p.type, p.module, ", ".join(v["accepts"])))
        out[name] = {"source": p.source, "queue_size": v["queue_size"]} if "queue_size" in v else p.source
    return out


def _src(v):
    return v["source"] if isinstance(v, dict) else v


def _unsafe(node, name, v, rule, why):
    _fail(node.get("_file") or "dataflow", "nodes.%s.inputs.%s" % (node["id"], name),
          "%s -- safety rule %d (%s): %s" % (_src(v), rule, DOC, why))


def check_safety(nodes, roles, chassis_id, ports):
    """Rule numbers are those of docs/NAV_MODULES.md: 1 cmd_vel path (tracker -> cmd_gate -> chassis),
    2 arm / estop only from the spine."""
    gates = [n for n in nodes if roles.get(n["id"]) == "spine.gate"]
    for n in nodes:
        role = str(roles.get(n["id"]))
        for name, v in (n.get("inputs") or {}).items():
            s = _src(v)
            rule = 1 if s == GATED["cmd_vel"] else 2
            if n["id"] == chassis_id:
                if name in GATED and s != GATED[name]:
                    _unsafe(n, name, v, 1 if name == "cmd_vel" else 2,
                            "the chassis %s comes only from %s" % (name, GATED[name]))
                if name not in GATED and s in PROTECTED:
                    _unsafe(n, name, v, rule, "%s feeds only the chassis input %s"
                            % (s, [k for k in GATED if GATED[k] == s][0]))
            elif s in PROTECTED and not role.startswith("spine."):
                _unsafe(n, name, v, rule, "only the spine and the chassis consume cmd_gate/cmd_vel, "
                        "navcmd/arm, navcmd/estop (this node's role: %s)" % role)
    tracker = ports.get("tracker.cmd_vel")
    for g in gates:
        v = (g.get("inputs") or {}).get("cmd_vel")
        if v is None:
            continue
        if tracker is None or _src(v) != tracker.source:
            _unsafe(g, "cmd_vel", v, 1, "cmd_gate takes cmd_vel only from the producer of tracker.cmd_vel (%s)"
                    % (tracker.source if tracker else "none in this pipeline"))
