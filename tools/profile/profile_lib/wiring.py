"""Port wiring, type checks and the safety rules (docs/NAV_MODULES.md "安全规则", spec 7, 9).

collect_ports      role ports and sensor slot ports -> Port(source, type, module); one producer per port (rule 4)
resolve_inputs     a node's {port:} inputs -> "<node>/<output>" or {source, queue_size}; literal sources and timers
                   pass through untouched (they are not type-checked)
check_safety       the structural rules 1 and 2 on the final nodes (protected sources found by role)
Errors read "<file>: <field path>: <reason>" (ProfileError)."""
from collections import namedtuple

from .schema import ProfileError
from .types import type_accepts

Port = namedtuple("Port", "source type module")   # source = "<node>/<output>"

DOC = "docs/NAV_MODULES.md"
ROLE_NAMESPACES = ("chassis", "localization", "obstacle", "path_source", "tracker", "world_model")
SPINE_NAMESPACES = ("task", "gate", "navcmd")
ARM_OUTPUTS = ("arm", "estop", "release")   # outputs of the spine.navcmd node nobody else may consume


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
            _check_namespace(m, name)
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


def _check_namespace(m, port):
    """Role-owned port namespaces: `<role>.*` only from a module of that role (or listing it in `also`);
    task.* / gate.* / navcmd.* only from the spine; sensor.* only through slots."""
    seg = port.split(".")[0]
    role = m.get("role", "")
    if seg == "sensor":
        _fail(m["_file"], "provides.%s" % port, "sensor.* ports come only from sensor slots, a module cannot provide them")
    elif seg in ROLE_NAMESPACES:
        if role != seg and seg not in (m.get("also") or []):
            _fail(m["_file"], "provides.%s" % port, "the %s.* ports belong to role %s; this module is role %s "
                  "(list it in `also` if it fills that role too) -- safety rule 1 (%s)" % (seg, seg, role, DOC))
    elif seg in SPINE_NAMESPACES and not role.startswith("spine."):
        _fail(m["_file"], "provides.%s" % port, "the %s.* ports belong to the spine; this module is role %s "
              "-- safety rule 2 (%s)" % (seg, role, DOC))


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
    2 arm / estop / release only from the spine. The protected sources are found by ROLE: the arm / estop / release
    outputs of the spine.navcmd node and the cmd_vel output of the spine.gate node."""
    seen = {}
    for n in nodes:
        if n["id"] in seen:
            _fail(n.get("_file") or "dataflow", "nodes.%s" % n["id"],
                  "node id used twice (also in %s) -- ids must be unique (safety rule 1, %s)"
                  % (seen[n["id"]].get("_file") or "dataflow", DOC))
        seen[n["id"]] = n
        want = {"navcmd": "spine.navcmd", "cmd_gate": "spine.gate"}.get(n["id"])
        if want and roles.get(n["id"]) != want:
            _fail(n.get("_file") or "dataflow", "nodes.%s" % n["id"],
                  "the node id %r is reserved for role %s, this node is role %s (safety rule 2, %s)"
                  % (n["id"], want, roles.get(n["id"]), DOC))
    navs = [i for i, r in roles.items() if r == "spine.navcmd"]
    gates = [i for i, r in roles.items() if r == "spine.gate"]
    nav = navs[0] if navs else None
    gate = gates[0] if gates else None
    allowed = {"cmd_vel": "%s/cmd_vel" % gate, "arm": "%s/arm" % nav, "estop": "%s/estop" % nav}
    protected = {"%s/%s" % (i, o): o for i in navs for o in ARM_OUTPUTS}
    protected.update({"%s/cmd_vel" % i: "cmd_vel" for i in gates})
    for n in nodes:
        role = str(roles.get(n["id"]))
        for name, v in (n.get("inputs") or {}).items():
            s = _src(v)
            if name == "execution_control" or s == "%s/execution_control" % nav:
                if role != "spine.gate" or name != "execution_control" or s != "%s/execution_control" % nav:
                    _unsafe(n, name, v, 2, "execution_control must go only from navcmd to the gate")
            if name == "execution_reply" or s == "%s/execution_reply" % gate:
                if role != "spine.navcmd" or name != "execution_reply" or s != "%s/execution_reply" % gate:
                    _unsafe(n, name, v, 2, "execution_reply must go only from the gate to navcmd")
            rule = 1 if protected.get(s) == "cmd_vel" else 2
            if n["id"] == chassis_id:
                if name in allowed and s != allowed[name]:
                    _unsafe(n, name, v, 1 if name == "cmd_vel" else 2,
                            "the chassis %s comes only from %s" % (name, allowed[name]))
                if name not in allowed and s in protected:
                    _unsafe(n, name, v, rule, "%s feeds only the chassis input %s" % (s, protected[s]))
                elif name not in allowed and not s.startswith("dora/") and s not in allowed.values():
                    _unsafe(n, name, v, 1, "only %s enter the chassis (cmd_gate's cmd_vel, navcmd's arm / estop)"
                            % ", ".join(sorted(allowed.values())))
            elif s in protected and not role.startswith("spine."):
                _unsafe(n, name, v, rule, "only the spine and the chassis consume the spine's cmd_vel / arm / estop "
                        "/ release (this node's role: %s)" % role)
    tracker = ports.get("tracker.cmd_vel")
    for g in nodes:
        if roles.get(g["id"]) != "spine.gate":
            continue
        v = (g.get("inputs") or {}).get("cmd_vel")
        if v is None:
            continue
        if tracker is None or _src(v) != tracker.source:
            _unsafe(g, "cmd_vel", v, 1, "cmd_gate takes cmd_vel only from the producer of tracker.cmd_vel (%s)"
                    % (tracker.source if tracker else "none in this pipeline"))


def wire_execution_ports(nodes, roles, chassis_id, ports):
    """Opt-in SDK control overlay, checked before and after adding both edges.

    Existing robot graphs remain byte-for-byte unchanged until the integration
    package explicitly selects this overlay. No alternate path to the chassis
    or arbitrary producer of execution control is admitted.
    """
    import copy
    check_safety(nodes,roles,chassis_id,ports)
    nav=[n for n in nodes if roles.get(n['id'])=='spine.navcmd']
    gate=[n for n in nodes if roles.get(n['id'])=='spine.gate']
    if len(nav)!=1 or len(gate)!=1:raise ProfileError('SDK execution requires exactly one navcmd and one gate')
    out=copy.deepcopy(nodes);registered=dict(ports)
    nav_id,gate_id=nav[0]['id'],gate[0]['id']
    for node in out:
        if node['id']==nav_id:
            node.setdefault('inputs',{})['execution_reply']=gate_id+'/execution_reply'
            outputs=node.setdefault('outputs',[])
            if 'execution_control' not in outputs:outputs.append('execution_control')
        elif node['id']==gate_id:
            node.setdefault('inputs',{})['execution_control']=nav_id+'/execution_control'
            outputs=node.setdefault('outputs',[])
            if 'execution_reply' not in outputs:outputs.append('execution_reply')
    registered['navcmd.execution_control']=Port(nav_id+'/execution_control','nav.execution_control/v1','navcmd')
    registered['gate.execution_reply']=Port(gate_id+'/execution_reply','nav.execution_reply/v1','cmd_gate')
    check_safety(out,roles,chassis_id,registered)
    return out,registered
