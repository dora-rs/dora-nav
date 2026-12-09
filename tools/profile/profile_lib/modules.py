"""Module descriptions: format check, loader, and the legacy driver descriptions read as modules (spec 8.3, 8.4;
docs/NAV_MODULES.md). Errors read "<file>: <dotted field>: <reason>" (ProfileError).

The check is by field, like render_dataflow._node_block. A `derive` name and its parameters must exist in
derive.DERIVES. check_module checks only where `self.*` / `@SELF@` may be written; expand_self fills them for one sensor
instance of the profile's sensors table (nav modules P1b, decision 3). New-format sensor driver descriptions
(robots/_drivers/<name>.yaml with a top-level module:) load with load_driver_module; the old ones become modules with
module_from_driver.

Kinematics conditions (the U-turn, db066e4). `when: {kinematics: [<type>, ...]}` (kinematics is the only condition, the
types those of schema.KINEMATICS_TYPES) holds when the robot's kinematics.type is one of them. It may be written on
  - an input, {port: ...} or {source: ...};
  - an output: an outputs item {name: <output>, when: ...} instead of the bare name;
  - an observe entry: {from: <node>/<output> or <provided port>, when: ...} instead of the bare source;
  - a block of extra config defaults: config.<tuning>.extra_defaults: [{when: ..., values: {<key>: <value>}}]: keys
    the default file does not have, added (as setdefault) for a robot the condition holds for, before the profile's
    modules.<tuning> is merged, so that robot can tune them; for any other robot a modules.<tuning>.<key> naming one is
    an error ("only an Ackermann robot (kinematics.type: ackermann) has this key").
resolve_when gives a description as one robot sees it: what holds stays, without its `when`; what does not is left out,
together with the provides entries and observe entries whose output it leaves out. The extra_defaults blocks stay for
assemble._entry_config (it needs both sides).

The black box's inputs (the spine.logger node; assemble._logger_inputs), in this order:
  1. the chosen modules' observe entries, in assemble.ORDER, each module's in its own order (decision 3), the input
     named by the entry's key; a localization / mapping module's LOGGER_ROLE_PORTS it provides and does not observe
     after its own;
  2. the spine logger's own inputs, in its description's order. An optional one (optional: true) is there only when
     a module of the flow provides its port; that is how a role port gets a logger input name and a place after
     navcmd's cmd_* inputs (tracker.phase is recorded as controller_phase) without naming the module producing it.
Every name is given once; a second one is an error naming both."""
import copy
import json
import re

import yaml

from .bundles import LEGACY_KEYS, check_spec
from .derive import check_entry
from .render_configs import _robot_file
from .render_dataflow import (ID_RE, NODE_KEYS, PLACEHOLDER_RE, RESTART_POLICIES, SOURCE_RE, _node_block,
                              unknown_node_key)
from .schema import KINEMATICS_TYPES, MAP_TYPE_RE, ProfileError, reserved_map_type

ROLES = ("chassis", "sensor", "localization", "mapper", "obstacle", "world_model", "path_source", "tracker")
SPINE_ROLES = ("spine.navcmd", "spine.resume", "spine.gate", "spine.logger")
SENSOR_KINDS = ("lidar3d", "lidar2d", "imu", "camera")
# nav modules P2 (module_description 1.1): sim: the sensor slots the simulator feeds and whether wheel odometry too
# (L2 runs the module in the loop); replay: the L1-loc dataset
SIM_KEYS = ("slots", "odom")
REPLAY_KEYS = ("dataset",)
REPLAY_REQUIRED = ("dataset",)
CONTRACTS = {"localization": (1,), "chassis": (1,), "sensor": (1,)}   # contract versions the core supports
# role -> the contract it implements (the mapper's is the localization contract's mapping section, the obstacle's the
# sensor contract's obstacle-scan section); path_source, tracker, world_model have none yet
ROLE_CONTRACT = {"localization": "localization", "mapper": "localization", "obstacle": "sensor",
                 "chassis": "chassis", "sensor": "sensor"}
FLOWS = ("nav", "mapping", "localization")
TOP_KEYS = ("execution", "module", "role", "also", "contract", "flows", "kind", "requires", "provides", "observe", "nodes",
            "config", "writes_maps", "bundles", "double", "replay", "sim", "fixed")
CONFIG_KEYS = ("node", "gen", "default", "build", "derive", "from_profile", "required_params", "extra_defaults")
INPUT_PORT_KEYS = ("port", "accepts", "queue_size", "optional", "flows", "when")
INPUT_SOURCE_KEYS = ("source", "queue_size", "when")
WHEN_KEYS = ("kinematics",)        # the conditions a `when` may test
REQUIRES_KEYS = ("slots", "site")              # requires: the sensor slots and the site resources a module needs
OUTPUT_KEYS = ("name", "when")                 # an outputs item with a condition
OBSERVE_KEYS = ("from", "when")                # an observe entry with a condition
PROVIDES_KEYS = ("from", "type")               # a provides entry (both required)
EXTRA_DEFAULTS_KEYS = ("when", "values")       # a config.<tuning>.extra_defaults block (both required)
# the keys each part must have (the check reads these tables; making a key required is a major change of
# module_description, contracts/README.md). A role in ROLE_CONTRACT needs contract: {<its contract>: <version>} too
TOP_REQUIRED = ("module", "role", "flows", "nodes")    # every description
NOT_SPINE_REQUIRED = ("provides",)                     # every description but a spine module's
SENSOR_REQUIRED = ("kind",)                            # role sensor
NODE_REQUIRED = ("id", "path")                         # a nodes[] block (its keys: render_dataflow.NODE_KEYS)
INPUT_PORT_REQUIRED = ("port", "accepts")              # a {port, ...} input
INPUT_SOURCE_REQUIRED = ("source",)                    # a {source, ...} input
OUTPUT_REQUIRED = ("name", "when")                     # an outputs item written as a mapping
OBSERVE_REQUIRED = ("from", "when")                    # an observe entry written as a mapping
CONFIG_REQUIRED = ("node", "gen")                      # a config.<tuning> entry (and exactly one of default, build)
WHEN_REQUIRED = ("kinematics",)                        # a when: condition
# (every key table above, and the required ones, are in the module_description fingerprint, profile_lib/versions.py)
_KINEMATICS_ROBOT = {"differential": "a differential robot", "ackermann": "an Ackermann robot"}
SAFETY_SUFFIXES = (".arm", ".estop", ".release")   # safety rule 2: only the spine (navcmd) makes or takes these
_DRIVER_GEN = {"chassis": "chassis.json", "lidar": "lidar.json", "imu": "imu.json"}   # as render_configs._DRIVERS
_PH = re.compile(r"__PH_([A-Z_][A-Z0-9_]*)__")

Module = dict   # a checked description plus "_file" (the path errors name) and "_root" (the root providing it)


def _fail(mfile, field, reason):
    raise ProfileError("%s: %s: %s" % (mfile, field, reason))


def _str(mfile, field, v):
    if not isinstance(v, str) or not v or "\n" in v:
        _fail(mfile, field, "expected a non-empty one-line string, got %r" % (v,))
    return v


def _str_list(mfile, field, v, allowed=None):
    if not isinstance(v, list) or not v or any(not isinstance(i, str) or not i for i in v):
        _fail(mfile, field, "expected a non-empty list of names, got %r" % (v,))
    for i in v:
        if allowed is not None and i not in allowed:
            _fail(mfile, field, "unknown %r (known: %s)" % (i, ", ".join(allowed)))
    return v


def _required(mfile, at, d, keys, why=""):
    """Each of keys (a required-key table above) in the mapping d (at: its dotted field, "" for the top)."""
    for k in keys:
        if k not in d:
            _fail(mfile, "%s.%s" % (at, k) if at else k, "missing required field" + why)


def _walk_strings(v):
    if isinstance(v, str):
        yield v
    elif isinstance(v, dict):
        for k, x in v.items():
            yield from _walk_strings(k)
            yield from _walk_strings(x)
    elif isinstance(v, list):
        for x in v:
            yield from _walk_strings(x)


# --- loading ---

def _load_file(layout, path, root, name, types, rel):
    shown = layout.display(path)
    try:
        with open(path) as f:
            m = yaml.safe_load(f)
    except OSError:
        raise ProfileError("%s: no such module description (%s)" % (shown, rel))
    except yaml.YAMLError as e:
        raise ProfileError("%s: not valid YAML: %s" % (shown, e))
    if not isinstance(m, dict):
        raise ProfileError("%s: expected a mapping of module fields" % shown)
    if m.get("module") != name:
        _fail(shown, "module", "expected the file's name %r, got %r" % (name, m.get("module")))
    reserved = [k for k in m if str(k).startswith("_")]
    if reserved:
        _fail(shown, reserved[0], "reserved field: names starting with _ are the loader's markers, not for a file")
    m["_file"], m["_root"], m["_core"] = shown, root, root == layout.core
    return check_module(m, shown, types)


def sim_required_inputs(m):
    """[(node id, input, port)] of m's inputs on a sim.* port that are not optional: such a module needs the simulator
    or a replay to feed it (nav modules P2), so a profile's pipeline cannot choose it."""
    out = []
    for node in m.get("nodes") or []:
        for name, v in (node.get("inputs") or {}).items():
            if isinstance(v, dict) and str(v.get("port", "")).split(".")[0] == "sim" and not v.get("optional"):
                out.append((node.get("id"), name, v["port"]))
    return out


def sim_only(m):
    """True when m has a required sim.* input (sim_required_inputs): it runs only in L2 / L1-loc."""
    return bool(sim_required_inputs(m))


def load_module(layout, name, types):
    """The checked description of module <name>, found in the package first, then in the tree."""
    path, root = layout.module(name)
    return _load_file(layout, path, root, name, types, "modules/_catalog/%s.yaml" % name)


def load_driver_module(layout, name, types):
    """A new-format driver description robots/_drivers/<name>.yaml (top-level module:, docs/NAV_MODULES.md), checked
    as any module description; `module` must be the file's name. Marked _driver_desc: its node paths follow the driver
    convention (render_dataflow.node_path)."""
    path, root = layout.driver(name)
    m = _load_file(layout, path, root, name, types, "robots/_drivers/%s.yaml" % name)
    m["_driver_desc"] = True
    return m


def _fill_self(v, instance):
    if isinstance(v, str):
        return v.replace("@SELF@", instance)
    if isinstance(v, dict):
        return {k: _fill_self(x, instance) for k, x in v.items()}
    if isinstance(v, list):
        return [_fill_self(x, instance) for x in v]
    return v


def _self_field(v, instance):
    """self.<field> (a field of the instance's own entry) as the profile path sensors.<instance>.<field>."""
    if isinstance(v, str) and (v == "self" or v.startswith("self.")):
        return "sensors.%s%s" % (instance, v[len("self"):])
    if isinstance(v, dict):
        return {k: _self_field(x, instance) for k, x in v.items()}
    if isinstance(v, list):
        return [_self_field(x, instance) for x in v]
    return v


def expand_self(m, instance, robot):
    """A copy of the checked sensor description m for the profile's sensor instance <instance>: every @SELF@ becomes
    the instance's name (node ids, args, env, provides, config node / gen), and in the config entries' from_profile
    and derive parameters every self.<field> becomes sensors.<instance>.<field>. Marked _instance; _raw_ids keeps
    the node ids as written (an id made from @SELF@ is set by the profile, sensors.<instance>)."""
    if not isinstance((robot.get("sensors") or {}).get(instance), dict):
        raise ProfileError("%s: sensors.%s: no such sensor (%s describes one of its instances)"
                           % (_robot_file(robot), instance, m.get("_file")))
    out = {k: (v if str(k).startswith("_") else _fill_self(copy.deepcopy(v), instance)) for k, v in m.items()}
    for e in (out.get("config") or {}).values():
        if isinstance(e, dict):
            for k in ("from_profile", "derive"):
                if k in e:
                    e[k] = _self_field(e[k], instance)
    out["_raw_ids"] = [n.get("id") for n in m.get("nodes") or []]
    out["_instance"] = instance
    return out


# --- the format check ---

def check_module(m, mfile, types):
    """Check a description; returns it (with _file set). `_core` (set by load_module) says the root is the tree;
    `_legacy` (module_from_driver) lets sensors.<instance> paths stand, as in today's drivers."""
    if not isinstance(m, dict):
        _fail(mfile, "(file)", "expected a mapping of module fields")
    legacy = bool(m.get("_legacy"))
    for k in m:
        if k not in TOP_KEYS and not str(k).startswith("_"):
            _fail(mfile, k, "unknown field (known: %s)" % ", ".join(TOP_KEYS))
    if "execution" in m:
        from .execution_v2 import declaration
        declaration(m["execution"])
        for direction in ("inputs","outputs"):
            if any(t not in types for t in m["execution"][direction].values()):_fail(mfile,"execution", "unknown port type")
    _required(mfile, "", m, TOP_REQUIRED)
    name = _str(mfile, "module", m.get("module"))
    if not ID_RE.fullmatch(name):
        _fail(mfile, "module", "not a module name: %r" % name)
    role = m.get("role")
    if role not in ROLES + SPINE_ROLES:
        _fail(mfile, "role", "expected one of %s, got %r" % (", ".join(ROLES + SPINE_ROLES), role))
    spine = role in SPINE_ROLES
    sensor = role == "sensor"
    if not spine:
        _required(mfile, "", m, NOT_SPINE_REQUIRED)
    if sensor:
        _required(mfile, "", m, SENSOR_REQUIRED, " (role sensor)")
    if "also" in m:
        _str_list(mfile, "also", m["also"], ROLES)
    # spine: fixed, core only
    if "fixed" in m and m["fixed"] not in (True, False):
        _fail(mfile, "fixed", "expected true or false, got %r" % (m["fixed"],))
    if spine and m.get("fixed") is not True:
        _fail(mfile, "fixed", "a spine module (role %s) must say fixed: true" % role)
    if m.get("fixed") and not spine:
        _fail(mfile, "fixed", "only spine modules are fixed; role %s is not one" % role)
    if spine and not m.get("_core", False):
        _fail(mfile, "role", "a spine role (%s) is the core's, not a package's: the description must be in Dora Nav "
                             "itself (modules/_catalog/spine/)" % role)
    # kind
    if sensor:
        if m.get("kind") not in SENSOR_KINDS:
            _fail(mfile, "kind", "a sensor needs a kind, one of %s; got %r" % (", ".join(SENSOR_KINDS), m.get("kind")))
    elif "kind" in m:
        _fail(mfile, "kind", "only for role sensor")
    # contract: the role says which contract (docs/NAV_MODULES.md)
    want = ROLE_CONTRACT.get(role)
    c = m.get("contract")
    if want is None and not spine:   # path_source, tracker, world_model: no written contract yet
        if c not in (None, {}):
            _fail(mfile, "contract", "role %s has no contract yet; leave it out or write {}, got %r" % (role, c))
    elif want is not None:
        if c is None:
            _fail(mfile, "contract", "missing required field (role %s: {%s: <version>})" % (role, want))
        if not isinstance(c, dict) or set(c) != {want}:
            _fail(mfile, "contract", "role %s implements the %s contract: expected {%s: <version>}, got %r"
                  % (role, want, want, c))
    if c:
        if not isinstance(c, dict):
            _fail(mfile, "contract", "expected a mapping {role: version}, got %r" % (c,))
        for k, v in c.items():
            if k not in CONTRACTS:
                _fail(mfile, "contract.%s" % k, "no such contract (known: %s)" % ", ".join(sorted(CONTRACTS)))
            if v not in CONTRACTS[k] or isinstance(v, bool):
                _fail(mfile, "contract.%s" % k, "version %r is not supported (core supports %s)"
                      % (v, ", ".join(str(i) for i in CONTRACTS[k])))
    _str_list(mfile, "flows", m["flows"], FLOWS)
    if "requires" in m:
        _check_requires(m["requires"], mfile)
    nodes = _check_nodes(m, mfile, role, sensor, spine, legacy)
    provides = _check_provides(m, mfile, nodes, types, spine)
    if "observe" in m:
        _check_observe(m["observe"], mfile, nodes, provides)
    if "config" in m:
        _check_config(m["config"], mfile, nodes, sensor, legacy)
    if "writes_maps" in m:
        _str_list(mfile, "writes_maps", m["writes_maps"])
    if "bundles" in m:
        _check_bundles(m["bundles"], mfile)
    if "double" in m and not isinstance(m["double"], dict):
        _fail(mfile, "double", "expected a mapping, got %r" % (m["double"],))
    if "sim" in m:
        _check_sim(m["sim"], mfile)
    if "replay" in m:
        _check_replay(m["replay"], mfile)
    m.setdefault("_file", mfile)
    return m


def _check_sim(v, mfile):
    """sim: {slots: [<sensor kind>...], odom: true|false} (nav modules P2)."""
    if not isinstance(v, dict):
        _fail(mfile, "sim", "expected a mapping {slots, odom}, got %r" % (v,))
    for k in v:
        if k not in SIM_KEYS:
            _fail(mfile, "sim.%s" % k, "unknown key (known: %s)" % ", ".join(SIM_KEYS))
    if "slots" in v:
        _str_list(mfile, "sim.slots", v["slots"], SENSOR_KINDS)
    if "odom" in v and not isinstance(v["odom"], bool):
        _fail(mfile, "sim.odom", "expected true or false, got %r" % (v["odom"],))


def _check_replay(v, mfile):
    """replay: {dataset: <file>} (nav modules P2, L1-loc)."""
    if not isinstance(v, dict):
        _fail(mfile, "replay", "expected a mapping {dataset}, got %r" % (v,))
    for k in v:
        if k not in REPLAY_KEYS:
            _fail(mfile, "replay.%s" % k, "unknown key (known: %s)" % ", ".join(REPLAY_KEYS))
    if not isinstance(v.get("dataset"), str) or not v["dataset"]:
        _fail(mfile, "replay.dataset", "expected the dataset file (relative to the package), got %r" % (v.get("dataset"),))


def _check_bundles(b, mfile):
    """bundles: {<resource type>: {files: [...], provides: {grid_yaml: <file>}}} (profile_lib/bundles.py): the versioned
    map bundles the module reads or writes, as a site resource each."""
    if not isinstance(b, dict) or not b:
        _fail(mfile, "bundles", "expected a mapping {<resource type>: {files, provides?}}, got %r" % (b,))
    for t, spec in b.items():
        if not isinstance(t, str) or not MAP_TYPE_RE.fullmatch(t) or t in LEGACY_KEYS:
            _fail(mfile, "bundles.%s" % (t,), "not a resource type: lower-case letters, digits, _ . - (and not %s, "
                                              "which are the site's own files)" % " / ".join(LEGACY_KEYS))
        if reserved_map_type(t):
            _fail(mfile, "bundles.%s" % t, "reserved: @MAP_%s@ is a flow placeholder (@MAP_OUT@, @MAP_ORIGIN@), "
                                           "not a resource type" % t.upper().replace(".", "_").replace("-", "_"))
        check_spec(spec, "%s: bundles.%s" % (mfile, t))


def _check_requires(r, mfile):
    if not isinstance(r, dict):
        _fail(mfile, "requires", "expected a mapping (slots, site), got %r" % (r,))
    for k, v in r.items():
        if k == "slots":
            _str_list(mfile, "requires.slots", v, SENSOR_KINDS)
        elif k == "site":
            if isinstance(v, dict):   # by flow
                for f, items in v.items():
                    if f not in FLOWS:
                        _fail(mfile, "requires.site.%s" % f, "not a flow (known: %s)" % ", ".join(FLOWS))
                    _str_list(mfile, "requires.site.%s" % f, items)
            else:
                _str_list(mfile, "requires.site", v)
        else:
            _fail(mfile, "requires.%s" % k, "unknown field (known: %s)" % ", ".join(REQUIRES_KEYS))


def _check_nodes(m, mfile, role, sensor, spine, legacy):
    nodes = m.get("nodes")
    if not isinstance(nodes, list) or not nodes:
        _fail(mfile, "nodes", "expected a non-empty list of node blocks")
    ids = {}
    for i, n in enumerate(nodes):
        at = "nodes[%d]" % i
        if not isinstance(n, dict):
            _fail(mfile, at, "expected a node block (mapping)")
        for k in n:
            if k not in NODE_KEYS:
                _fail(mfile, "%s.%s" % (at, k), unknown_node_key(k))
        _required(mfile, at, n, NODE_REQUIRED)
        _self_check(mfile, "%s.id" % at, n["id"], sensor)
        nid = _str(mfile, "%s.id" % at, n["id"])
        if not ID_RE.fullmatch(nid.replace("@SELF@", "x")):
            _fail(mfile, "%s.id" % at, "not a node id: %r" % nid)
        if nid in ids:
            _fail(mfile, "%s.id" % at, "duplicate node id %r" % nid)
        _str(mfile, "%s.path" % at, n["path"])
        if "args" in n:
            _str(mfile, "%s.args" % at, n["args"])
            _self_check(mfile, "%s.args" % at, n["args"], sensor)
        if "restart_policy" in n and n["restart_policy"] not in RESTART_POLICIES:
            _fail(mfile, "%s.restart_policy" % at, "expected one of %s, got %r" % (list(RESTART_POLICIES), n["restart_policy"]))
        for k in ("restart_delay", "max_restart_delay"):
            if k in n and (isinstance(n[k], bool) or not isinstance(n[k], (int, float)) or n[k] < 0):
                _fail(mfile, "%s.%s" % (at, k), "expected a number >= 0, got %r" % (n[k],))
        outs = n.get("outputs", [])
        if not isinstance(outs, list):
            _fail(mfile, "%s.outputs" % at, "expected a list of distinct output names, got %r" % (outs,))
        names = [_check_output(mfile, "%s.outputs[%d]" % (at, j), o) for j, o in enumerate(outs)]
        if any(not isinstance(o, str) or not ID_RE.fullmatch(o) for o in names) or len(set(names)) != len(names):
            _fail(mfile, "%s.outputs" % at, "expected a list of distinct output names, got %r" % (outs,))
        if "env" in n:
            if not isinstance(n["env"], dict):
                _fail(mfile, "%s.env" % at, "expected a mapping of variables, got %r" % (n["env"],))
            for k, v in n["env"].items():
                _self_check(mfile, "%s.env.%s" % (at, k), v, sensor)
        ids[nid] = names
        if "inputs" in n:
            _check_inputs(n["inputs"], mfile, at, spine, sensor)
    return ids


def _check_output(mfile, w, o):
    """An outputs item: the output's name, or {name, when} (an output only some robots have). Returns the name."""
    if not isinstance(o, dict):
        return o
    for k in o:
        if k not in OUTPUT_KEYS:
            _fail(mfile, "%s.%s" % (w, k), "unknown field (known: %s)" % ", ".join(OUTPUT_KEYS))
    if any(k not in o for k in OUTPUT_REQUIRED):
        _fail(mfile, w, "a mapping is an output with a condition, {name: <output>, when: {kinematics: [...]}}; an "
                        "output without one is just its name, got %r" % (o,))
    if "when" in o:
        check_when(mfile, w + ".when", o["when"])
    return o.get("name")


def check_when(mfile, field, w):
    """when: {kinematics: [<type>, ...]} (module docstring): kinematics is the only condition, its types those of
    schema.KINEMATICS_TYPES."""
    if not isinstance(w, dict):
        _fail(mfile, field, "expected a mapping {kinematics: [<type>, ...]}, got %r" % (w,))
    for k in w:
        if k not in WHEN_KEYS:
            _fail(mfile, "%s.%s" % (field, k), "unknown condition (known: %s)" % ", ".join(WHEN_KEYS))
    if any(k not in w for k in WHEN_REQUIRED):
        _fail(mfile, field, "expected a condition {kinematics: [<type>, ...]}, got %r" % (w,))
    ks = w["kinematics"]
    if (not isinstance(ks, list) or not ks or any(not isinstance(k, str) for k in ks)
            or len(set(ks)) != len(ks)):
        _fail(mfile, field + ".kinematics", "expected a non-empty list of distinct kinematics types (%s), got %r"
              % (", ".join(KINEMATICS_TYPES), ks))
    for k in ks:
        if k not in KINEMATICS_TYPES:
            _fail(mfile, field + ".kinematics", "unknown kinematics type %r (known: %s)"
                  % (k, ", ".join(KINEMATICS_TYPES)))
    return w


def when_holds(w, robot):
    """True when the checked condition w holds for the robot (its kinematics.type is listed)."""
    return robot["kinematics"]["type"] in w["kinematics"]


def when_text(w):
    """The robots a checked condition holds for, as messages name them: "an Ackermann robot (kinematics.type:
    ackermann)"."""
    ks = w["kinematics"]
    return "%s (kinematics.type: %s)" % (" or ".join(_KINEMATICS_ROBOT.get(k, "a %s robot" % k) for k in ks),
                                         " / ".join(ks))


def _self_check(mfile, field, value, sensor):
    if not sensor and isinstance(value, str) and "@SELF@" in value:
        _fail(mfile, field, "@SELF@ (the instance's name) is only for role sensor")


def _check_inputs(inputs, mfile, at, spine, sensor):
    if not isinstance(inputs, dict) or not inputs:
        _fail(mfile, "%s.inputs" % at, "expected a mapping of inputs, got %r" % (inputs,))
    for k, v in inputs.items():
        w = "%s.inputs.%s" % (at, k)
        if not isinstance(k, str) or not ID_RE.fullmatch(k):
            _fail(mfile, w, "not an input name")
        if isinstance(v, str):
            if not SOURCE_RE.fullmatch(v):
                _fail(mfile, w, "expected <node>/<output> or dora/timer/millis/<n>, got %r" % v)
        elif isinstance(v, dict) and "source" in v:
            for kk in v:
                if kk not in INPUT_SOURCE_KEYS:
                    _fail(mfile, "%s.%s" % (w, kk), "unknown field (known: %s)" % ", ".join(INPUT_SOURCE_KEYS))
            _required(mfile, w, v, INPUT_SOURCE_REQUIRED)
            if not isinstance(v["source"], str) or not SOURCE_RE.fullmatch(v["source"]):
                _fail(mfile, "%s.source" % w, "expected <node>/<output> or dora/timer/millis/<n>, got %r" % (v["source"],))
            _queue(mfile, w, v)
            if "when" in v:
                check_when(mfile, w + ".when", v["when"])
        elif isinstance(v, dict) and "port" in v:
            for kk in v:
                if kk not in INPUT_PORT_KEYS:
                    _fail(mfile, "%s.%s" % (w, kk), "unknown field (known: %s)" % ", ".join(INPUT_PORT_KEYS))
            _required(mfile, w, v, INPUT_PORT_REQUIRED)
            port = _str(mfile, "%s.port" % w, v["port"])
            if not spine and port.endswith(SAFETY_SUFFIXES):
                _fail(mfile, "%s.port" % w, "%s: only the spine (navcmd) takes arm / estop / release (safety rule 2)" % port)
            _queue(mfile, w, v)
            if "optional" in v and not isinstance(v["optional"], bool):
                _fail(mfile, "%s.optional" % w, "expected true or false, got %r" % (v["optional"],))
            if "flows" in v:
                _str_list(mfile, "%s.flows" % w, v["flows"], FLOWS)
            if "when" in v:
                check_when(mfile, w + ".when", v["when"])
            acc = v.get("accepts")
            if not isinstance(acc, list) or not acc:
                _fail(mfile, "%s.accepts" % w, "a port input needs accepts: a non-empty list of concrete types")
            v["accepts"] = _concrete(mfile, "%s.accepts" % w, acc)
        else:
            _fail(mfile, w, "expected <node>/<output>, {source, queue_size?, when?} or {port, accepts, ...}, got %r"
                  % (v,))


def _queue(mfile, w, v):
    if "queue_size" in v:
        q = v["queue_size"]
        if isinstance(q, bool) or not isinstance(q, int) or q < 1:
            _fail(mfile, "%s.queue_size" % w, "expected a whole number >= 1, got %r" % (q,))


def _concrete(mfile, field, names):
    for i, a in enumerate(names):
        if not isinstance(a, str) or "*" in a:
            _fail(mfile, "%s[%d]" % (field, i), "wildcard types are not allowed, list the concrete types: %r" % (a,))
    return names


def _check_provides(m, mfile, nodes, types, spine):
    p = m.get("provides")
    if p is None:
        if spine:
            return {}
        _fail(mfile, "provides", "missing required field")
    if not isinstance(p, dict):
        _fail(mfile, "provides", "expected a mapping {port: {from, type}}, got %r" % (p,))
    for port, e in p.items():
        at = "provides.%s" % port
        if not isinstance(port, str) or not port:
            _fail(mfile, "provides", "port names are strings, got %r" % (port,))
        if not spine and port.endswith(SAFETY_SUFFIXES):
            _fail(mfile, at, "only the spine (navcmd) produces arm / estop / release (safety rule 2)")
        if not isinstance(e, dict) or set(e) != set(PROVIDES_KEYS):
            _fail(mfile, at, "expected {from: <node>/<output>, type: <type>}, got %r" % (e,))
        src = _str(mfile, at + ".from", e["from"])
        node, _, out = src.partition("/")
        if node not in nodes or out not in nodes[node]:
            _fail(mfile, at + ".from", "%r: no such node output in this description (nodes: %s)"
                  % (src, ", ".join("%s/%s" % (n, o) for n, os_ in nodes.items() for o in os_) or "none declared"))
        t = _str(mfile, at + ".type", e["type"])
        if "*" in t:
            _fail(mfile, at + ".type", "wildcard types are not allowed, give the concrete type: %r" % t)
        if t not in types:
            _fail(mfile, at + ".type", "%r is not in the type registry" % t)
    for i, n in enumerate(m["nodes"]):
        for k, v in (n.get("inputs") or {}).items():
            if isinstance(v, dict) and "accepts" in v:
                for j, a in enumerate(v["accepts"]):
                    if a not in types:
                        _fail(mfile, "nodes[%d].inputs.%s.accepts[%d]" % (i, k, j), "%r is not in the type registry" % a)
    return p


def _check_observe(o, mfile, nodes, provides):
    if not isinstance(o, dict) or not o:
        _fail(mfile, "observe", "expected a mapping {name: <node>/<output> or a provided port}, got %r" % (o,))
    for k, v in o.items():
        at = "observe.%s" % k
        if not isinstance(k, str) or not ID_RE.fullmatch(k):
            _fail(mfile, at, "not an input name for the black box")
        if isinstance(v, dict):
            for kk in v:
                if kk not in OBSERVE_KEYS:
                    _fail(mfile, "%s.%s" % (at, kk), "unknown field (known: %s)" % ", ".join(OBSERVE_KEYS))
            if any(kk not in v for kk in OBSERVE_REQUIRED):
                _fail(mfile, at, "a mapping is an entry with a condition, {from: <source>, when: {kinematics: [...]}}; "
                                 "an entry without one is just its source, got %r" % (v,))
            if "when" in v:
                check_when(mfile, at + ".when", v["when"])
            v = v.get("from")
        _str(mfile, at, v)
        node, _, out = v.partition("/")
        if v in provides or (node in nodes and out in nodes[node]):
            continue
        _fail(mfile, at, "%r is neither a node output of this description nor one of its provided ports" % v)


def _check_config(c, mfile, nodes, sensor, legacy):
    if not isinstance(c, dict) or not c:
        _fail(mfile, "config", "expected a mapping {tuning name: {node, gen, ...}}, got %r" % (c,))
    for name, e in c.items():
        at = "config.%s" % name
        if not isinstance(e, dict):
            _fail(mfile, at, "expected {node, gen, default | build, ...}, got %r" % (e,))
        for k in e:
            if k not in CONFIG_KEYS:
                _fail(mfile, "%s.%s" % (at, k), "unknown field (known: %s)" % ", ".join(CONFIG_KEYS))
        _required(mfile, at, e, CONFIG_REQUIRED)
        if _str(mfile, at + ".node", e["node"]) not in nodes:
            _fail(mfile, at + ".node", "%r is not a node of this description (nodes: %s)" % (e["node"], ", ".join(nodes)))
        _str(mfile, at + ".gen", e["gen"])
        _self_check(mfile, at + ".gen", e["gen"], sensor)
        if ("default" in e) == ("build" in e):
            _fail(mfile, at, "exactly one of default and build is needed")
        if "default" in e:
            _str(mfile, at + ".default", e["default"])
        elif not (isinstance(e["build"], (str, dict)) and e["build"]):
            _fail(mfile, at + ".build", "expected a name or a mapping, got %r" % (e["build"],))
        if "required_params" in e:
            _str_list(mfile, at + ".required_params", e["required_params"])
        if "extra_defaults" in e:
            _check_extra_defaults(e["extra_defaults"], mfile, at + ".extra_defaults", "default" in e)
        if "from_profile" in e:
            fp = e["from_profile"]
            if not isinstance(fp, dict) or not fp:
                _fail(mfile, at + ".from_profile", "expected a mapping {config key: profile field}, got %r" % (fp,))
            for k, v in fp.items():
                w = "%s.from_profile.%s" % (at, k)
                _str(mfile, w, v)
                _profile_ref(mfile, w, v, sensor, legacy)
        if "derive" in e:
            _check_derive(e["derive"], mfile, at + ".derive", sensor, legacy)


def _check_extra_defaults(blocks, mfile, at, has_default):
    """extra_defaults: [{when, values: {key: value}}] (module docstring); a key is in one block only."""
    if not has_default:
        _fail(mfile, at, "only for an entry with a default file (its keys are added to that file's); a build: entry "
                         "writes its whole file")
    if not isinstance(blocks, list) or not blocks:
        _fail(mfile, at, "expected a non-empty list of {when: {kinematics: [...]}, values: {<key>: <value>}}, got %r"
              % (blocks,))
    seen = {}
    for i, b in enumerate(blocks):
        w = "%s[%d]" % (at, i)
        if not isinstance(b, dict):
            _fail(mfile, w, "expected {when: {kinematics: [...]}, values: {<key>: <value>}}, got %r" % (b,))
        for k in b:
            if k not in EXTRA_DEFAULTS_KEYS:
                _fail(mfile, "%s.%s" % (w, k), "unknown field (known: %s)" % ", ".join(EXTRA_DEFAULTS_KEYS))
        for k in EXTRA_DEFAULTS_KEYS:
            if k not in b:
                _fail(mfile, "%s.%s" % (w, k), "missing required field")
        check_when(mfile, w + ".when", b["when"])
        values = b["values"]
        if not isinstance(values, dict) or not values:
            _fail(mfile, w + ".values", "expected a non-empty mapping {<config key>: <value>}, got %r" % (values,))
        for k in values:
            _str(mfile, "%s.values" % w, k)
            if k in seen:
                _fail(mfile, "%s.values.%s" % (w, k), "also in extra_defaults[%d]; a key is in one block only" % seen[k])
            seen[k] = i


def _profile_ref(mfile, w, v, sensor, legacy):
    if v.startswith("sensors.") and not legacy:
        _fail(mfile, w, "%s: a description may not name a sensor instance; take the value by slot "
                        "(sensor_mount(slot), sensor_params(slot), imu_extrinsics(slot=imu))" % v)
    if v.startswith("self.") and not sensor:
        _fail(mfile, w, "%s: self.* (the instance's own fields) is only for role sensor" % v)


def _check_derive(d, mfile, at, sensor, legacy):
    """The shape of the entries, then their names and parameters against derive.DERIVES."""
    if not isinstance(d, list) or not d:
        _fail(mfile, at, "expected a non-empty list of names or {name: {params}}, got %r" % (d,))
    for i, e in enumerate(d):
        w = "%s[%d]" % (at, i)
        if isinstance(e, str) and e:
            continue
        if not (isinstance(e, dict) and len(e) == 1):
            _fail(mfile, w, "expected a name or a one-key mapping {name: {params}}, got %r" % (e,))
        (nm, params), = e.items()
        if not isinstance(nm, str) or not nm or not isinstance(params, dict):
            _fail(mfile, w, "expected {name: {params}}, got %r" % (e,))
        for s in _walk_strings(params):
            _profile_ref(mfile, "%s.%s" % (w, nm), s, sensor, legacy)
    for i, e in enumerate(d):
        check_entry(e, "%s: %s[%d]" % (mfile, at, i))


# --- one robot's view of a description ---

def resolve_when(m, robot):
    """A copy of the checked description m as this robot sees it (module docstring): inputs, outputs and observe
    entries whose `when` holds stay, without it (an input {source} alone becomes its source string); the others are
    left out, with every provides entry and observe entry (by source or by provided port) whose output that leaves
    out. Not changed: config (the extra_defaults blocks are for assemble._entry_config) and the loader's markers."""
    out = dict(m)
    dropped = set()                      # "<node>/<output>" a `when` leaves out
    nodes = []
    for n in m.get("nodes") or []:
        n2 = dict(n)
        if "outputs" in n:
            outs = []
            for o in n["outputs"]:
                if isinstance(o, dict):
                    if not when_holds(o["when"], robot):
                        dropped.add("%s/%s" % (n["id"], o["name"]))
                        continue
                    o = o["name"]
                outs.append(o)
            n2["outputs"] = outs
        if "inputs" in n:
            inputs = {}
            for k, v in n["inputs"].items():
                if isinstance(v, dict) and "when" in v:
                    if not when_holds(v["when"], robot):
                        continue
                    v = {kk: x for kk, x in v.items() if kk != "when"}
                    if set(v) == {"source"}:
                        v = v["source"]
                inputs[k] = v
            n2["inputs"] = inputs
            if not inputs:
                del n2["inputs"]
        nodes.append(n2)
    if "nodes" in m:
        out["nodes"] = nodes
    provides = m.get("provides") or {}
    if "provides" in m:
        out["provides"] = {p: e for p, e in provides.items() if e["from"] not in dropped}
    if "observe" in m:
        observe = {}
        for k, v in m["observe"].items():
            if isinstance(v, dict):
                if not when_holds(v["when"], robot):
                    continue
                v = v["from"]
            if (provides[v]["from"] if v in provides else v) not in dropped:
                observe[k] = v
        out["observe"] = observe
    return out


# --- legacy driver descriptions (spec 8.4) ---

def module_from_driver(d, dfile, root, instance, node_id):
    """A robots/_drivers/<name>.yaml as a module. The node block is the driver's `node`, checked by
    render_dataflow._node_block; its placeholders stay (@GEN@ ...) for the assembler to fill."""
    kind = d.get("kind")
    if kind not in _DRIVER_GEN:
        _fail(dfile, "kind", "expected one of %s, got %r" % (", ".join(_DRIVER_GEN), kind))
    if not isinstance(d.get("node"), dict):
        _fail(dfile, "node", "missing required field")
    ph = {p: "__PH_%s__" % p.strip("@") for p in PLACEHOLDER_RE.findall(json.dumps(d["node"]))}
    block = _node_block(kind, d, dfile, node_id, ph)
    node = _restore(block)
    outs = node.get("outputs", [])

    def need(out):
        if out not in outs:
            _fail(dfile, "node.outputs", "a %s driver outputs %s, got %r" % (kind, out, outs))

    if kind == "chassis":
        need("state")
        provides = {"chassis.state": {"from": "%s/state" % node_id, "type": "chassis.state/v1"}}
        if "odom" in outs:   # its type: the driver's odom_type (schema.ODOM_TYPES), odom.wheel/v1 when left out
            provides["chassis.odom"] = {"from": "%s/odom" % node_id, "type": d.get("odom_type", "odom.wheel/v1")}
        elif "odom_type" in d:
            _fail(dfile, "odom_type", "%s: the driver's node has no odom output (node.outputs: %r)"
                  % (d["odom_type"], outs))
        head = {"role": "chassis", "contract": {"chassis": int(d.get("chassis_contract_version", 1))}}
    elif kind == "lidar":
        need("pointcloud")
        pf = d.get("point_format")
        if not isinstance(pf, str) or not pf:
            _fail(dfile, "point_format", "missing (the type of the pointcloud output)")
        provides = {"cloud": {"from": "%s/pointcloud" % node_id, "type": "cloud.%s/v1" % pf}}
        if "imu" in outs:
            provides["imu"] = {"from": "%s/imu" % node_id, "type": "imu/v1"}
        head = {"role": "sensor", "kind": "lidar3d", "contract": {"sensor": 1}}
    else:
        need("imu")
        provides = {"imu": {"from": "%s/imu" % node_id, "type": "imu/v1"}}
        head = {"role": "sensor", "kind": "imu", "contract": {"sensor": 1}}
    m = {"module": d.get("name", instance), **head, "flows": list(FLOWS), "provides": provides, "nodes": [node]}
    cfg = d.get("config")
    if isinstance(cfg, dict):
        e = {"node": node_id, "gen": _DRIVER_GEN[kind]}
        for k in ("default", "from_profile", "required_params"):
            if k in cfg:
                e[k] = copy.deepcopy(cfg[k])
        m["config"] = {kind: e}
    if "double" in d:
        m["double"] = copy.deepcopy(d["double"])
    m.update(_file=dfile, _root=root, _legacy=True, _instance=instance, _driver=d)
    return m


def _restore(v):
    if isinstance(v, str):
        return _PH.sub(lambda g: "@%s@" % g.group(1), v)
    if isinstance(v, dict):
        return {k: _restore(x) for k, x in v.items()}
    if isinstance(v, list):
        return [_restore(x) for x in v]
    return v
