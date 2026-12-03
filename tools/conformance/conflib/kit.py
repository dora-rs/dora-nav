"""robots/<robot>/kit.yaml and the chassis driver's `double:` section (shape checks only)."""
import os

import yaml

from profile_lib.modules import sim_only
from profile_lib.schema import _find_duplicate

EVENTS = ("base_silent", "rc_override", "base_fault")
OPTIONAL_EVENTS = ("rc_override", "base_fault")
NOT_READY = ("no_feedback", "low_battery")
REQUIRES = ("vcan0",)
CLAIMS = (0, 1, 2, 4)              # the levels a kit can claim: L3 (replay) is optional and no step towards L4
# The only checks an approved exception can turn into EXEMPT (docs/ROBOT_KIT.md "例外怎么提"): the C7 events the
# hardware may lack (no remote, no fault report; the double then declares no such event, C7.<event> is SKIP) and
# C10.not_ready (chassis_suite: the SKIP when the double declares no not_ready state at all). C10.<name> of a declared
# state is a judgement of the driver (chassis_checks.judge_not_ready), never exempt; base_silent never.
EXEMPTABLE = frozenset({"C7.rc_override", "C7.base_fault", "C10.not_ready"})


class KitError(Exception):
    """Message format: "<file>: <field>: <reason>"."""


def _fail(file, field, reason):
    raise KitError("%s: %s: %s" % (file, field, reason))


def _is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _mapping(file, field, v, allowed, required=()):
    if not isinstance(v, dict):
        _fail(file, field, "must be a mapping")
    for k in v:
        if k not in allowed:
            _fail(file, "%s.%s" % (field, k) if field else str(k), "unknown field")
    for k in required:
        if k not in v:
            _fail(file, "%s.%s" % (field, k) if field else k, "missing required field")
    return v


def _str_list(file, field, v, allowed=None):
    if not isinstance(v, list):
        _fail(file, field, "must be a list")
    for i, x in enumerate(v):
        if not isinstance(x, str):
            _fail(file, "%s[%d]" % (field, i), "must be a string")
        if allowed is not None and x not in allowed:
            _fail(file, field, "unknown value %r (allowed: %s)" % (x, ", ".join(allowed)))
    return list(v)


def _layout_of(repo):
    """repo as a profile_lib Layout (a plain path: the tree alone)."""
    from profile_lib.layout import as_layout
    return as_layout(repo)


def stack_choices(repo):
    """The values kit.yaml's `stack` takes: "lio3d" (the old value) and the name of every module with role
    localization (or `also` localization) in modules/_catalog of the tree and of each package, sorted, except the
    sim-only ones (sim_truth: profile_lib.modules.sim_only, nav modules P2). The stack is shown in reports; it changes
    no render."""
    out = {"lio3d"}
    for root in _layout_of(repo).roots():
        cat = os.path.join(root, "modules", "_catalog")
        for f in sorted(os.listdir(cat)) if os.path.isdir(cat) else []:
            if not f.endswith(".yaml"):
                continue
            try:
                with open(os.path.join(cat, f)) as fh:
                    m = yaml.safe_load(fh)
            except (OSError, yaml.YAMLError):
                continue
            if isinstance(m, dict) and m.get("module") == f[:-5] and (
                    m.get("role") == "localization" or "localization" in (m.get("also") if isinstance(m.get("also"), list) else [])) \
                    and not sim_only(m):
                out.add(f[:-5])
    return sorted(out)


def load_kit(repo, robot):
    path = _layout_of(repo).kit(robot)        # next to the robot's robot.yaml: in a robot package or the tree
    try:
        with open(path) as f:
            text = f.read()
        dup = _find_duplicate(yaml.compose(text, Loader=yaml.SafeLoader))
        if dup:
            _fail(path, dup, "duplicate key")
        data = yaml.safe_load(text)
    except (OSError, yaml.YAMLError) as e:
        raise KitError("%s: -: cannot read: %s" % (path, e))
    _mapping(path, "", data, ("kit_version", "robot", "stack", "claims", "live", "exceptions"),
             ("kit_version", "robot", "stack", "claims"))
    if not _is_int(data["kit_version"]) or data["kit_version"] != 1:
        _fail(path, "kit_version", "must be 1")
    if data["robot"] != robot:
        _fail(path, "robot", "must equal the directory name %r" % robot)
    stack = data["stack"]
    choices = stack_choices(repo)
    if not isinstance(stack, str) or stack not in choices:
        _fail(path, "stack", 'must be "lio3d" or the name of a localization module (choose one of: %s)'
              % ", ".join(choices))
    if not _is_int(data["claims"]) or data["claims"] not in CLAIMS:
        _fail(path, "claims", "must be 0, 1, 2 or 4 (the level the kit asserts; L3 is no level a kit can claim)")
    live = _mapping(path, "live", data.get("live") or {}, ("max_goal_dist_m",))
    dist = live.get("max_goal_dist_m", 1.0)
    if not _is_num(dist) or dist <= 0:
        _fail(path, "live.max_goal_dist_m", "must be a number > 0")
    exceptions = data.get("exceptions")
    if exceptions is None:
        exceptions = []
    if not isinstance(exceptions, list):
        _fail(path, "exceptions", "must be a list")
    out = []
    for i, e in enumerate(exceptions):
        p = "exceptions[%d]" % i
        _mapping(path, p, e, ("check", "reason", "approved_by", "date"), ("check", "reason"))
        for k in ("check", "reason"):
            if not isinstance(e[k], str) or not e[k]:
                _fail(path, "%s.%s" % (p, k), "must be a non-empty string")
        if e["check"] not in EXEMPTABLE:
            _fail(path, "%s.check" % p, "%r cannot be exempted (only %s)" % (e["check"], ", ".join(sorted(EXEMPTABLE))))
        for k in ("approved_by", "date"):
            if e.get(k) is not None:
                if k == "date" and not isinstance(e[k], str):
                    e[k] = str(e[k])   # YAML reads 2026-11-25 as a date
                if not isinstance(e[k], str):
                    _fail(path, "%s.%s" % (p, k), "must be a string or null")
        out.append({"check": e["check"], "reason": e["reason"],
                    "approved_by": e.get("approved_by"), "date": e.get("date")})
    return {"kit_version": 1, "robot": robot, "stack": stack, "claims": data["claims"],
            "live": {"max_goal_dist_m": dist}, "exceptions": out}


def load_double(driver, driver_file):
    """Validate driver["double"] (shape only: `program` is not checked on disk). Returns it with defaults."""
    f = driver_file
    dbl = driver.get("double")
    if dbl is None:
        _fail(f, "double", "chassis driver has no double: section")
    _mapping(f, "double", dbl, ("program", "args", "bind", "requires", "events", "not_ready"),
             ("program", "events"))
    if not isinstance(dbl["program"], str) or not dbl["program"]:
        _fail(f, "double.program", "must be a non-empty path relative to the repo")
    args = dbl.get("args")
    args = [] if args is None else _str_list(f, "double.args", [str(a) if _is_num(a) else a for a in args]
                                            if isinstance(args, list) else args)
    bind = _mapping(f, "double.bind", dbl.get("bind") or {}, ("params",))
    params = bind.get("params")
    if params is None:
        params = {}
    if not isinstance(params, dict):
        _fail(f, "double.bind.params", "must be a mapping")
    requires = _str_list(f, "double.requires", dbl.get("requires") or [], REQUIRES)
    events = dbl["events"]
    if not isinstance(events, dict):
        _fail(f, "double.events", "must be a mapping of event name to reason")
    seen = {}
    for k, v in events.items():
        if k not in EVENTS:
            _fail(f, "double.events.%s" % k, "unknown event (allowed: %s)" % ", ".join(EVENTS))
        if not isinstance(v, str) or not v:
            _fail(f, "double.events.%s" % k, "must be a non-empty string")
        if v in seen:                  # C7 tells the events apart only by the reason the driver reports
            _fail(f, "double.events", "reason %r is declared for both %s and %s: each event needs its own reason"
                  % (v, seen[v], k))
        seen[v] = k
    not_ready = _str_list(f, "double.not_ready", dbl.get("not_ready") or [], NOT_READY)
    return {"program": dbl["program"], "args": args, "bind": {"params": dict(params)},
            "requires": requires, "events": dict(events), "not_ready": not_ready}


def missing_not_ready(double, exceptions):
    """["no_feedback"] when the double's not_ready lacks it, else []: every double can stop the base's reports
    (base_silent is mandatory), so C10 always has one state to test. An approved C10.not_ready exception waives it
    only when not_ready declares no state at all (P4); once any state is declared, no_feedback must be among them."""
    declared = double.get("not_ready") or []
    if "no_feedback" in declared:
        return []
    if not declared and any(e["check"] == "C10.not_ready" and e.get("approved_by") for e in exceptions):
        return []
    return ["no_feedback"]


def missing_events(double, exceptions):
    """base_silent is always required; the others unless an approved C7.<event> exception exists."""
    have = double.get("events", {})
    waived = {e["check"] for e in exceptions if e.get("approved_by")}
    need = ["base_silent"] + [ev for ev in OPTIONAL_EVENTS if "C7." + ev not in waived]
    return sorted(ev for ev in need if ev not in have)
