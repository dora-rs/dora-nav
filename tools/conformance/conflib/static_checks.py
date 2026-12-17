"""L0: static checks of a robot's profile, kit and generated configs. Nothing here touches a robot, the repo's
apps/<apps_dir>/ or the caller's environment: the full render is made in memory, the configs-only render goes to
<work>/gen. <work>/gen that cannot be written (not a directory, disk full, no permission) is an EnvError (exit 2),
never a FAIL: it says nothing about the kit."""
import glob
import hashlib
import json
import os
import shutil
import subprocess
import sys

import yaml

from conflib.kit import KitError, load_double, load_kit, missing_events, missing_not_ready
from conflib.report import CheckResult, EnvError

MODEL_MAX_BYTES = 4 * 1024 * 1024
MODEL_EXTS = (".stl", ".obj", ".glb")
STOP_ZONE_MIN_POINTS = 3
# static.golden: the golden tests of each robot that has tests/golden/<robot>/. A robot with that directory but no
# entry here FAILs (never runs another robot's tests in its place).
GOLDEN_TESTS = {
    "tracer_mini": ("tools/profile/tests/test_golden_configs.py", "tools/profile/tests/test_golden_dataflow.py"),
}


def check_work_dir(repo, work):
    """EnvError when work is <repo>/apps or inside it: run_static clears <work>/gen and must never touch apps/."""
    apps = os.path.realpath(os.path.join(str(repo), "apps"))
    w = os.path.realpath(str(work))
    if w == apps or w.startswith(apps + os.sep):
        raise EnvError("--work %s is inside %s: the conformance run never writes into apps/" % (work, apps))


def _walk_todo(node, path, out):
    """Dotted paths (list items as name[i]) of every string, and mapping key, that contains TODO."""
    if isinstance(node, dict):
        for k, v in node.items():
            p = "%s.%s" % (path, k) if path else str(k)
            if "TODO" in str(k) or isinstance(v, str) and "TODO" in v:
                out.append(p)
            _walk_todo(v, p, out)
    elif isinstance(node, list):
        for i, v in enumerate(node):
            p = "%s[%d]" % (path, i)
            if isinstance(v, str) and "TODO" in v:
                out.append(p)
            _walk_todo(v, p, out)


def todo_paths(repo, robot):
    """Fields still holding a TODO (the scaffold's placeholder, tools/conformance/new_kit.py) in robots/<robot>/robot.yaml
    (plain paths, e.g. kinematics.max_linear), robots/<robot>/kit.yaml ("kit.yaml:claims") and the drivers the profile
    names ("<driver>:node.path"), in file order. A file that is missing or is not YAML is skipped: loading it reports that."""
    def load(path):
        try:
            with open(path) as f:
                return yaml.safe_load(f)
        except (OSError, yaml.YAMLError):
            return None

    from profile_lib.layout import as_layout
    layout = as_layout(repo)
    robot_file, _ = layout.robot(robot)
    base = os.path.dirname(robot_file)          # robots/<robot>/ in a robot package or the tree
    robot_d = load(robot_file)
    found = []
    _walk_todo(robot_d, "", found)
    kit = []
    _walk_todo(load(os.path.join(base, "kit.yaml")), "", kit)
    found += ["kit.yaml:" + p for p in kit]
    names = []
    if isinstance(robot_d, dict):
        chassis = robot_d.get("chassis")
        sensors = robot_d.get("sensors")
        if isinstance(chassis, dict):
            names.append(chassis.get("driver"))
        if isinstance(sensors, dict):
            names += [s.get("driver") for s in sensors.values() if isinstance(s, dict)]
    for name in dict.fromkeys(n for n in names if isinstance(n, str) and "/" not in n and not n.startswith(".")):
        drv = []
        try:
            dpath, _ = layout.driver(name)
        except Exception:   # noqa: BLE001  (a package shadowing the tree: loading it reports that)
            continue
        _walk_todo(load(dpath), "", drv)
        found += ["%s:%s" % (name, p) for p in drv]
    return list(dict.fromkeys(found))


def _r(cid, result, evidence=None, clause="L0"):
    return CheckResult(cid, 0, clause, result, evidence)


def _guard(cid, fn):
    """fn() returns a CheckResult; an unexpected exception is a FAIL carrying its text, never a crash. An EnvError
    (e.g. <work> cannot be written) is no verdict on the kit: it passes through (run.py: exit 2)."""
    try:
        return fn()
    except EnvError:
        raise
    except Exception as e:   # noqa: BLE001
        return _r(cid, "FAIL", "%s: %s" % (type(e).__name__, e))


def _load_json(path):
    with open(path) as f:
        return json.load(f)


def _check_bridge_identity(bridge, robot):
    """bridge.json carries the profile's robot_id and footprint (design section 8, static mutation)."""
    want_id, want_fp = robot["robot_id"], robot["base"]["footprint"]
    if bridge.get("robot_id") != want_id:
        return _r("static.bridge_identity", "FAIL", "robot_id %r, profile has %r" % (bridge.get("robot_id"), want_id))
    fp = bridge.get("footprint")
    if fp != want_fp:
        return _r("static.bridge_identity", "FAIL", "footprint %r, profile has %r" % (fp, want_fp))
    return _r("static.bridge_identity", "PASS", "robot_id %s, %d footprint points" % (want_id, len(want_fp)))


def _check_model(bridge):
    cid = "static.model"
    if not bridge.get("robot_model"):
        return _r(cid, "PASS", "无模型")
    path = bridge.get("robot_model_file")
    if not path or not os.path.isfile(path):
        return _r(cid, "FAIL", "model file missing: %s" % path)
    ext = os.path.splitext(path)[1].lower()
    if ext not in MODEL_EXTS:
        return _r(cid, "FAIL", "extension %s, expected one of %s" % (ext, "/".join(MODEL_EXTS)))
    size = os.path.getsize(path)
    if size > MODEL_MAX_BYTES:
        return _r(cid, "FAIL", "%d bytes > %d" % (size, MODEL_MAX_BYTES))
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    if bridge.get("robot_model_sha256") != h.hexdigest():
        return _r(cid, "FAIL", "bridge.json sha256 %s != file %s" % (bridge.get("robot_model_sha256"), h.hexdigest()))
    return _r(cid, "PASS", "%s, %d bytes" % (os.path.basename(path), size))


def _gate_has_stop_zone(cmd_gate):
    if not isinstance(cmd_gate, dict):
        return False
    cm = cmd_gate.get("collision_monitor")
    if not isinstance(cm, dict) or not cm.get("enabled"):
        return False
    zones = cm.get("zones")
    if not isinstance(zones, list):
        return False
    return any(isinstance(z, dict) and z.get("action") == "stop" for z in zones)


def _check_rpp(pp, cmd_gate=None):
    cid = "static.rpp_safety"
    bad = []
    gate_stop = _gate_has_stop_zone(cmd_gate)
    if gate_stop:
        cm_to = (cmd_gate.get("collision_monitor") or {}).get("scan_timeout_s")
        if isinstance(cm_to, bool) or not isinstance(cm_to, (int, float)) or not cm_to > 0:
            bad.append("cmd_gate collision_monitor.scan_timeout_s must be > 0 (is %r)" % (cm_to,))
        required_timeouts = ("path_timeout_s", "pose_timeout_s")
    else:
        if not pp.get("use_collision_detection"):
            bad.append("use_collision_detection is not true")
        zone = pp.get("stop_zone")
        if not isinstance(zone, list) or len(zone) < STOP_ZONE_MIN_POINTS:
            bad.append("stop_zone needs at least %d points" % STOP_ZONE_MIN_POINTS)
        required_timeouts = ("path_timeout_s", "scan_timeout_s", "pose_timeout_s")
    for k in required_timeouts:
        v = pp.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not v > 0:
            bad.append("%s must be > 0 (is %r)" % (k, v))
    if bad:
        return _r(cid, "FAIL", "; ".join(bad))
    detail = ("cmd_gate collision_monitor stop active and timeouts set" if gate_stop
              else "collision detection on, stop zone and timeouts set")
    return _r(cid, "PASS", detail)


def _check_golden(repo, robot):
    tests = GOLDEN_TESTS.get(robot)
    if not tests:
        return _r("static.golden", "FAIL", "tests/golden/%s/ exists but no golden test is registered for %s "
                  "(GOLDEN_TESTS in tools/conformance/conflib/static_checks.py)" % (robot, robot))
    p = subprocess.run([sys.executable, "-m", "pytest", "-q"] + list(tests), cwd=str(repo),
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    tail = " ".join(p.stdout.strip().splitlines()[-1:])
    return _r("static.golden", "PASS" if p.returncode == 0 else "FAIL", tail or "exit %d" % p.returncode)


# --- the module checks (nav modules P1b): the profile's pipeline against the module descriptions, all three flows. All
# of it is the assembler's own machinery (assemble.plan / wiring / bundles); nothing here wires a port a second time.
FLOWS = ("nav", "localization", "mapping")
ARMED_INPUTS = ("cmd_vel", "arm", "estop")      # what no listening chassis may be given (design section 10)


def _plans(robot_d, repo):
    """{flow: assemble.Plan} of the profile in the three flows."""
    from profile_lib.assemble import plan
    p = plan(robot_d, repo, "nav")
    return {f: p if f == "nav" else p.for_flow(f) for f in FLOWS}


def _site_modules(p):
    """The chosen modules of a plan and its new-format sensors: what a site's resources are checked against."""
    return [m for _, m in p.chosen] + [m for m in p.sensors.values() if not m.get("_legacy")]


def _check_modules(repo, robot_d, site_d):
    """The chosen descriptions are valid (check_module: fields, the contract version the core supports), the slots
    they need are bound, and the site gives the resources they require (requires.site) in the flows with a site."""
    from profile_lib.bundles import resolve_site
    plans = _plans(robot_d, repo)
    seen = {}
    for flow, p in plans.items():
        for m in _site_modules(p) + ([p.chassis_module()] if p.has_chassis else []):
            seen.setdefault(m["module"], m)
        if flow != "mapping":
            resolve_site(site_d, "sites/%s/site.yaml" % site_d["site"], _site_modules(p), flow)

    def contract(m):
        c = m.get("contract") or {}
        return " ".join("%s %s" % kv for kv in sorted(c.items()))
    shown = ", ".join("%s (%s)" % (n, contract(m)) if contract(m) else n for n, m in sorted(seen.items()))
    return _r("static.modules", "PASS", "%d modules in 3 flows: %s; slots bound, site resources present"
              % (len(seen), shown))


def _check_types(repo, robot_d):
    """Every port input of every module of each flow resolves against the flow's ports with a type it accepts
    (wiring.resolve_inputs, the function the assembler wires with)."""
    from profile_lib.wiring import resolve_inputs
    counts = {}
    for flow, p in _plans(robot_d, repo).items():
        n = 0
        for m in p.modules() + [x for x in p.sensors.values() if not x.get("_legacy")]:
            for node in m["nodes"]:
                resolve_inputs(m, node, p.ports_for(m), flow)
                n += sum(1 for v in (node.get("inputs") or {}).values()
                         if isinstance(v, dict) and "port" in v and flow in v.get("flows", [flow]))
        counts[flow] = n
    return _r("static.types", "PASS", "checked %d port inputs (%s)"
              % (sum(counts.values()), ", ".join("%s %d" % kv for kv in counts.items())))


def _check_safety_wiring(repo, robot_d, site_d, work):
    """The three flows are rendered (assemble_dataflow runs wiring.check_safety on each); in localization and mapping
    the chassis node, when there is one, must have nothing but timers as inputs: no cmd_vel, arm or estop source."""
    from profile_lib.assemble import assemble_dataflow, pin_site_for
    chassis_id = robot_d["chassis"]["node_id"]
    done, errors = [], []
    for flow in FLOWS:
        try:
            site = None if flow == "mapping" else pin_site_for(robot_d, site_d, repo, ["nav"] if flow == "nav"
                                                               else ["nav", flow])
            text = assemble_dataflow(robot_d, site, repo, flow=flow,
                                     map_dir=os.path.join(os.path.abspath(str(work)), "map") if flow == "mapping"
                                     else None)
        except Exception as e:   # noqa: BLE001  (a ProfileError of the safety rules, or of the flow's wiring)
            errors.append("%s: %s" % (flow, str(e).replace("\n", " ")))
            continue
        if flow == "nav":
            done.append("nav: check_safety passed")
            continue
        node = next((n for n in yaml.safe_load(text)["nodes"] if n["id"] == chassis_id), None)
        if node is None:
            done.append("%s: no chassis node" % flow)
            continue
        inputs = node.get("inputs") or {}
        bad = [n for n, v in inputs.items() if n in ARMED_INPUTS
               or not str(v["source"] if isinstance(v, dict) else v).startswith("dora/")]
        if bad:
            errors.append("%s: the chassis %s listens only, but has the input%s %s (%s)" % (
                flow, chassis_id, "s" if len(bad) > 1 else "", ", ".join(bad), "/".join(ARMED_INPUTS)
                + " must have no source here"))
        else:
            done.append("%s: chassis %s listen-only (timer inputs %s; no cmd_vel / arm / estop source)"
                        % (flow, chassis_id, ", ".join(inputs) or "-"))
    if errors:
        return _r("static.safety_wiring", "FAIL", "; ".join(errors))
    return _r("static.safety_wiring", "PASS", "; ".join(done))


def _check_map_bundle(repo, robot_d, site_d):
    """Each map bundle the site gives for a resource type that a chosen module declares: `current` resolves to a
    version whose manifest and files check out (bundles.resolve_bundle)."""
    from profile_lib.assemble import _bundle_modules
    from profile_lib.bundles import LEGACY_KEYS, declared, resolve_bundle
    decl = declared(_bundle_modules(robot_d, repo, ["nav", "localization"]))
    found = []
    for t, (spec, _) in sorted(decl.items()):
        if t in site_d["map"] and t not in LEGACY_KEYS:
            where = "sites/%s/site.yaml: map.%s" % (site_d["site"], t)
            found.append("%s -> %s" % (t, os.path.basename(resolve_bundle(site_d["map"][t], spec, where, t))))
    if not found:
        return _r("static.map_bundle", "PASS", "没有地图包")
    return _r("static.map_bundle", "PASS", "%d map bundle%s: %s" % (len(found), "s" if len(found) > 1 else "",
                                                                    "; ".join(found)))


def _check_site_replay(repo, robot_d, site_d):
    """site.yaml replay: (nav modules P4) names an L1-loc dataset by module. An entry for the chosen localization
    module is used by L1-loc, so that module must replay (a replay: in its description); entries for other modules
    wait for a profile that chooses them."""
    from profile_lib.assemble import plan
    from profile_lib.schema import ProfileError
    loc = dict(plan(robot_d, repo, "nav").chosen).get("localization")
    name = loc["module"] if loc else None
    where = "sites/%s/site.yaml: replay" % site_d["site"]
    if name in site_d["replay"]:
        if not loc.get("replay"):
            return _r("static.site_replay", "FAIL", "%s.%s: module %s has no replay: in its description, L1-loc "
                                                    "never replays it" % (where, name, name))
        return _r("static.site_replay", "PASS", "%s -> %s" % (name, site_d["replay"][name]))
    def known(m):               # a module of this tree or its packages (a typo in a key shows here, not as a PASS)
        try:
            return os.path.exists(repo.module(m)[0])
        except ProfileError:   # found twice: it exists
            return True
    entries = ["%s%s" % (k, "" if known(k) else " (no such module here)") for k in sorted(site_d["replay"])]
    return _r("static.site_replay", "PASS", "no entry for %s; entries: %s"
              % (name or "a localization module", ", ".join(entries)))


def run_static(repo, robot, site, work):
    """L0 results (all level 0). Never raises on a broken profile: static.profile FAILs with the error and the
    checks that need a loaded profile are left out."""
    from profile_lib.render_dataflow import chassis_contract_version, check_names, load_drivers
    from profile_lib.schema import ProfileError
    from render import declared_env, load_profiles, render_outputs, write_outputs

    from profile_lib.layout import as_layout
    repo = as_layout(repo)         # the tree, and a robot package when there is one
    check_work_dir(repo, work)
    env = declared_env(None, {})   # clean: L0 never depends on the caller's shell
    results = []
    todo = todo_paths(repo, robot)   # a scaffolded profile: name the fields; the schema's own message may not say TODO
    if todo:
        return [_r("static.profile", "FAIL", "TODO left: %s -- fill them in robots/%s/robot.yaml, "
                   "robots/%s/kit.yaml and the new driver (docs/ROBOT_KIT.md)" % (", ".join(todo), robot, robot))]
    try:
        robot_d, site_d = load_profiles(repo, robot, site)
        check_names(robot_d)
        drivers = load_drivers(robot_d, repo)
    except Exception as e:   # noqa: BLE001  (ProfileError, or anything a TODO-filled profile trips over)
        msg = str(e).replace("\n", " ") if isinstance(e, ProfileError) else "%s: %s" % (type(e).__name__, e)
        return [_r("static.profile", "FAIL", msg)]
    results.append(_r("static.profile", "PASS", "robots/%s + sites/%s" % (robot, site)))

    def render_full():
        _, files, rid = render_outputs(repo, robot, site, env, configs_only=False)
        return _r("static.render", "PASS", "%d files in memory, render id %s" % (len(files), rid))
    results.append(_guard("static.render", render_full))

    def no_ros():
        from conflib.no_ros import evidence, scan_no_ros
        files = render_outputs(repo, robot, site, env, configs_only=False)[1]
        dataflow = yaml.safe_load(files[0][1])          # the dataflow is the first file of a full render
        caches = []
        for pkg in repo.packages:                       # the core's own cache legitimately names /opt/ros (Go2)
            for pat in ("build*", os.path.join("*", "build*")):       # top two levels
                caches += glob.glob(os.path.join(pkg, pat, "CMakeCache.txt"))
        bad, missing, nbin, nscr = scan_no_ros(dataflow, os.path.dirname(files[0][0]), sorted(caches))
        if bad:
            return _r("static.no_ros", "FAIL", "; ".join(bad))
        return _r("static.no_ros", "PASS", evidence(nbin, nscr, missing))
    results.append(_guard("static.no_ros", no_ros))
    results.append(_guard("static.modules", lambda: _check_modules(repo, robot_d, site_d)))
    results.append(_guard("static.types", lambda: _check_types(repo, robot_d)))
    results.append(_guard("static.safety_wiring", lambda: _check_safety_wiring(repo, robot_d, site_d, work)))
    results.append(_guard("static.map_bundle", lambda: _check_map_bundle(repo, robot_d, site_d)))
    if site_d["replay"]:      # only a site that names datasets has the check: no other robot's L0 count changes
        results.append(_guard("static.site_replay", lambda: _check_site_replay(repo, robot_d, site_d)))

    gen = os.path.join(str(work), "gen")

    def render_configs():
        shutil.rmtree(gen, ignore_errors=True)
        out, files, _ = render_outputs(repo, robot, site, env, configs_only=True, out_dir=gen)   # in memory
        try:
            write_outputs(out, files)
        except OSError as e:           # the work directory's problem, not the kit's
            where = " (%s)" % e.filename if e.filename and e.filename != out else ""
            raise EnvError("cannot write the generated configs to %s%s: %s" % (out, where, e.strerror or e))
        return _r("static.configs", "PASS", "%d files in %s" % (len(files), out))
    configs = _guard("static.configs", render_configs)
    results.append(configs)

    def impl():
        todo = [d["name"] for d, _ in drivers.values() if not d.get("implemented")]
        return _r("static.drivers_implemented", "FAIL", "not implemented: " + ", ".join(todo)) if todo else \
            _r("static.drivers_implemented", "PASS", ", ".join(d["name"] for d, _ in drivers.values()))
    results.append(_guard("static.drivers_implemented", impl))

    def contract():
        d, dfile = drivers["chassis"]
        version, declared = chassis_contract_version(d, dfile)   # an unknown version already failed static.profile
        outputs = list((d.get("node") or {}).get("outputs") or [])
        how = "declared" if declared else "not declared, read as %d: add chassis_contract_version: %d" % (version,
                                                                                                        version)
        if "state" not in outputs:
            return _r("static.chassis_contract", "FAIL", "%s: node.outputs %s has no state (docs/CHASSIS_CONTRACT.md "
                      "v%d: state is required, odom optional)" % (dfile, outputs, version))
        return _r("static.chassis_contract", "PASS", "%s v%d (%s); outputs state%s" % (
            d["name"], version, how, ", odom" if "odom" in outputs else " (no odom: optional)"))
    results.append(_guard("static.chassis_contract", contract))

    kit = None

    def kit_check():
        nonlocal kit
        try:
            kit = load_kit(repo, robot)
        except KitError as e:
            return _r("static.kit", "FAIL", str(e))
        return _r("static.kit", "PASS", "claims %d" % kit["claims"])
    results.append(_guard("static.kit", kit_check))

    def double_check():
        d, dfile = drivers["chassis"]
        try:
            double = load_double(d, dfile)
        except KitError as e:
            return _r("static.double", "FAIL", str(e))
        exceptions = kit["exceptions"] if kit else []
        bad = []
        miss = missing_events(double, exceptions)
        if miss:
            bad.append("double lacks events: " + ", ".join(miss))
        if missing_not_ready(double, exceptions):
            bad.append("double.not_ready lacks no_feedback (C10 needs it; an approved C10.not_ready exception waives "
                       "it only when not_ready declares nothing)")
        if bad:
            return _r("static.double", "FAIL", "; ".join(bad))
        return _r("static.double", "PASS", "events %s; not_ready %s" % (", ".join(sorted(double["events"])),
                                                                      ", ".join(double["not_ready"]) or "-"))
    results.append(_guard("static.double", double_check))

    if configs.result == "PASS":
        def with_bridge(cid, fn):
            def go():
                return fn(_load_json(os.path.join(gen, "bridge.json")))
            return _guard(cid, go)
        results.append(with_bridge("static.model", _check_model))
        gate_path = os.path.join(gen, "cmd_gate.json")
        results.append(_guard("static.rpp_safety", lambda: _check_rpp(
            _load_json(os.path.join(gen, "pure_pursuit.json")),
            _load_json(gate_path) if os.path.isfile(gate_path) else None)))
        results.append(with_bridge("static.bridge_identity", lambda b: _check_bridge_identity(b, robot_d)))
    else:
        for cid in ("static.model", "static.rpp_safety", "static.bridge_identity"):
            results.append(_r(cid, "SKIP", "static.configs failed"))

    if os.path.isdir(os.path.join(repo, "tests", "golden", robot)):
        results.append(_guard("static.golden", lambda: _check_golden(repo, robot)))
    return results
