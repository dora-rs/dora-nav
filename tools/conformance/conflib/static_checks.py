"""L0: static checks of a robot's profile, kit and generated configs. Nothing here touches a robot, the repo's
apps/<apps_dir>/ or the caller's environment: the full render is made in memory, the configs-only render goes to
<work>/gen."""
import hashlib
import json
import os
import shutil
import subprocess
import sys

from conflib.kit import KitError, load_double, load_kit, missing_events
from conflib.report import CheckResult, EnvError

MODEL_MAX_BYTES = 4 * 1024 * 1024
MODEL_EXTS = (".stl", ".obj", ".glb")
STOP_ZONE_MIN_POINTS = 3
GOLDEN_TESTS = ("tools/profile/tests/test_golden_configs.py", "tools/profile/tests/test_golden_dataflow.py")


def check_work_dir(repo, work):
    """EnvError when work is <repo>/apps or inside it: run_static clears <work>/gen and must never touch apps/."""
    apps = os.path.realpath(os.path.join(str(repo), "apps"))
    w = os.path.realpath(str(work))
    if w == apps or w.startswith(apps + os.sep):
        raise EnvError("--work %s is inside %s: the conformance run never writes into apps/" % (work, apps))


def _r(cid, result, evidence=None, clause="L0"):
    return CheckResult(cid, 0, clause, result, evidence)


def _guard(cid, fn):
    """fn() returns a CheckResult; an unexpected exception is a FAIL carrying its text, never a crash."""
    try:
        return fn()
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


def _check_rpp(pp):
    cid = "static.rpp_safety"
    bad = []
    if not pp.get("use_collision_detection"):
        bad.append("use_collision_detection is not true")
    zone = pp.get("stop_zone")
    if not isinstance(zone, list) or len(zone) < STOP_ZONE_MIN_POINTS:
        bad.append("stop_zone needs at least %d points" % STOP_ZONE_MIN_POINTS)
    for k in ("path_timeout_s", "scan_timeout_s", "pose_timeout_s"):
        v = pp.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not v > 0:
            bad.append("%s must be > 0 (is %r)" % (k, v))
    return _r(cid, "FAIL", "; ".join(bad)) if bad else _r(cid, "PASS", "collision detection on, stop zone and timeouts set")


def _check_golden(repo, golden):
    p = subprocess.run([sys.executable, "-m", "pytest", "-q"] + list(GOLDEN_TESTS), cwd=str(repo),
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    tail = " ".join(p.stdout.strip().splitlines()[-1:])
    return _r("static.golden", "PASS" if p.returncode == 0 else "FAIL", tail or "exit %d" % p.returncode)


def run_static(repo, robot, site, work):
    """L0 results (all level 0). Never raises on a broken profile: static.profile FAILs with the error and the
    checks that need a loaded profile are left out."""
    from profile_lib.render_dataflow import check_names, load_drivers
    from profile_lib.schema import ProfileError
    from render import declared_env, load_profiles, render_outputs, write_outputs

    repo = os.path.abspath(str(repo))
    check_work_dir(repo, work)
    env = declared_env(None, {})   # clean: L0 never depends on the caller's shell
    results = []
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

    gen = os.path.join(str(work), "gen")

    def render_configs():
        shutil.rmtree(gen, ignore_errors=True)
        out, files, _ = render_outputs(repo, robot, site, env, configs_only=True, out_dir=gen)
        write_outputs(out, files)
        return _r("static.configs", "PASS", "%d files in %s" % (len(files), out))
    configs = _guard("static.configs", render_configs)
    results.append(configs)

    def impl():
        todo = [d["name"] for d, _ in drivers.values() if not d.get("implemented")]
        return _r("static.drivers_implemented", "FAIL", "not implemented: " + ", ".join(todo)) if todo else \
            _r("static.drivers_implemented", "PASS", ", ".join(d["name"] for d, _ in drivers.values()))
    results.append(_guard("static.drivers_implemented", impl))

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
        miss = missing_events(double, kit["exceptions"] if kit else [])
        if miss:
            return _r("static.double", "FAIL", "double lacks events: " + ", ".join(miss))
        return _r("static.double", "PASS", "events " + ", ".join(sorted(double["events"])))
    results.append(_guard("static.double", double_check))

    if configs.result == "PASS":
        def with_bridge(cid, fn):
            def go():
                return fn(_load_json(os.path.join(gen, "bridge.json")))
            return _guard(cid, go)
        results.append(with_bridge("static.model", _check_model))
        results.append(_guard("static.rpp_safety", lambda: _check_rpp(_load_json(os.path.join(gen, "pure_pursuit.json")))))
        results.append(with_bridge("static.bridge_identity", lambda b: _check_bridge_identity(b, robot_d)))
    else:
        for cid in ("static.model", "static.rpp_safety", "static.bridge_identity"):
            results.append(_r(cid, "SKIP", "static.configs failed"))

    if os.path.isdir(os.path.join(repo, "tests", "golden", robot)):
        results.append(_guard("static.golden", lambda: _check_golden(repo, robot)))
    return results
