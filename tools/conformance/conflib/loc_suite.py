"""L1-loc (spec 11.2, docs/LOCALIZATION_CONTRACT.md; nav modules P2): a recorded sensor stream replayed into the
robot's localization module alone, its outputs judged against the localization contract (loc_checks.judge_loc).

The module runs only when its description has replay: {dataset: <file>}: the file relative to the module's package
(or the tree), else $NAV_DATASETS/<its basename>. The dataset is a navrec v1 recording (navrec.py) with the port
scan (scan.sensor/v1), optionally odom (odom.wheel/v2) and truth (pose.map_base/v1); make_dataset.py makes one in the
simulator. The dataflow conf-<robot_id>-l1loc: replay (the recording, live stamps), the module (assemble_sim.
expand_module: sensor.lidar2d.scan, chassis.odom, sim.truth from the replay, task.initialpose from loc_driver),
loc_driver (three initial poses, driver_plan: the truth 0.5 s into the data, then at 1/3 and 2/3 of it the truth
plus LIMITS reloc_near / reloc_far -- a wrong guess the module must relocalize from (nav modules P3); the site's start
pose instead of the truth without one) and a recorder of everything the judgement needs (<work>/l1loc/l1loc_rec.navrec). A missing or wrong
dataset is an EnvError (exit 2), not a FAIL."""
import json
import math
import os
import time

import yaml

from conflib import dora_util
from conflib.loc_checks import LIMITS, LOC_IDS, judge_loc, wrap
from conflib.report import CheckResult, EnvError

CONF_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NODES = os.path.join(CONF_DIR, "nodes")
DELAY_S = 3.0          # the replay waits this long: the module under test starts
TAIL_S = 3.0           # after the last record: loc.lost looks at what the module says once the scans stop
TYPES = {"scan": "scan.sensor/v1", "odom": "odom.wheel/v2", "truth": "pose.map_base/v1"}
START_GRACE_S = 60.0   # beyond the data's own length: how long the replay may take to finish (a slow-starting module)
MIN_SCAN_FRACTION = 0.95   # of the dataset's scans that must reach the recorder (a rare dropped message is no error)


def wait_for_done(path, deadline_s, poll_s=0.5, clock=time.monotonic, sleep=time.sleep):
    """True once the recording at path has the replay's done record, False when deadline_s passes first. The file is
    being written (the recorder flushes every second); a partial last record is skipped (navrec.read_records)."""
    from navrec import read_records
    t0 = clock()
    while True:
        try:
            if any(r.name == "done" for r in read_records(path)[1]):
                return True
        except (OSError, ValueError):
            pass
        if clock() - t0 >= deadline_s:
            return False
        sleep(poll_s)


def check_replayed(dataset_scans, recorded_scans, path):
    """EnvError when fewer than MIN_SCAN_FRACTION of the dataset's scans reached the recorder: the replay was cut short,
    and the loc.* results would judge a different stream."""
    if recorded_scans < MIN_SCAN_FRACTION * dataset_scans:
        raise EnvError("L1-loc: only %d of %d scans of %s were replayed; the run was cut short (no verdict)"
                       % (recorded_scans, dataset_scans, path))


def dataset_path(loc, site_d=None):
    """The dataset file of module loc's replay: (path or None, the places looked). A site that names a dataset for the
    module (site.yaml replay.<module>, nav modules P4) gives the only place: its file, or nothing -- never the module's
    own dataset, which belongs to whatever site it was recorded at."""
    given = ((site_d or {}).get("replay") or {}).get(loc.get("module"))
    if given:
        return (given if os.path.isfile(given) else None), [given]
    rel = (loc.get("replay") or {}).get("dataset")
    if not rel:
        return None, []
    places = [os.path.join(loc.get("_root") or "", rel)]
    if os.environ.get("NAV_DATASETS"):
        places.append(os.path.join(os.environ["NAV_DATASETS"], os.path.basename(rel)))
    return next((p for p in places if os.path.isfile(p)), None), places


def read_dataset(path):
    """(records, {port: type}, meta) of a navrec dataset with a scan port; EnvError naming what is wrong (Review Focus 3)."""
    from navrec import read_records
    try:
        meta, recs = read_records(path)
    except (OSError, ValueError) as e:
        raise EnvError("L1-loc: %s is not a navrec v1 recording: %s" % (path, e))
    ports = dict(meta.get("ports") or {})
    if "scan" not in ports or not any(r.name == "scan" for r in recs):
        raise EnvError("L1-loc: %s has no port scan (ports: %s); the module needs scan.sensor/v1 scans"
                       % (path, ", ".join(sorted(ports)) or "none"))
    for port, want in TYPES.items():
        if port in ports and ports[port] not in (None, want):
            raise EnvError("L1-loc: %s: port %s is %s, expected %s" % (path, port, ports[port], want))
    return recs, {p: TYPES[p] for p in TYPES if p in ports}, meta


def recorded_elsewhere(meta, robot, site, path):
    """Why the dataset at path, recorded for another robot or site, is not replayed here, or None. make_dataset writes
    the robot and the site into the meta (P3, final review I3): the scans are that world's, the module would localize
    them against this site's map. A dataset without them (older, or another recorder's) is replayed as before."""
    for key, here in (("site", site), ("robot", robot)):
        there = meta.get(key)
        if there is not None and there != here:
            return ("%s was recorded for %s %s, this run is %s %s: L1-loc replays a dataset only for the robot and the "
                    "site it was recorded for (make_dataset.py --robot %s --site %s makes one here)"
                    % (path, key, there, key, here, robot, site))
    return None


DATASET_PORTS = {"sensor.lidar2d.scan": "scan", "chassis.odom": "odom", "sim.truth": "truth"}


def check_module_needs(loc, ports, path, flow="nav"):
    """EnvError (before anything starts) when module loc has a required input in this flow that the replay cannot feed:
    a port the dataset lacks (scan / odom / truth), or a port no replay gives (only those and task.initialpose)."""
    for node in loc.get("nodes") or []:
        for name, v in (node.get("inputs") or {}).items():
            if not isinstance(v, dict) or "port" not in v or v.get("optional") or flow not in v.get("flows", [flow]):
                continue
            port = v["port"]
            if port == "task.initialpose":
                continue
            if port not in DATASET_PORTS:
                raise EnvError("L1-loc: %s.%s needs %s; a replay gives only %s and task.initialpose"
                               % (node["id"], name, port, ", ".join(sorted(DATASET_PORTS))))
            if DATASET_PORTS[port] not in ports:
                raise EnvError("L1-loc: %s has no port %s, which %s.%s needs (%s)"
                               % (path, DATASET_PORTS[port], node["id"], name, port))


def _pose_of(rec):
    m = json.loads(bytes(rec.data).decode())
    q = m["pose"]["orientation"]
    return [m["pose"]["position"]["x"], m["pose"]["position"]["y"], 2 * math.atan2(q["z"], q["w"])]


def driver_plan(recs, site, limits=None):
    """The three initial poses [{"t", "pose", "kind"}] (t after loc_driver's start = the replay's start + DELAY_S):
    "start" 0.5 s into the data, the recorded truth there; "near" at 1/3 and "far" at 2/3 of the data, the truth there
    plus limits reloc_near / reloc_far ((dx m, dy m, dyaw deg) in the site's frame). Without truth the site's start
    pose stands in for it."""
    lim = dict(LIMITS, **(limits or {}))
    t0, t1 = recs[0].t, recs[-1].t
    truth = [r for r in recs if r.name == "truth"]

    def pose_near(t):
        if not truth:
            sp = site["start_pose"]
            return [sp["x"], sp["y"], math.radians(sp["yaw_deg"])]
        return _pose_of(min(truth, key=lambda r: abs(r.t - t)))

    def off(pose, d):
        return [pose[0] + d[0], pose[1] + d[1], wrap(pose[2] + math.radians(d[2]))]
    a, b, c = t0 + 0.5, t0 + (t1 - t0) / 3, t0 + 2 * (t1 - t0) / 3
    return [{"t": DELAY_S + (a - t0), "pose": pose_near(a), "kind": "start"},
            {"t": DELAY_S + (b - t0), "pose": off(pose_near(b), lim["reloc_near"]), "kind": "near"},
            {"t": DELAY_S + (c - t0), "pose": off(pose_near(c), lim["reloc_far"]), "kind": "far"}]


def l1loc_dataflow(layout, robot, site, loc, dataset, ports, plan, work, core, gen):
    from profile_lib.assemble_sim import expand_module, nav_subst
    from profile_lib.wiring import Port
    table = {"task.initialpose": Port("loc_driver/initialpose", "initialpose/v1", "loc_driver"),
             "sensor.lidar2d.scan": Port("replay/scan", TYPES["scan"], "replay")}
    if "odom" in ports:
        table["chassis.odom"] = Port("replay/odom", TYPES["odom"], "replay")
    if "truth" in ports:
        table["sim.truth"] = Port("replay/truth", TYPES["truth"], "replay")
    mod = expand_module(layout, robot, loc, table, gen, "nav", core, nav_subst(robot, site, [loc]))   # as L2 (P3)
    prov = loc["provides"]
    rec_in = {"pose": prov["localization.pose"]["from"], "trust": prov["localization.trust"]["from"],
              "state": prov["localization.state"]["from"], "scan": "replay/scan", "initialpose": "loc_driver/initialpose",
              "done": "replay/done", "flush": "dora/timer/millis/500"}
    if "truth" in ports:
        rec_in["truth"] = "replay/truth"
    nodes = [{"id": "replay", "path": os.path.join(NODES, "replay.py"),
              "env": {"NAVREC_IN": dataset, "NAVREC_DELAY_S": str(DELAY_S), "NAVREC_TYPES": json.dumps(ports)},
              "inputs": {"tick": "dora/timer/millis/5"}, "outputs": sorted(ports) + ["done"]}] + mod + [
        {"id": "loc_driver", "path": os.path.join(NODES, "loc_driver.py"), "env": {"LOC_DRIVER_PLAN": json.dumps(plan)},
         "inputs": {"tick": "dora/timer/millis/50"}, "outputs": ["initialpose"]},
        {"id": "l1loc_rec", "path": os.path.join(NODES, "recorder.py"),
         "env": {"NAVREC_OUT": os.path.join(work, "l1loc_rec.navrec"), "NAVREC_UNRECORDED": "flush",
                 "NAVREC_TYPES": json.dumps({"pose": "pose.map_base/v1", "trust": "loc.trust/v1", "state": "loc.state/v1",
                                             "scan": TYPES["scan"], "initialpose": "initialpose/v1",
                                             "truth": TYPES["truth"]})},
         "inputs": rec_in}]
    return {"nodes": nodes}


def judge_recording(path):
    """judge_loc over the run's recording: the module's outputs, the scan window, the initial poses, the truth."""
    from navrec import read_records
    _, recs = read_records(path)
    outs = [(r.t, r.name, r.data) for r in recs if r.name in ("pose", "trust", "state")]
    scans = [r.t for r in recs if r.name == "scan"]
    plan = [r.t for r in recs if r.name == "initialpose"]
    truth = [(r.t, *_pose_of(r)) for r in recs if r.name == "truth"]
    if not scans:
        raise EnvError("L1-loc: no scan reached the module in %s (did the replay run?)" % path)
    return judge_loc(outs, truth, plan, (scans[0], scans[-1]))


def _module(repo, robot, site):
    """(layout, robot dict, site dict, the localization module of the nav flow or None)."""
    from profile_lib.assemble import plan as make_plan
    from profile_lib.layout import as_layout
    from render import load_profiles
    layout = as_layout(repo)
    robot_d, site_d = load_profiles(layout, robot, site)
    return layout, robot_d, site_d, dict(make_plan(robot_d, layout, "nav").chosen).get("localization")


def check_dataset(repo, robot, site):
    """The dataset of the robot's localization module (None when it has no replay:); EnvError when it is not there
    (run.run_level1 asks before the chassis suite runs; P2 minor 13)."""
    repo, _, site_d, loc = _module(repo, robot, site)          # repo: the layout (as_layout)
    if loc is None or not loc.get("replay"):
        return None
    path, places = dataset_path(loc, site_d)
    if path is None and loc["module"] in site_d["replay"]:
        pkgs = "".join(" --package %s" % p for p in repo.packages)   # this run's packages (the site may be one's)
        raise EnvError("L1-loc: the dataset %s that sites/%s/site.yaml gives module %s (replay.%s) is not there; make "
                       "one with tools/conformance/make_dataset.py --robot %s --site %s%s --out %s"
                       % (places[0], site, loc["module"], loc["module"], robot, site, pkgs, places[0]))
    if path is None:
        raise EnvError("L1-loc: the dataset %s of module %s is not there (looked in %s); make one with "
                       "tools/conformance/make_dataset.py" % (loc["replay"].get("dataset"), loc["module"], ", ".join(places)))
    return path


def run_loc(repo, robot, site, work):
    """The loc.* results (level 1) of the robot's localization module, [] when its description has no replay:."""
    from conflib.sim_suite import _profile
    layout, robot_d, site_d, loc = _module(repo, robot, site)
    path = check_dataset(layout, robot, site)
    if path is None:
        return []
    recs, ports, meta = read_dataset(path)
    elsewhere = recorded_elsewhere(meta, robot, site, path)
    if elsewhere:
        return [CheckResult(i, 1, "L1-loc: the replay of module %s's dataset" % loc["module"], "SKIP", elsewhere)
                for i in LOC_IDS]
    check_module_needs(loc, ports, path)
    wd = os.path.join(os.path.abspath(str(work)), "l1loc")
    os.makedirs(wd, exist_ok=True)
    _profile(layout, robot, site, wd)                       # the module's config in <wd>/gen
    core = os.path.abspath(os.path.expanduser(os.environ.get("DORA_NAV") or layout.core))
    rec_path = os.path.join(wd, "l1loc_rec.navrec")
    if os.path.exists(rec_path):
        os.remove(rec_path)
    from profile_lib.schema import ProfileError
    try:
        flow = l1loc_dataflow(layout, robot_d, site_d, loc, os.path.abspath(path), ports, driver_plan(recs, site_d), wd,
                              core, os.path.join(wd, "gen"))
    except ProfileError as e:   # the module cannot be wired to this replay: an environment problem, not a verdict
        raise EnvError("L1-loc: %s cannot run on %s: %s" % (loc["module"], path, e))
    yml = os.path.join(wd, "conf_l1loc.yml")
    with open(yml, "w") as f:
        f.write("# conformance L1-loc (tools/conformance/conflib/loc_suite.py); generated, do not edit\n")
        yaml.safe_dump(flow, f, sort_keys=False, default_flow_style=False)
    name = "conf-%s-l1loc" % robot_d["robot_id"]
    dora_util.start(yml, name, wd)
    try:
        finished = wait_for_done(rec_path, DELAY_S + (recs[-1].t - recs[0].t) + START_GRACE_S)
        if finished:
            time.sleep(TAIL_S)          # loc.lost: what the module says once the scans have stopped
    finally:
        dora_util.stop(name)
    if not finished:
        raise EnvError("L1-loc: the replay of %s did not finish within %.0f s (no verdict)"
                       % (path, DELAY_S + (recs[-1].t - recs[0].t) + START_GRACE_S))
    from navrec import read_records
    check_replayed(sum(r.name == "scan" for r in recs), sum(r.name == "scan" for r in read_records(rec_path)[1]), path)
    return judge_recording(rec_path)
