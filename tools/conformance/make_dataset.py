#!/usr/bin/env python3
"""make_dataset.py -- a replay dataset for L1-loc, made in the simulator (nav modules P2, spec 11.2 / 12.3).

  make_dataset.py --robot R --site S [--package P ...] [--workspace W] --out FILE [--waypoints "x,y;x,y"]
                  [--final-yaw-deg D] [--seconds N]

Renders the robot's node configs (sim2d.json gets the 2D lidar and the wheel odometry its localization module runs on:
the description's sim:), then runs conf-<robot_id>-dataset: sim2d on the site's grid from its start pose, sim_tour
driving it around the waypoints (default: the site's test_goals, then back to the start pose) with the truth, and the
recorder writing FILE (navrec v1): scan (scan.sensor/v1), odom (odom.wheel/v2, when simulated) and truth
(pose.map_base/v1, sim2d's map_base). Stops when sim_tour is done (after turning to --final-yaw-deg when given) or
after --seconds (default 120). A tour that hit the world is an EnvError (exit 2; conflib/tour.py). Needs a running
dora coordinator and the built sim2d; never touches a car's dataflow."""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "tools", "profile"))

import yaml  # noqa: E402

from conflib import dora_util  # noqa: E402
from conflib.report import EnvError  # noqa: E402
from conflib.tour import check_tour, tour_node, wait_tour  # noqa: E402

SIM2D = "build/modules/simulation/sim2d_dora/sim2d_dora_node"


def waypoints(site, text):
    if text:
        return [tuple(float(v) for v in p.split(",")) for p in text.split(";") if p.strip()]
    sp = site["start_pose"]
    return [(g["x"], g["y"]) for g in site.get("test_goals") or []] + [(sp["x"], sp["y"])]


def dataset_flow(core, gen, out, wps, odom, final_yaw_deg=None, meta=None):
    rec_in = {"scan": "sim2d/scan_sensor", "truth": "sim2d/map_base"}
    types = {"scan": "scan.sensor/v1", "truth": "pose.map_base/v1"}
    if odom:
        rec_in["odom"], types["odom"] = "sim2d/odom", "odom.wheel/v2"
    return {"nodes": [
        {"id": "sim2d", "path": os.path.join(core, SIM2D), "args": os.path.join(gen, "sim2d.json"),
         "inputs": {"cmd_vel": "sim_tour/cmd_vel", "tick": "dora/timer/millis/50"},
         "outputs": ["map_base", "scan", "sim_state", "scan_sensor"] + (["odom"] if odom else [])},
        tour_node(wps, final_yaw_deg),
        {"id": "recorder", "path": os.path.join(HERE, "nodes", "recorder.py"),
         "env": {"NAVREC_OUT": out, "NAVREC_TYPES": json.dumps(types), "NAVREC_META": json.dumps(meta or {})},
         "inputs": rec_in}]}


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument("--site", required=True)
    ap.add_argument("--package", action="append")
    ap.add_argument("--workspace")
    ap.add_argument("--out", required=True)
    ap.add_argument("--waypoints")
    ap.add_argument("--final-yaw-deg", type=float)
    ap.add_argument("--seconds", type=float, default=120.0)
    return ap.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    from profile_lib.layout import Layout
    from profile_lib.schema import ProfileError
    from render import declared_env, load_profiles, render_outputs, write_outputs
    try:
        layout = Layout(REPO, a.package, a.workspace)
        robot, site = load_profiles(layout, a.robot, a.site)
        base = a.workspace or os.path.dirname(os.path.abspath(a.out))
        work = os.path.join(os.path.abspath(base), "dataset_%s" % robot["robot_id"])
        gen = os.path.join(work, "gen")
        os.makedirs(work, exist_ok=True)
        outd, files, _ = render_outputs(layout, a.robot, a.site, declared_env(None, {}), configs_only=True, out_dir=gen)
        write_outputs(outd, files)
        sim = json.load(open(os.path.join(gen, "sim2d.json")))
        if "scan_sensor" not in sim:
            raise EnvError("%s: its localization module has no sim: {slots: [lidar2d]}: sim2d simulates no 2D lidar, "
                           "there is nothing to record" % a.robot)
        out = os.path.abspath(a.out)
        partial = out + ".partial"       # recorded beside the dataset, renamed onto it only on success (final review I2)
        os.makedirs(os.path.dirname(out), exist_ok=True)
        if os.path.exists(partial):
            os.remove(partial)
        wps = waypoints(site, a.waypoints)
        yml = os.path.join(work, "dataset.yml")
        with open(yml, "w") as f:
            # the robot and the site the dataset belongs to: L1-loc replays it only for them (final review I3)
            yaml.safe_dump(dataset_flow(os.environ.get("DORA_NAV") or REPO, gen, partial, wps, "odom" in sim,
                                        a.final_yaw_deg, {"robot": a.robot, "site": a.site}), f,
                           sort_keys=False, default_flow_style=False)
        name = "conf-%s-dataset" % robot["robot_id"]
        uuid = dora_util.start(yml, name, work)
        log = os.path.join(dora_util.log_dir(work, uuid), "log_sim_tour.jsonl")
        t0 = time.monotonic()
        try:
            done, collisions, clearance = wait_tour(log, a.seconds)
        finally:
            dora_util.stop(name)
        try:
            check_tour(done, collisions, clearance, "make_dataset")
        except EnvError as e:
            raise EnvError("%s; the recording is kept in %s, %s is unchanged" % (e, partial, out))
        os.replace(partial, out)
        print("make_dataset: %s, %d waypoints, %s after %.0f s" % (out, len(wps), "toured" if done else "stopped",
                                                                   time.monotonic() - t0))
        return 0
    except (EnvError, ProfileError) as e:
        print("make_dataset: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
