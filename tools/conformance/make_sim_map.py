#!/usr/bin/env python3
"""make_sim_map.py -- a map bundle made in the simulator by the robot's own mapper (nav modules P3, spec 12.3).

  make_sim_map.py --robot R --site S [--package P ...] [--workspace W] --out DIR [--waypoints "x,y;x,y"]
                  [--final-yaw-deg D] [--seconds N] [--save-timeout N]

The site is the world: sim2d ray-casts its map.grid_yaml and starts at its start_pose; its map bundles are not read
(the map being made need not exist). The mapper is the profile's mapping-flow mapper (its description must have sim:);
it runs in the mapping flow with @MAP_OUT@ = DIR and the map origin = the site's start_pose, so the bundle's frame
puts the new map into the site's frame. sim_tour drives the waypoints (default: the site's test_goals, then back to
the start pose) and turns to --final-yaw-deg (default: the start pose's heading), so the map's last node is the start
pose; it starts only once the mapper is ready (map_tour), so the map's first node is the start pose too. Then dora
stops the dataflow with --save-timeout (default 180 s) of grace: the mapper saves on Stop (spec 12.1:
the final optimization takes time). The run succeeds only when DIR/current then points at a NEW version that passes
the bundle check (manifest, sha256; profile_lib/bundles.resolve_bundle). A tour that hit the world, did not finish
within --seconds (default 300), or a mapper that wrote no new version: EnvError, exit 2; a version the failed run's
mapper did write is kept, but DIR/current is put back to what it was. Needs a running dora
coordinator and the built sim2d; dataflow conf-<robot_id>-simmap; never touches a car's dataflow."""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "tools", "profile"))

import yaml  # noqa: E402

from conflib import dora_util  # noqa: E402
from conflib.report import EnvError  # noqa: E402
from conflib.tour import check_tour, tour_node, wait_tour  # noqa: E402
from make_dataset import waypoints  # noqa: E402


READY_HOLD_S = 1.0    # after the mapper says TRACKING: a few more scans at the start pose before the tour moves
BLIND_HOLD_S = 5.0    # a mapper without a localization.state output: stand still this long first


def map_tour(mapper, wps, final_yaw_deg):
    """sim_tour for a mapping run: it must not move before the mapper took its first node (the map origin is the
    start pose; P3 Task 7: carto2d started 0.6 s after sim2d, the tour had turned ~11 deg, the map came out rotated).
    With the mapper's localization.state: wait for TRACKING, then READY_HOLD_S; else BLIND_HOLD_S."""
    state = ((mapper.get("provides") or {}).get("localization.state") or {}).get("from")
    if state:
        return tour_node(wps, final_yaw_deg, hold_s=READY_HOLD_S, ready=state)
    return tour_node(wps, final_yaw_deg, hold_s=BLIND_HOLD_S)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument("--site", required=True, help="the world: its grid_yaml and start_pose")
    ap.add_argument("--package", action="append")
    ap.add_argument("--workspace")
    ap.add_argument("--out", required=True, help="the map directory (versions/, current)")
    ap.add_argument("--waypoints")
    ap.add_argument("--final-yaw-deg", type=float)
    ap.add_argument("--seconds", type=float, default=300.0)
    ap.add_argument("--save-timeout", type=float, default=180.0)
    return ap.parse_args(argv)


def _current(out):
    link = os.path.join(out, "current")
    return os.readlink(link) if os.path.islink(link) else None


def _put_back(out, before):
    """<out>/current back to before (None: no current link), atomically like a mapper's own switch: a failed run's
    version must not be the one consumers read (final review I2; the mapper saves on Stop, whatever the tour did)."""
    link = os.path.join(out, "current")
    if before is None:
        if os.path.islink(link):
            os.unlink(link)
        return
    tmp = link + ".put_back"
    if os.path.lexists(tmp):
        os.unlink(tmp)
    os.symlink(before, tmp)
    os.replace(tmp, link)


def main(argv=None):
    a = parse_args(argv)
    from profile_lib.assemble import plan, sim2d_config
    from profile_lib.assemble_sim import assemble_sim_mapping
    from profile_lib.bundles import resolve_bundle
    from profile_lib.layout import Layout
    from profile_lib.schema import ProfileError
    from render import declared_env, load_profiles, render_outputs, write_outputs
    try:
        layout = Layout(REPO, a.package, a.workspace)
        robot, site = load_profiles(layout, a.robot, a.site)
        out = os.path.abspath(a.out)
        os.makedirs(out, exist_ok=True)
        base = a.workspace or os.path.dirname(out)
        work = os.path.join(os.path.abspath(base), "simmap_%s" % robot["robot_id"])
        gen = os.path.join(work, "gen")
        os.makedirs(work, exist_ok=True)
        sp = site["start_pose"]
        origin = (sp["x"], sp["y"], sp["yaw_deg"])
        outd, files, _ = render_outputs(layout, a.robot, None, declared_env(None, {}), configs_only=True, out_dir=gen,
                                        flow="mapping", map_dir=out, map_origin=origin)
        write_outputs(outd, files)
        mapper = dict(plan(robot, layout, "mapping").chosen).get("mapper")
        core = os.environ.get("DORA_NAV") or REPO
        assembly = assemble_sim_mapping(robot, site, layout, core, gen, out)
        with open(os.path.join(gen, "sim2d.json"), "w") as f:
            json.dump(sim2d_config(robot, site, layout, mapper), f, indent=2)
            f.write("\n")
        wps = waypoints(site, a.waypoints)
        final_yaw = a.final_yaw_deg if a.final_yaw_deg is not None else sp["yaw_deg"]
        yml = os.path.join(work, "simmap.yml")
        with open(yml, "w") as f:
            f.write("# make_sim_map (tools/conformance/make_sim_map.py); generated, do not edit\n")
            yaml.safe_dump({"nodes": assembly.nodes + [map_tour(mapper, wps, final_yaw)]}, f, sort_keys=False,
                           default_flow_style=False)
        before = _current(out)
        name = "conf-%s-simmap" % robot["robot_id"]
        uuid = dora_util.start(yml, name, work)
        logs = dora_util.log_dir(work, uuid)
        try:
            done, collisions, clearance = wait_tour(os.path.join(logs, "log_sim_tour.jsonl"), a.seconds)
        finally:
            dora_util.stop(name, grace_s=a.save_timeout)    # the mapper saves on Stop
        after = _current(out)
        try:
            check_tour(done, collisions, clearance, "make_sim_map")
            if not done:
                raise EnvError("make_sim_map: the tour did not finish within %.0f s" % a.seconds)
            if after is None or after == before:
                raise EnvError("make_sim_map: %s: the mapper wrote no new version (see %s)" % (out, logs))
            rtype = (mapper.get("writes_maps") or [None])[0]
            try:
                resolve_bundle(os.path.join(out, "current"), mapper["bundles"][rtype], "make_sim_map: %s" % out, rtype)
            except ProfileError as e:
                raise EnvError("make_sim_map: the new version is not a complete bundle: %s" % e)
        except EnvError as e:
            if after is None or after == before:
                raise
            _put_back(out, before)
            raise EnvError("%s; %s/current put back to %s (this run's %s is kept to look at)"
                           % (e, out, before or "nothing", after))
        print("make_sim_map: %s/current -> %s (%d waypoints, collisions %d, min clearance %s m)"
              % (out, after, len(wps), collisions or 0, "%.2f" % clearance if clearance is not None else "?"))
        return 0
    except (EnvError, ProfileError) as e:
        print("make_sim_map: %s" % e if not str(e).startswith("make_sim_map") else str(e), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
