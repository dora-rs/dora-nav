"""Exercise the compiled Dora nodes in a local simulator with a localization outage."""

import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "apps/astar_global_planning"))
from run_example import make_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args()
    work = args.work_dir.resolve()
    work.mkdir(parents=True, exist_ok=False)
    make_map(work)
    flow = (HERE / "flow.yml.in").read_text()
    for key, path in {
        "SIM": "simulation/sim2d_dora",
        "PLANNER": "planner/global_planner/astar_planner_dora",
        "SMOOTHER": "planner/local_planner/path_smoother_dora",
        "TIMING": "planner/local_planner/time_parameterization_dora",
        "CONTROLLER": "planner/local_planner/pure_pursuit_dora",
    }.items():
        exe = args.build / "modules" / path / (Path(path).name + "_node")
        flow = flow.replace(f"@{key}@", json.dumps(str(exe.resolve(strict=True))))
    (work / "flow.yml").write_text(flow)
    probe = work / "probe.sh"
    probe.write_text("#!/bin/sh\nexec " + shlex.join([sys.executable, str(HERE / "probe.py")]) + "\n")
    probe.chmod(0o700)
    planner = json.loads((ROOT / "apps/astar_global_planning/config.json").read_text())
    planner.update(publish_costmap=False, publish_pose_ready=False)
    controller = json.loads((HERE / "controller.json").read_text())
    grid = planner["map_set"] + "/map.yaml"
    smoother = json.loads((HERE / "smoother.json").read_text())
    smoother.update(map_yaml=grid)
    sim = dict(map_yaml=grid, start=[1, 1, 0], footprint=controller["footprint"])
    local = ROOT / "modules/planner/local_planner"
    timing = json.loads((local / "time_parameterization_dora/config/example.json").read_text())
    for key, config in dict(planner=planner, controller=controller, sim=sim, smoother=smoother, timing=timing).items():
        (work / (key + ".json")).write_text(json.dumps(config))
    env = {k: v for k, v in os.environ.items() if k not in {"SIM2D_MAP", "PLANNER_MAP", "SIM2D_CONFIG"}}
    subprocess.run(["dora", "run", "flow.yml", "--stop-after", "15s"], env=env, cwd=work, check=True)
    print((work / "result.json").read_text())


if __name__ == "__main__":
    main()
