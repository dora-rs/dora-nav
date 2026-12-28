"""Launch three offline Sim2D runs in a fresh directory."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
MODULE = Path("modules/planner/local_planner/time_parameterization_dora")


def write_map(work):
    wall = bytes(280)
    row = bytes(2) + bytes([255]) * 276 + bytes(2)
    (work / "map.pgm").write_bytes(
        b"P5\n280 200\n255\n" + wall * 2 + row * 196 + wall * 2
    )
    (work / "map.yaml").write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=ROOT / MODULE / "config/example.json")
    parser.add_argument("--offset-m", type=float, default=0.0)
    args = parser.parse_args()
    work = args.work_dir.resolve()
    if work == ROOT or ROOT in work.parents or args.work_dir.is_symlink() or work.exists():
        parser.error("choose a new work directory outside the source tree")
    if not -0.15 <= args.offset_m <= 0.15:
        parser.error("initial lateral offset must be within ±0.15 m")
    build = args.build_dir.resolve()
    paths = {
        "@DEMO@": build / "apps/time_parameterization/time_parameterization_demo",
        "@TIMING@": build / MODULE / "time_parameterization_dora_node",
    }
    for path in paths.values():
        if not path.is_file() or not os.access(path, os.X_OK):
            parser.error(f"missing executable {path}")
    template = (HERE / "dataflow.yml.in").read_text()
    flow = re.sub(r"@(?:TIMING|DEMO)@",
                  lambda m: json.dumps(str(paths[m[0]]), ensure_ascii=False), template)
    work.mkdir(parents=True)
    write_map(work)
    (work / "config.json").write_bytes(args.config.read_bytes())
    (work / "offset.json").write_text(json.dumps(args.offset_m))
    (work / "dataflow.yml").write_text(flow)
    result = subprocess.run(["dora", "run", "dataflow.yml"], cwd=work, timeout=90)
    if result.returncode:
        return result.returncode
    for name in "ABC":
        print((work / f"{name}-result.json").read_text().strip())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
