"""Run the finite offline path smoothing example in a new directory."""
import argparse
import json
import os
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
MODULE = Path("modules/planner/local_planner/path_smoother_dora")


def write_map(work):
    width, height = 240, 160
    pixels = bytearray()
    for y in reversed(range(height)):
        for x in range(width):
            wall = x < 2 or x >= 238 or y < 2 or y >= 158
            block = 100 <= x < 140 and 40 <= y < 120
            pixels.append(0 if wall or block else 255)
    (work / "map.pgm").write_bytes(b"P5\n240 160\n255\n" + pixels)
    (work / "map.yaml").write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args()
    root = HERE.parents[1]
    work = args.work_dir.resolve()
    if work == root or root in work.parents or args.work_dir.is_symlink():
        parser.error("choose a new directory outside the source tree")
    flow = (HERE / "dataflow.yml.in").read_text()
    for key, name in [("@DEMO@", "path_smoothing_demo"),
                      ("@SMOOTHER@", "path_smoother_dora_node")]:
        binary = args.build_dir.resolve() / MODULE / name
        if not binary.is_file() or not os.access(binary, os.X_OK):
            parser.error(f"missing executable {binary}")
        flow = flow.replace(key, json.dumps(str(binary), ensure_ascii=False))
    work.mkdir(parents=True)
    write_map(work)
    (work / "config.json").write_bytes((root / MODULE / "config/example.json").read_bytes())
    (work / "dataflow.yml").write_text(flow)
    subprocess.run(["dora", "run", "dataflow.yml"], cwd=work, check=True)
    for line in (work / "paths.jsonl").read_text().splitlines():
        print(line)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(str(exc))
