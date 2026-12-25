"""Render an offline graph outside the checkout. Only Python's standard library is needed."""
import argparse
import json
from pathlib import Path
import signal
import os
import subprocess

HERE = Path(__file__).resolve().parent


def make_map(work):
    directory = work / "maps/two_passages"
    directory.mkdir(parents=True, exist_ok=True)
    pixels = bytearray()
    points = []
    for y in reversed(range(160)):
        for x in range(240):
            wall = (x < 2 or x >= 238 or y < 2 or y >= 158 or
                    (110 <= x < 130 and 40 <= y < 120))
            pixels.append(0 if wall else 254)
            if wall:
                points.append(f"{(x+.5)/20:.3f} {(y+.5)/20:.3f} 0")
    (directory / "map.pgm").write_bytes(b"P5\n240 160\n255\n" + pixels)
    (directory / "map.yaml").write_text(
        "image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    (directory / "map.pcd").write_text(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n"
        + "\n".join(points) + "\n")
    manifest = dict(source="synthetic occupied cell centres", frame_id="map",
                    keyframes=1, stamp_ns=1000000000, clock_domain="simulation")
    manifest.update({name: name for name in ("map.yaml", "map.pgm", "map.pcd")})
    (directory / "map_set.yml").write_text(json.dumps(manifest))


def sample(seq, x, y, state="converged", generation=1):
    header = dict(frame_id="none", stamp_ns=seq*1000000000, header_seq=seq,
                  source="hdl", clock_domain="simulation",
                  validity="ok" if state == "converged" else "invalid")
    status = dict(schema="hdl.localization_status/v1", header=header,
                  generation=generation, state=state)
    pose = dict(header=dict(header, frame_id="map", generation=generation),
                pose=dict(position=dict(x=x, y=y, z=0),
                          orientation=dict(x=0, y=0, z=0, w=1)))
    return [["loc_status", status], ["pose", pose]]


LOW = dict(xmin=5.5, xmax=6.5, ymin=0, ymax=2.2)
HIGH = dict(LOW, ymin=5.8, ymax=8)


def zones(revision, hard=(), soft=()):
    header = dict(frame_id="map", stamp_ns=(4+revision)*1000000000,
                  header_seq=revision)
    return ["constraints", dict(schema="astar.constraints/v1", header=header,
                                revision=revision, keepout=hard, cost_zones=soft)]


def scenario():
    steps = []
    for seq, (x, y, gx, gy) in enumerate(
            [(1, 3, 11, 3), (1, 5, 11, 5), (10, 4.5, 2, 3.5), (1, 3, 11, 3)], 1):
        goal = dict(id=f"G{seq}" if seq < 4 else "G1-zones", x=gx, y=gy)
        steps.append(sample(seq, x, y))
        steps.append([["goal", goal]])
    steps.extend([[zones(1, soft=[dict(LOW, penalty=5000)])], [zones(2)],
                  [zones(3, [LOW])], [zones(4, [LOW, HIGH])], [zones(5)]])
    return steps


def render(planner, work):
    work.mkdir(parents=True, exist_ok=True)
    make_map(work)
    demo = planner.with_name("astar_demo")
    if not demo.is_file():
        subprocess.run(["cmake", "--build", planner.parents[4], "--target", "astar_demo"], check=True)
    flow = (HERE / "dataflow.yml.in").read_text()
    flow = flow.replace("@PLANNER@", json.dumps(str(planner))).replace("@DEMO@", json.dumps(str(demo)))
    (work / "dataflow.yml").write_text(flow)
    (work / "config.json").write_text((HERE / "config.json").read_text())
    (work / "steps.json").write_text(json.dumps(scenario(), indent=2))


def run(work):
    version = subprocess.check_output(["dora", "--version"], text=True)
    if version.strip().split()[-1] != "1.1.0":
        raise RuntimeError(f"Expected Dora 1.1.0, found {version}")
    process = subprocess.Popen(["dora", "run", "dataflow.yml"], cwd=work, start_new_session=True)
    try:
        code = process.wait(timeout=90)
    except (KeyboardInterrupt, subprocess.TimeoutExpired):
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        raise
    if code:
        raise SystemExit(code)
    for line in (work / "results.jsonl").read_text().splitlines():
        print(json.loads(line)["status"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--planner", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args()
    directory = args.work_dir.resolve()
    render(args.planner.resolve(strict=True), directory)
    run(directory)
