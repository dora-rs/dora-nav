"""Generate a fresh isolated dataflow and verify actual node results."""

import argparse, json, os, re, shlex, signal, subprocess, sys
from pathlib import Path
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
CASES = dict(
    nominal=["good"] * 4,
    reject=["bad"] * 4,
    recovery=["good"] + ["bad"] * 3 + ["good", "reset", "good", "reset", "good"],
    legacy=["good"] * 3,
    edges=["wait", "reset", "crop", "good"],
)


def write(path, value):
    Path(path).write_text(json.dumps(value, indent=2) + "\n")


def generate(case, node):
    rng = np.random.default_rng(2301)
    parts = []
    for x, y, w, d, z in [
        (-4, -3, 9, 0.06, 3),
        (-4, 4, 9, 0.06, 3),
        (-4, -3, 0.06, 7, 3),
        (5, -3, 0.06, 7, 3),
        (-2, 1, 0.5, 0.4, 2.6),
        (3, -1, 0.3, 0.3, 1.3),
        (1, 2, 1, 0.4, 1.8),
        (-4, -3, 9, 7, 0.06),
    ]:
        parts.append(rng.uniform([x, y, -1], [x + w, y + d, z - 1], (4500, 3)))
    xyz = np.vstack(parts)
    points = np.column_stack((xyz, np.ones(len(xyz)))).astype("<f4")
    header = f"""VERSION .7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH {len(points)}
HEIGHT 1
POINTS {len(points)}
DATA binary
"""
    Path("map.pcd").write_bytes(header.encode() + points.tobytes())
    # Identity pose. Corrupt a local patch while leaving most features fixed.
    scan = points[::3].copy()
    scan.tofile("good.bin")
    scan[:1500, 1] += 1.2
    scan.tofile("bad.bin")
    plan = [[kind, 10 + i * 0.125] for i, kind in enumerate(CASES[case])]
    write("plan.json", plan)
    config = dict(
        map=dict(pcd_file="map.pcd", downsample_resolution=0),
        imu=dict(enabled=False),
        ndt=dict(
            method="NDT_OMP",
            resolution=1.0,
            num_threads=1,
            max_fitness_score=0.01,
            lock_loss_streak=3,
        ),
        scan_matching=dict(
            input_format="XYZI", time_offset=0, downsample_resolution=0.12
        ),
        transform=dict(lidar_to_base_link=dict(x=0, y=0, z=0, roll=0, pitch=0, yaw=0)),
        wait_for_initialpose=False,
        output=dict(publish_status=case != "legacy", publish_aligned_points=False),
    )
    if case == "edges":
        config["wait_for_initialpose"] = True
        config["scan_matching"].update(time_offset=0.05, max_range=20)
        config["output"]["publish_aligned_points"] = True
        points[:100].tofile("wait.bin")
        (points[:100] + 100).tofile("crop.bin")
    write("config.json", config)
    graph = yaml.safe_load((HERE / "dataflow.yml.in").read_text())
    for item in graph["nodes"]:
        name = item["id"]
        if name == "hdl":
            item["path"] = str(node)
        else:
            path = Path(name).resolve()
            path.write_text(
                "#!/bin/sh\nexec "
                + shlex.join([sys.executable, str(HERE / (name + ".py"))])
                + "\n"
            )
            path.chmod(0o755)
            item["path"] = str(path)
    if case == "edges":
        graph["nodes"][1]["outputs"].append("aligned_points")
        graph["nodes"][2]["inputs"]["aligned_points"] = "hdl/aligned_points"
    if case == "legacy":
        graph["nodes"][1]["outputs"].remove("status")
        del graph["nodes"][2]["inputs"]["status"]
    Path("dataflow.yml").write_text(yaml.safe_dump(graph, sort_keys=False))
    return plan


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--case", choices=CASES, required=True)
    p.add_argument("--node", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--timeout", type=int, default=120)
    a = p.parse_args()
    node = a.node.resolve(strict=True)
    if not os.access(node, os.X_OK):
        raise PermissionError(node)
    if not __debug__ or os.environ.get("PYTHONOPTIMIZE"):
        raise RuntimeError("Assertions required")
    a.out.mkdir(parents=True)
    os.chdir(a.out)
    plan = generate(a.case, node)
    report = dict(
        case=a.case,
        seed=2301,
        timeout=0,
        version=subprocess.check_output(["dora", "--version"], text=True).strip(),
    )
    for stage in ["validate", "run"]:
        with open(stage + ".log", "w") as out, open(stage + ".err", "w") as err:
            proc = subprocess.Popen(
                ["dora", stage, "dataflow.yml"],
                stdout=out,
                stderr=err,
                start_new_session=True,
            )
            try:
                report[stage] = proc.wait(timeout=a.timeout)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                report["timeout"] += 1
                report[stage] = proc.returncode
                write("report.json", report)
                raise
        write("report.json", report)
        if report[stage]:
            raise RuntimeError(stage)
    logs = Path("run.log").read_text() + Path("run.err").read_text()
    assert not re.search(
        r"Failed to publish|undeclared output|Traceback|panicked at", logs
    )
    assert Path("checked").exists()
    assert [json.loads(x) for x in Path("sent.jsonl").read_text().splitlines()] == plan
    received = [json.loads(x) for x in Path("received.jsonl").read_text().splitlines()]
    statuses = [x["status"] for x in received if "status" in x]
    poses = [x["pose"] for x in received if "pose" in x]
    n = sum(k != "reset" for k, _ in plan)
    assert len(poses) == sum(k in ("good", "bad") for k, _ in plan) and len(
        statuses
    ) == (0 if a.case == "legacy" else len(plan))
    times = [x["processing_ms"] for x in statuses if x["event"] == "cloud"]
    report.update(
        sent=n,
        poses=len(poses),
        invalid_notifications=sum(p["status"] == "INVALID" for p in poses),
        valid_poses=sum(p["header"].get("validity", "ok") == "ok" for p in poses),
        statuses=len(statuses),
        processing_ms_p50_p95_max=(
            np.percentile(times, [50, 95, 100]).tolist() if times else None
        ),
    )
    summaries = re.findall(r"HDL_SUMMARY (\{[^\n}]+\})", logs)
    assert summaries, "missing shutdown diagnostics"
    report.update(json.loads(summaries[-1]))
    write("report.json", report)
    assert report["accepted"] == report["processed"] == n
    assert not any(
        report[k]
        for k in [
            "overwritten",
            "input_rejected",
            "overflow",
            "cancelled",
            "fenced",
            "send_errors",
        ]
    )
    print(report)


if __name__ == "__main__":
    main()
