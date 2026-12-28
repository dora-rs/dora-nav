"""Render a self-contained, finite Dora graph in a fresh directory."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args()
    binaries = args.build.resolve() / "modules/mapping/hdl_graph_slam_dora"
    flow = (HERE / "dataflow.yml.in").read_text()
    for key, name in (("@DEMO@", "hdl_mapping_demo"), ("@MAPPER@", "hdl_graph_slam_dora_node")):
        flow = flow.replace(key, json.dumps(str((binaries / name).resolve(strict=True))))
    work = args.work_dir.resolve()
    if HERE.parents[1] in (work, *work.parents):
        parser.error("choose an external work directory")
    work.mkdir(parents=True, exist_ok=True)
    if any(work.iterdir()):
        parser.error("work directory must be empty")
    (work / "dataflow.yml").write_text(flow)
    shutil.copyfile(HERE / "mapping.yaml", work / "mapping.yaml")
    process = subprocess.Popen(["dora", "run", "dataflow.yml"], cwd=work, start_new_session=True)
    try:
        if process.wait(timeout=60):
            raise SystemExit("Dora mapping example failed")
    except (subprocess.TimeoutExpired, KeyboardInterrupt):
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        raise SystemExit("Dora mapping example stopped or timed out")
    pcd = work / "map.pcd"
    if not pcd.is_file() or not pcd.stat().st_size:
        raise SystemExit("missing exit map")
    frames = work / "map.pcd.keyframes.csv"
    if not frames.is_file() or len(frames.read_text().splitlines()) < 3:
        raise SystemExit("missing optimized keyframes")
    print(pcd)


if __name__ == "__main__":
    main()
