#!/usr/bin/env python3
"""Native Engine-only synthetic memory/latency stress; never operates a robot."""
import argparse
import json
import os
from pathlib import Path
import platform
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--format", choices=["MID360", "XYZITRR"], default="MID360")
    parser.add_argument("--mode", choices=["nav", "mapping"], default="nav")
    parser.add_argument("--frames", type=int, default=36000)
    parser.add_argument("--points", type=int, default=1200)
    parser.add_argument("--checkpoint-frames", type=int, default=100)
    parser.add_argument("--paced", action="store_true", help="pace at 10Hz instead of accelerated sensor-time replay")
    parser.add_argument("--offline", action="store_true", help="use already cached Cargo dependencies")
    parser.add_argument("--target-dir", type=Path)
    parser.add_argument("--out", type=Path, required=True, help="new or empty absolute results directory")
    args = parser.parse_args()
    if platform.system() not in ("Darwin", "Linux"):
        parser.error("native macOS and Linux only")
    if not args.out.is_absolute():
        parser.error("--out must be absolute")
    here = Path(__file__).resolve().parent
    target = args.target_dir.resolve() if args.target_dir else here / "target"
    cmd = ["cargo", "build", "--release", "--locked", "--manifest-path", str(here / "Cargo.toml"), "--target-dir", str(target)]
    if args.offline:
        cmd.append("--offline")
    subprocess.run(cmd, check=True)
    run = [str(target / "release" / "fast-lio-long-run"), args.format, str(args.frames), str(args.points), args.mode, str(args.out), "paced" if args.paced else "fast", str(args.checkpoint_frames)]
    subprocess.run(run, check=True)
    (args.out / "host.json").write_text(json.dumps({"platform": platform.platform(), "machine": platform.machine(), "logical_cpus": os.cpu_count(), "command": run}, indent=2) + "\n")
    print("Results:", args.out / "summary.json", args.out / "samples.csv")


if __name__ == "__main__":
    main()
