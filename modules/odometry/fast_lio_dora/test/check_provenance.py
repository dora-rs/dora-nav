#!/usr/bin/env python3
"""Reverse the documented local patch and verify the supplied snapshot hashes."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


def verify(module):
    expected = json.loads((module / "UPSTREAM_SHA256.json").read_text())
    prefix = "crates/fast-lio/"
    expected = {name[len(prefix):]: value for name, value in expected.items() if name.startswith(prefix)}
    with tempfile.TemporaryDirectory(prefix="fast-lio-provenance-") as temporary:
        tree = Path(temporary) / "snapshot"
        shutil.copytree(module / "core" / "fast-lio", tree)
        patch = module / "LOCAL_PATCHES.patch"
        if patch.stat().st_size:
            result = subprocess.run(["git", "apply", "--reverse", "--whitespace=nowarn", str(patch.resolve())],
                                    cwd=tree, capture_output=True, text=True)
            if result.returncode:
                raise ValueError("source hash verification: cannot reverse LOCAL_PATCHES.patch: " + result.stderr.strip())
        actual = {str(p.relative_to(tree)): hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in tree.rglob("*") if p.is_file()}
        differences = sorted(name for name in expected.keys() | actual.keys() if expected.get(name) != actual.get(name))
        if differences:
            raise ValueError("source hash mismatch: " + ", ".join(differences))
    return len(expected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--module", type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    try:
        count = verify(args.module)
    except (OSError, ValueError) as error:
        parser.exit(1, str(error) + "\n")
    print("FAST-LIO source snapshot verified: %d original files + documented patch" % count)


if __name__ == "__main__":
    main()
