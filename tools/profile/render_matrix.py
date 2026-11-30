#!/usr/bin/env python3
"""Render snapshots of the test matrix, and their comparison (profile_lib/matrix.py).

  render_matrix.py snapshot --out DIR [--packages-dir DIR]    the tree's cases (+ the package cases with a dir)
  render_matrix.py compare A B                                exit 1 when the two snapshot directories differ,
                                                              2 when one is missing or empty (dataflows are
                                                              compared without their comments)"""
import argparse
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from profile_lib.matrix import compare_dirs, package_cases, snapshot, tree_cases  # noqa: E402

CORE = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("snapshot")
    s.add_argument("--out", required=True)
    s.add_argument("--packages-dir")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    args = ap.parse_args(argv)
    if args.cmd == "compare":
        try:
            diffs = compare_dirs(args.a, args.b)
        except ValueError as e:
            print("render_matrix.py: %s" % e, file=sys.stderr)
            return 2
        print("\n".join(diffs) if diffs else "same")
        return 1 if diffs else 0
    with tempfile.TemporaryDirectory(prefix="render_matrix_") as ws:
        pk = os.path.abspath(args.packages_dir) if args.packages_dir else None
        snapshot(CORE, tree_cases() + package_cases(pk), args.out, pk, ws)
    return 0


if __name__ == "__main__":
    sys.exit(main())
