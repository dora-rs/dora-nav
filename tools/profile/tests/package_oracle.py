"""The oracle of the render matrix's package cases (nav modules P1b, Task 6).

tests/render_baseline/<BASELINE>-packages/ holds the two robot packages' cases as matrix.snapshot writes them
(normalised: @CORE@ / @PKG@ / @WS@, no render id), rendered by the template renderer of feature/hunter-se <BASELINE>
itself (as the tree's baseline, matrix.py), plus the gen/ports.json of each nav case, which only the assembler writes;
tests/render_baseline/<BASELINE>-packages.json records the commit of each package they were rendered from. The
packages live outside the tree (NAV_TEST_PACKAGES_DIR), so a case is compared with its oracle only when that package
is at the recorded commit with no uncommitted change; otherwise the test is skipped with the reason (skip_reason),
never silently left out.

The Hunter package's cases were rendered again on 2026-12-08 at its commit recorded beside them, by this tree's
assembler (render_matrix.py snapshot): the package gained a dora: block (robot_profile 1.5), which <BASELINE>'s template
renderer cannot read, and its old commit no longer passed the inner-steer check. The new snapshot differs from the
template renderer's only by the package's own changes since (steering 0.26359 and what derives from it, the lidar
mount, the self filter, hybrid_astar's change_penalty) and the dora: additions (the two nodes' shared_memory_pool_size,
gen/zenoh-overlay.json5, bringup.env's ZENOH_OVERLAY); the dataflows' comments are the assembler's (not compared)."""
import json
import os
import subprocess

from profile_lib.matrix import BASELINE, case_dirname, package_cases

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
ORACLE = os.path.join(REPO, "tests", "render_baseline", BASELINE + "-packages")
COMMITS = ORACLE + ".json"


def packages_dir():
    """NAV_TEST_PACKAGES_DIR (the directory holding the packages), or None."""
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    return os.path.expanduser(d) if d else None


def cases():
    """The matrix's package cases when NAV_TEST_PACKAGES_DIR is set, else none."""
    return package_cases(packages_dir())


def oracle_dir(case):
    return os.path.join(ORACLE, case_dirname(case))


def _git(root, *args):
    return subprocess.run(["git", "-C", root] + list(args), capture_output=True, text=True, timeout=30)


def skip_reason(case):
    """None when the case can be compared with its oracle; else why not (for pytest.skip)."""
    rel = os.path.relpath(oracle_dir(case), REPO)
    if not os.path.isdir(oracle_dir(case)):
        return "no package oracle %s" % rel
    try:
        with open(COMMITS) as f:
            want = (json.load(f).get(case.package) or {}).get("commit")
    except (OSError, ValueError) as e:
        return "cannot read %s: %s" % (os.path.relpath(COMMITS, REPO), e)
    if not want:
        return "%s records no commit of %s" % (os.path.relpath(COMMITS, REPO), case.package)
    root = os.path.join(packages_dir(), case.package)
    head = _git(root, "rev-parse", "HEAD")
    if head.returncode != 0:
        return "cannot read the git HEAD of %s: %s" % (root, head.stderr.strip())
    if head.stdout.strip() != want:
        return "%s is at %s; its oracle %s was rendered from %s" % (root, head.stdout.strip()[:12], rel, want[:12])
    dirty = _git(root, "status", "--porcelain")
    if dirty.returncode != 0 or dirty.stdout.strip():
        return "%s has uncommitted changes; its oracle %s was rendered from %s" % (root, rel, want[:12])
    return None
