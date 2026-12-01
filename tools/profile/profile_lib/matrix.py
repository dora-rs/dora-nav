"""The render test matrix (nav modules P1a, Task 1): every robot x site x flow the tree renders today, plus the two
robot packages outside the tree. A snapshot is one directory per case holding that case's rendered files, normalized so
that two snapshots of the same renderer are byte-identical on any machine (render id, absolute roots); compare_dirs
tells which files differ, a dataflow (*.gen.yml) compared without its comments (decision 2: render.py assembles from the
module descriptions since P1b Task 6, and the banner names those). tests/render_baseline/<BASELINE>/ is the snapshot of
the tree's cases by the template renderer of feature/hunter-se 90c80de itself (a throwaway clone of it, driven by this
render_matrix.py; after the U-turn commits, the self filter / start escape commits, the carrot_extend commit and the
near-goal commit, which add cloud_to_scan's, pure_pursuit's and sim2d's self_filter polygons, hybrid_astar's
start_escape_footprint and final_approach_m, an Ackermann pure_pursuit's carrot_extend and feedback_* keys, and R1's
bridge.json "format"), plus the gen/ports.json of each nav case, which only the assembler writes (P1b Task 7: a
baseline may only gain those files)."""
import os
import re
import shutil
from collections import namedtuple

from .layout import Layout
from .render_dataflow import DATAFLOW_SUFFIX
from .schema import ProfileError

Case = namedtuple("Case", "robot site flow package")   # package: None (a robot of the tree) or the package dir name

BASELINE = "90c80de"        # tests/render_baseline/<BASELINE>/: the tree's cases rendered by that base's own renderer
FLOWS = ("nav", "localization", "mapping")
MAP_DIR = "/nav-baseline/map"      # mapping's map_dir: only a string in the render, never created
NO_SITE = "-ms"                    # the site part of a mapping case's directory name: mapping has no site

_TREE = (("tracer_mini", "garage_20261121"), ("hunter_se", "area_3p2x4p6_20261127"),
         ("ref_ackermann", "sim_box_3p2x4p6"), ("go2_mid360", "garage_20261121_opt5"),
         ("sensor_rig_helios_wit", "garage_20261121"))
_PACKAGES = (("agilex_tracer_mini", "tracer_garage_20261121", "tracer-mini-dora-node"),
             ("agilex_hunter_se", "agilex_hunter_lab_20261127", "agilex-hunter-dora-node"))

CASES = ([Case(r, s, f, None) for r, s in _TREE for f in FLOWS]
         + [Case(r, s, f, p) for r, s, p in _PACKAGES for f in FLOWS])


def tree_cases():
    return [c for c in CASES if c.package is None]


def package_cases(packages_dir):
    """The package cases; none without a directory holding the packages."""
    return [c for c in CASES if c.package is not None] if packages_dir else []


def case_dirname(case):
    return "%s__%s__%s" % (case.robot, NO_SITE if case.flow == "mapping" else case.site, case.flow)


_ID_LINE = re.compile(r"^(# render id: [0-9a-f]+|RENDER_ID=[0-9a-f]+)\n", re.M)


def normalize_text(text, roots):
    """text without its render id lines, each root directory (token -> absolute path) replaced by its token."""
    text = _ID_LINE.sub("", text)
    for token, path in sorted(roots.items(), key=lambda kv: -len(kv[1] or "")):
        if path:
            text = text.replace(path.rstrip(os.sep), token)
    return text


def strip_comments(text):
    """text without whole-line comments, trailing ' # ...' and blank lines (decision 2: what 'verbatim' compares)."""
    out = []
    for line in text.splitlines():
        line = re.sub(r"\s+#.*$", "", line)
        if line.strip() and not line.lstrip().startswith("#"):
            out.append(line)
    return "".join(line + "\n" for line in out)


def render_case(core, case, packages_dir, workspace):
    """{file name relative to apps/<apps_dir>/: normalized text} of one case, or {"ERROR": message}."""
    from render import render_outputs
    package = os.path.join(packages_dir, case.package) if case.package else None
    roots = {"@CORE@": os.path.abspath(core), "@PKG@": package and os.path.abspath(package),
             "@WS@": os.path.abspath(workspace)}
    try:
        layout = Layout(core, package, workspace)
        _, files, _ = render_outputs(layout, case.robot, None if case.flow == "mapping" else case.site, {},
                                     flow=case.flow, map_dir=MAP_DIR if case.flow == "mapping" else None)
        apps = os.path.join(os.path.abspath(workspace), "apps")
        out = {}
        for path, text in files:
            rel = os.path.relpath(path, apps).split(os.sep, 1)[1]    # drop <apps_dir>/
            out[rel] = normalize_text(text, roots)
        return out
    except (ProfileError, OSError, ValueError) as exc:
        kind = "" if isinstance(exc, ProfileError) else type(exc).__name__ + ": "
        return {"ERROR": normalize_text(kind + str(exc), roots)}


def snapshot(core, cases, out_dir, packages_dir, workspace):
    """One directory per case under out_dir (replaced if present), the case's files inside."""
    for case in cases:
        d = os.path.join(out_dir, case_dirname(case))
        shutil.rmtree(d, ignore_errors=True)
        for name, text in render_case(core, case, packages_dir, workspace).items():
            path = os.path.join(d, name)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w") as f:
                f.write(text if text.endswith("\n") else text + "\n")


def _tree_files(root):
    return {os.path.relpath(os.path.join(d, f), root) for d, _, fs in os.walk(root) for f in fs}


def _content(path):
    """What compare_dirs compares of one file: a dataflow's text without comments (decision 2: the banner names the
    renderer's sources, render ids aside), any other file's bytes."""
    with open(path, "rb") as f:
        data = f.read()
    return strip_comments(data.decode("utf-8")) if path.endswith(DATAFLOW_SUFFIX) else data


def compare_dirs(a, b):
    """One line per file that differs (missing on one side, or other content; dataflows without their comments); []
    when the two are the same. ValueError when a or b is no directory or holds no file (that compares as nothing)."""
    for d in (a, b):
        if not os.path.isdir(d):
            raise ValueError("%s: no such snapshot directory" % d)
        if not _tree_files(d):
            raise ValueError("%s: an empty snapshot (no file in it)" % d)
    fa, fb = _tree_files(a), _tree_files(b)
    out = ["only in %s: %s" % (a, f) for f in sorted(fa - fb)] + ["only in %s: %s" % (b, f) for f in sorted(fb - fa)]
    for f in sorted(fa & fb):
        if _content(os.path.join(a, f)) != _content(os.path.join(b, f)):
            out.append("differs: %s" % f)
    return out
