"""obstacles.self_filter_margin (the Hunter SE's rear edge in its own scan, 2026-11-29): cloud_to_scan.json,
sim2d.json (scan.self_filter) and pure_pursuit.json get the footprint grown by it; left out, every file is as before;
0 <= margin < base.stop_zone_margin. modules.sim2d.self_points (the body points the sim adds to its scan)."""
import os

import pytest
import yaml

from profile_lib.render_configs import _grow, dumps_config, render_configs
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
HUNTER = os.path.join(REPO, "robots", "hunter_se", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
HUNTER_SITE = os.path.join(REPO, "sites", "area_3p2x4p6_20261127", "site.yaml")
FILES = ("cloud_to_scan.json", "sim2d.json", "pure_pursuit.json")


def _doc(path):
    with open(path) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)          # the model path is relative to the robot's directory
    return doc


def _load(tmp_path, doc, name="sf_bot"):
    d = tmp_path / "robots" / name
    d.mkdir(parents=True)
    (d / "robot.yaml").write_text(yaml.safe_dump(dict(doc, robot=name)))
    return load_robot(str(d / "robot.yaml"))


def _configs(robot, site):
    return render_configs(robot, load_site(site), {}, REPO)


def _same(a, b):
    a, b = dict(a), dict(b)
    a.pop("_comment", None), b.pop("_comment", None)
    return dumps_config("x.json", a) == dumps_config("x.json", b)


def test_absent_renders_as_before(tmp_path):
    doc = _doc(HUNTER)
    assert doc["obstacles"]["self_filter_margin"] == 0.05      # the Hunter as committed
    off = dict(doc, obstacles={k: v for k, v in doc["obstacles"].items() if k != "self_filter_margin"})
    robot = _load(tmp_path, off)
    assert "self_filter_margin" not in robot["obstacles"]
    c = _configs(robot, HUNTER_SITE)
    assert "self_filter" not in c["cloud_to_scan.json"] and "self_filter" not in c["pure_pursuit.json"]
    assert "scan" not in c["sim2d.json"]
    tracer = _configs(load_robot(TRACER), SITE)
    for f in FILES:
        assert "self_filter" not in tracer[f] and "self_filter" not in tracer[f].get("scan", {}), f


def test_hunter_renders_the_grown_footprint(tmp_path):
    robot = load_robot(HUNTER)
    want = _grow(robot["base"]["footprint"], 0.05)
    assert want == [[0.72, 0.37], [0.72, -0.37], [-0.2, -0.37], [-0.2, 0.37]]
    c = _configs(robot, HUNTER_SITE)
    assert c["cloud_to_scan.json"]["self_filter"] == want
    assert c["sim2d.json"]["scan"] == {"self_filter": want}
    assert c["pure_pursuit.json"]["self_filter"] == want
    # nothing else changes: the same profile without the key renders the same files minus self_filter
    doc = _doc(HUNTER)
    doc["obstacles"].pop("self_filter_margin")
    off = _configs(_load(tmp_path, doc), HUNTER_SITE)
    for f in FILES:
        on = dict(c[f])
        on.pop("self_filter", None)
        if f == "sim2d.json":
            on.pop("scan")
        assert _same(on, off[f]), f


def test_zero_margin_is_the_footprint(tmp_path):
    doc = _doc(TRACER)
    doc["obstacles"] = dict(doc.get("obstacles") or {}, self_filter_margin=0)
    robot = _load(tmp_path, doc)
    assert _configs(robot, SITE)["cloud_to_scan.json"]["self_filter"] == _grow(robot["base"]["footprint"], 0.0)


@pytest.mark.parametrize("margin, zone", [(-0.01, 0.10), (0.10, 0.10), (0.2, 0.10), (0.0, 0.0), ("a", 0.10)])
def test_margin_checked(tmp_path, margin, zone):
    doc = _doc(TRACER)
    doc["obstacles"] = dict(doc.get("obstacles") or {}, self_filter_margin=margin)
    doc["base"] = dict(doc["base"], stop_zone_margin=zone)
    with pytest.raises(ProfileError, match="obstacles.self_filter_margin"):
        _load(tmp_path, doc)


def test_margin_below_a_custom_stop_zone(tmp_path):
    doc = _doc(TRACER)
    doc["obstacles"] = dict(doc.get("obstacles") or {}, self_filter_margin=0.12)
    doc["base"] = dict(doc["base"], stop_zone_margin=0.15)
    assert _load(tmp_path, doc)["obstacles"]["self_filter_margin"] == 0.12


def test_sim2d_self_points(tmp_path):
    doc = _doc(HUNTER)
    doc["modules"]["sim2d"] = {"self_points": {"points": [[-0.16, -0.08]], "dropout": 0.5}}
    c = _configs(_load(tmp_path, doc), HUNTER_SITE)["sim2d.json"]
    assert c["self_points"] == {"points": [[-0.16, -0.08]], "dropout": 0.5}
    doc["modules"]["sim2d"] = {"self_points": {"points": [[-0.16, -0.08]]}}   # dropout optional
    assert _configs(_load(tmp_path, doc, "sf2"), HUNTER_SITE)["sim2d.json"]["self_points"] == {"points": [[-0.16, -0.08]]}


@pytest.mark.parametrize("group, where", [
    ({"points": []}, "self_points.points"),
    ({"points": [[0.0]]}, "self_points.points"),
    ({"dropout": 0.5}, "self_points.points"),
    ({"points": [[0, 0]], "dropout": 1.0}, "self_points.dropout"),
    ({"points": [[0, 0]], "dropout": -0.1}, "self_points.dropout"),
    ({"points": [[0, 0]], "p": 0.1}, "self_points.p"),
])
def test_sim2d_self_points_checked(tmp_path, group, where):
    doc = _doc(HUNTER)
    doc["modules"]["sim2d"] = {"self_points": group}
    with pytest.raises(ProfileError, match="modules.sim2d." + where.replace(".", r"\.")):
        _load(tmp_path, doc)
