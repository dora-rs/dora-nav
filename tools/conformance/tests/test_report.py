import json
import os
import re
import subprocess

import pytest

from conflib import report
from conflib.report import CheckResult, apply_exceptions, level_reached, summary, write_report

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def R(i, lvl, res, ev=None):
    return CheckResult(i, lvl, "c", res, ev)


def test_level_basic():
    rs = [R("a", 0, "PASS"), R("b", 1, "PASS"), R("c", 2, "FAIL")]
    assert level_reached(rs) == 1


def test_level_skips_empty_level():
    assert level_reached([R("a", 0, "PASS"), R("b", 4, "PASS")]) == 0


def test_level_skip_not_pass():
    assert level_reached([R("a", 0, "PASS"), R("b", 1, "SKIP")]) == 0


def test_level_none_and_empty():
    assert level_reached([R("a", 0, "FAIL"), R("b", 1, "PASS")]) is None
    assert level_reached([]) is None


def test_level_all():
    rs = [R("a", 0, "PASS"), R("b", 1, "PASS"), R("c", 2, "EXEMPT"), R("d", 4, "PASS")]
    assert level_reached(rs) == 4


def test_l3_ignored():
    rs = [R("a", 0, "PASS"), R("b", 1, "PASS"), R("c", 3, "FAIL")]
    assert level_reached(rs) == 1


def test_approved_exception():
    ex = [{"check": "C7.rc_override", "reason": "no rc", "approved_by": "bob", "date": None}]
    out = apply_exceptions([R("C7.rc_override", 1, "FAIL"), R("C1", 1, "PASS")], ex)
    assert [r.result for r in out] == ["EXEMPT", "PASS"]
    assert out[0].evidence == {"original": None, "exception": ex[0]}
    assert level_reached([R("a", 0, "PASS")] + out) == 1


def test_unapproved_exception():
    ex = [{"check": "C7.rc_override", "reason": "why", "approved_by": None, "date": None}]
    rs = [R("a", 0, "PASS"), R("C7.rc_override", 1, "FAIL")]
    out = apply_exceptions(rs, ex)
    assert out[1].result == "FAIL"
    extra = out[-1]
    assert (extra.id, extra.level, extra.clause, extra.result, extra.evidence) == \
        ("kit.exception.C7.rc_override", 0, "kit", "FAIL", "why")
    assert level_reached(out) is None
    assert rs[1].result == "FAIL" and len(rs) == 2  # input untouched


def test_write_and_summary(tmp_path):
    rs = [R("a", 0, "PASS", "ok"), R("b", 1, "FAIL", {"x": 1})]
    p = tmp_path / "r.json"
    write_report(str(p), {"robot": "t"}, rs)
    d = json.loads(p.read_text())
    assert d["meta"] == {"robot": "t"} and d["level"] == 0
    assert d["results"][1] == {"id": "b", "level": 1, "clause": "c", "result": "FAIL", "evidence": {"x": 1}}
    lines = summary(rs).splitlines()
    assert lines[0].startswith("PASS a") and lines[1].startswith("FAIL b") and lines[-1] == "level: L0"
    assert summary([R("a", 0, "FAIL")]).splitlines()[-1] == "level: none"


def test_approved_exception_outside_the_allow_list_is_not_applied():     # final review F2
    for cid, lvl in (("C4.timeout_zero", 1), ("static.double", 0), ("C7.base_silent", 1), ("L4.estop", 4)):
        ex = [{"check": cid, "reason": "self-approved", "approved_by": "me", "date": None}]
        rs = [R("a", 0, "PASS"), R(cid, lvl, "FAIL", "orig")]
        out = apply_exceptions(rs, ex)
        assert (out[1].id, out[1].result, out[1].evidence) == (cid, "FAIL", "orig")
        extra = out[-1]
        assert (extra.id, extra.level, extra.result) == ("kit.exception." + cid, 0, "FAIL")
        assert "cannot be exempted" in extra.evidence
        assert level_reached(out) is None


def test_write_report_level_can_be_null(tmp_path):                       # final review F9: the selftest report
    p = tmp_path / "r.json"
    write_report(str(p), {"kind": "selftest"}, [R("selftest.guard", 0, "PASS")], level=None)
    assert json.loads(p.read_text())["level"] is None
    write_report(str(p), {}, [R("a", 0, "PASS")])
    assert json.loads(p.read_text())["level"] == 0


# --- final review F11: provenance in report meta ------------------------------------------------------------------------

def git(repo, *args):
    return subprocess.run(["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@example.com"] + list(args),
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, check=True).stdout


def test_provenance_of_this_checkout():
    p = report.provenance(REPO)
    assert p["git_head"] == git(REPO, "rev-parse", "HEAD").strip() and re.fullmatch(r"[0-9a-f]{40}", p["git_head"])
    assert isinstance(p["dirty"], list)


def test_provenance_lists_dirty_paths_under_the_kit_dirs_only(tmp_path):
    repo = tmp_path / "r"
    for d in ("tools/conformance", "robots/x", "sites/s", "modules/chassis/d", "modules/other", "docs"):
        (repo / d).mkdir(parents=True)
        (repo / d / "f.txt").write_text("a\n")
    git(repo, "init", "-q")
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", "init")
    for d in ("tools/conformance", "robots/x", "modules/chassis/d", "modules/other", "docs"):
        (repo / d / "f.txt").write_text("b\n")
    (repo / "sites" / "s" / "new.yaml").write_text("x\n")
    p = report.provenance(str(repo))
    assert p["git_head"] == git(repo, "rev-parse", "HEAD").strip()
    assert sorted(p["dirty"]) == ["modules/chassis/d/f.txt", "robots/x/f.txt", "sites/s/new.yaml",
                                  "tools/conformance/f.txt"]


def test_provenance_not_a_git_tree_is_null(tmp_path):
    assert report.provenance(str(tmp_path)) is None


def test_provenance_without_git_is_null(monkeypatch):
    def no_git(*a, **k):
        raise FileNotFoundError(2, "No such file or directory: 'git'")
    monkeypatch.setattr(report.subprocess, "run", no_git)
    assert report.provenance(REPO) is None
