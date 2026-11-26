import json

from conflib.report import CheckResult, apply_exceptions, level_reached, summary, write_report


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
