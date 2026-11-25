"""Check results, exceptions, and the conformance level (order 0, 1, 2, 4; L3 does not count)."""
import json
from dataclasses import asdict, dataclass

LEVELS = (0, 1, 2, 4)


class EnvError(Exception):
    """A usage or environment problem (not a driver's fault): the run ends with exit code 2."""


@dataclass
class CheckResult:
    id: str
    level: int
    clause: str
    result: str      # PASS | FAIL | SKIP | EXEMPT
    evidence: object = None


def apply_exceptions(results, exceptions):
    """FAIL/SKIP with an approved exception become EXEMPT; an exception without approved_by is itself a FAIL."""
    approved = {e["check"]: e for e in exceptions if e.get("approved_by")}
    out = []
    for r in results:
        if r.id in approved and r.result in ("FAIL", "SKIP"):
            r = CheckResult(r.id, r.level, r.clause, "EXEMPT",
                            {"original": r.evidence, "exception": approved[r.id]})
        out.append(r)
    for e in exceptions:
        if not e.get("approved_by"):
            out.append(CheckResult("kit.exception." + e["check"], 0, "kit", "FAIL", e.get("reason")))
    return out


def level_reached(results):
    """Highest level with at least one result where it and every lower level (L3 excluded) are PASS/EXEMPT."""
    reached = None
    for lv in LEVELS:
        rs = [r for r in results if r.level == lv]
        if not rs or any(r.result not in ("PASS", "EXEMPT") for r in rs):
            break
        reached = lv
    return reached


def write_report(path, meta, results):
    with open(str(path), "w") as f:
        json.dump({"meta": meta, "level": level_reached(results), "results": [asdict(r) for r in results]},
                  f, indent=2, ensure_ascii=False)
        f.write("\n")


def _brief(ev, n=100):
    s = ev if isinstance(ev, str) else json.dumps(ev, ensure_ascii=False, default=str)
    s = " ".join(s.split())
    return s if len(s) <= n else s[:n - 3] + "..."


def summary(results):
    lines = ["%s %s — %s" % (r.result, r.id, _brief(r.evidence)) for r in results]
    lv = level_reached(results)
    lines.append("level: " + ("none" if lv is None else "L%d" % lv))
    return "\n".join(lines)
