"""Check results, exceptions, the conformance level (order 0, 1, 2, 4; L3 does not count), and the provenance a report
records (which code and kit files produced it)."""
import json
import subprocess
from dataclasses import asdict, dataclass

LEVELS = (0, 1, 2, 4)
PROVENANCE_PATHS = ("tools/conformance", "robots", "sites", "modules/chassis", "contracts")
GIT_TIMEOUT_S = 10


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
    """FAIL/SKIP with an approved exception become EXEMPT; an exception without approved_by is itself a FAIL, and so
    is one for a check outside kit.EXEMPTABLE (load_kit refuses those already; this holds for any exceptions list, e.g.
    the one live report reads back from a check report): it exempts nothing."""
    from conflib.kit import EXEMPTABLE        # the allow-list lives with the kit.yaml schema
    approved = {e["check"]: e for e in exceptions if e.get("approved_by") and e["check"] in EXEMPTABLE}
    out = []
    for r in results:
        if r.id in approved and r.result in ("FAIL", "SKIP"):
            r = CheckResult(r.id, r.level, r.clause, "EXEMPT",
                            {"original": r.evidence, "exception": approved[r.id]})
        out.append(r)
    for e in exceptions:
        if not e.get("approved_by"):
            out.append(CheckResult("kit.exception." + e["check"], 0, "kit", "FAIL", e.get("reason")))
        elif e["check"] not in EXEMPTABLE:
            out.append(CheckResult("kit.exception." + e["check"], 0, "kit", "FAIL",
                                   "%s cannot be exempted (only %s)" % (e["check"], ", ".join(sorted(EXEMPTABLE)))))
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


_REACHED = object()


def write_report(path, meta, results, level=_REACHED):
    """{"meta", "level", "results"}; level: level_reached(results) by default, None (null) for a report that is no
    conformance level at all (the selftest's)."""
    lv = level_reached(results) if level is _REACHED else level
    with open(str(path), "w") as f:
        json.dump({"meta": meta, "level": lv, "results": [asdict(r) for r in results]},
                  f, indent=2, ensure_ascii=False)
        f.write("\n")


def _git(repo, *args):
    """git's stdout, or None when git is missing, fails or hangs. --no-optional-locks: never writes the index (the
    repo may be a read-only checkout)."""
    try:
        r = subprocess.run(["git", "--no-optional-locks", "-C", str(repo)] + list(args), stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, universal_newlines=True, timeout=GIT_TIMEOUT_S)
    except (OSError, subprocess.SubprocessError):
        return None
    return r.stdout if r.returncode == 0 else None


def provenance(repo, paths=None):
    """meta.provenance of a report: {"git_head": the checked-out commit, "dirty": the paths `git status --porcelain`
    lists under PROVENANCE_PATHS (uncommitted changes to the tool, the profiles, the sites, the chassis drivers and
    doubles), "interfaces": the interface versions of that Dora Nav (contracts/versions.yaml, R1; left out when the
    tree has none)}. Best effort: None when git is unavailable or repo is no git work tree; "dirty" None when only the
    status cannot be read."""
    head = _git(repo, "rev-parse", "HEAD")
    if not head or not head.strip():
        return None
    st = _git(repo, "status", "--porcelain", "--", *(PROVENANCE_PATHS if paths is None else paths))
    dirty = None if st is None else [line[3:] for line in st.splitlines() if len(line) > 3]
    out = {"git_head": head.strip(), "dirty": dirty}
    ifs = interfaces(repo)
    if ifs is not None:
        out["interfaces"] = ifs
    return out


def interfaces(repo):
    """{interface: "MAJOR.MINOR"} of the Dora Nav tree repo (contracts/versions.yaml), None when it has none."""
    import os
    from profile_lib.schema import ProfileError
    from profile_lib.versions import VERSIONS_FILE, load_versions, version_strings
    if not os.path.isfile(os.path.join(str(repo), VERSIONS_FILE)):
        return None
    try:
        return version_strings(load_versions(repo))
    except ProfileError:
        return None


def package_provenance(layout):
    """meta.package_provenance of a report on a robot package: the package's git head and every uncommitted path in
    it (provenance; null when it is no git work tree), and its manifest's name, manifest_version (null: the format
    before 1.0), requires and warnings (profile_lib.layout.read_manifest)."""
    p = provenance(layout.package, paths=()) or {"git_head": None, "dirty": None}
    m = layout.manifest or {}
    p.update(package=m.get("package"), manifest_version=m.get("manifest_version"), requires=m.get("requires"),
             warnings=list(layout.warnings))
    return p


def packages_provenance(layout):
    """meta.packages_provenance: one entry per package, in search order, even for one:
    {"package": name, "path": dir, "git_head": commit or None, "dirty": [uncommitted paths] or None}. Git best effort
    as in provenance(); the package's own state is every uncommitted path in it."""
    out = []
    for p in layout.packages:
        pv = provenance(p, paths=()) or {}
        out.append({"package": layout.package_name(p), "path": p,
                    "git_head": pv.get("git_head"), "dirty": pv.get("dirty")})
    return out


def _brief(ev, n=100):
    s = ev if isinstance(ev, str) else json.dumps(ev, ensure_ascii=False, default=str)
    s = " ".join(s.split())
    return s if len(s) <= n else s[:n - 3] + "..."


def summary(results):
    lines = ["%s %s — %s" % (r.result, r.id, _brief(r.evidence)) for r in results]
    lv = level_reached(results)
    lines.append("level: " + ("none" if lv is None else "L%d" % lv))
    return "\n".join(lines)
