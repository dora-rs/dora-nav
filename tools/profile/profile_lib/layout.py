"""Where a render or a conformance run reads its inputs and writes its outputs (robot packages, 2026-11-29; plan
docs/superpowers/plans/2026-11-29-robot-package-plan.md).

A Layout is the Dora Nav tree -- its string value is that tree's root, so every caller that joins module defaults,
templates or tools onto `repo` keeps working unchanged -- plus, optionally:

  package    a robot package outside the tree, laid out like the tree: robots/<robot>/{robot,kit}.yaml,
             robots/_drivers/<driver>.yaml, sites/<site>/site.yaml (docs/INTEGRATION.md). Robots, sites and driver
             descriptions are looked up in the package first, then in the tree, so the tree's sensor drivers are
             reused. A name found in both is an error: a package never shadows the tree.
  workspace  where renders go: <workspace>/apps/<apps_dir>/ instead of the tree's apps/. A package needs one (the
             tree stays read-only); the tree's own robots may use one too.

Relative paths in a driver description are relative to the root that holds it. In the tree, node.path keeps its
historical convention (relative to apps/<apps_dir>/, where dora runs the dataflow) and config.default /
double.program are relative to the tree root; in a package every one of them, node.path included, is relative to
the package root. A render into a workspace writes absolute node paths, since the dataflow no longer sits in the
tree's apps/ (render_dataflow.node_path). Without a package and a workspace everything is as before.

The package's manifest (dora_nav_package.yaml, read_manifest) is read and its `requires` checked against the core's
interface versions (contracts/versions.yaml, profile_lib/versions.py) when the Layout is made, so before any profile,
site or driver file of the package is parsed: a package that needs a newer profile format gets a version error that
names both versions, not an `unknown field`."""
import os

import yaml

from .schema import ProfileError
from .versions import REQUIRABLE, check_requires, has_upper_bound, load_versions, parse_range, parse_version

PACKAGE_MANIFEST = "dora_nav_package.yaml"   # marks a robot package's root: its name, the interface versions it
                                             # needs (requires), the Dora Nav commits it was accepted with (verified)
# manifest format 1.1 (docs/INTEGRATION.md section 9): section -> its keys (fingerprinted, contracts/versions.yaml)
MANIFEST_KEYS = {
    "": ("manifest_version", "package", "requires", "verified", "provides", "depends"),
    "requires": REQUIRABLE,
    "verified[]": ("core", "package_commit", "date", "levels", "report"),
    "verified[].core": ("repo", "branch", "commit"),
    "provides": ("robots", "drivers", "sites", "modules"),
    "depends[]": ("package", "commit"),
}
# the keys a later manifest format added -> that format (nav modules C4: 1.1). A manifest declaring an older
# manifest_version may not use them: an older Dora Nav reads it, and would refuse them as unknown fields instead of
# refusing the package by its manifest format
MANIFEST_SINCE = {"depends": "1.1", "provides.modules": "1.1"}
# before manifest_version (the M2 packages, 2026-11-29): package, dora_nav {repo, branch, commit},
# chassis_contract_version, provides; read as one verified record, with a warning (no compatibility range)
OLD_MANIFEST_KEYS = ("package", "name", "dora_nav", "chassis_contract_version", "provides")


def read_manifest(package, core):
    """<package>/dora_nav_package.yaml, checked against the core's interface versions before anything else of the
    package is read: {"manifest_version": "M.m" or None (the old format), "package": name, "requires": {interface:
    "range"}, "verified": [...], "provides": {...}, "warnings": [str]}. ProfileError on a malformed manifest, a
    manifest format this core does not read, or an interface version the core does not provide."""
    path = os.path.join(package, PACKAGE_MANIFEST)
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise ProfileError("%s: (file): cannot read: %s" % (path, e.strerror))
    except yaml.YAMLError as e:
        raise ProfileError("%s: (file): invalid YAML: %s" % (path, str(e).replace("\n", " ")))

    def fail(field, reason):
        raise ProfileError("%s: %s: %s" % (path, field, reason))

    if data is None:
        data = {}
    if not isinstance(data, dict):
        fail("(file)", "top level must be a mapping")
    versions = load_versions(core)
    core_manifest = versions["interfaces"]["package_manifest"]["version"]
    if "manifest_version" not in data:
        return _old_manifest(data, path, fail, versions)
    try:
        mv = parse_version(data["manifest_version"], "manifest_version")
    except ValueError as e:
        fail("manifest_version", str(e))
    name = data.get("package")
    who = name if isinstance(name, str) and name else os.path.basename(package.rstrip(os.sep))
    if mv.major != core_manifest.major or mv > core_manifest:
        fail("manifest_version", "%s uses manifest format %s; this Dora Nav reads %d.0 to %s (contracts/versions.yaml). "
             "%s" % (who, mv, core_manifest.major, core_manifest,
                     "Use a newer Dora Nav or an older package." if mv > core_manifest
                     else "Use an older Dora Nav or a newer package."))
    for key in data:
        if key not in MANIFEST_KEYS[""]:
            fail(key, "unknown field (manifest format %s: %s)" % (mv, ", ".join(MANIFEST_KEYS[""])))
    if not isinstance(name, str) or not name:
        fail("package", "expected the package's name, got %r" % (name,))

    def since(field):
        need = parse_version(MANIFEST_SINCE[field])
        if mv < need:
            fail(field, "needs manifest format %s or later (write manifest_version: \"%s\"); this manifest declares %s"
                 % (need, need, mv))
    req = data.get("requires")
    if not isinstance(req, dict) or not req:
        fail("requires", "missing: the interface versions this package needs, e.g. robot_profile: \">=1.0,<2\" "
             "(docs/INTEGRATION.md section 9)")
    requires, parsed, warnings = {}, {}, []
    for key, value in req.items():
        if key not in REQUIRABLE:
            if key in versions["interfaces"] or not isinstance(key, str):
                fail("requires." + str(key), "not an interface a package can require (%s)" % ", ".join(REQUIRABLE))
            fail("requires." + key, "%s requires an interface %r this Dora Nav does not provide (%s: %s). Use a "
                 "newer Dora Nav or an older package." % (name, key, "contracts/versions.yaml",
                                                         ", ".join(REQUIRABLE)))
        if key == "sensor_formats":
            if not isinstance(value, list) or not value or any(not isinstance(v, str) for v in value):
                fail("requires.sensor_formats", "expected a list of format names, e.g. [XYZITRR], got %r" % (value,))
            parsed[key], requires[key] = list(value), list(value)
            continue
        try:
            rng = parse_range(value, "requires." + key)
        except ValueError as e:
            fail("requires." + key, str(e))
        if not has_upper_bound(rng):
            warnings.append("%s: requires.%s %s has no upper bound: a later major of %s may not work with this "
                            "package (write e.g. \"%s,<%d\")" % (path, key, value, key, value,
                                                                   versions["interfaces"][key]["version"].major + 1))
        parsed[key], requires[key] = rng, " ".join(value.split())
    verified = data.get("verified") or []
    if not isinstance(verified, list) or any(not isinstance(v, dict) for v in verified):
        fail("verified", "expected a list of {core: {repo, commit}, package_commit, date, levels, report}")
    for i, v in enumerate(verified):
        for key in v:
            if key not in MANIFEST_KEYS["verified[]"]:
                fail("verified[%d].%s" % (i, key), "unknown field")
        c = v.get("core")
        if not isinstance(c, dict) or not isinstance(c.get("commit"), str):
            fail("verified[%d].core" % i, "expected {repo, commit} of the Dora Nav it was accepted with")
        for key in c:
            if key not in MANIFEST_KEYS["verified[].core"]:
                fail("verified[%d].core.%s" % (i, key), "unknown field")
    provides = data.get("provides") or {}
    if not isinstance(provides, dict) or any(k not in MANIFEST_KEYS["provides"] for k in provides):
        fail("provides", "expected a mapping with %s" % ", ".join(MANIFEST_KEYS["provides"]))
    if "modules" in provides:
        since("provides.modules")
    if "depends" in data:
        since("depends")
        depends = data["depends"]
        if not isinstance(depends, list) or any(not isinstance(d, dict) for d in depends):
            fail("depends", "expected a list of {package, commit}")
        for i, d in enumerate(depends):
            for key in d:
                if key not in MANIFEST_KEYS["depends[]"]:
                    fail("depends[%d].%s" % (i, key), "unknown field")
            if not isinstance(d.get("package"), str) or not d["package"]:
                fail("depends[%d].package" % i, "expected the name of a package given with another --package, got %r"
                     % (d.get("package"),))
    try:
        check_requires(parsed, versions, name, requires)
    except ProfileError as e:
        raise ProfileError("%s: %s" % (path, e))
    return {"manifest_version": str(mv), "package": name, "requires": requires, "verified": verified,
            "provides": provides, "warnings": warnings}


def _old_manifest(data, path, fail, versions):
    """The manifest before manifest_version: its dora_nav commit as one verified record, no requires (warning)."""
    for key in data:
        if key not in OLD_MANIFEST_KEYS:
            fail(key, "unknown field (no manifest_version: the format before 1.0, keys %s)"
                 % ", ".join(OLD_MANIFEST_KEYS))
    name = data.get("package") or data.get("name") or os.path.basename(os.path.dirname(path))
    verified, requires = [], {}
    dn = data.get("dora_nav")
    if isinstance(dn, dict) and isinstance(dn.get("commit"), str):
        verified.append({"core": {k: dn[k] for k in ("repo", "branch", "commit") if k in dn}})
    if "chassis_contract_version" in data:       # the chassis contract's major
        try:
            major = parse_version(data["chassis_contract_version"], "chassis_contract_version").major
        except ValueError as e:
            fail("chassis_contract_version", str(e))
        rng = [(">=", parse_version(major)), ("<", parse_version(major + 1))]
        requires["chassis_contract"] = ">=%d.0,<%d" % (major, major + 1)
        try:
            check_requires({"chassis_contract": rng}, versions, name, requires)
        except ProfileError as e:
            raise ProfileError("%s: %s" % (path, e))
    # the format to move to is this core's: it reads everything an old manifest may hold (provides.modules needs 1.1)
    current = versions["interfaces"]["package_manifest"]["version"]
    warn = ("%s: no manifest_version: %s declares no compatibility range (requires); it was checked only with the "
            "Dora Nav commit it names (dora_nav.commit). Move it to manifest format %s (manifest_version: \"%s\" and "
            "requires, docs/INTEGRATION.md section 9)" % (path, name, current, current))
    return {"manifest_version": None, "package": name, "requires": requires, "verified": verified,
            "provides": data.get("provides") or {}, "warnings": [warn]}


class Layout(str):
    """The Dora Nav tree root (the str value), robot packages outside it (none, one or several) and a workspace.

    `package` may be a path, a list of paths or None. `.packages` is the tuple of their absolute paths, in the order
    given -- the order they are searched in, the tree last; `.package` is the first one or None. A name (robot, site,
    driver, module) found in two roots is an error naming them all. A package's dora_nav_package.yaml may list
    `depends: [{package: <name>, commit: <sha>}]`: a dependency not among the packages is an error, a package at
    another commit is a warning (`.warnings`; nothing is downloaded)."""

    def __new__(cls, core, package=None, workspace=None):
        self = super().__new__(cls, os.path.abspath(str(core)))
        self.core = str.__str__(self)
        if package is None or package == "":
            pkgs = []
        elif isinstance(package, (list, tuple)):
            pkgs = [str(p) for p in package if p]
        else:
            pkgs = [str(package)]
        self.packages = tuple(os.path.abspath(p) for p in pkgs)
        self.package = self.packages[0] if self.packages else None
        self.workspace = os.path.abspath(str(workspace)) if workspace else None
        self.warnings = []
        if self.packages and self.workspace is None:
            raise ProfileError("--package %s: needs --workspace: a package's renders and reports never go into the "
                               "Dora Nav tree" % self.package)
        for p in self.packages:
            if not os.path.isfile(os.path.join(p, PACKAGE_MANIFEST)):
                raise ProfileError("--package %s: no %s, not a robot package (docs/INTEGRATION.md)"
                                   % (p, PACKAGE_MANIFEST))
        if len(set(self.packages)) != len(self.packages):
            raise ProfileError("--package: the same package given twice (%s)" % ", ".join(self.packages))
        # first: each package's manifest against the core's interface versions, before any of its files is parsed
        self.manifests = tuple(read_manifest(p, self.core) for p in self.packages)
        self.manifest = self.manifests[0] if self.manifests else None
        for m in self.manifests:
            self.warnings.extend(m["warnings"])
        if self.workspace is not None and _inside(self.workspace, self.core):
            raise ProfileError("--workspace %s: inside the Dora Nav tree %s; a workspace is outside it"
                               % (self.workspace, self.core))
        self._check_provides_modules()
        self._check_depends()
        return self

    @property
    def external(self):
        """Renders go outside the tree (a workspace): node paths are written absolute."""
        return self.workspace is not None

    def roots(self):
        """The packages in the order given, then the tree."""
        return list(self.packages) + [self.core]

    def raw_manifest(self, root):
        """The parsed dora_nav_package.yaml of a package root ({} when it is not a mapping)."""
        data = _read_manifest(root)
        return data if isinstance(data, dict) else {}

    def package_name(self, root):
        """The package's name (`package:` of its manifest, else its directory name); "-" stays as written."""
        name = self.raw_manifest(root).get("package")
        return str(name) if name else os.path.basename(os.path.abspath(root))

    def _check_provides_modules(self):
        """provides.modules of each manifest (when present): every listed module is modules/_catalog/<name>.yaml of
        that package (an error otherwise); a module file of the package that is not listed is a warning."""
        for p in self.packages:
            mf = os.path.join(p, PACKAGE_MANIFEST)
            prov = self.raw_manifest(p).get("provides")
            if not isinstance(prov, dict) or "modules" not in prov:
                continue
            listed = prov["modules"] if prov["modules"] is not None else []
            if not isinstance(listed, list) or not all(isinstance(n, str) and n for n in listed):
                raise ProfileError("%s: provides.modules: must be a list of module names" % mf)
            for n in listed:
                if n != os.path.basename(n) or not os.path.isfile(os.path.join(p, "modules", "_catalog", n + ".yaml")):
                    raise ProfileError("%s: provides.modules: module %s is not in this package "
                                       "(modules/_catalog/%s.yaml)" % (mf, n, n))
            cat = os.path.join(p, "modules", "_catalog")
            files = sorted(f[:-5] for f in os.listdir(cat) if f.endswith(".yaml")) if os.path.isdir(cat) else []
            for n in files:
                if n not in listed:
                    self.warnings.append("package %s: module %s is in modules/_catalog but not listed in "
                                         "provides.modules of %s" % (self.package_name(p), n, mf))

    def _check_depends(self):
        names = {}
        for p in self.packages:
            names.setdefault(self.package_name(p), p)
        for p in self.packages:
            deps = self.raw_manifest(p).get("depends") or []
            if not isinstance(deps, list):
                raise ProfileError("%s: depends: must be a list of {package, commit}" % os.path.join(p, PACKAGE_MANIFEST))
            for d in deps:
                if not isinstance(d, dict) or not d.get("package"):
                    raise ProfileError("%s: depends: each entry needs a package name (and optionally a commit)"
                                       % os.path.join(p, PACKAGE_MANIFEST))
                dep = str(d["package"])
                if dep not in names:
                    raise ProfileError("package %s depends on package %s, which is not given: add --package <the %s "
                                       "checkout> (packages are never downloaded)"
                                       % (self.package_name(p), dep, dep))
                want = d.get("commit")
                if want:
                    have = _git_head(names[dep])
                    want = str(want)
                    if have is None:
                        self.warnings.append("package %s depends on %s at commit %s; %s is no git work tree, so its "
                                             "commit cannot be checked" % (self.package_name(p), dep, want, names[dep]))
                    elif not (have.startswith(want) or want.startswith(have)):
                        self.warnings.append("package %s depends on %s at commit %s; %s is at %s"
                                             % (self.package_name(p), dep, want, names[dep], have))

    def _find(self, kind, rel):
        hits = [r for r in self.roots() if os.path.exists(os.path.join(r, rel))]
        if len(hits) > 1:
            raise ProfileError("%s: found in %s; a package may not shadow a %s of Dora Nav or of another package, "
                               "give it another name" % (rel, " and ".join(hits), kind))
        root = hits[0] if hits else self.core   # not found: the tree's path, so the loader's error names it
        return os.path.join(root, rel), root

    def robot(self, name):
        """(robots/<name>/robot.yaml, the root holding it)."""
        return self._find("robot", os.path.join("robots", name, "robot.yaml"))

    def site(self, name):
        return self._find("site", os.path.join("sites", name, "site.yaml"))

    def driver(self, name):
        return self._find("driver", os.path.join("robots", "_drivers", name + ".yaml"))

    def module(self, name):
        """(modules/_catalog/<name>.yaml or modules/_catalog/spine/<name>.yaml, the root holding it). Found twice
        (two roots, or the catalog and its spine directory) is an error."""
        if not isinstance(name, str) or not name or name != os.path.basename(name) or name.startswith("."):
            raise ProfileError("module %r: not a module name" % (name,))
        rels = [os.path.join("modules", "_catalog", name + ".yaml"),
                os.path.join("modules", "_catalog", "spine", name + ".yaml")]
        hits = [(r, rel) for r in self.roots() for rel in rels if os.path.exists(os.path.join(r, rel))]
        if len({r for r, _ in hits}) > 1:
            raise ProfileError("%s: found in %s; a package may not shadow a module of Dora Nav or of another "
                               "package, give it another name"
                               % (hits[0][1], " and ".join(sorted({r for r, _ in hits}, key=self.roots().index))))
        if len(hits) > 1:
            raise ProfileError("module %s: found twice (%s); a module is in modules/_catalog or modules/_catalog/spine, "
                               "not both" % (name, ", ".join(self.display(os.path.join(r, rel)) for r, rel in hits)))
        root, rel = hits[0] if hits else (self.core, rels[0])   # not found: the tree's path, so the loader names it
        return os.path.join(root, rel), root

    def kit(self, robot):
        """robots/<robot>/kit.yaml next to that robot's robot.yaml."""
        _, root = self.robot(robot)
        return os.path.join(root, "robots", robot, "kit.yaml")

    def apps(self, apps_dir):
        """The directory a robot's dataflow and gen/ are rendered into."""
        return os.path.join(self.workspace or self.core, "apps", apps_dir)

    def in_package(self, root):
        return os.path.abspath(root) in self.packages

    def display(self, path):
        """A path as messages name it: relative to the tree for the tree's files (as before packages existed),
        absolute for a package's."""
        path = os.path.abspath(path)
        if any(_inside(path, p) for p in self.packages):
            return path
        if _inside(path, self.core):
            return os.path.relpath(path, self.core)
        return path


def as_layout(repo):
    """repo as a Layout (a plain path: the tree alone, as before packages existed)."""
    return repo if isinstance(repo, Layout) else Layout(repo)


def _read_manifest(root):
    """The parsed dora_nav_package.yaml of a root: None when the file is not there; an unparseable file or a top level
    that is not a mapping is a ProfileError naming the file."""
    import yaml
    path = os.path.join(root, PACKAGE_MANIFEST)
    if not os.path.isfile(path):
        return None
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        raise ProfileError("%s: yaml: %s" % (path, " ".join(str(e).split())))
    if data is not None and not isinstance(data, dict):
        raise ProfileError("%s: top level: expected a mapping, got %s" % (path, type(data).__name__))
    return data


def _git_head(path):
    import subprocess
    try:
        out = subprocess.run(["git", "-C", path, "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return None
    return out.stdout.strip() if out.returncode == 0 and out.stdout.strip() else None


def _inside(path, root):
    path, root = os.path.abspath(path), os.path.abspath(root)
    return path == root or path.startswith(root.rstrip(os.sep) + os.sep)
