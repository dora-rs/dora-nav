"""Site resources and versioned map bundles (nav modules P1b, Task 3; spec 9.2, 12.1).

A site's `map:` is a table of resource types. `pcd` and `grid_yaml` are the legacy keys (a file each). Any other key is a
resource type a module description declares in `bundles: {<type>: {files: [...], provides: {grid_yaml: <file>}}}`; the
site gives it as `<map dir>/current`. The bundle format is the one the outside package's map store writes:

  <map dir>/versions/<name>/<files...>, manifest.yaml     <name>: YYYYmmddTHHMMSSZ (maybe -1, -2)
  <map dir>/current -> versions/<name>                    a relative symlink, replaced atomically
  manifest.yaml: bundle: <type>, bundle_version: 1, created_utc, files: [{name, sha256, bytes}], extra: {...}

resolve_bundle reads `current` ONCE, verifies the version against its manifest and returns the version directory's
absolute path; the renderer writes that path into every config, so a running dataflow never sees a half-switched map.
No concrete resource type name appears in this module: types come from the descriptions and the site."""
import hashlib
import os
import re

import yaml

from .schema import MAP_TYPE_RE, ProfileError

LEGACY_KEYS = ("pcd", "grid_yaml")      # the site's own files, not bundles
MANIFEST = "manifest.yaml"
BUNDLE_VERSION = 1
SHA_RE = re.compile(r"[0-9a-f]{64}")
PROVIDES = ("grid_yaml",)               # what a bundle can provide to the renderer


def safe_name(n):
    """A file or version name inside a bundle: one path component (the map store's rule), not the manifest."""
    return isinstance(n, str) and n not in ("", ".", "..") and "/" not in n and "\0" not in n and "\n" not in n


def placeholder(rtype):
    """@MAP_<TYPE>@: the type upper-cased, `.` and `-` made `_`."""
    return "@MAP_%s@" % rtype.upper().replace(".", "_").replace("-", "_")


def check_spec(spec, where):
    """The shape of one `bundles.<type>` entry of a description (modules.check_module): {files: [names], provides:
    {grid_yaml: <one of files>}}. ProfileError "<where>: <field>: <reason>"."""
    def fail(field, reason):
        raise ProfileError("%s: %s: %s" % (where, field, reason))

    if not isinstance(spec, dict):
        fail("(entry)", "expected a mapping {files, provides?}, got %r" % (spec,))
    for k in spec:
        if k not in ("files", "provides"):
            fail(k, "unknown field (known: files, provides)")
    files = spec.get("files")
    if not isinstance(files, list) or not files:
        fail("files", "expected a non-empty list of file names, got %r" % (files,))
    for f in files:
        if not safe_name(f) or f == MANIFEST:
            fail("files", "%r is not a file name of the bundle (one path component, not %s)" % (f, MANIFEST))
    if len(set(files)) != len(files):
        fail("files", "a file is listed twice")
    prov = spec.get("provides", {})
    if not isinstance(prov, dict):
        fail("provides", "expected a mapping, got %r" % (prov,))
    for k, v in prov.items():
        if k not in PROVIDES:
            fail("provides.%s" % k, "unknown (known: %s)" % ", ".join(PROVIDES))
        if v not in files:
            fail("provides.%s" % k, "%r is not one of files" % (v,))


def _sha256(path):
    h, size = hashlib.sha256(), 0
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
            size += len(chunk)
    return h.hexdigest(), size


def _link_target(link, where):
    """The one version name `current` points at: exactly versions/<name> (relative, normalized), else refused."""
    def fail(reason):
        raise ProfileError("%s: %s: %s" % (where, link, reason))

    if os.path.basename(link) != "current":
        fail("expected a path ending in /current (the bundle's symlink), got %r" % os.path.basename(link))
    if not os.path.islink(link):
        fail("%s" % ("not a symlink; a map bundle's `current` is the relative symlink versions/<name>"
                     if os.path.lexists(link) else "no such symlink (no map bundle there yet?)"))
    target = os.readlink(link)
    parts = target.split("/")
    if len(parts) != 2 or parts[0] != "versions" or not safe_name(parts[1]):
        fail("-> %s is not of the form versions/<name> (relative, no ./, no trailing /, no ..)" % target)
    return parts[1]


def _manifest(path, where, rtype):
    """The checked manifest: {file name: (sha256, bytes)}."""
    def fail(field, reason):
        raise ProfileError("%s: %s: %s: %s" % (where, path, field, reason))

    try:
        with open(path) as f:
            m = yaml.safe_load(f)
    except OSError as e:
        fail("(file)", "cannot read: %s" % e.strerror)
    except yaml.YAMLError as e:
        fail("(file)", "invalid YAML: %s" % str(e).replace("\n", " "))
    if not isinstance(m, dict):
        fail("(file)", "top level must be a mapping")
    if rtype is not None and m.get("bundle") != rtype:
        fail("bundle", "expected %s, got %r (not a bundle of this resource type)" % (rtype, m.get("bundle")))
    if isinstance(m.get("bundle_version"), bool) or m.get("bundle_version") != BUNDLE_VERSION:
        fail("bundle_version", "expected %d, got %r (unsupported)" % (BUNDLE_VERSION, m.get("bundle_version")))
    files = m.get("files")
    if not isinstance(files, list):
        fail("files", "expected a list of {name, sha256, bytes}, got %r" % (files,))
    out = {}
    for i, e in enumerate(files):
        at = "files[%d]" % i
        if not isinstance(e, dict):
            fail(at, "expected {name, sha256, bytes}, got %r" % (e,))
        name, sha, size = e.get("name"), e.get("sha256"), e.get("bytes")
        if not safe_name(name) or name == MANIFEST:
            fail(at + ".name", "%r is not a file name of the bundle" % (name,))
        if not isinstance(sha, str) or not SHA_RE.fullmatch(sha):
            fail(at + ".sha256", "expected 64 lowercase hex digits, got %r" % (sha,))
        if isinstance(size, bool) or not isinstance(size, int) or size < 0:
            fail(at + ".bytes", "expected a size >= 0, got %r" % (size,))
        if name in out:
            fail(at + ".name", "%s is listed twice" % name)
        out[name] = (sha, size)
    return out


def resolve_bundle(site_dir_value, spec, where, rtype=None):
    """The absolute path of the version directory the bundle's `current` (site_dir_value: <map dir>/current) points
    at, read once; every file of spec["files"] is there and matches the manifest (sha256, bytes), as is every other
    file the manifest lists. rtype (optional): the manifest's `bundle` must equal it. where: what the errors name first
    (e.g. "sites/x/site.yaml: map.<type>"). Any problem: ProfileError naming the file."""
    link = os.path.abspath(site_dir_value)
    name = _link_target(link, where)
    map_dir = os.path.dirname(link)
    vdir = os.path.join(map_dir, "versions", name)
    if not os.path.isdir(vdir):
        raise ProfileError("%s: %s: current points at the missing version directory %s" % (where, link, vdir))
    mpath = os.path.join(vdir, MANIFEST)
    if not os.path.isfile(mpath):
        raise ProfileError("%s: %s: no %s: the version is incomplete (the map store writes it last)"
                           % (where, mpath, MANIFEST))
    listed = _manifest(mpath, where, rtype)
    for f in spec["files"]:
        if f not in listed:
            raise ProfileError("%s: %s: not listed (the description needs %s in the bundle)" % (where, mpath, f))
    for f in list(spec["files"]) + [f for f in listed if f not in spec["files"]]:
        path = os.path.join(vdir, f)
        try:
            sha, size = _sha256(path)
        except OSError as e:
            raise ProfileError("%s: %s: cannot read: %s" % (where, path, e.strerror or e))
        want_sha, want_size = listed[f]
        if size != want_size:
            raise ProfileError("%s: %s: %d bytes, the manifest says %d" % (where, path, size, want_size))
        if sha != want_sha:
            raise ProfileError("%s: %s: sha256 mismatch (the manifest says %s, the file is %s)"
                               % (where, path, want_sha, sha))
    return vdir


def bundle_file(version_dir, name):
    """The absolute path of file `name` of a resolved version directory."""
    if not safe_name(name):
        raise ProfileError("%s: %r is not a file name of the bundle" % (version_dir, name))
    return os.path.join(version_dir, name)


# --- a site against the chosen modules ---

def site_needs(m, flow):
    """The site resources module m needs in this flow: requires.site as a list (every flow) or by flow (a flow
    without a key needs nothing)."""
    s = (m.get("requires") or {}).get("site") or []
    return list(s.get(flow, [])) if isinstance(s, dict) else list(s)


def declared(modules):
    """{type: (spec, module file)} of the `bundles` of these modules; the same type declared differently by two
    modules is an error naming both descriptions."""
    out = {}
    for m in modules:
        for t, spec in (m.get("bundles") or {}).items():
            if t in out and out[t][0] != spec:
                raise ProfileError("%s: bundles.%s: differs from the declaration in %s (one resource type, one "
                                   "description of its files)" % (m["_file"], t, out[t][1]))
            out.setdefault(t, (spec, m["_file"]))
    return out


def resolve_site(site, site_file, modules, flow):
    """Pins the bundles of the site that the chosen modules declare, and checks the modules' requires.site for this
    flow. Returns {"resources": {type: version dir}, "grid_yaml": <path or None>}. The pins are kept in
    site["_pinned"], so one site dict is resolved once however many renders (configs, bridge, dataflow) read it;
    load the site again for a new render. A mapping render has no site: nothing to do."""
    if site is None or flow == "mapping":
        return {"resources": {}, "grid_yaml": None}
    mp = site["map"]
    decl = declared(modules)
    pinned = site.setdefault("_pinned", {})
    resources, seen = {}, {}
    for t, (spec, _) in decl.items():
        if t not in mp or t in LEGACY_KEYS:
            continue
        if t not in pinned:
            pinned[t] = resolve_bundle(mp[t], spec, "%s: map.%s" % (site_file, t), t)
        resources[t] = pinned[t]
        ph = placeholder(t)
        if ph in seen:
            raise ProfileError("%s: map.%s: the placeholder %s is also map.%s's; rename one resource type"
                               % (site_file, t, ph, seen[ph]))
        seen[ph] = t
    grid = _grid_yaml(mp, site_file, decl, resources)
    for m in modules:
        for need in site_needs(m, flow):
            have = grid if need == "grid_yaml" else mp.get(need)
            if have is None:
                raise ProfileError("%s: map.%s: missing (module %s needs it: %s: requires.site)"
                                   % (site_file, need, m["module"], m["_file"]))
    return {"resources": resources, "grid_yaml": grid}


def _grid_yaml(mp, site_file, decl, resources):
    """The site's grid_yaml when it gives one, else the one file a pinned bundle provides (two: refused)."""
    if mp.get("grid_yaml") is not None:
        return mp["grid_yaml"]
    found = [(t, bundle_file(d, decl[t][0]["provides"]["grid_yaml"])) for t, d in resources.items()
             if "grid_yaml" in decl[t][0].get("provides", {})]
    if len(found) > 1:
        raise ProfileError("%s: map: no grid_yaml, and %s all provide one; give map.grid_yaml"
                           % (site_file, ", ".join("map.%s" % t for t, _ in found)))
    return found[0][1] if found else None
