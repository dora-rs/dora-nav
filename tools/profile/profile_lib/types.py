"""Port type registry: <root>/types/types.yaml for every root (spec section 7).

Types are concrete; an input lists the exact types it accepts, never a wildcard.
Errors read "<file>: <type>.<field>: <reason>" (ProfileError).
"""
import os
import re

import yaml

from .schema import ProfileError

TYPE_NAME_RE = re.compile(r"^[a-z][a-z0-9_]*(\.[A-Za-z0-9_]+)*/v[1-9][0-9]*$")
CLOCKS = ("mono", "proc", "wall", "none")
ENCODINGS = ("json", "binary")
FIELD_TYPES = {"f64": 8, "f32": 4, "u32": 4, "i32": 4, "u8": 1}
REGISTRY = os.path.join("types", "types.yaml")
_REQUIRED = ("name", "encoding", "clock", "frame", "doc", "summary")
OPTIONAL_KEYS = ("layout", "stamp")      # an entry's other keys: a binary type's layout, a mono type's stamp
LAYOUT_KEYS = ("name", "type", "count")  # a layout field
STAMP_KINDS = ("binary_f64_at", "json")  # where a mono type's stamp is
# (the key tables above, the clocks, encodings, field types and the core's types are the port_types fingerprint,
# profile_lib/versions.py; a type's own version is the /vN of its name)
_DOTTED = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)*$")


def _fail(name, field, reason):
    raise ProfileError("%s: %s.%s: %s" % (REGISTRY, name, field, reason))


def _check_layout(name, e):
    lay = e.get("layout")
    if not isinstance(lay, list) or not lay:
        _fail(name, "layout", "a binary type needs a layout: a non-empty list of {name, type}")
    seen, offsets, off = [], {}, 0
    for i, f in enumerate(lay):
        where = "layout[%d]" % i
        if not isinstance(f, dict) or not isinstance(f.get("name"), str) or not f["name"]:
            _fail(name, "layout", "%s: needs a name" % where)
        if f.get("type") not in FIELD_TYPES:
            _fail(name, "layout", "%s (%s): type must be one of %s, got %r"
                  % (where, f["name"], "/".join(FIELD_TYPES), f.get("type")))
        if set(f) - set(LAYOUT_KEYS):
            _fail(name, "layout", "%s (%s): unknown key %s" % (where, f["name"], sorted(set(f) - set(LAYOUT_KEYS))))
        if f["name"] in seen:
            _fail(name, "layout", "%s: duplicate field %s" % (where, f["name"]))
        if "count" in f and not (isinstance(f["count"], str)
                                 and all(c in seen or c.isdigit() for c in f["count"].split("*"))):
            _fail(name, "layout", "%s (%s): count must name an earlier field (or a product like 'a*b' or '4*n' of earlier "
                  "fields and integers), got %r" % (where, f["name"], f["count"]))
        offsets[f["name"]] = (off, f["type"], "count" in f)
        off += FIELD_TYPES[f["type"]]
        seen.append(f["name"])
    return offsets


def _check_stamp(name, e, offsets):
    st = e.get("stamp")
    if not isinstance(st, dict) or len(st) != 1:
        _fail(name, "stamp", "a clock: mono type needs stamp: {binary_f64_at: <offset>} or {json: <dotted path>}")
    (kind, val), = st.items()
    if kind == "binary_f64_at":
        if e["encoding"] != "binary":
            _fail(name, "stamp", "binary_f64_at is for binary types")
        if not any(o == val and t == "f64" and not arr for o, t, arr in offsets.values()):
            _fail(name, "stamp", "binary_f64_at: %r is not the byte offset of an f64 field of the layout" % (val,))
    elif kind == "json":
        if e["encoding"] != "json":
            _fail(name, "stamp", "json is for json types")
        if not isinstance(val, str) or not _DOTTED.match(val):
            _fail(name, "stamp", "json: needs a dotted field path, got %r" % (val,))
    else:
        _fail(name, "stamp", "unknown key %r (%s)" % (kind, " or ".join(STAMP_KINDS)))


def _check_entry(e):
    if not isinstance(e, dict):
        raise ProfileError("%s: types: every entry must be a mapping" % REGISTRY)
    name = e.get("name")
    label = name if isinstance(name, str) else "?"
    if not isinstance(name, str) or not TYPE_NAME_RE.match(name):
        _fail(label, "name", "must match %s, got %r" % (TYPE_NAME_RE.pattern, name))
    for k in _REQUIRED:
        if k not in e:
            _fail(name, k, "required")
    if e["encoding"] not in ENCODINGS:
        _fail(name, "encoding", "must be json or binary, got %r" % (e["encoding"],))
    if e["clock"] not in CLOCKS:
        _fail(name, "clock", "must be one of %s, got %r" % ("/".join(CLOCKS), e["clock"]))
    if e["frame"] is not None and not isinstance(e["frame"], str):
        _fail(name, "frame", "must be a string or null, got %r" % (e["frame"],))
    for k in ("doc", "summary"):
        if not isinstance(e[k], str) or not e[k].strip():
            _fail(name, k, "must be a non-empty string")
    offsets = {}
    if e["encoding"] == "binary":
        offsets = _check_layout(name, e)
    elif e.get("layout") is not None:
        _fail(name, "layout", "only binary types have a layout")
    if e["clock"] == "mono":
        _check_stamp(name, e, offsets)
    return name


def load_types(roots):
    """Read <root>/types/types.yaml of every root (a root without one is skipped); {name: entry}."""
    out, where = {}, {}
    roots = list(roots)
    for i, root in enumerate(roots):
        path = os.path.join(root, REGISTRY)
        if not os.path.exists(path):
            continue
        try:
            data = yaml.safe_load(open(path)) or {}
        except yaml.YAMLError as ex:
            raise ProfileError("%s: types: not valid YAML: %s" % (path, ex))
        entries = data.get("types") if isinstance(data, dict) else None
        if not isinstance(entries, list):
            raise ProfileError("%s: types: must be a list of type entries" % REGISTRY)
        for e in entries:
            name = _check_entry(e)
            if name in out:
                raise ProfileError("%s: %s.name: defined in both %s and %s; a type name is defined once"
                                   % (REGISTRY, name, where[name], root))
            if i < len(roots) - 1:          # a package's (every root but the last, the core): <package>.<name>/vN
                prefix = package_prefix(root)
                if not name.startswith(prefix):
                    raise ProfileError("%s: %s.name: a type of the package %s must start with %r (the package name "
                                       "with - as _, then a dot); Dora Nav's own types are the core's"
                                       % (os.path.join(root, REGISTRY), name, root, prefix))
            out[name], where[name] = e, root
    return out


def package_prefix(root):
    """"<package>." for a package root: `package:` of its dora_nav_package.yaml (else the directory name), - as _."""
    from .layout import _read_manifest
    m = _read_manifest(root)
    name = m.get("package") if isinstance(m, dict) else None
    return "%s." % str(name or os.path.basename(os.path.abspath(root))).replace("-", "_")


def type_accepts(produced, accepts):
    """True when the produced type is in the input's list. Types are concrete: a wildcard is an error."""
    for a in accepts:
        if "*" in a:
            raise ProfileError("types: %r: wildcard types are not allowed, list the concrete types" % a)
    return produced in accepts
