"""Interface versions of the core (R1, plan docs/superpowers/plans/2026-11-30-r1-interface-versioning.md).

contracts/versions.yaml is the one place the core declares the version of each interface it offers (robot profile,
driver description, chassis contract, sensor formats, navigation interface, robot package manifest, bridge.json, and
since nav modules C4 the module description and the port type registry) and the dviz protocol version it was checked
with (owned by dorobot-studio). Rules: contracts/README.md.

  version      "MAJOR.MINOR". Minor +1: an optional field, an enum value, an optional command or output (an old user is
               not affected). Major +1: a field removed or renamed, optional made required, a meaning or unit changed.
  fingerprint  16 hex digits of a sha256 over the interface's field table and enum values as the code has them
               (fingerprints() here), or null when no field table exists in code (the document is the contract).
               tools/profile/tests/test_versions.py fails when the code's fields change and versions.yaml does not.

A robot package declares the range it needs per interface (dora_nav_package.yaml `requires`, layout.read_manifest);
satisfied() compares. Only the core's current major is supported: a range that does not contain the core's version
is refused, with the versions named, before any profile or driver file is parsed.
"""
import hashlib
import json
import os
import re

import yaml

from .schema import ProfileError

VERSIONS_FILE = os.path.join("contracts", "versions.yaml")
_CORE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
# every interface versions.yaml must name; requires: may name the ones the core provides (not the dviz protocol,
# which Studio owns, nor the package manifest, whose version is the manifest's own manifest_version)
INTERFACES = ("robot_profile", "driver_description", "chassis_contract", "sensor_formats", "nav_api",
              "package_manifest", "bridge_json", "module_description", "port_types", "dviz_protocol")
REQUIRABLE = ("robot_profile", "driver_description", "chassis_contract", "sensor_formats", "nav_api", "bridge_json",
              "module_description", "port_types")
OWNERS = ("DORA_NAV", "dorobot-studio")

_VERSION_RE = re.compile(r"(0|[1-9][0-9]*)(?:\.(0|[1-9][0-9]*))?")
_CLAUSE_RE = re.compile(r"\s*(>=|<=|==|>|<)\s*([0-9][0-9.]*)\s*")


class Version(tuple):
    """(major, minor), ordered; str() "MAJOR.MINOR"."""

    def __new__(cls, major, minor=0):
        return super().__new__(cls, (int(major), int(minor)))

    major = property(lambda self: self[0])
    minor = property(lambda self: self[1])

    def __str__(self):
        return "%d.%d" % self

    __repr__ = __str__


def parse_version(text, what="version"):
    """ "1.2" -> Version(1, 2); "1" or the integer 1 -> Version(1, 0). ValueError otherwise."""
    if isinstance(text, bool) or not isinstance(text, (str, int)):
        raise ValueError("%s: expected \"MAJOR.MINOR\", got %r" % (what, text))
    m = _VERSION_RE.fullmatch(str(text).strip())
    if not m:
        raise ValueError("%s: expected \"MAJOR.MINOR\", got %r" % (what, text))
    return Version(m.group(1), m.group(2) or 0)


_OPS = {">=": lambda a, b: a >= b, ">": lambda a, b: a > b, "<=": lambda a, b: a <= b, "<": lambda a, b: a < b,
        "==": lambda a, b: a == b}


def parse_range(text, what="range"):
    """ ">=1.1,<2" -> [(">=", Version(1, 1)), ("<", Version(2, 0))]. ValueError on anything else."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("%s: expected a range like \">=1.0,<2\", got %r" % (what, text))
    out = []
    for part in text.split(","):
        m = _CLAUSE_RE.fullmatch(part)
        if not m:
            raise ValueError("%s: %r: expected clauses like \">=1.0\" and \"<2\" separated by commas" % (what, text))
        out.append((m.group(1), parse_version(m.group(2), what)))
    return out


def satisfied(version, rng):
    """version (a Version) inside the parsed range rng."""
    return all(_OPS[op](version, v) for op, v in rng)


def has_upper_bound(rng):
    return any(op in ("<", "<=", "==") for op, _ in rng)


def range_text(rng):
    return ",".join(op + str(v) for op, v in rng)


def load_versions(core):
    """contracts/versions.yaml of the Dora Nav tree `core`, checked: {"interfaces": {name: {"version": Version,
    "owner", "doc", "fingerprint", "formats" (sensor_formats only: {name: Version})}}, "file": its path}.
    ProfileError when it is missing or malformed."""
    path = os.path.join(str(core), VERSIONS_FILE)
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise ProfileError("%s: (file): cannot read: %s (a Dora Nav from before R1 has no interface versions)"
                           % (path, e.strerror))
    except yaml.YAMLError as e:
        raise ProfileError("%s: (file): invalid YAML: %s" % (path, str(e).replace("\n", " ")))

    def fail(field, reason):
        raise ProfileError("%s: %s: %s" % (path, field, reason))

    if not isinstance(data, dict) or not isinstance(data.get("interfaces"), dict):
        fail("interfaces", "expected a mapping of interface: {version, owner, doc, fingerprint}")
    out = {}
    for name in INTERFACES:
        e = data["interfaces"].get(name)
        if not isinstance(e, dict):
            fail("interfaces." + name, "missing")
        item = {}
        try:
            item["version"] = parse_version(e.get("version"))
        except ValueError as err:
            fail("interfaces.%s.version" % name, str(err))
        if e.get("owner") not in OWNERS:
            fail("interfaces.%s.owner" % name, "expected one of %s, got %r" % (list(OWNERS), e.get("owner")))
        item["owner"], item["doc"], item["fingerprint"] = e["owner"], e.get("doc"), e.get("fingerprint")
        if name == "sensor_formats":
            fm = e.get("formats")
            if not isinstance(fm, dict) or not fm:
                fail("interfaces.sensor_formats.formats", "expected a mapping of format: version")
            try:
                item["formats"] = {k: parse_version(v) for k, v in fm.items()}
            except ValueError as err:
                fail("interfaces.sensor_formats.formats", str(err))
        out[name] = item
    for name in data["interfaces"]:
        if name not in INTERFACES:
            fail("interfaces." + str(name), "unknown interface (known: %s)" % ", ".join(INTERFACES))
    return {"interfaces": out, "file": path}


def version_strings(versions):
    """{interface: "MAJOR.MINOR"} (and sensor formats as "sensor_formats.<F>") for reports."""
    out = {name: str(e["version"]) for name, e in versions["interfaces"].items()}
    for f, v in sorted(versions["interfaces"]["sensor_formats"]["formats"].items()):
        out["sensor_formats." + f] = str(v)
    return out


def check_requires(requires, versions, who, texts=None):
    """A package's parsed requires ({interface: range} and "sensor_formats": [names]) against the core's versions:
    ProfileError naming both versions when one is not met. who: the package name for the message; texts: the ranges
    as the package wrote them (for the message; default: range_text)."""
    ifs = versions["interfaces"]
    vfile = VERSIONS_FILE
    for name in sorted(requires):
        want = requires[name]
        if name == "sensor_formats":
            have = ifs["sensor_formats"]["formats"]
            missing = [f for f in want if f not in have]
            if missing:
                raise ProfileError("%s requires sensor_formats %s; this Dora Nav provides %s (%s). Use a newer "
                                   "Dora Nav or an older package." % (who, ", ".join(missing),
                                                                     ", ".join(sorted(have)), vfile))
            continue
        have = ifs[name]["version"]
        if not satisfied(have, want):
            below = any(op in (">=", ">", "==") and not _OPS[op](have, v) for op, v in want)
            advice = ("Use a newer Dora Nav or an older package." if below
                      else "Use an older Dora Nav or a newer package.")
            raise ProfileError("%s requires %s %s; this Dora Nav provides %s %s (%s). %s"
                               % (who, name, (texts or {}).get(name) or range_text(want), name, have, vfile, advice))


# --- fingerprints of the field tables in code ---

def _spec_lines(node, path, out):
    from . import schema
    if isinstance(node, dict):
        for key in sorted(node):
            p = key if not path else path + "." + key
            sub = node[key]
            if isinstance(sub, dict):
                out.append(p + " {}")
                _spec_lines(sub, p, out)
            else:
                _spec_lines(sub, p, out)
    elif isinstance(node, schema._Optional):
        out.append(path + " optional-section")
        _spec_lines(node.spec, path, out)
    elif isinstance(node, schema._SensorsTable):          # robot.sensors: lidar / imu, and any other name generic
        out.append(path + " sensors-table")
        _spec_lines(node.named, path, out)
        out.append(path + ".<name> generic")
        _spec_lines(node.generic, path + ".<name>", out)
    elif isinstance(node, schema._OpenTable):             # site.map: pcd / grid_yaml, and any resource type's path
        out.append(path + " open-table")
        _spec_lines(node.named, path, out)
        out.append(path + ".<type> path")
    elif isinstance(node, schema._PoseNode):
        out.append(path + " pose " + ("required" if node.required else "optional"))
    elif isinstance(node, schema.Field):
        out.append(path + (" required" if node.required else " optional"))
    else:
        raise TypeError("%s: not a spec node: %r" % (path, node))
    return out


def _digest(lines):
    return hashlib.sha256("\n".join(lines).encode("utf-8")).hexdigest()[:16]


def field_tables():
    """{interface: [lines]}: what each fingerprint covers. The robot profile: robot.yaml's and site.yaml's field tables
    (with the sensors table, the site's resource table, studio.model and modules.sim2d), the module names modules: may
    tune (not their keys: those are each module's default config), the kinematics types, the pipeline's roles, the
    reserved resource types and the name patterns of a sensor instance and a resource type. The driver description: its
    fields, node: keys, config: keys, restart policies, kinds, odom types and the chassis contract majors. Sensor
    formats: the point formats and which super_lio reads. bridge.json: its keys (the template's and the generated ones).
    Package manifest: its keys (layout.MANIFEST_KEYS) and the format each later key needs (layout.MANIFEST_SINCE).
    Module description: its fields, roles, sensor kinds, contracts, flows, the keys of each section and which of them
    are required (nav modules C4 review: making a key required is a major change, so it must change the fingerprint), a
    bundle type's pattern, the derivations (with their parameters) and the builds a description may name (not the
    placeholders: docs/NAV_MODULES.md is their contract). Port types: the registry's entry format and the core's types
    (name, encoding, clock, frame, layout, stamp; a type's own version is the /vN of its name)."""
    from . import bundles, derive, layout, modules, render_configs, render_dataflow, schema, types, wiring
    tables = {}
    rp = _spec_lines(schema.ROBOT_SPEC, "robot", [])
    rp += _spec_lines(schema.STUDIO_MODEL_SPEC, "robot.studio.model", [])
    rp += _spec_lines(schema.SIM2D_SPEC, "robot.modules.sim2d", [])
    rp += _spec_lines(schema.SITE_SPEC, "site", [])
    rp.append("modules: " + ",".join(sorted(set(render_configs._MODULES) | {"sim2d"})))
    rp.append("kinematics.type: " + ",".join(schema.KINEMATICS_TYPES))
    rp.append("imu accel units: " + ",".join(render_configs.IMU_ACCEL_UNITS))
    rp.append("pipeline: " + ",".join(schema.PIPELINE_ROLES + ("bindings",)))
    rp.append("site.map reserved: " + ",".join(schema.RESERVED_MAP_TYPES))
    rp.append("site.map type: " + schema.MAP_TYPE_RE.pattern)
    rp.append("sensors name: " + schema.SENSOR_NAME_RE.pattern)
    rp.append("site.replay module: " + schema.MODULE_KEY_RE.pattern)
    rp.append("dora: shared_memory_pool_size MiB %d-%d, zenoh_real_time_queue %d-%d"
              % (schema.DORA_POOL_MIB + schema.DORA_QUEUE))
    rp.append("safety.collision_monitor.action: " + ",".join(schema.COLLISION_ACTIONS))
    tables["robot_profile"] = rp
    dd = _spec_lines(schema.DRIVER_SPEC, "driver", [])
    dd.append("keys: " + ",".join(render_dataflow.DRIVER_KEYS))
    dd.append("node: " + ",".join(render_dataflow.NODE_KEYS))
    dd.append("config: " + ",".join(render_configs.DRIVER_CONFIG_KEYS))
    dd.append("restart_policy: " + ",".join(render_dataflow.RESTART_POLICIES))
    dd.append("kind: " + ",".join(schema.DRIVER_KINDS))
    dd.append("odom_type: " + ",".join(schema.ODOM_TYPES))
    dd.append("chassis_contract_version: " + ",".join(map(str, render_dataflow.CHASSIS_CONTRACT_VERSIONS)))
    from .execution_v2 import EXECUTION_DECL_KEYS,CAPABILITIES,ROLES as EXECUTION_ROLES
    dd.append("execution: "+",".join(EXECUTION_DECL_KEYS))
    dd.append("execution capabilities: "+",".join(sorted(CAPABILITIES)))
    dd.append("execution feedback roles: "+",".join(sorted(EXECUTION_ROLES)))
    tables["driver_description"] = dd
    tables["sensor_formats"] = ["point_format: " + ",".join(schema.POINT_FORMATS),
                                "super_lio: " + ",".join(schema.SUPER_LIO_POINT_FORMATS)]
    with open(os.path.join(_CORE, render_dataflow.BRIDGE_TEMPLATE)) as f:
        template = json.load(f)
    tables["bridge_json"] = ["template: " + ",".join(sorted(k for k in template if not k.startswith("_"))),
                             "template cmd: " + ",".join(sorted(template.get("cmd") or {})),
                             "generated: " + ",".join(render_dataflow.BRIDGE_GENERATED_KEYS),
                             "robot: " + ",".join(render_dataflow.BRIDGE_ROBOT_KEYS)]
    tables["package_manifest"] = ["%s: %s" % (k, ",".join(v)) for k, v in sorted(layout.MANIFEST_KEYS.items())]
    tables["package_manifest"] += ["since %s: %s" % kv for kv in sorted(layout.MANIFEST_SINCE.items())]

    def req(keys):
        return "; required: " + ",".join(keys)
    md = ["top: " + ",".join(modules.TOP_KEYS) + req(modules.TOP_REQUIRED)
          + "; unless spine: " + ",".join(modules.NOT_SPINE_REQUIRED)
          + "; role sensor: " + ",".join(modules.SENSOR_REQUIRED),
          "role: " + ",".join(modules.ROLES),
          "spine role: " + ",".join(modules.SPINE_ROLES),
          "kind: " + ",".join(modules.SENSOR_KINDS),
          "contract: " + ",".join("%s=%s" % (k, "/".join(map(str, v))) for k, v in sorted(modules.CONTRACTS.items())),
          "role contract: " + ",".join("%s=%s" % kv for kv in sorted(modules.ROLE_CONTRACT.items())),
          "flows: " + ",".join(modules.FLOWS),
          "requires: " + ",".join(modules.REQUIRES_KEYS),
          "node: " + ",".join(render_dataflow.NODE_KEYS) + req(modules.NODE_REQUIRED),
          "restart_policy: " + ",".join(render_dataflow.RESTART_POLICIES),
          "output: " + ",".join(modules.OUTPUT_KEYS) + req(modules.OUTPUT_REQUIRED),
          "input port: " + ",".join(modules.INPUT_PORT_KEYS) + req(modules.INPUT_PORT_REQUIRED),
          "input source: " + ",".join(modules.INPUT_SOURCE_KEYS) + req(modules.INPUT_SOURCE_REQUIRED),
          "provides: " + ",".join(modules.PROVIDES_KEYS) + req(modules.PROVIDES_KEYS),
          "observe: " + ",".join(modules.OBSERVE_KEYS) + req(modules.OBSERVE_REQUIRED),
          "config: " + ",".join(modules.CONFIG_KEYS) + req(modules.CONFIG_REQUIRED),
          "extra_defaults: " + ",".join(modules.EXTRA_DEFAULTS_KEYS) + req(modules.EXTRA_DEFAULTS_KEYS),
          "when: " + ",".join(modules.WHEN_KEYS) + req(modules.WHEN_REQUIRED),
          "sim: " + ",".join(modules.SIM_KEYS) + "; slots of kind",            # nav modules P2 (1.1)
          "replay: " + ",".join(modules.REPLAY_KEYS) + req(modules.REPLAY_REQUIRED),
          "reserved port namespace: " + wiring.SIM_NAMESPACE + " (simulator / replay only)",
          "bundles: " + ",".join(bundles.SPEC_KEYS) + req(bundles.SPEC_REQUIRED) + "; provides: "
          + ",".join(bundles.PROVIDES) + "; type: " + schema.MAP_TYPE_RE.pattern + " not "
          + ",".join(bundles.LEGACY_KEYS + schema.RESERVED_MAP_TYPES),
          "build: " + ",".join(sorted(derive.BUILDS))]
    md += ["derive %s(%s)" % (n, ",".join(sorted(derive.DERIVES[n][1]))) for n in sorted(derive.DERIVES)]
    tables["module_description"] = md
    pt = ["name: " + types.TYPE_NAME_RE.pattern,
          "entry: " + ",".join(types._REQUIRED) + "; optional: " + ",".join(types.OPTIONAL_KEYS),
          "encoding: " + ",".join(types.ENCODINGS),
          "clock: " + ",".join(types.CLOCKS),
          "layout: " + ",".join(types.LAYOUT_KEYS) + "; field types: "
          + ",".join("%s=%d" % kv for kv in sorted(types.FIELD_TYPES.items())),
          "stamp: " + ",".join(types.STAMP_KINDS)]
    for name, e in sorted(types.load_types([_CORE]).items()):
        line = "type %s: %s %s %s" % (name, e["encoding"], e["clock"], e["frame"])
        if e.get("layout"):
            line += " layout " + ",".join("%s:%s%s" % (f["name"], f["type"], "*%s" % f["count"] if "count" in f else "")
                                          for f in e["layout"])
        if e.get("stamp"):
            line += " stamp " + ",".join("%s=%s" % kv for kv in sorted(e["stamp"].items()))
        pt.append(line)
    tables["port_types"] = pt
    return tables


def fingerprints():
    """{interface: 16 hex digits} for the interfaces with a field table in code (field_tables)."""
    return {name: _digest(lines) for name, lines in field_tables().items()}


def stale_fingerprints(versions):
    """[(interface, fingerprint in versions.yaml, fingerprint of the code)] where they differ: the code's fields
    changed and versions.yaml was not updated (bump the version, add a CHANGELOG entry, then the new fingerprint)."""
    out = []
    for name, fp in sorted(fingerprints().items()):
        have = versions["interfaces"][name]["fingerprint"]
        if have != fp:
            out.append((name, have, fp))
    return out
