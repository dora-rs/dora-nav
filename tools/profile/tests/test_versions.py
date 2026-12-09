"""Interface versions (R1, plan docs/superpowers/plans/2026-11-30-r1-interface-versioning.md): contracts/versions.yaml
covers every interface, the documents name the same versions, the code's field tables match the fingerprints, ranges
parse and compare."""
import os
import re

import pytest

from profile_lib import bundles, derive, layout, modules, render_dataflow, schema, types, versions
from profile_lib.versions import Version, parse_range, parse_version, satisfied

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
# R1's 1.0 baseline, then nav modules C4 (contracts/CHANGELOG.md "1.1"): robot_profile, driver_description and
# package_manifest one minor up, module_description and port_types new
PLAN = {"robot_profile": "1.5", "driver_description": "1.2", "chassis_contract": "1.3", "sensor_formats": "1.1",
        "nav_api": "1.5", "package_manifest": "1.1", "bridge_json": "1.0", "module_description": "1.2",
        "port_types": "1.4", "dviz_protocol": "1.0"}


@pytest.fixture(scope="module")
def v():
    return versions.load_versions(REPO)


def test_every_interface_has_a_version_and_an_owner(v):
    assert set(v["interfaces"]) == set(PLAN)
    assert {k: str(e["version"]) for k, e in v["interfaces"].items()} == PLAN    # R1, then nav modules C4, P2
    assert set(versions.REQUIRABLE) == set(PLAN) - {"package_manifest", "dviz_protocol"}
    assert v["interfaces"]["dviz_protocol"]["owner"] == "dorobot-studio"
    assert {e["owner"] for k, e in v["interfaces"].items() if k != "dviz_protocol"} == {"DORA_NAV"}


def _doc_versions(path):
    """{interface: "X.Y"} from the lines of a document that state its interface version (接口版本)."""
    out = {}
    with open(os.path.join(REPO, path)) as f:
        for line in f:
            if "接口版本" in line:
                for name, ver in re.findall(r"`([a-z_]+)` (\d+\.\d+)", line):
                    out[name] = ver
    return out


def test_documents_state_the_same_versions(v):
    for name, e in v["interfaces"].items():
        if e["owner"] != "DORA_NAV":
            continue
        assert os.path.isfile(os.path.join(REPO, e["doc"])), (name, e["doc"])
        assert _doc_versions(e["doc"]).get(name) == str(e["version"]), (name, e["doc"])


def test_contracts_readme_table_states_the_same_versions(v):
    """contracts/README.md "接口和负责方": one row per interface, its version column is versions.yaml's."""
    text = open(os.path.join(REPO, "contracts", "README.md")).read()
    rows = re.findall(r"^\| `(\w+)` [^|]*\|[^|]*\| (\d+\.\d+) \|", text, re.M)
    assert len(rows) == len({name for name, _ in rows}), rows      # one row each (a merge can leave two)
    assert dict(rows) == {k: str(e["version"]) for k, e in v["interfaces"].items()}


def test_sensor_formats_document_and_code_agree(v):
    formats = v["interfaces"]["sensor_formats"]["formats"]
    assert set(formats) == set(schema.POINT_FORMATS) | {"IMU_JSON", "SOURCE_CLOUD"}
    text = open(os.path.join(REPO, "contracts", "sensor_formats.md")).read()
    for name, ver in formats.items():
        assert re.search(r"^## `%s` %s" % (name, re.escape(str(ver))), text, re.M), name


def test_changelog_names_every_current_version(v):
    text = open(os.path.join(REPO, "contracts", "CHANGELOG.md")).read()
    for name, e in v["interfaces"].items():
        assert "`%s` %s" % (name, e["version"]) in text, name
    assert "## 1.0 之前" in text


def test_chassis_contract_major_is_what_drivers_declare(v):
    assert render_dataflow.CHASSIS_CONTRACT_VERSIONS == (v["interfaces"]["chassis_contract"]["version"].major,)


def test_fingerprints_match_the_code(v):
    stale = versions.stale_fingerprints(v)
    assert not stale, ("the fields of %s changed: bump the version in contracts/versions.yaml (minor for an optional "
                       "field, major otherwise), add it to contracts/CHANGELOG.md, then write the fingerprint: %s"
                       % (", ".join(s[0] for s in stale), ", ".join("%s %s" % (s[0], s[2]) for s in stale)))


@pytest.mark.parametrize("change,interface", [
    (lambda m: m.setattr(schema, "ROBOT_SPEC", dict(schema.ROBOT_SPEC, future=schema.Field(schema.string))),
     "robot_profile"),
    (lambda m: m.setattr(schema, "SITE_SPEC", dict(schema.SITE_SPEC, extra=schema.Field(schema.string))),
     "robot_profile"),
    (lambda m: m.setattr(schema, "KINEMATICS_TYPES", schema.KINEMATICS_TYPES + ("omni",)), "robot_profile"),
    (lambda m: m.setattr(schema, "DRIVER_SPEC", dict(schema.DRIVER_SPEC, port=schema.Field(schema.string))),
     "driver_description"),
    (lambda m: m.setattr(schema, "POINT_FORMATS", schema.POINT_FORMATS + ("XYZRGB",)), "sensor_formats"),
    (lambda m: m.setattr(render_dataflow, "BRIDGE_ROBOT_KEYS", render_dataflow.BRIDGE_ROBOT_KEYS + ("x",)),
     "bridge_json"),
    # nav modules (C4): the sensors table, the site's resource table, the pipeline's roles, the odom types
    (lambda m: m.setattr(schema, "ROBOT_SPEC", dict(schema.ROBOT_SPEC, sensors=schema._SensorsTable(
        schema.ROBOT_SPEC["sensors"].named, dict(schema.ROBOT_SPEC["sensors"].generic,
                                                 rate=schema.Field(schema.string))))), "robot_profile"),
    (lambda m: m.setattr(schema, "SITE_SPEC", dict(schema.SITE_SPEC, map=schema._OpenTable(
        dict(schema.SITE_SPEC["map"].named, pgm=schema.Field(schema.string))))), "robot_profile"),
    (lambda m: m.setattr(schema, "PIPELINE_ROLES", schema.PIPELINE_ROLES + ("planner",)), "robot_profile"),
    (lambda m: m.setattr(schema, "ODOM_TYPES", schema.ODOM_TYPES + ("odom.wheel/v3",)), "driver_description"),
    (lambda m: m.setitem(layout.MANIFEST_KEYS, "provides", layout.MANIFEST_KEYS["provides"] + ("maps",)),
     "package_manifest"),
    # the module description's format: its fields, roles, kinds, contracts, keys, derivations, builds
    (lambda m: m.setattr(modules, "TOP_KEYS", modules.TOP_KEYS + ("future",)), "module_description"),
    (lambda m: m.setattr(modules, "ROLES", modules.ROLES + ("manipulator",)), "module_description"),
    (lambda m: m.setattr(modules, "SENSOR_KINDS", modules.SENSOR_KINDS + ("radar",)), "module_description"),
    (lambda m: m.setitem(modules.CONTRACTS, "localization", (1, 2)), "module_description"),
    (lambda m: m.setattr(modules, "CONFIG_KEYS", modules.CONFIG_KEYS + ("schema",)), "module_description"),
    (lambda m: m.setattr(modules, "OUTPUT_KEYS", modules.OUTPUT_KEYS + ("type",)), "module_description"),
    (lambda m: m.setattr(modules, "OBSERVE_KEYS", modules.OBSERVE_KEYS + ("rate",)), "module_description"),
    (lambda m: m.setattr(modules, "PROVIDES_KEYS", modules.PROVIDES_KEYS + ("doc",)), "module_description"),
    (lambda m: m.setattr(modules, "EXTRA_DEFAULTS_KEYS", modules.EXTRA_DEFAULTS_KEYS + ("doc",)),
     "module_description"),
    (lambda m: m.setattr(modules, "REQUIRES_KEYS", modules.REQUIRES_KEYS + ("gpu",)), "module_description"),
    (lambda m: m.setattr(bundles, "SPEC_KEYS", bundles.SPEC_KEYS + ("format",)), "module_description"),
    (lambda m: m.setitem(derive.DERIVES, "new_derivation", (None, frozenset({"key"}))), "module_description"),
    (lambda m: m.setitem(derive.BUILDS, "new_build", None), "module_description"),
    # the port type registry: its entry format, and the core's types
    (lambda m: m.setattr(types, "CLOCKS", types.CLOCKS + ("gps",)), "port_types"),
    (lambda m: m.setattr(types, "LAYOUT_KEYS", types.LAYOUT_KEYS + ("unit",)), "port_types"),
    (lambda m: m.setattr(types, "STAMP_KINDS", types.STAMP_KINDS + ("header",)), "port_types"),
    (lambda m: m.setattr(types, "load_types", lambda roots, f=types.load_types: dict(
        f(roots), **{"x.y/v1": {"name": "x.y/v1", "encoding": "json", "clock": "none", "frame": None}})),
     "port_types"),
])
def test_a_field_change_without_a_version_change_fails(v, monkeypatch, change, interface):
    change(monkeypatch)
    assert [s[0] for s in versions.stale_fingerprints(v)] == [interface]


def test_a_core_type_changed_in_place_is_seen(v, monkeypatch):
    # a type's version is in its name (/vN): changing a released type's encoding, clock, frame, layout or stamp in
    # place, instead of adding a /v(N+1), changes the port_types fingerprint
    real = types.load_types

    def edited(roots):
        out = real(roots)
        out["odom.wheel/v2"] = dict(out["odom.wheel/v2"], stamp={"json": "header.stamp"})
        return out
    monkeypatch.setattr(types, "load_types", edited)
    assert [s[0] for s in versions.stale_fingerprints(v)] == ["port_types"]


def test_a_required_flag_change_is_seen(v, monkeypatch):
    obstacles = dict(schema.ROBOT_SPEC["obstacles"], z_band=schema.Field(schema.num_list(2), required=True))
    monkeypatch.setattr(schema, "ROBOT_SPEC", dict(schema.ROBOT_SPEC, obstacles=obstacles))
    assert [s[0] for s in versions.stale_fingerprints(v)] == ["robot_profile"]


# nav modules C4 review I2: which keys a module description must have, and the name patterns a profile's sensor
# instances and site resource types must match, are part of the interface: making a key required or narrowing a
# pattern is a major change (contracts/README.md), so it must change the fingerprint as a new key does
@pytest.mark.parametrize("change,stale", [
    (lambda m: m.setattr(modules, "NODE_REQUIRED", modules.NODE_REQUIRED + ("outputs",)), ["module_description"]),
    (lambda m: m.setattr(modules, "TOP_REQUIRED", modules.TOP_REQUIRED + ("requires",)), ["module_description"]),
    (lambda m: m.setattr(modules, "NOT_SPINE_REQUIRED", modules.NOT_SPINE_REQUIRED + ("observe",)),
     ["module_description"]),
    (lambda m: m.setattr(modules, "SENSOR_REQUIRED", modules.SENSOR_REQUIRED + ("config",)), ["module_description"]),
    (lambda m: m.setattr(modules, "INPUT_PORT_REQUIRED", modules.INPUT_PORT_REQUIRED + ("queue_size",)),
     ["module_description"]),
    (lambda m: m.setattr(modules, "INPUT_SOURCE_REQUIRED", modules.INPUT_SOURCE_REQUIRED + ("queue_size",)),
     ["module_description"]),
    (lambda m: m.setattr(modules, "OUTPUT_REQUIRED", modules.OUTPUT_REQUIRED[:1]), ["module_description"]),
    (lambda m: m.setattr(modules, "OBSERVE_REQUIRED", modules.OBSERVE_REQUIRED[:1]), ["module_description"]),
    (lambda m: m.setattr(modules, "CONFIG_REQUIRED", modules.CONFIG_REQUIRED + ("required_params",)),
     ["module_description"]),
    (lambda m: m.setattr(bundles, "SPEC_REQUIRED", bundles.SPEC_REQUIRED + ("provides",)), ["module_description"]),
    # site.map.<type> in a profile, bundles.<type> in a description
    (lambda m: m.setattr(schema, "MAP_TYPE_RE", re.compile(r"[a-z][a-z0-9_]*")),
     ["module_description", "robot_profile"]),
    (lambda m: m.setattr(schema, "RESERVED_MAP_TYPES", schema.RESERVED_MAP_TYPES + ("tmp",)),
     ["module_description", "robot_profile"]),
    (lambda m: m.setattr(schema, "SENSOR_NAME_RE", re.compile(r"[a-z_][a-z0-9_]*")), ["robot_profile"]),
])
def test_a_required_key_or_name_pattern_change_is_seen(v, monkeypatch, change, stale):
    change(monkeypatch)
    assert [s[0] for s in versions.stale_fingerprints(v)] == stale


# --- versions and ranges ---

@pytest.mark.parametrize("text,want", [("1.0", (1, 0)), ("1.12", (1, 12)), ("2", (2, 0)), (1, (1, 0)),
                                       (" 3.4 ", (3, 4))])
def test_parse_version(text, want):
    assert parse_version(text) == Version(*want) and str(parse_version(text)) == "%d.%d" % want


@pytest.mark.parametrize("bad", ["", "1.", "v1", "1.0.0", "01.0", None, True, 1.5, "1.x"])
def test_bad_versions(bad):
    with pytest.raises(ValueError):
        parse_version(bad)


@pytest.mark.parametrize("rng,inside,outside", [
    (">=1.0,<2", ["1.0", "1.9", "1.10"], ["0.9", "2.0", "2.1"]),
    (">=1.1,<2", ["1.1", "1.5"], ["1.0", "2.0"]),
    ("==1.1", ["1.1"], ["1.0", "1.2"]),
    (">1.0, <=1.2", ["1.1", "1.2"], ["1.0", "1.3"]),
])
def test_ranges(rng, inside, outside):
    r = parse_range(rng)
    assert all(satisfied(parse_version(x), r) for x in inside)
    assert not any(satisfied(parse_version(x), r) for x in outside)


@pytest.mark.parametrize("bad", ["", "1.0", ">=", ">=1.0;<2", "~1.0", ">=1.0,", None, 1])
def test_bad_ranges(bad):
    with pytest.raises(ValueError):
        parse_range(bad)


def test_missing_versions_file_is_a_clear_error(tmp_path):
    with pytest.raises(schema.ProfileError, match="before R1 has no interface versions"):
        versions.load_versions(str(tmp_path))


def test_the_robot_profile_fingerprint_covers_the_site_replay_key_rule():    # P4 final review 1
    from profile_lib import schema
    assert "site.replay module: " + schema.MODULE_KEY_RE.pattern in versions.field_tables()["robot_profile"]


@pytest.mark.parametrize("name,value", [("DORA_POOL_MIB", (8, 512)), ("DORA_QUEUE", (2, 32))])
def test_the_robot_profile_fingerprint_covers_the_dora_bounds(monkeypatch, name, value):    # robot_profile 1.5
    from profile_lib import schema
    before = versions.fingerprints()["robot_profile"]
    monkeypatch.setattr(schema, name, value)
    assert versions.fingerprints()["robot_profile"] != before
