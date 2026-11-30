"""Interface versions (R1, plan docs/superpowers/plans/2026-11-30-r1-interface-versioning.md): contracts/versions.yaml
covers every interface, the documents name the same versions, the code's field tables match the fingerprints, ranges
parse and compare."""
import os
import re

import pytest

from profile_lib import render_dataflow, schema, versions
from profile_lib.versions import Version, parse_range, parse_version, satisfied

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PLAN = {"robot_profile": "1.0", "driver_description": "1.0", "chassis_contract": "1.1", "sensor_formats": "1.0",
        "nav_api": "1.0", "package_manifest": "1.0", "bridge_json": "1.0", "dviz_protocol": "1.0"}


@pytest.fixture(scope="module")
def v():
    return versions.load_versions(REPO)


def test_every_interface_has_a_version_and_an_owner(v):
    assert set(v["interfaces"]) == set(PLAN)
    assert {k: str(e["version"]) for k, e in v["interfaces"].items()} == PLAN    # the R1 baseline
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


def test_sensor_formats_document_and_code_agree(v):
    formats = v["interfaces"]["sensor_formats"]["formats"]
    assert set(formats) == set(schema.POINT_FORMATS) | {"IMU_JSON"}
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
])
def test_a_field_change_without_a_version_change_fails(v, monkeypatch, change, interface):
    change(monkeypatch)
    assert [s[0] for s in versions.stale_fingerprints(v)] == [interface]


def test_a_required_flag_change_is_seen(v, monkeypatch):
    obstacles = dict(schema.ROBOT_SPEC["obstacles"], z_band=schema.Field(schema.num_list(2), required=True))
    monkeypatch.setattr(schema, "ROBOT_SPEC", dict(schema.ROBOT_SPEC, obstacles=obstacles))
    assert [s[0] for s in versions.stale_fingerprints(v)] == ["robot_profile"]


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
