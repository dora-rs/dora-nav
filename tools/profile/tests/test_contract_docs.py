import os
import re
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from profile_lib import assemble, derive, modules, render_dataflow  # noqa: E402
from profile_lib.bundles import placeholder  # noqa: E402
from profile_lib.types import load_types  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TYPE_IN_TEXT = re.compile(r"`([a-z][a-z0-9_.A-Z]*/v[0-9]+)`")
DOCS = ["NAV_MODULES.md", "LOCALIZATION_CONTRACT.md", "SENSOR_CONTRACT.md"]
P1B_DOCS = ["ROBOT_PROFILE.md", "INTEGRATION.md", "NAV_MODULES.md", "CHANGELOG.md"]   # what P1b documents


def _read(doc):
    with open(os.path.join(REPO, "docs", doc), encoding="utf-8") as f:
        return f.read()


@pytest.mark.parametrize("doc", DOCS)
def test_every_type_a_contract_names_is_registered(doc):
    names = set(TYPE_IN_TEXT.findall(_read(doc)))
    assert names, doc
    registered = set(load_types([REPO]))
    assert names <= registered, names - registered


def test_localization_contract_numbers():
    t = _read("LOCALIZATION_CONTRACT.md")
    for s in ("≥ 5 Hz", "≤ 0.3 s", "≤ 0.2 s", "≥ 1 Hz", "≤ 1.0 s", "≤ 5 s", "WAIT_DATA", "RELOCALIZING",
              "CONVERGING", "TRACKING", "FAILED"):
        assert s in t, s
    for cid in ("loc.pose_rate", "loc.trust_rate", "loc.state_rate", "loc.formats", "loc.converges",
                "loc.accuracy", "loc.initialpose", "loc.lost", "static.modules", "static.types",
                "static.safety_wiring", "static.no_ros"):
        assert cid in t, cid


@pytest.mark.parametrize("doc", sorted(set(DOCS + P1B_DOCS)))
def test_core_docs_name_no_outside_module(doc):
    assert "cartographer" not in _read(doc).lower()


# --- the names the P1b docs use are the code's (derivations, description fields, placeholders) ---

DERIVE_CALL = re.compile(r"`([a-z][a-z0-9_]*)\(([^`]*)\)`")        # `name(slot, ...)`: a derivation mentioned in prose
PLACEHOLDER = re.compile(r"@[A-Z][A-Z0-9_]*(?:<[^>@]*>[A-Z0-9_]*)?@")  # @GEN@, @MAP_<类型大写…>@
PORT_PLACEHOLDER = re.compile(r"@PORT\??:<[^>@]*>@")                     # the viz overlay's @PORT:<port>@


def _section(text, heading):
    """The lines under a '### <heading>' line, up to the next heading."""
    lines, out, on = text.splitlines(), [], False
    for ln in lines:
        if ln.startswith("#"):
            if on:
                break
            on = ln.lstrip("#").strip() == heading
        elif on:
            out.append(ln)
    assert out, "no section %r" % heading
    return out


def _rows(lines):
    """[(first cell, other cells)] of a markdown table: the rows whose first cell starts with a backtick."""
    out = []
    for ln in lines:
        if ln.startswith("| `"):
            cells = [c.strip() for c in ln.strip().strip("|").split(" | ")]
            out.append((cells[0], cells[1:]))
    return out


def _ticks(cell):
    return re.findall(r"`([^`]+)`", cell)


def derive_mentions(text):
    """The derivations a doc text names as `name(...)`."""
    return {m.group(1) for m in DERIVE_CALL.finditer(text)}


def placeholder_mentions(text):
    """The placeholders a doc text names, @MAP_<...>@ as the prefix @MAP_@, @PORT:<..>@ as @PORT@."""
    out = {re.sub(r"<[^>]*>[A-Z0-9_]*@", "@", m.group(0)) if "<" in m.group(0) else m.group(0)
           for m in PLACEHOLDER.finditer(text)}
    out |= {"@PORT@" for _ in PORT_PLACEHOLDER.finditer(text)}
    return out


def code_placeholders():
    """The placeholders the renderer substitutes: the @NAME@ literals of the assembler, the description loader and the
    old-format driver blocks, the map bundle family (bundles.placeholder), and the overlay's @PORT:<port>@."""
    found = set()
    for mod in (assemble, modules, render_dataflow):
        with open(mod.__file__, encoding="utf-8") as f:
            found |= set(re.findall(r'"(@[A-Z][A-Z0-9_]*@)"', f.read()))
    fam = placeholder("x")                      # @MAP_X@: the family is @MAP_<TYPE>@
    assert fam == "@MAP_X@"
    return found | {"@MAP_@", "@PORT@"}


def test_derivation_table_is_the_derives_table():
    rows = _rows(_section(_read("NAV_MODULES.md"), "派生函数"))
    names = {_ticks(name)[0] for name, _ in rows}
    assert names == set(derive.DERIVES), (names ^ set(derive.DERIVES))
    for name, cells in rows:
        n = _ticks(name)[0]
        assert set(_ticks(cells[0])) == set(derive.DERIVES[n][1]), (n, cells[0], derive.DERIVES[n][1])


@pytest.mark.parametrize("doc", P1B_DOCS)
def test_every_derivation_a_doc_names_is_in_derives(doc):
    bad = derive_mentions(_read(doc)) - set(derive.DERIVES)
    assert not bad, "%s names derivations that do not exist: %s" % (doc, sorted(bad))


def test_description_fields_table_is_the_fields_modules_accepts():
    rows = _rows(_section(_read("NAV_MODULES.md"), "字段"))
    documented = {t for cell, _ in rows for t in _ticks(cell)}
    assert documented == set(modules.TOP_KEYS), documented ^ set(modules.TOP_KEYS)
    by = {t: cells for cell, cells in rows for t in _ticks(cell)}
    # the keys of a config entry, a node's input and a node block are written out in their rows
    for keys, field in ((modules.CONFIG_KEYS, "config"), (modules.INPUT_PORT_KEYS, "nodes"),
                        (modules.INPUT_SOURCE_KEYS, "nodes"), (modules.NODE_KEYS, "nodes")):
        text = " ".join(by[field])
        missing = [k for k in keys if "`%s`" % k not in text and not re.search(r"\b%s\b" % k, text)]
        assert not missing, (field, missing)


@pytest.mark.parametrize("doc", P1B_DOCS)
def test_every_placeholder_a_doc_names_is_substituted(doc):
    bad = placeholder_mentions(_read(doc)) - code_placeholders()
    assert not bad, "%s names placeholders the renderer does not substitute: %s" % (doc, sorted(bad))


def test_the_flow_placeholders_are_documented():
    text = _read("NAV_MODULES.md")
    for ph in ("@SELF@", "@FLOW_MODE@", "@MAP_OUT@", "@MAP_ORIGIN@", "@MAP_PCD@"):
        assert ph in text and ph in code_placeholders(), ph
    assert "@MAP_@" in placeholder_mentions(text) and "@PORT@" in placeholder_mentions(_read("ROBOT_PROFILE.md"))


def test_the_checkers_catch_a_wrong_name():
    """RED on a deliberately wrong name: the three extractors flag what the code does not know."""
    assert derive_mentions("`lidar_to_basee(slot)` and `sensor_mount(slot, key)`") - set(derive.DERIVES) \
        == {"lidar_to_basee"}
    assert placeholder_mentions("@FLOWMODE@ @MAP_ORIGIN@ @MAP_<类型>@") - code_placeholders() == {"@FLOWMODE@"}
