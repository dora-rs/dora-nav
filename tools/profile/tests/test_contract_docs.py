import os
import re
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from profile_lib.types import load_types  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TYPE_IN_TEXT = re.compile(r"`([a-z][a-z0-9_.A-Z]*/v[0-9]+)`")
DOCS = ["NAV_MODULES.md", "LOCALIZATION_CONTRACT.md", "SENSOR_CONTRACT.md"]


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


def test_core_docs_name_no_outside_module():
    for doc in DOCS:
        assert "cartographer" not in _read(doc).lower()
