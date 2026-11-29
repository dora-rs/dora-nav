"""Profile nav_api.zenoh (docs/NAV_API.md "远程传输"): the nav_api_zenoh gateway node in the nav dataflow."""
import copy
import os

import pytest
import yaml

from profile_lib.layout import Layout
from profile_lib.render_dataflow import render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
HUNTER = load_robot(os.path.join(REPO, "robots", "hunter_se", "robot.yaml"))
SITE = load_site(os.path.join(REPO, "sites", "area_3p2x4p6_20261127", "site.yaml"))


def with_zenoh(**z):
    r = copy.deepcopy(HUNTER)
    r["nav_api"]["zenoh"] = dict({"token_file": "~/.config/dora-nav/nav_api_token", "max_goal_per_s": 2.0}, **z)
    return r


def nodes(text):
    return {n["id"]: n for n in yaml.safe_load(text)["nodes"]}


def test_no_nav_api_no_gateway():
    assert HUNTER["nav_api"] == {"operator_port": 9998, "app_port": 9999, "zenoh": None}
    assert "nav_api_zenoh" not in nodes(render_dataflow(HUNTER, SITE, REPO))


def test_gateway_node_from_the_profile():
    n = nodes(render_dataflow(with_zenoh(listen=["tcp/0.0.0.0:7460", "tcp/127.0.0.1:7460"]), SITE, REPO))
    g = n["nav_api_zenoh"]
    assert g["path"] == "../../modules/interface/nav_api_zenoh/nav_api_zenoh.py"
    assert g["env"] == {"NAV_ROBOT_ID": "hunter", "NAV_ZENOH_LISTEN": "tcp/0.0.0.0:7460,tcp/127.0.0.1:7460",
                        "NAV_ZENOH_TOKEN_FILE": "~/.config/dora-nav/nav_api_token", "NAV_ZENOH_MAX_GOAL_PER_S": "2.0"}
    assert g["inputs"] == {"tick": "dora/timer/millis/1000"} and g["restart_policy"] == "on-failure"


def test_gateway_into_a_workspace_is_absolute(tmp_path):
    text = render_dataflow(with_zenoh(listen=["tcp/0.0.0.0:7460"]), SITE, Layout(REPO, workspace=str(tmp_path)))
    assert nodes(text)["nav_api_zenoh"]["path"] == os.path.join(REPO, "modules", "interface", "nav_api_zenoh",
                                                                "nav_api_zenoh.py")


@pytest.mark.parametrize("listen,words", [([], "at least one"), (["0.0.0.0:7460"], "not a Zenoh endpoint"),
                                          (["tcp/host"], "not a Zenoh endpoint"), (["tcp/a:1,tcp/b:2"], "endpoint")])
def test_bad_endpoints_are_profile_errors(listen, words):
    with pytest.raises(ProfileError, match=words):
        render_dataflow(with_zenoh(listen=listen), SITE, REPO)


def test_schema_takes_the_section(tmp_path):
    t = open(os.path.join(REPO, "robots", "hunter_se", "robot.yaml")).read()
    p = tmp_path / "robot.yaml"
    p.write_text(t + "\nnav_api:\n  zenoh:\n    listen: [tcp/0.0.0.0:7460]\n")
    r = load_robot(str(p))
    assert r["nav_api"]["zenoh"] == {"listen": ["tcp/0.0.0.0:7460"], "token_file": "~/.config/dora-nav/nav_api_token",
                                     "max_goal_per_s": 2.0}
    p.write_text(t + "\nnav_api:\n  zenoh:\n    port: 7460\n")
    with pytest.raises(ProfileError):
        load_robot(str(p))
