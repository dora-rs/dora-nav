"""The switch to generated configs (Task 5): today's hand-written Tracer configs live only in tests/golden/tracer_mini/,
the nodes default to their module's neutral file, the gtests read the golden copies, the sims read a configs-only
render in apps/sim_gen/ (never the robot's apps/tracer/gen/)."""
import os
import re
import subprocess

import yaml

from profile_lib.render_configs import render_configs
from profile_lib.schema import load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
GOLDEN = "tests/golden/tracer_mini"
MOVED = {   # old path -> its golden copy (byte-identical at 06fac01)
    "apps/tracer/hdl_tracer_live.json": "hdl_tracer_live.json",
    "apps/tracer/tracer_nav.yml": "tracer_nav.yml",
    "modules/odometry/super_lio_dora/config/super_lio_tracer.yaml": "super_lio_tracer.yaml",
    "modules/localization/loc_refine_dora/config/loc_refine_tracer.yaml": "loc_refine_tracer.yaml",
    "modules/localization/loc_trust_dora/config/loc_trust_tracer.json": "loc_trust_tracer.json",
    "modules/interface/goal_resume_dora/config/goal_resume_tracer.json": "goal_resume_tracer.json",
    "modules/planner/global_planner/astar_planner_dora/config/astar_planner_tracer.json": "astar_planner_tracer.json",
    "modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_tracer.json": "pure_pursuit_tracer.json",
    "modules/safety/cmd_gate_dora/config/cmd_gate_tracer.json": "cmd_gate_tracer.json",
    "modules/chassis/tracer_dora_node/config/tracer_mini.json": "tracer_mini.json",
    "modules/drivers/livox_driver/config/MID360_tracer.json": "MID360_tracer.json",
}
# node source -> the default config when it runs without argv[1]: the module's neutral file
NODE_DEFAULTS = {
    "modules/chassis/tracer_dora_node/src/tracer_dora_node.cpp": "tracer_agilex_default.json",
    "modules/interface/goal_resume_dora/src/goal_resume_node.cpp": "goal_resume_default.json",
    "modules/localization/loc_refine_dora/src/loc_refine_node.cpp": "loc_refine_default.yaml",
    "modules/localization/loc_trust_dora/src/loc_trust_node.cpp": "loc_trust_default.json",
    "modules/odometry/super_lio_dora/src/super_lio_dora_node.cpp": "super_lio_default.yaml",
    "modules/safety/cmd_gate_dora/src/cmd_gate_node.cpp": "cmd_gate_default.json",
}
GTESTS = {
    "modules/odometry/super_lio_dora/test/test_param_loader.cpp": ["super_lio_tracer.yaml"],
    "modules/localization/loc_refine_dora/test/test_driver.cpp": ["loc_refine_tracer.yaml"],
    "modules/planner/global_planner/astar_planner_dora/test/test_planner.cpp": ["astar_planner_tracer.json"],
    "modules/planner/local_planner/pure_pursuit_dora/test/test_rpp.cpp": ["pure_pursuit_tracer.json"],
}
SIM_APPS = {   # apps/<file>: the generated configs it reads from apps/sim_gen/
    "apps/nav_sim2d.yml": {"sim2d.json", "goal_resume.json", "astar_planner.json", "pure_pursuit.json", "cmd_gate.json"},
    "apps/super_lio.yml": {"super_lio.yaml"},
}
SIM_RENDER = ("python3 ../tools/profile/render.py --robot tracer_mini --site garage_20261121 --configs-only "
              "--out sim_gen")


def read(rel):
    with open(os.path.join(REPO, rel)) as f:
        return f.read()


def test_moved_configs_live_only_in_golden():
    for old, golden in MOVED.items():
        assert not os.path.exists(os.path.join(REPO, old)), old
        assert os.path.isfile(os.path.join(REPO, GOLDEN, golden)), golden
    # kept as the module's example (design 8.), not compared
    assert os.path.isfile(os.path.join(REPO, "modules/localization/hdl_localization_dora/config/"
                                             "hdl_localization_tracer.json"))


def code_files():
    """Dataflows, app scripts, node and test sources, CMake files: what runs or builds."""
    out = [os.path.join("apps", f) for f in os.listdir(os.path.join(REPO, "apps")) if f.endswith(".yml")]
    out += [os.path.join("apps", "tracer", f) for f in os.listdir(os.path.join(REPO, "apps", "tracer"))
            if f.endswith((".sh", ".py", ".in"))]
    for dirpath, dirnames, files in os.walk(os.path.join(REPO, "modules")):
        dirnames[:] = [d for d in dirnames if d not in ("third_party", "core", "config")]
        for f in files:
            if f.endswith((".cpp", ".h", ".hpp", ".py")) or f == "CMakeLists.txt":
                out.append(os.path.relpath(os.path.join(dirpath, f), REPO))
    return out


def test_no_code_names_a_moved_config_outside_golden():
    names = sorted({os.path.basename(p) for p in MOVED})
    pattern = re.compile(r"(?<![\w.-])(%s)\b" % "|".join(re.escape(n) for n in names))
    hits = []
    for rel in code_files():
        text = read(rel).replace(GOLDEN + "/", GOLDEN + "/@")     # tests/golden/tracer_mini/<name> is the new home
        hits += ["%s: %s" % (rel, m.group(1)) for m in pattern.finditer(text) if text[m.start() - 1] != "@"]
    assert hits == []


def test_nodes_default_to_their_neutral_config():
    for src, name in NODE_DEFAULTS.items():
        text = read(src)
        line = [l for l in text.splitlines() if "argc > 1" in l and "config/" in l]
        assert len(line) == 1 and ("config/" + name) in line[0], (src, line)
    # every config/<file> any node source names exists in its module
    for dirpath, dirnames, files in os.walk(os.path.join(REPO, "modules")):
        dirnames[:] = [d for d in dirnames if d not in ("third_party", "core")]
        if os.path.basename(dirpath) != "src":
            continue
        module = os.path.dirname(dirpath)
        for f in files:
            if not f.endswith(".cpp"):
                continue
            for m in re.finditer(r'config/([A-Za-z0-9_.-]+\.(?:json|yaml|yml))"', read(os.path.join(dirpath, f))):
                assert os.path.isfile(os.path.join(module, "config", m.group(1))), (f, m.group(1))


def test_gtests_read_the_golden_copies():
    for test, names in GTESTS.items():
        text = read(test)
        for name in names:
            assert re.search(r'"/(\.\./)+%s/%s"' % (re.escape(GOLDEN), re.escape(name)), text), (test, name)
            assert "/config/" + name not in text
            assert os.path.isfile(os.path.join(REPO, GOLDEN, name))


def test_sim_apps_read_a_configs_only_render_in_sim_gen():
    rendered = set(render_configs(load_robot(os.path.join(REPO, "robots/tracer_mini/robot.yaml")),
                                  load_site(os.path.join(REPO, "sites/garage_20261121/site.yaml")), {}, REPO))
    for app, want in SIM_APPS.items():
        text = read(app)
        assert SIM_RENDER in text.split("\nnodes:")[0], app          # the header says to render first
        nodes = yaml.safe_load(text)["nodes"]
        values = [n.get("args") for n in nodes] + [v for n in nodes for v in (n.get("env") or {}).values()]
        assert not [v for v in values if "gen/" in str(v) and not str(v).startswith("sim_gen/")], app  # never tracer/gen
        args = {n["id"]: n.get("args") for n in nodes}
        got = {a[len("sim_gen/"):] for a in args.values() if isinstance(a, str) and a.startswith("sim_gen/")}
        assert got == want and want <= rendered, (app, args)


def test_gitignore_covers_sim_gen_and_overlays():
    for rel in ("apps/sim_gen/pure_pursuit.json", "apps/tracer/tracer-nav.viz.yml", "apps/tracer/tracer_nav.viz.yml",
                "apps/tracer/gen/bringup.env", "apps/tracer/tracer-nav.gen.yml"):
        assert subprocess.run(["git", "check-ignore", "-q", rel], cwd=REPO).returncode == 0, rel
