import ast
import os
import stat
import subprocess
import sys

import yaml

import new_kit
from conflib.kit import load_double, load_kit
from conflib.static_checks import run_static, todo_paths
from test_static import REPO, make_repo

NEW_KIT = os.path.join(REPO, "tools", "conformance", "new_kit.py")
RUN = os.path.join(REPO, "tools", "conformance", "run.py")
DRIVER_FILES = ("robots/_drivers/demo_base.yaml", "modules/chassis/demo_base_dora/README.md",
                "modules/chassis/demo_base_dora/double/fake_demo_base.py")


def run_new_kit(repo, *args):
    return subprocess.run([sys.executable, NEW_KIT] + list(args) + ["--repo", repo],
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)


def keys(d, prefix=""):
    out = set()
    for k, v in d.items():
        out.add(prefix + k)
        if isinstance(v, dict):
            out |= keys(v, prefix + k + ".")
    return out


def test_scaffold_with_driver_writes_every_file(tmp_path):
    repo = make_repo(tmp_path)
    p = run_new_kit(repo, "demo", "--new-driver", "demo_base")
    assert p.returncode == 0, p.stderr
    for rel in ("robots/demo/robot.yaml", "robots/demo/kit.yaml") + DRIVER_FILES:
        assert os.path.isfile(os.path.join(repo, rel)), rel
    assert os.stat(os.path.join(repo, DRIVER_FILES[2])).st_mode & stat.S_IXUSR
    ast.parse(open(os.path.join(repo, DRIVER_FILES[2])).read())


def test_scaffolded_yaml_shapes(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    kit = load_kit(repo, "demo")
    assert kit["claims"] == 0 and kit["exceptions"] == []
    dfile = os.path.join(repo, DRIVER_FILES[0])
    drv = yaml.safe_load(open(dfile))
    assert drv["implemented"] is False and drv["name"] == "demo_base" and drv["kind"] == "chassis"
    dbl = load_double(drv, dfile)
    assert sorted(dbl["events"]) == ["base_fault", "base_silent", "rc_override"]
    assert dbl["program"] == "modules/chassis/demo_base_dora/double/fake_demo_base.py"
    assert dbl["not_ready"] == ["no_feedback"]   # C10 needs at least no_feedback, else L1 is not reached
    robot = yaml.safe_load(open(os.path.join(repo, "robots", "demo", "robot.yaml")))
    assert robot["robot"] == "demo" and robot["chassis"]["driver"] == "demo_base"
    assert robot["modules"]["pure_pursuit"]["use_collision_detection"] is True


def test_robot_template_has_the_tracer_structure(tmp_path):
    """The template keeps the reference profile's fields (only studio, which is optional, may be missing)."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo").returncode == 0
    mine = yaml.safe_load(open(os.path.join(repo, "robots", "demo", "robot.yaml")))
    ref = yaml.safe_load(open(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")))
    ref_keys = {k for k in keys(ref) if k.count(".") < 2 and not k.startswith(("studio", "apps_dir", "dataflow_name"))}
    assert ref_keys - keys(mine) == set(), ref_keys - keys(mine)   # TODO leaves (a pose's xyz, ...) are not compared
    for k in ("use_collision_detection", "stop_zone_max_points", "max_allowed_time_to_collision", "path_timeout_s",
              "scan_timeout_s", "pose_timeout_s"):
        assert k in mine["modules"]["pure_pursuit"]


def test_no_driver_leaves_driver_todo(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo").returncode == 0
    assert not os.path.exists(os.path.join(repo, DRIVER_FILES[0]))
    rs = {r.id: r for r in run_static(repo, "demo", "garage_20261121", str(tmp_path / "w"))}
    assert rs["static.profile"].result == "FAIL"
    assert "chassis.driver" in rs["static.profile"].evidence


def test_static_profile_fails_naming_the_todo_fields(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    rs = run_static(repo, "demo", "garage_20261121", str(tmp_path / "w"))
    assert [r.id for r in rs] == ["static.profile"] and rs[0].result == "FAIL"
    ev = rs[0].evidence
    assert ev.startswith("TODO left: ")
    for field in ("kinematics.max_linear", "chassis.params", "sensors.lidar.mount", "base.footprint",
                  "sensors.lidar.network.lidar_ip", "demo_base:node.path"):
        assert field in ev, field


def test_filled_robot_yaml_passes_the_scan_for_robot(tmp_path):
    """Replace every TODO in robot.yaml with a valid value: no TODO is reported for it any more."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    ref = yaml.safe_load(open(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")))
    path = os.path.join(repo, "robots", "demo", "robot.yaml")
    d = yaml.safe_load(open(path))
    d["base"] = ref["base"]
    d["kinematics"].update(max_linear=0.2, max_angular=0.6)
    d["chassis"]["params"] = {"port": "x"}
    d["sensors"]["lidar"].update(mount=ref["sensors"]["lidar"]["mount"], network=ref["sensors"]["lidar"]["network"])
    d["obstacles"] = ref["obstacles"]
    d["modules"]["astar_planner"] = {"inflation_radius": 0.55, "goal_tolerance": 0.3}
    yaml.safe_dump(d, open(path, "w"))
    assert todo_paths(repo, "demo") == ["demo_base:node.path", "demo_base:double.bind.params.TODO"]


def test_second_run_refuses_with_exit_2_and_changes_nothing(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    path = os.path.join(repo, "robots", "demo", "robot.yaml")
    open(path, "a").write("# edited\n")
    before = open(path).read()
    p = run_new_kit(repo, "demo", "--new-driver", "demo_base")
    assert p.returncode == 2 and "already exists" in p.stderr
    assert open(path).read() == before


def test_existing_driver_blocks_everything(tmp_path):
    """tracer_agilex exists: the refusal comes before any file of the new robot is written."""
    repo = make_repo(tmp_path)
    p = run_new_kit(repo, "demo", "--new-driver", "tracer_agilex")
    assert p.returncode == 2
    assert not os.path.exists(os.path.join(repo, "robots", "demo"))
    p = run_new_kit(repo, "tracer_mini")
    assert p.returncode == 2


def test_bad_names_and_repo_exit_2(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "../evil").returncode == 2
    assert run_new_kit(repo, "demo", "--new-driver", "a/b").returncode == 2
    assert run_new_kit(str(tmp_path / "nowhere"), "demo").returncode == 2


def test_scaffolded_double_refuses_until_filled_in(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    p = subprocess.run([sys.executable, os.path.join(repo, DRIVER_FILES[2])], stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True, timeout=20)
    assert p.returncode != 0 and "TODO" in p.stderr and p.stdout == ""


def test_todo_paths_unit(tmp_path):
    repo = tmp_path / "r"
    (repo / "robots" / "x").mkdir(parents=True)
    (repo / "robots" / "x" / "robot.yaml").write_text(
        "a: {b: TODO, c: [1, TODO]}\nd: 'TODO: measure'\ne: 3  # TODO in a comment is not a value\n")
    assert todo_paths(str(repo), "x") == ["a.b", "a.c[1]", "d"]
    assert todo_paths(str(repo), "missing") == []


def test_cli_check_level0_on_scaffold_exits_1(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    p = subprocess.run([sys.executable, RUN, "check", "--robot", "demo", "--site", "garage_20261121", "--level", "0",
                        "--repo", repo, "--work", str(tmp_path / "w")],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 1 and "FAIL static.profile" in p.stdout and "TODO left" in p.stdout


def test_scaffold_yaml_has_todo_only_as_values(tmp_path):
    """Final fix wave 2, G8 (M9): in the scaffolded YAML every TODO is a field's placeholder, never in a comment, so
    once every field is filled the reviewer's `grep -rn TODO` over the kit's YAML comes back clean."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    for rel in ("robots/demo/robot.yaml", "robots/demo/kit.yaml", "robots/_drivers/demo_base.yaml"):
        for n, line in enumerate(open(os.path.join(repo, rel)), 1):
            comment = line.split("#", 1)[1] if "#" in line else ""
            assert "TODO" not in comment, "%s:%d: %s" % (rel, n, line)


def test_scaffold_with_every_field_filled_greps_clean(tmp_path):
    """Fill every TODO field (the values static.profile names) as an author would, comments untouched: no TODO left
    in the kit's YAML."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    for rel in ("robots/demo/robot.yaml", "robots/demo/kit.yaml", "robots/_drivers/demo_base.yaml"):
        path = os.path.join(repo, rel)
        lines = []
        for line in open(path):
            code, sep, comment = line.partition("#")
            lines.append(code.replace("TODO", "x") + sep + comment)
        open(path, "w").write("".join(lines))
        assert "TODO" not in open(path).read(), rel
