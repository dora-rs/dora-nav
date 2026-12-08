import ast
import os
import stat
import subprocess
import sys

import pytest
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
    """The template keeps the reference profile's fields (only studio, which is optional, may be missing, and the
    Tracer's legacy modules.super_lio values, kept only so its render stays byte-identical to the golden)."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo").returncode == 0
    mine = yaml.safe_load(open(os.path.join(repo, "robots", "demo", "robot.yaml")))
    ref = yaml.safe_load(open(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")))
    ref_keys = {k for k in keys(ref) if k.count(".") < 2
                and not k.startswith(("studio", "apps_dir", "dataflow_name", "modules.super_lio"))}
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


def test_todo_scan_reads_the_chassis_driver_without_a_lidar(tmp_path):
    """A robot whose only scanner is a lidar2d (no sensors.lidar) still has its chassis driver scanned."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    path = os.path.join(repo, "robots", "demo", "robot.yaml")
    d = yaml.safe_load(open(path))
    del d["sensors"]["lidar"]
    d["sensors"]["scan"] = {"driver": "TODO_no_such_driver", "mount": [0, 0, 0, 0, 0, 0]}
    yaml.safe_dump(d, open(path, "w"))
    assert "demo_base:node.path" in todo_paths(repo, "demo")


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


def _fill(path, src, chassis_src=None, kinematics_src=None):
    """Replace robots/<x>/robot.yaml's placeholders with the values of the profile at `src` (comments are lost);
    the chassis block from `chassis_src` when given, and then the kinematics from that same profile: the steering
    limits belong to the base whose driver caps them (P4A: a centre angle over the driver's max_inner_steer is refused).
    `kinematics_src` overrides where the kinematics come from."""
    d = yaml.safe_load(open(path))
    ref = yaml.safe_load(open(src))
    kin = yaml.safe_load(open(kinematics_src or chassis_src or src))["kinematics"]
    d["base"] = ref["base"]
    for k, v in d["kinematics"].items():
        if v == "TODO":
            d["kinematics"][k] = kin[k]
    d["chassis"] = dict(yaml.safe_load(open(chassis_src))["chassis"] if chassis_src else ref["chassis"])
    for k in ("lidar", "imu"):
        if k in d["sensors"]:
            d["sensors"][k] = ref["sensors"][k]
    d["obstacles"] = ref["obstacles"]
    for m, v in list(d["modules"].items()):
        if isinstance(v, dict):
            for k, x in v.items():
                if x == "TODO":
                    v[k] = ref["modules"][m][k]
    yaml.safe_dump(d, open(path, "w"))


def test_ackermann_helios_scaffold_shape(tmp_path):
    """W8 (plan 4 boundary report): an Ackermann car with a lidar without a built-in IMU."""
    repo = make_repo(tmp_path)
    p = run_new_kit(repo, "car", "--new-driver", "car_base", "--kinematics", "ackermann", "--lidar",
                    "rslidar_helios16p")
    assert p.returncode == 0, p.stderr
    robot = yaml.safe_load(open(os.path.join(repo, "robots", "car", "robot.yaml")))
    kin = robot["kinematics"]
    assert kin["type"] == "ackermann" and "max_angular" not in kin and "rotate_to_heading" not in kin
    for k in ("wheelbase", "max_steering_angle", "max_linear", "max_reverse"):
        assert kin[k] == "TODO", k
    assert "astar_planner" not in robot["modules"]
    assert robot["modules"]["pure_pursuit"]["yaw_goal_tolerance"] == 0.20
    lidar = robot["sensors"]["lidar"]
    assert lidar["driver"] == "rslidar_helios16p" and "imu_in_lidar" not in lidar
    assert sorted(lidar["network"]) == ["difop_port", "host_ip", "lidar_ip", "msop_port", "nic"]
    assert robot["sensors"]["imu"] == {"driver": "TODO", "mount": "TODO", "accel_unit": "g", "params": "TODO"}
    drv_text = open(os.path.join(repo, DRIVER_FILES[0].replace("demo_base", "car_base"))).read()
    drv = yaml.safe_load(drv_text)
    assert drv["node"]["outputs"] == ["state"]
    assert "#     wheelbase: kinematics.wheelbase" in drv_text and "max_w" not in drv_text
    readme = open(os.path.join(repo, "modules", "chassis", "car_base_dora", "README.md")).read()
    assert "C3.steer_capped" in readme and "max_reverse" in readme


def test_default_scaffold_is_differential_livox(tmp_path):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "demo", "--new-driver", "demo_base").returncode == 0
    robot = yaml.safe_load(open(os.path.join(repo, "robots", "demo", "robot.yaml")))
    assert robot["kinematics"]["type"] == "differential" and "imu" not in robot["sensors"]
    assert robot["sensors"]["lidar"]["imu_in_lidar"]["xyz"] == [0.011, 0.02329, -0.04412]
    assert yaml.safe_load(open(os.path.join(repo, DRIVER_FILES[0])))["node"]["outputs"] == ["odom", "state"]
    text = open(os.path.join(repo, "robots", "demo", "robot.yaml")).read()
    assert "the only" not in text   # the stale "only type / only lidar the kit knows" comments are gone


@pytest.mark.parametrize("kin,lidar,ref", [("differential", "livox_mid360", "tracer_mini"),
                                           ("ackermann", "rslidar_helios16p", "hunter_se"),
                                           ("ackermann", "livox_mid360", "ref_ackermann")])
def test_filled_scaffold_renders(tmp_path, kin, lidar, ref):
    """Fill each template with a real profile's values: static.profile and static.render pass (the generator's
    templates are valid profiles once the placeholders are filled, for both kinematics types)."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "car", "--kinematics", kin, "--lidar", lidar).returncode == 0
    path = os.path.join(repo, "robots", "car", "robot.yaml")
    _fill(path, os.path.join(REPO, "robots", ref, "robot.yaml"),   # a real chassis driver (make_repo has no selftest/)
          os.path.join(REPO, "robots", "hunter_se", "robot.yaml") if kin == "ackermann" else None)
    assert todo_paths(repo, "car") == []
    rs = {r.id: r for r in run_static(repo, "car", "garage_20261121", str(tmp_path / "w"))}
    for k in ("static.profile", "static.render", "static.chassis_contract"):
        assert rs[k].result == "PASS", (k, rs[k].evidence)


def test_filled_scaffold_over_the_drivers_inner_steer_cap_is_refused(tmp_path):
    """ref_ackermann's centre angle (0.30628 rad, wheelbase 0.6) on the hunter_v2 driver: an inner wheel angle over the
    driver's max_inner_steer, so static.render fails and names the cap (P4A fail-closed check, bcd58a8e)."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "car", "--kinematics", "ackermann", "--lidar", "livox_mid360").returncode == 0
    _fill(os.path.join(repo, "robots", "car", "robot.yaml"), os.path.join(REPO, "robots", "ref_ackermann", "robot.yaml"),
          os.path.join(REPO, "robots", "hunter_se", "robot.yaml"),
          kinematics_src=os.path.join(REPO, "robots", "ref_ackermann", "robot.yaml"))
    rs = {r.id: r for r in run_static(repo, "car", "garage_20261121", str(tmp_path / "w"))}
    assert rs["static.render"].result == "FAIL", rs["static.render"].evidence
    assert "max_inner_steer" in rs["static.render"].evidence and "0.30628" in rs["static.render"].evidence


def test_unknown_lidar_or_kinematics_exit_2_and_write_nothing(tmp_path):
    repo = make_repo(tmp_path)
    p = run_new_kit(repo, "car", "--lidar", "no_such_lidar")
    assert p.returncode == 2 and "rslidar_helios16p" in p.stderr   # names the known ones
    p = run_new_kit(repo, "car", "--lidar", "wit_hwt9073")        # an IMU, not a lidar
    assert p.returncode == 2
    assert run_new_kit(repo, "car", "--kinematics", "omni").returncode == 2
    assert not os.path.exists(os.path.join(repo, "robots", "car"))


# --- step 3 (2026-11-28 draft): two entries, reuse an existing chassis driver or scaffold a new one ------------------

def test_reuse_driver_takes_its_kinematics_params_and_writes_no_driver_files(tmp_path):
    repo = make_repo(tmp_path)
    p = run_new_kit(repo, "car", "--driver", "hunter_v2", "--lidar", "rslidar_helios16p", "--imu", "wit_hwt9073")
    assert p.returncode == 0, p.stderr
    assert "wrote robots/car/robot.yaml" in p.stdout and "_drivers" not in p.stdout   # only the profile and kit
    assert not os.path.exists(os.path.join(repo, "modules", "chassis", "car_dora"))
    robot = yaml.safe_load(open(os.path.join(repo, "robots", "car", "robot.yaml")))
    assert robot["kinematics"]["type"] == "ackermann"                 # from what hunter_v2's config reads
    assert robot["chassis"]["driver"] == "hunter_v2" and robot["chassis"]["params"] == {"port": "TODO"}
    assert robot["sensors"]["imu"]["driver"] == "wit_hwt9073" and robot["sensors"]["imu"]["params"] == {"port": "TODO"}
    _fill(os.path.join(repo, "robots", "car", "robot.yaml"), os.path.join(REPO, "robots", "hunter_se", "robot.yaml"))
    assert todo_paths(repo, "car") == []
    rs = {r.id: r for r in run_static(repo, "car", "garage_20261121", str(tmp_path / "w"))}
    for k in ("static.profile", "static.render", "static.chassis_contract"):
        assert rs[k].result == "PASS", (k, rs[k].evidence)


@pytest.mark.parametrize("driver,kin", [("tracer_agilex", "differential"), ("ref_ackermann", "ackermann")])
def test_reuse_driver_kinematics_is_inferred(tmp_path, driver, kin):
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "car", "--driver", driver).returncode == 0
    robot = yaml.safe_load(open(os.path.join(repo, "robots", "car", "robot.yaml")))
    assert robot["kinematics"]["type"] == kin and robot["chassis"]["driver"] == driver
    assert new_kit.driver_kinematics(yaml.safe_load(open(os.path.join(REPO, "robots", "_drivers",
                                                                      driver + ".yaml")))) == kin


@pytest.mark.parametrize("args,words", [
    (["--driver", "hunter_v2", "--kinematics", "differential"], ["serves ackermann"]),
    (["--driver", "tracer_agilex", "--kinematics", "ackermann"], ["serves differential"]),
    (["--driver", "no_such_base"], ["known:", "hunter_v2", "--new-driver"]),
    (["--driver", "livox_mid360"], ["no chassis driver"]),                      # a lidar, not a chassis driver
    (["--driver", "tracer_agilex", "--new-driver", "x_base"], ["give one"]),
    (["--imu", "no_such_imu", "--lidar", "rslidar_helios16p"], ["known:", "wit_hwt9073"]),
])
def test_bad_entry_options_exit_2_and_write_nothing(tmp_path, args, words):
    repo = make_repo(tmp_path)
    p = run_new_kit(repo, "car", *args)
    assert p.returncode == 2, p.stdout
    for w in words:
        assert w in p.stderr, (w, p.stderr)
    assert not os.path.exists(os.path.join(repo, "robots", "car"))


def test_separate_imu_replaces_the_lidar_builtin_one(tmp_path):
    """--imu with a lidar that has an IMU (Livox): sensors.imu, and no imu_in_lidar (the schema allows one source)."""
    repo = make_repo(tmp_path)
    assert run_new_kit(repo, "car", "--imu", "wit_hwt9073").returncode == 0
    robot = yaml.safe_load(open(os.path.join(repo, "robots", "car", "robot.yaml")))
    assert "imu_in_lidar" not in robot["sensors"]["lidar"] and robot["sensors"]["imu"]["driver"] == "wit_hwt9073"
    assert "replaces livox_mid360's built-in one" in open(os.path.join(repo, "robots", "car", "robot.yaml")).read()


def test_next_steps_name_the_guide_render_and_check(tmp_path):
    repo = make_repo(tmp_path)
    out = run_new_kit(repo, "car", "--new-driver", "car_base").stdout
    for w in ("docs/INTEGRATION.md", "implement modules/chassis/car_base_dora/", "run.py check --robot car",
              "tools/profile/render.py --robot car"):
        assert w in out, w
