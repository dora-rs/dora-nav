"""new_kit.py --package (R2, plan docs/superpowers/plans/2026-11-30-r2-package-tooling.md): a robot package scaffolded
outside the tree -- its shape, its manifest (read by profile_lib.layout.read_manifest), its own tests, and L0 (the
static checks) from the package once the placeholders are filled as an author would. The tree is never written."""
import ast
import json
import os
import re
import shutil
import subprocess
import sys

import pytest
import yaml

import new_kit_package as nkp
from conflib.static_checks import run_static, todo_paths
from profile_lib.layout import Layout, read_manifest
from profile_lib.versions import load_versions
from test_new_kit import NEW_KIT
from test_static import REPO

CORE_FILES = ("dora_nav_package.yaml", "README.md", ".gitignore", "tests/test_package_files.py",
              "robots/car/robot.yaml", "robots/car/kit.yaml", "robots/_drivers/car_base.yaml",
              "sites/car_site/site.yaml")
PY_FILES = ("car_dora_node/__init__.py", "car_dora_node/__main__.py", "car_dora_node/core.py", "car_dora_node/link.py",
            "car_dora_node/chassis_node.py", "car_dora_node/config/car_base_default.json",
            "car_dora_node/double/__init__.py", "car_dora_node/double/fake_car_base.py", "nodes/chassis.py",
            "nodes/fake_base.py", "pyproject.toml", "tests/test_core.py")
CPP_FILES = ("CMakeLists.txt", "src/car_base_core.h", "src/car_base_core.cpp", "src/car_base_link.h",
             "src/car_base_link.cpp", "src/car_base_node.cpp", "tests/test_car_base_core.cpp",
             "config/car_base_default.json", "double/fake_car_base.py", "third_party/dora_nav/chassis_contract.hpp")
REF = {"ackermann": "hunter_se", "differential": "tracer_mini"}


def new_kit(*args):
    return subprocess.run([sys.executable, NEW_KIT] + list(args), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True, timeout=60)


def tree_files():
    out = set()
    for root, dirs, files in os.walk(REPO):
        dirs[:] = [d for d in dirs if d not in (".git", "build", "__pycache__", ".pytest_cache", "apps")]
        out |= {os.path.join(root, f) for f in files}
    return out


def scaffold(tmp_path, *args, name="car-dora-node"):
    pkg = str(tmp_path / name)
    p = new_kit("car", "--package", pkg, *args)
    assert p.returncode == 0, p.stderr
    return pkg


def fill(pkg, kinematics, lidar_ref=None):
    """Fill the placeholders as an author would: the robot from a real profile of that kinematics (the chassis block
    stays the package's driver, its port a test value), the site from sim_box_3p2x4p6 (maps copied), the driver's
    double bound to vcan0 and implemented: true."""
    ref = yaml.safe_load(open(os.path.join(REPO, "robots", lidar_ref or REF[kinematics], "robot.yaml")))
    path = os.path.join(pkg, "robots", "car", "robot.yaml")
    d = yaml.safe_load(open(path))
    d["base"] = ref["base"]
    for k, v in d["kinematics"].items():
        if v == "TODO":
            d["kinematics"][k] = ref["kinematics"][k]
    d["chassis"]["params"] = {"port": "can9"}
    for k in ("lidar", "imu"):
        if k in d["sensors"]:
            d["sensors"][k] = ref["sensors"][k]
    d["obstacles"] = {"z_band": ref["obstacles"]["z_band"], "range": ref["obstacles"]["range"]}
    for m, v in list(d["modules"].items()):
        if isinstance(v, dict):
            for k, x in v.items():
                if x == "TODO":
                    v[k] = ref["modules"][m][k]
    yaml.safe_dump(d, open(path, "w"))
    dpath = os.path.join(pkg, "robots", "_drivers", "car_base.yaml")
    text = open(dpath).read().replace("implemented: false", "implemented: true").replace("port: TODO", "port: vcan0")
    open(dpath, "w").write(text)
    site = os.path.join(pkg, "sites", "car_site")
    for f in ("map.pcd", "map.pgm", "map.yaml"):
        shutil.copy(os.path.join(REPO, "sites", "sim_box_3p2x4p6", f), site)
    s = yaml.safe_load(open(os.path.join(REPO, "sites", "sim_box_3p2x4p6", "site.yaml")))
    s["site"] = "car_site"
    yaml.safe_dump(s, open(os.path.join(site, "site.yaml"), "w"))


@pytest.mark.parametrize("lang,files", [("python", PY_FILES), ("cpp", CPP_FILES)])
def test_package_skeleton_has_every_file(tmp_path, lang, files):
    before = tree_files()
    pkg = scaffold(tmp_path, "--lang", lang)
    for rel in CORE_FILES + files:
        assert os.path.isfile(os.path.join(pkg, rel)), rel
    assert tree_files() == before                              # the tree is not written
    for root, _, fs in os.walk(pkg):
        for f in fs:
            assert "@" not in os.path.join(root, f), f         # no token left in a path
            text = open(os.path.join(root, f)).read()
            assert not re.search(r"@[A-Z_]+@", text.replace("@GEN@", "")), (f, re.findall(r"@[A-Z_]+@", text))
            if f.endswith(".py"):
                ast.parse(text)
    assert os.access(os.path.join(pkg, files[-2] if lang == "cpp" else "car_dora_node/double/fake_car_base.py"),
                     os.X_OK)


def test_manifest_requires_this_dora_nav_and_is_read(tmp_path):
    pkg = scaffold(tmp_path, "--kinematics", "ackermann", "--lidar", "rslidar_helios16p", "--imu", "wit_hwt9073")
    m = read_manifest(pkg, REPO)
    v = load_versions(REPO)["interfaces"]
    assert m["manifest_version"] == str(v["package_manifest"]["version"]) and m["package"] == "car-dora-node"
    for k in ("robot_profile", "driver_description", "chassis_contract"):
        assert m["requires"][k] == ">=%s,<%d" % (v[k]["version"], v[k]["version"].major + 1)
    assert m["requires"]["sensor_formats"] == ["XYZITRR", "IMU_JSON"]
    assert m["verified"] == [] and m["warnings"] == []
    assert m["provides"] == {"robots": ["car"], "drivers": ["car_base"], "sites": ["car_site"]}
    pkg2 = scaffold(tmp_path, name="other")                     # Livox: MID360 and its built-in IMU
    assert read_manifest(pkg2, REPO)["requires"]["sensor_formats"] == ["MID360", "IMU_JSON"]
    assert read_manifest(pkg2, REPO)["package"] == "other"


def test_driver_description_is_relative_to_the_package(tmp_path):
    pkg = scaffold(tmp_path, "--lang", "cpp", "--kinematics", "ackermann")
    d = yaml.safe_load(open(os.path.join(pkg, "robots", "_drivers", "car_base.yaml")))
    assert d["implemented"] is False and d["chassis_contract_version"] == 1
    assert d["node"]["path"] == "build/car_base_node" and d["node"]["outputs"] == ["state"]
    assert d["config"]["default"] == "config/car_base_default.json"
    assert d["config"]["from_profile"] == {"max_v": "kinematics.max_linear", "max_reverse": "kinematics.max_reverse",
                                           "wheelbase": "kinematics.wheelbase",
                                           "max_steering_angle": "kinematics.max_steering_angle"}
    assert d["double"]["program"] == "double/fake_car_base.py" and d["double"]["bind"] == {"params": {"port": "TODO"}}
    cfg = json.load(open(os.path.join(pkg, "config", "car_base_default.json")))
    assert cfg["cmd_timeout_s"] <= 0.5 and cfg["base_silent_s"] <= 1.0 and cfg["port"] is None
    py = scaffold(tmp_path, name="py")
    d = yaml.safe_load(open(os.path.join(py, "robots", "_drivers", "car_base.yaml")))
    assert d["node"]["path"] == "nodes/chassis.py" and d["double"]["program"] == "nodes/fake_base.py"
    assert d["config"]["from_profile"] == {"max_v": "kinematics.max_linear", "max_w": "kinematics.max_angular"}


def test_l0_names_the_todos_until_filled(tmp_path):
    pkg = scaffold(tmp_path)
    layout = Layout(REPO, pkg, str(tmp_path / "ws"))
    todo = todo_paths(layout, "car")
    for field in ("kinematics.max_linear", "base.footprint", "car_base:double.bind.params.port"):
        assert field in todo, (field, todo)
    rs = run_static(layout, "car", "sim_box_3p2x4p6", str(tmp_path / "ws" / "conformance" / "car"))
    assert rs[0].id == "static.profile" and rs[0].result == "FAIL"


@pytest.mark.parametrize("lang,kin,lidar,imu", [("python", "differential", "livox_mid360", None),
                                                ("python", "ackermann", "rslidar_helios16p", "wit_hwt9073"),
                                                ("cpp", "ackermann", "livox_mid360", None),
                                                ("cpp", "differential", "livox_mid360", None)])
def test_filled_package_passes_l0(tmp_path, lang, kin, lidar, imu):
    """Every static check passes from the package once the placeholders are filled (the template's profile, driver
    description, config and double are valid; the tree is only read)."""
    args = ["--lang", lang, "--kinematics", kin, "--lidar", lidar] + (["--imu", imu] if imu else [])
    pkg = scaffold(tmp_path, *args)
    fill(pkg, kin, "hunter_se" if lidar == "rslidar_helios16p" else ("ref_ackermann" if kin == "ackermann" else None))
    ws = str(tmp_path / "ws")
    layout = Layout(REPO, pkg, ws)
    assert todo_paths(layout, "car") == []
    rs = {r.id: r for r in run_static(layout, "car", "car_site", os.path.join(ws, "conformance", "car"))}
    assert all(r.result == "PASS" for r in rs.values()), [(r.id, r.evidence) for r in rs.values() if r.result != "PASS"]
    for k in ("static.profile", "static.render", "static.configs", "static.drivers_implemented",
              "static.chassis_contract", "static.kit", "static.double", "static.rpp_safety"):
        assert k in rs, k


def test_python_skeleton_tests_pass(tmp_path):
    for kin in ("ackermann", "differential"):
        pkg = scaffold(tmp_path, "--kinematics", kin, name="py-" + kin)
        p = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "tests"], cwd=pkg,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=120)
        assert p.returncode == 0, p.stdout
        assert "10 passed" in p.stdout, p.stdout


def test_python_skeleton_node_refuses_until_the_link_is_written(tmp_path):
    pkg = scaffold(tmp_path)
    cfg = tmp_path / "c.json"
    cfg.write_text(json.dumps({"port": "vcan0", "max_v": 0.2, "max_w": 0.6}))
    p = subprocess.run([sys.executable, os.path.join(pkg, "nodes", "chassis.py"), str(cfg)], stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True, timeout=30)
    assert p.returncode == 2 and "TODO" in p.stderr
    p = subprocess.run([sys.executable, os.path.join(pkg, "nodes", "fake_base.py")], stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True, timeout=30)
    assert p.returncode != 0 and "TODO" in p.stderr


def _dora_root():
    root = os.environ.get("DORA_ROOT", "")
    return root if os.path.isfile(os.path.join(root, "lib", "libdora_node_api_c.a")) else None


@pytest.mark.skipif(_dora_root() is None or shutil.which("cmake") is None,
                    reason="needs cmake and the dora C node API (DORA_ROOT)")
@pytest.mark.parametrize("kin", ["ackermann", "differential"])
def test_cpp_skeleton_builds_outside_the_tree_and_its_tests_pass(tmp_path, kin):
    pkg = scaffold(tmp_path, "--lang", "cpp", "--kinematics", kin)
    env = dict(os.environ)
    build = os.path.join(pkg, "build")
    for cmd in (["cmake", "-S", pkg, "-B", build, "-DDORA_ROOT=" + _dora_root()],
                ["cmake", "--build", build, "-j4"], ["ctest", "--test-dir", build, "--output-on-failure"]):
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
                           timeout=600, env=env)
        assert p.returncode == 0, (cmd, p.stdout[-3000:])
    assert os.access(os.path.join(build, "car_base_node"), os.X_OK)
    cfg = tmp_path / "c.json"
    cfg.write_text(json.dumps({"port": "vcan0", "max_v": 0.2, "max_w": 0.6, "max_reverse": 0.1, "wheelbase": 0.5,
                               "max_steering_angle": 0.3}))
    p = subprocess.run([os.path.join(build, "car_base_node"), str(cfg)], stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True, timeout=30)
    assert p.returncode == 2 and "TODO" in p.stderr           # the link is not written: never runs


def test_cpp_header_copy_is_the_core_header(tmp_path):
    pkg = scaffold(tmp_path, "--lang", "cpp")
    copy = open(os.path.join(pkg, "third_party", "dora_nav", "chassis_contract.hpp")).read()
    core = open(os.path.join(REPO, nkp.CONTRACT_HEADER)).read()
    assert copy.endswith(core) and copy.startswith("// Copied from Dora Nav contracts/cpp/")


def test_contract_header_version_is_the_versions_file():
    text = open(os.path.join(REPO, nkp.CONTRACT_HEADER)).read()
    major = int(re.search(r"#define DORA_NAV_CHASSIS_CONTRACT_MAJOR (\d+)", text).group(1))
    minor = int(re.search(r"#define DORA_NAV_CHASSIS_CONTRACT_MINOR (\d+)", text).group(1))
    v = load_versions(REPO)["interfaces"]["chassis_contract"]["version"]
    assert (major, minor) == (v.major, v.minor)


def test_second_robot_in_an_existing_package(tmp_path):
    pkg = scaffold(tmp_path, "--kinematics", "ackermann")
    p = new_kit("car2", "--package", pkg, "--driver", "car_base", "--site", "lab2")
    assert p.returncode == 0, p.stderr
    assert os.path.isfile(os.path.join(pkg, "robots", "car2", "robot.yaml"))
    assert os.path.isfile(os.path.join(pkg, "sites", "lab2", "site.yaml"))
    robot = yaml.safe_load(open(os.path.join(pkg, "robots", "car2", "robot.yaml")))
    assert robot["chassis"]["driver"] == "car_base" and robot["kinematics"]["type"] == "ackermann"
    assert "provides.robots" in p.stdout
    p = new_kit("car3", "--package", pkg, "--driver", "tracer_agilex")       # a Dora Nav driver, reused
    assert p.returncode == 0, p.stderr
    p = new_kit("car4", "--package", pkg, "--new-driver", "x_base")
    assert p.returncode == 2 and "one adapter per package" in p.stderr
    p = new_kit("car4", "--package", pkg)
    assert p.returncode == 2 and "--driver" in p.stderr
    assert not os.path.exists(os.path.join(pkg, "robots", "car4"))


@pytest.mark.parametrize("args,words", [
    (["--lang", "cpp"], ["--lang goes with --package"]),
    (["--site", "x"], ["--site goes with --package"]),
    (["--package", REPO + "/pkgs/x"], ["inside the Dora Nav tree"]),
    (["--package", "@NONEMPTY@"], ["neither empty nor a robot package"]),
    (["--package", "@NEW@", "--package-name", "9bad"], ["package name"]),
    (["--package", "@NEW@", "--site", "a/b"], ["site name"]),
])
def test_refusals_write_nothing(tmp_path, args, words):
    nonempty = tmp_path / "nonempty"
    nonempty.mkdir()
    (nonempty / "x").write_text("x")
    args = [a.replace("@NONEMPTY@", str(nonempty)).replace("@NEW@", str(tmp_path / "new")) for a in args]
    before = tree_files()
    p = new_kit("car", *args)
    assert p.returncode == 2, p.stdout
    for w in words:
        assert w in p.stderr, (w, p.stderr)
    assert not os.path.exists(tmp_path / "new") and sorted(os.listdir(nonempty)) == ["x"]
    assert tree_files() == before


def test_an_existing_target_writes_nothing(tmp_path):
    pkg = tmp_path / "p"
    pkg.mkdir()                                       # empty: a new package
    p = new_kit("car", "--package", str(pkg))
    assert p.returncode == 0
    p = new_kit("car", "--package", str(pkg), "--driver", "car_base")   # robots/car exists now
    assert p.returncode == 2 and "already exists" in p.stderr
