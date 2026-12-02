"""Flows of the nav modules (nav modules P1b, Task 4; spec 10 step 1): a listen-only chassis in the localization and
mapping flows when a selected module consumes chassis.odom, --map-origin and the flow placeholders (@FLOW_MODE@,
@MAP_OUT@, @MAP_ORIGIN@), the configs each flow renders, a bundle placeholder a module does not need in a flow, and the
port_wired derivation."""
import copy
import hashlib
import os
import shutil

import pytest
import yaml

from profile_lib import derive
from profile_lib import assemble as asm
from profile_lib.assemble import assemble_configs, assemble_dataflow
from profile_lib.matrix import MAP_DIR
from profile_lib.schema import ProfileError
from render import main as render_main, render_outputs
from test_sensors_pipeline import FRONT, REPO, SITE, TEST_LOC, make_pkg, nodes, profiles, render_files

ODOM_IN = {"port": "chassis.odom", "accepts": ["odom.wheel/v2"], "queue_size": 100, "optional": True}

ODOM_LOC = copy.deepcopy(TEST_LOC)                # a localization module that fuses the wheel odometry
ODOM_LOC.update(module="odom_loc", flows=["nav", "localization", "mapping"])
ODOM_LOC["nodes"][0]["inputs"]["odom"] = ODOM_IN
ODOM_LOC["nodes"][0]["env"] = {"FLOW": "@FLOW_MODE@", "OUT": "@MAP_OUT@", "ORIGIN": "@MAP_ORIGIN@"}
ODOM_LOC["role"], ODOM_LOC["also"] = "localization", ["mapper"]

TEST_MAPPER = {                                   # a mapper (mapping flow only) that fuses the wheel odometry
    "module": "odom_map", "role": "mapper", "contract": {"localization": 1}, "flows": ["mapping"],
    "requires": {"slots": ["lidar2d"]},
    "provides": {"odom.lio": {"from": "odom_map/odom", "type": "odom.lio/v1"}},
    "observe": {"lio_odom": "odom.lio"},
    "nodes": [{"id": "odom_map", "path": "build/odom_map", "args": "@GEN@/odom_map.json",
               "env": {"FLOW": "@FLOW_MODE@", "OUT": "@MAP_OUT@", "ORIGIN": "@MAP_ORIGIN@"},
               "inputs": {"scan": {"port": "sensor.lidar2d.scan", "accepts": ["scan.sensor/v1"], "queue_size": 4},
                          "odom": ODOM_IN, "tick": "dora/timer/millis/100"},
               "outputs": ["odom"]}],
    "config": {"odom_map": {"node": "odom_map", "gen": "odom_map.json", "default": "config/odom_map_default.json",
                            "derive": [{"sensor_mount": {"slot": "lidar2d", "key": ["lidar_mount"]}}]}},
}


SCAN_OBSTACLE = {                                 # an obstacle module that reads the 2D scan (nav only), for 2D robots
    "module": "scan_obstacle", "role": "obstacle", "contract": {"sensor": 1}, "flows": ["nav"],
    "requires": {"slots": ["lidar2d"]},
    "provides": {"obstacle.scan": {"from": "scan_obstacle/scan", "type": "scan.base/v1"}},
    "nodes": [{"id": "scan_obstacle", "path": "build/scan_obstacle",
               "inputs": {"scan": {"port": "sensor.lidar2d.scan", "accepts": ["scan.sensor/v1"], "queue_size": 4}},
               "outputs": ["scan"]}],
}


def chassis_v2(tmp_path):
    """The Tracer chassis driver description with odom_type odom.wheel/v2, as a package driver."""
    with open(os.path.join(REPO, "robots", "_drivers", "tracer_agilex.yaml")) as f:
        d = yaml.safe_load(f)
    d.update(name="tracer_v2odom", odom_type="odom.wheel/v2")
    d["config"]["default"] = os.path.join(REPO, d["config"]["default"])
    return d


def odom_pkg(tmp_path, loc=ODOM_LOC, mapper=TEST_MAPPER, pipeline=None):
    pipeline = pipeline or {"localization": loc["module"], "mapper": mapper["module"]}
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, pipeline,
                      patch=lambda doc: doc["chassis"].update(driver="tracer_v2odom"),
                      modules=[(loc["module"], loc), (mapper["module"], mapper)],
                      drivers=[("tracer_v2odom", chassis_v2(tmp_path))])
    with open(os.path.join(layout.package, "config", "odom_map_default.json"), "w") as f:
        f.write('{"lidar_mount": null}')
    return layout


def flow_nodes(layout, flow, **kw):
    robot, site = profiles(layout, flow=flow)
    return nodes(assemble_dataflow(robot, site, layout, flow=flow, map_dir=MAP_DIR if flow == "mapping" else None,
                                   **kw))


@pytest.mark.parametrize("flow", ["localization", "mapping"])
def test_listen_only_chassis_in_localization_and_mapping(tmp_path, flow):
    layout = odom_pkg(tmp_path)
    n = flow_nodes(layout, flow)
    assert "tracer" in n                                           # the chassis node is there ...
    assert n["tracer"]["inputs"] == {"tick": "dora/timer/millis/20"}   # ... with its timer only
    assert n["tracer"]["outputs"] == ["odom", "state"]
    for bad in ("cmd_vel", "arm", "estop"):
        assert bad not in n["tracer"]["inputs"]
    consumer = "odom_map" if flow == "mapping" else "test_loc"
    assert n[consumer]["inputs"]["odom"] == {"source": "tracer/odom", "queue_size": 100}
    assert not {"cmd_gate", "pure_pursuit", "astar_planner"} & set(n)   # still no controller
    nav = flow_nodes(layout, "nav")
    assert set(nav["tracer"]["inputs"]) == {"cmd_vel", "arm", "estop", "tick"}      # the nav flow's chassis as ever


def test_chassis_only_when_a_module_consumes_chassis_odom(tmp_path):
    plain = copy.deepcopy(ODOM_LOC)
    plain["module"] = "plain_loc"
    del plain["nodes"][0]["inputs"]["odom"]
    mapper = copy.deepcopy(TEST_MAPPER)
    mapper["module"] = "plain_map"
    del mapper["nodes"][0]["inputs"]["odom"]
    layout = odom_pkg(tmp_path, plain, mapper)
    for flow in ("localization", "mapping"):
        assert "tracer" not in flow_nodes(layout, flow)


def test_lio3d_flows_have_no_chassis():
    from profile_lib.schema import load_robot, load_site
    robot = load_robot(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml"))
    site = load_site(os.path.join(REPO, "sites", "garage_20261121", "site.yaml"))
    for flow in ("localization", "mapping"):
        n = nodes(assemble_dataflow(robot, None if flow == "mapping" else site, REPO, flow=flow, map_dir=MAP_DIR))
        assert robot["chassis"]["node_id"] not in n, flow
    # and the render matrix keeps the bytes (tests/test_render_matrix.py)


def test_map_origin_reaches_the_mapper(tmp_path):
    layout = odom_pkg(tmp_path)
    n = flow_nodes(layout, "mapping", map_origin=(1.5, 0.5, 4.4))
    assert n["odom_map"]["env"] == {"FLOW": "mapping", "OUT": MAP_DIR, "ORIGIN": "1.5,0.5,4.4"}
    assert flow_nodes(layout, "mapping")["odom_map"]["env"]["ORIGIN"] == "0,0,0"
    loc = flow_nodes(layout, "localization")["test_loc"]["env"]
    assert loc == {"FLOW": "localization", "OUT": "", "ORIGIN": "0,0,0"}
    nav = flow_nodes(layout, "nav")["test_loc"]["env"]
    assert nav == {"FLOW": "nav", "OUT": "", "ORIGIN": "0,0,0"}
    robot, site = profiles(layout)
    with pytest.raises(ProfileError, match="--map-origin"):
        assemble_dataflow(robot, site, layout, flow="localization", map_origin=(1, 2, 3))
    with pytest.raises(ProfileError, match="--map-origin"):
        assemble_configs(robot, site, {}, layout, flow="nav", map_origin=(1, 2, 3))


def cli(layout, *extra):
    args = ["--robot", "twod_bot", "--repo", REPO, "--package", layout.package, "--workspace", layout.workspace]
    return render_main(args + list(extra))


def test_map_origin_cli(tmp_path, capsys):
    layout = odom_pkg(tmp_path)
    assert cli(layout, "--flow", "mapping", "--map-dir", MAP_DIR, "--map-origin", "1.5,0.5,4.4") == 0
    gen = layout.apps("tracer")
    text = open(os.path.join(gen, "tracer-nav-mapping.gen.yml")).read()
    assert nodes(text)["odom_map"]["env"]["ORIGIN"] == "1.5,0.5,4.4"
    assert "chassis.json" in os.listdir(os.path.join(gen, "gen"))      # the listen-only chassis's config
    for bad in (["--flow", "localization", "--site", SITE, "--map-origin", "1,2,3"],
                ["--site", SITE, "--map-origin", "1,2,3"]):
        with pytest.raises(SystemExit) as e:
            cli(layout, *bad)
        assert e.value.code == 2
    for bad in ("1,2", "a,b,c", "1,2,3,4", "1,2,nan", "1,2,inf", ""):
        with pytest.raises(SystemExit) as e:
            cli(layout, "--flow", "mapping", "--map-dir", MAP_DIR, "--map-origin", bad)
        assert e.value.code == 2, bad


def test_configs_follow_the_flows(tmp_path, monkeypatch):
    layout = odom_pkg(tmp_path)
    robot, site = profiles(layout)
    nav = set(assemble_configs(robot, site, {}, layout, flow="nav"))
    loc = set(assemble_configs(robot, site, {}, layout, flow="localization"))
    assert loc == nav and "test_loc.json" in nav and "odom_map.json" not in nav     # the mapper is not a nav module
    robot, _ = profiles(layout, flow="mapping")
    mapping = assemble_configs(robot, None, {}, layout, flow="mapping", map_dir=MAP_DIR)
    # the mapper, the sensors' and the listen-only chassis's configs; no planner, no controller, no localizer
    assert set(mapping) == {"odom_map.json", "lidar2d.json", "chassis.json"}
    # localization = the union of the modules selected in the nav and localization flows: an obstacle module that is
    # in the localization flow only (the flow tables are patched for it) gets its config there, not in nav
    cts = {"module": "cts2", "role": "obstacle", "contract": {"sensor": 1}, "flows": ["nav", "localization"],
           "provides": {"obstacle.scan": {"from": "cts2/scan", "type": "scan.base/v1"}},
           "nodes": [{"id": "cts2", "path": "build/cts2", "outputs": ["scan"]}],
           "config": {"cts2": {"node": "cts2", "gen": "cts2.json", "default": "config/cts2_default.json"}}}
    layout = make_pkg(tmp_path / "u", {"lidar2d": FRONT},
                      {"localization": "odom_loc", "mapper": "odom_map", "obstacle": "cts2"},
                      patch=lambda doc: doc["chassis"].update(driver="tracer_v2odom"),
                      modules=[("odom_loc", ODOM_LOC), ("odom_map", TEST_MAPPER), ("cts2", cts)],
                      drivers=[("tracer_v2odom", chassis_v2(tmp_path))])
    for name, text in (("cts2_default.json", "{}"), ("odom_map_default.json", '{"lidar_mount": null}')):
        with open(os.path.join(layout.package, "config", name), "w") as f:
            f.write(text)
    robot, site = profiles(layout)
    monkeypatch.setitem(asm.FLOW_ROLES, "nav", asm.FLOW_ROLES["nav"] - {"obstacle"})
    monkeypatch.setitem(asm.FLOW_ROLES, "localization", asm.FLOW_ROLES["localization"] | {"obstacle"})
    assert "cts2.json" not in assemble_configs(robot, site, {}, layout, flow="nav")
    assert "cts2.json" in assemble_configs(robot, site, {}, layout, flow="localization")


# --- port_wired ---

def test_port_wired():
    robot = {"robot": "r"}
    entry = {"port_wired": {"port": "chassis.odom", "key": ["use_odom"]}}
    got = derive.run_derive(entry, {"robot": robot, "flow": "mapping", "ports": {"chassis.odom", "x.y"}}, "m.yaml: d")
    assert got == [(("use_odom",), True, "whether chassis.odom is wired in the mapping flow", True)]
    got = derive.run_derive(entry, {"robot": robot, "flow": "nav", "ports": {"x.y"}}, "m.yaml: d")
    assert got == [(("use_odom",), False, "whether chassis.odom is wired in the nav flow", True)]
    with pytest.raises(ProfileError, match="port"):
        derive.run_derive({"port_wired": {"key": ["a"]}}, {"flow": "nav", "ports": set()}, "m.yaml: d")


def test_port_wired_through_the_assembler(tmp_path):
    loc = copy.deepcopy(ODOM_LOC)
    loc["config"]["test_loc"]["derive"].append({"port_wired": {"port": "chassis.odom", "key": ["use_odom"]}})
    layout = odom_pkg(tmp_path, loc)
    robot, site = profiles(layout)
    for flow, want in (("nav", True), ("localization", True)):
        assert assemble_configs(robot, site, {}, layout, flow=flow)["test_loc.json"]["use_odom"] is want
    plain_layout = make_pkg(tmp_path / "p", {"lidar2d": FRONT}, {"localization": "odom_loc"},
                            modules=[("odom_loc", loc)])      # chassis.odom is v1: still wired (a producer exists)
    robot, site = profiles(plain_layout)
    assert assemble_configs(robot, site, {}, plain_layout, flow="nav")["test_loc.json"]["use_odom"] is True
    # a flow without a producer: the localization module does not consume odometry there -> the port is not wired
    layout2 = odom_pkg(tmp_path / "q", loc)
    robot, site = profiles(layout2)
    loc_only = copy.deepcopy(loc)
    del loc_only["nodes"][0]["inputs"]["odom"]
    layout3 = odom_pkg(tmp_path / "r", loc_only)
    robot, site = profiles(layout3)
    assert assemble_configs(robot, site, {}, layout3, flow="localization")["test_loc.json"]["use_odom"] is False
    assert assemble_configs(robot, site, {}, layout3, flow="nav")["test_loc.json"]["use_odom"] is True


@pytest.mark.parametrize("entry,name", [
    ({"map_pcd": {"key": ["pcd"]}}, "map_pcd"),
    ({"grid_yaml": {"key": ["grid"]}}, "grid_yaml"),
    ({"lidar_initial_pose": {"slot": "lidar2d", "key": ["pose"]}}, "lidar_initial_pose"),
])
def test_site_derivation_in_the_mapping_flow_is_a_profile_error(tmp_path, entry, name):
    """A module that localizes and maps and derives from the site: the mapping flow has no site -> a ProfileError."""
    loc = copy.deepcopy(ODOM_LOC)
    loc["config"]["test_loc"]["derive"].append(entry)
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "odom_loc", "mapper": "odom_loc"}, modules=[("odom_loc", loc)])
    robot, _ = profiles(layout, flow="mapping")
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, None, {}, layout, flow="mapping", map_dir=MAP_DIR)
    assert "%s needs a site; the mapping flow has none" % name in str(e.value)
    assert ": " in str(e.value).split(" needs a site")[0]


# --- the outside packages' own mapper / localization modules, three flows ---

PKGS = os.environ.get("NAV_TEST_PACKAGES_DIR")


def _outside_modules():
    """[(package dir, module description dict)] of the modules the packages under NAV_TEST_PACKAGES_DIR provide
    (dora_nav_package.yaml provides.modules) that localize or map and declare a map bundle, and need only a 2D lidar."""
    out = []
    for d in sorted(os.listdir(PKGS)) if PKGS and os.path.isdir(PKGS) else []:
        manifest = os.path.join(PKGS, d, "dora_nav_package.yaml")
        if not os.path.isfile(manifest):
            continue
        with open(manifest) as f:
            names = ((yaml.safe_load(f) or {}).get("provides") or {}).get("modules") or []
        for name in names:
            path = os.path.join(PKGS, d, "modules", "_catalog", name + ".yaml")
            if not os.path.isfile(path):
                continue
            with open(path) as f:
                m = yaml.safe_load(f)
            if (m.get("role") == "localization" or "mapper" in (m.get("also") or [])) and m.get("bundles") \
                    and set(m.get("requires", {}).get("slots") or []) <= {"lidar2d"} \
                    and {"nav", "localization", "mapping"} <= set(m["flows"]):
                out.append((os.path.join(PKGS, d), m))
    return out


def _bundle_version(maps, rtype, spec):
    v = os.path.join(maps, "versions", "20261130T010203Z")
    os.makedirs(v)
    entries = []
    for f in spec["files"]:
        data = b"x" + f.encode()
        with open(os.path.join(v, f), "wb") as fh:
            fh.write(data)
        entries.append({"name": f, "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)})
    with open(os.path.join(v, "manifest.yaml"), "w") as fh:
        yaml.safe_dump({"bundle": rtype, "bundle_version": 1, "created_utc": "2026-11-30T01:02:03Z",
                        "files": entries, "extra": {}}, fh, sort_keys=False)
    os.symlink("versions/20261130T010203Z", os.path.join(maps, "current"))
    return v


@pytest.mark.skipif(not _outside_modules(), reason="NAV_TEST_PACKAGES_DIR not set, or no package under it provides a "
                    "localization / mapper module with a map bundle that needs only a lidar2d")
@pytest.mark.parametrize("pkg, mod", _outside_modules() or [(None, None)],
                         ids=lambda v: v["module"] if isinstance(v, dict) else None)
def test_outside_mapper_modules_render_in_three_flows(tmp_path, pkg, mod):
    name = mod["module"]
    pipeline = {"localization": name, "obstacle": "scan_obstacle"}
    if mod["role"] == "mapper" or "mapper" in (mod.get("also") or []):
        pipeline["mapper"] = name
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, pipeline, modules=[(name, mod), ("scan_obstacle", SCAN_OBSTACLE)],
                      patch=lambda doc: doc["chassis"].update(driver="tracer_v2odom"),
                      drivers=[("tracer_v2odom", chassis_v2(tmp_path))])
    for entry in (mod.get("config") or {}).values():          # the description's default files, from the package
        if "default" in entry:
            dst = os.path.join(layout.package, entry["default"])
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copy(os.path.join(pkg, entry["default"]), dst)
    (rtype, spec), = mod["bundles"].items()
    site_dir = os.path.join(layout.package, "sites", "box")
    os.makedirs(os.path.join(site_dir, "maps"))
    with open(os.path.join(site_dir, "site.yaml"), "w") as f:
        f.write("site: box\nmap: {%s: maps/current}\nstart_pose: {x: 1.0, y: 1.0, yaw_deg: 0.0}\n" % rtype)
    vdir = _bundle_version(os.path.join(site_dir, "maps"), rtype, spec)
    bundle_ph = "@MAP_%s@" % rtype.upper().replace(".", "_").replace("-", "_")
    origin = (1.5, 0.5, 4.4)

    def env_of(flow):
        _, files, _ = render_outputs(layout, "twod_bot", None if flow == "mapping" else "box", {}, flow=flow,
                                     map_dir=MAP_DIR if flow == "mapping" else None,
                                     map_origin=origin if flow == "mapping" else None)
        by_name = {os.path.relpath(p, layout.apps("tracer")): t for p, t in files}
        assert any(k.startswith("gen/") and k.endswith(".json") for k in by_name)
        return nodes(by_name["tracer-nav%s.gen.yml" % ("" if flow == "nav" else "-" + flow)])[mod["nodes"][0]["id"]]

    for flow in ("nav", "localization", "mapping"):
        env = env_of(flow).get("env") or {}
        mapping = flow == "mapping"
        want = {"@FLOW_MODE@": flow, "@MAP_OUT@": MAP_DIR if mapping else "",
                "@MAP_ORIGIN@": "1.5,0.5,4.4" if mapping else "0,0,0", bundle_ph: "" if mapping else vdir}
        checked = 0
        for key, raw in (mod["nodes"][0].get("env") or {}).items():
            if raw in want:
                assert env[key] == want[raw], (flow, key, raw, env[key])
                checked += 1
        assert checked, "the description's node env uses none of the flow placeholders"


def test_map_origin_nothing_uses_it_warns(tmp_path, capsys):
    mapper = copy.deepcopy(TEST_MAPPER)
    del mapper["nodes"][0]["env"]["ORIGIN"]
    layout = odom_pkg(tmp_path, mapper=mapper)
    assert cli(layout, "--flow", "mapping", "--map-dir", MAP_DIR, "--map-origin", "5,3,90") == 0
    assert "--map-origin has no effect" in capsys.readouterr().err
    assert cli(layout, "--flow", "mapping", "--map-dir", MAP_DIR) == 0
    assert "no effect" not in capsys.readouterr().err
    layout = odom_pkg(tmp_path / "u")                  # a node that reads @MAP_ORIGIN@: no warning
    assert cli(layout, "--flow", "mapping", "--map-dir", MAP_DIR, "--map-origin", "5,3,90") == 0
    assert "no effect" not in capsys.readouterr().err
