"""Port wiring, type checks and safety rules (profile_lib.wiring) on small synthetic descriptions."""
import pytest

from profile_lib.schema import ProfileError
from profile_lib.wiring import Port, check_safety, collect_ports, resolve_inputs


def mod(name, role, provides=None, nodes=None, f=None):
    return {"module": name, "role": role, "nodes": nodes or [], "provides": provides or {},
            "_file": f or "modules/%s.yaml" % name}


def prov(src, typ):
    return {"from": src, "type": typ}


def sensor(name, provides, legacy=True):
    return mod(name, "sensor", provides, f="robots/_drivers/%s.yaml" % name)


PORTS = {"obstacle.scan": Port("c2s/scan", "scan.base/v1", "cloud_to_scan")}


def consumer(inp):
    m = mod("planner", "path_source", nodes=[{"id": "planner", "path": "x", "inputs": {"scan": inp}}])
    return m, m["nodes"][0]


def test_port_resolves_to_node_output():
    m, n = consumer({"port": "obstacle.scan", "accepts": ["scan.base/v1"]})
    assert resolve_inputs(m, n, PORTS, "nav") == {"scan": "c2s/scan"}


def test_queue_size_gives_a_source_dict_and_literals_pass_through():
    m = mod("p", "path_source", nodes=[{"id": "p", "path": "x", "inputs": {
        "scan": {"port": "obstacle.scan", "accepts": ["scan.base/v1"], "queue_size": 2},
        "tick": "dora/timer/millis/100", "g": "a/b", "h": {"source": "c/d", "queue_size": 3}}}])
    assert resolve_inputs(m, m["nodes"][0], PORTS, "nav") == {
        "scan": {"source": "c2s/scan", "queue_size": 2}, "tick": "dora/timer/millis/100",
        "g": "a/b", "h": {"source": "c/d", "queue_size": 3}}


def test_type_mismatch_names_module_port_and_types():
    m, n = consumer({"port": "obstacle.scan", "accepts": ["cloud.XYZI/v1"]})
    with pytest.raises(ProfileError) as e:
        resolve_inputs(m, n, PORTS, "nav")
    s = str(e.value)
    for part in ("modules/planner.yaml", "nodes.planner.inputs.scan", "scan.base/v1", "cloud.XYZI/v1", "obstacle.scan"):
        assert part in s


def test_optional_input_without_producer_is_dropped():
    m, n = consumer({"port": "nothing.here", "accepts": ["scan.base/v1"], "optional": True})
    assert resolve_inputs(m, n, PORTS, "nav") == {}


def test_optional_does_not_excuse_a_type_mismatch():
    m, n = consumer({"port": "obstacle.scan", "accepts": ["cloud.XYZI/v1"], "optional": True})
    with pytest.raises(ProfileError, match="cloud.XYZI/v1"):
        resolve_inputs(m, n, PORTS, "nav")


def test_required_input_without_producer_is_an_error():
    m, n = consumer({"port": "nothing.here", "accepts": ["scan.base/v1"]})
    with pytest.raises(ProfileError, match=r"nodes\.planner\.inputs\.scan.*nothing\.here"):
        resolve_inputs(m, n, PORTS, "nav")


def test_input_outside_its_flows_is_not_wired():
    m, n = consumer({"port": "nothing.here", "accepts": ["scan.base/v1"], "flows": ["nav"]})
    assert resolve_inputs(m, n, PORTS, "mapping") == {}
    with pytest.raises(ProfileError):
        resolve_inputs(m, n, PORTS, "nav")


def test_two_producers_of_one_port_is_an_error():
    a = mod("a", "obstacle", {"obstacle.scan": prov("a/scan", "scan.base/v1")})
    b = mod("b", "obstacle", {"obstacle.scan": prov("b/scan", "scan.base/v1")})
    with pytest.raises(ProfileError) as e:
        collect_ports([a, b], {}, {})
    assert "modules/a.yaml" in str(e.value) and "modules/b.yaml" in str(e.value) and "rule 4" in str(e.value)


def test_collect_ports_registers_roles_and_sensor_slots():
    chassis = mod("ch", "chassis", {"chassis.state": prov("ch/state", "chassis.state/v1")})
    mid = sensor("mid", {"cloud": prov("lidar/pointcloud", "cloud.MID360/v1"), "imu": prov("lidar/imu", "imu/v1")})
    ports = collect_ports([chassis], {"lidar": mid}, {"lidar3d": "lidar", "imu": "lidar"})
    assert ports["chassis.state"] == Port("ch/state", "chassis.state/v1", "ch")
    assert ports["sensor.lidar3d.cloud"].source == "lidar/pointcloud"
    assert ports["sensor.lidar3d.imu"].source == "lidar/imu"
    assert ports["sensor.imu.imu"] == Port("lidar/imu", "imu/v1", "mid")
    assert "sensor.imu.cloud" not in ports


def _safety_nodes(case):
    chassis = {"id": "drv", "inputs": {"cmd_vel": "cmd_gate/cmd_vel", "arm": "navcmd/arm", "estop": "navcmd/estop",
                                       "tick": "dora/timer/millis/20"}}
    gate = {"id": "cmd_gate", "inputs": {"cmd_vel": "pure_pursuit/cmd_vel", "arm": "navcmd/arm"}}
    nav = {"id": "navcmd", "inputs": {"tick": "dora/timer/millis/50"}}
    pp = {"id": "pure_pursuit", "inputs": {"path": "astar_planner/path"}}
    other = {"id": "astar_planner", "inputs": {}}
    if case == "module_feeds_chassis_cmd_vel":
        chassis["inputs"]["cmd_vel"] = "pure_pursuit/cmd_vel"
    elif case == "chassis_extra_input_from_tracker":
        chassis["inputs"]["extra"] = "pure_pursuit/cmd_vel"
    elif case == "module_reads_navcmd_arm":
        other["inputs"]["arm"] = "navcmd/arm"
    elif case == "gate_cmd_vel_not_from_tracker":
        gate["inputs"]["cmd_vel"] = "astar_planner/path"
    elif case == "chassis_arm_not_from_navcmd":
        chassis["inputs"]["arm"] = {"source": "astar_planner/arm"}
    elif case == "module_reads_navcmd_release":
        other["inputs"]["r"] = "navcmd/release"
    elif case == "module_reads_gate_cmd_vel":
        other["inputs"]["x"] = {"source": "cmd_gate/cmd_vel", "queue_size": 1}
    return [chassis, gate, nav, pp, other]


ROLES = {"drv": "chassis", "cmd_gate": "spine.gate", "navcmd": "spine.navcmd", "pure_pursuit": "tracker",
         "astar_planner": "path_source"}
SAFE_PORTS = {"tracker.cmd_vel": Port("pure_pursuit/cmd_vel", "cmd_vel/v1", "pure_pursuit")}


def test_safe_wiring_passes():
    check_safety(_safety_nodes("ok"), ROLES, "drv", SAFE_PORTS)


@pytest.mark.parametrize("case", ["module_feeds_chassis_cmd_vel", "module_reads_navcmd_arm",
                                  "gate_cmd_vel_not_from_tracker", "chassis_arm_not_from_navcmd",
                                  "module_reads_gate_cmd_vel", "module_reads_navcmd_release",
                                  "chassis_extra_input_from_tracker"])
def test_safety_rules(case):
    with pytest.raises(ProfileError) as e:
        check_safety(_safety_nodes(case), ROLES, "drv", SAFE_PORTS)
    assert "safety rule %d" % RULE[case] in str(e.value) and "docs/NAV_MODULES.md" in str(e.value)


RULE = {"module_feeds_chassis_cmd_vel": 1, "module_reads_navcmd_arm": 2, "gate_cmd_vel_not_from_tracker": 1,
        "chassis_arm_not_from_navcmd": 2, "module_reads_gate_cmd_vel": 1, "module_reads_navcmd_release": 2,
        "chassis_extra_input_from_tracker": 1}


def test_node_named_cmd_gate_without_the_gate_role_is_refused():
    nodes = _safety_nodes("ok")
    nodes[4]["id"] = "cmd_gate"
    nodes.pop(1)
    roles = dict(ROLES, cmd_gate="path_source")
    with pytest.raises(ProfileError, match="reserved for role spine.gate"):
        check_safety(nodes, roles, "drv", SAFE_PORTS)


def test_duplicate_node_ids_are_refused():
    nodes = _safety_nodes("ok") + [{"id": "astar_planner", "inputs": {}}]
    with pytest.raises(ProfileError, match="used twice"):
        check_safety(nodes, ROLES, "drv", SAFE_PORTS)


def test_protection_follows_the_role_not_the_node_id():
    # a spine gate under another id: its cmd_vel is protected, and a module reading it is refused
    nodes = _safety_nodes("ok")
    nodes[1]["id"] = "g2"
    nodes[0]["inputs"]["cmd_vel"] = "g2/cmd_vel"
    nodes[4]["inputs"]["x"] = "g2/cmd_vel"
    roles = dict(ROLES, g2="spine.gate")
    del roles["cmd_gate"]
    with pytest.raises(ProfileError, match="safety rule 1"):
        check_safety(nodes, roles, "drv", SAFE_PORTS)


def test_path_source_cannot_provide_tracker_cmd_vel():
    m = mod("p", "path_source", {"tracker.cmd_vel": prov("p/cmd_vel", "cmd_vel/v1")})
    with pytest.raises(ProfileError, match=r"modules/p.yaml.*tracker.cmd_vel.*role tracker"):
        collect_ports([m], {}, {})


def test_tracker_can_provide_tracker_cmd_vel():
    m = mod("t", "tracker", {"tracker.cmd_vel": prov("t/cmd_vel", "cmd_vel/v1")})
    assert collect_ports([m], {}, {})["tracker.cmd_vel"].source == "t/cmd_vel"


def test_non_spine_cannot_provide_gate_state():
    m = mod("x", "tracker", {"gate.state": prov("x/state", "gate.state/v1")})
    with pytest.raises(ProfileError, match="gate.state.*spine"):
        collect_ports([m], {}, {})
    ok = mod("g", "spine.gate", {"gate.state": prov("g/state", "gate.state/v1")})
    assert "gate.state" in collect_ports([ok], {}, {})


def test_mapper_provides_localization_only_via_also():
    p = {"localization.pose": prov("m/pose", "pose.map_base/v1")}
    with pytest.raises(ProfileError, match="localization"):
        collect_ports([mod("m", "mapper", p)], {}, {})
    m = mod("m", "mapper", p)
    m["also"] = ["localization"]
    assert "localization.pose" in collect_ports([m], {}, {})


def test_module_cannot_provide_sensor_ports_and_free_namespaces_are_free():
    with pytest.raises(ProfileError, match="slots"):
        collect_ports([mod("x", "localization", {"sensor.lidar3d.cloud": prov("x/c", "cloud.XYZI/v1")})], {}, {})
    assert "odom.lio" in collect_ports([mod("x", "mapper", {"odom.lio": prov("x/o", "odom.lio/v1")})], {}, {})

@pytest.mark.parametrize('source', ['pure_pursuit/control', 'astar_planner/control'])
def test_execution_control_only_from_navcmd(source):
    nodes=_safety_nodes('ok')
    nodes[1]['inputs']['execution_control']=source
    with pytest.raises(ProfileError, match='execution_control'):
        check_safety(nodes,ROLES,'drv',SAFE_PORTS)


def test_execution_reply_only_from_gate():
    nodes=_safety_nodes('ok')
    nodes[2]['inputs']['execution_reply']='pure_pursuit/reply'
    with pytest.raises(ProfileError,match='execution_reply'):
        check_safety(nodes,ROLES,'drv',SAFE_PORTS)


# --- nav modules P2: sim.* ports come only from the simulator or a replay ---

def test_a_module_cannot_provide_sim_ports():
    m = mod("fake_truth", "localization", {"sim.truth": prov("fake/truth", "pose.map_base/v1")})
    with pytest.raises(ProfileError) as e:
        collect_ports([m], {}, {})
    assert "provides.sim.truth" in str(e.value) and "sim.* ports" in str(e.value), str(e.value)
