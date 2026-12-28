"""The simulation dataflow assembled from the module descriptions (nav modules P2, spec 11.3): what L2 runs.

sim2d stands in for the sensors, the chassis and the obstacle scan (sim_ports); the profile's nav-flow modules run as
the robot runs them otherwise (plan(): the spine's navcmd, goal_resume and cmd_gate, the path source, the tracker). The
localization module runs in the loop when its description has sim: (render_configs.sim_needs: sim2d then simulates its
2D lidar and wheel odometry, and gen/sim2d.json has the matching groups); otherwise sim_truth (modules/_catalog) stands
in for it with sim2d's pose. The black box, the gateway and the conformance kit's own nodes (sim_mission, the Studio
bridge) are the suite's (tools/conformance/conflib/sim_suite.py).

Ports the simulator does not have are left out only when listed in SIM_ABSENT_PORTS (the chassis's state: today's L2
had no chassis either); any other input without a producer is an error, as in a render. expand_module() is also what
L1-loc (tools/conformance/conflib/loc_suite.py) runs a module under test with."""
import copy
import os
from collections import namedtuple

from .assemble import _expand, gate_needs_scan, module_subst, origin_text, plan
from .bundles import placeholder, resolve_site
from .modules import load_module, resolve_when
from .render_dataflow import _site_file
from .render_configs import sim_needs
from .schema import ProfileError
from .wiring import Port, collect_ports

SimAssembly = namedtuple("SimAssembly", "nodes ports localization in_loop")

SIM_ABSENT_PORTS = ("chassis.state",)
SIM2D_PATH = "build/modules/simulation/sim2d_dora/sim2d_dora_node"    # relative to the core
SIM_TRUTH = "sim_truth"
# the roles of the nav flow that run in the simulation, in the dataflow's order (after sim2d)
SIM_ROLES = ("localization", "spine.navcmd", "spine.resume", "path_source", "tracker", "spine.gate")


def sim_ports(scan=True, odom=True):
    """{port: Port} of sim2d: the obstacle scan and the truth always, the 2D lidar and the wheel odometry when they are
    simulated (sim_needs)."""
    ports = {"obstacle.scan": Port("sim2d/scan", "scan.base/v1", "sim2d"),
             "sim.truth": Port("sim2d/map_base", "pose.map_base/v1", "sim2d")}
    if scan:
        ports["sensor.lidar2d.scan"] = Port("sim2d/scan_sensor", "scan.sensor/v1", "sim2d")
    if odom:
        ports["chassis.odom"] = Port("sim2d/odom", "odom.wheel/v2", "sim2d")
    return ports


def _absolute(path, core):
    """A core node's path relative to apps/<apps_dir>/ (../../<path in the tree>) -> <core>/<path in the tree>."""
    return os.path.join(core, path[len("../../"):]) if core and isinstance(path, str) and path.startswith("../../") \
        else path


def expand_module(layout, robot, m, ports, gen, flow="nav", core=None, subst=None):
    """The node dicts of module m with its {port:} inputs resolved against `ports` (wiring.resolve_inputs, the
    render's rules: an optional input without a producer is left out, a required one is an error, types are checked),
    except the inputs on SIM_ABSENT_PORTS, which are left out. @GEN@ is `gen` (absolute); `subst` adds placeholders;
    with `core`, a core node's ../../ path becomes absolute under it."""
    dsubst = dict(subst or {}, **{"@GEN@": gen})
    out = []
    for i, raw in enumerate(m["nodes"]):
        node = copy.deepcopy(raw)
        inputs = node.get("inputs") or {}
        for name in [k for k, v in inputs.items() if isinstance(v, dict) and v.get("port") in SIM_ABSENT_PORTS]:
            del inputs[name]
        n = _expand(layout, robot, m, i, node, ports, flow, module_subst(m, flow, dsubst))
        if "path" in n:
            n["path"] = _absolute(n["path"], core)
        out.append(n)
    return out


def _sim2d_node(core, gen, scan, odom):
    return {"id": "sim2d", "path": os.path.join(core, SIM2D_PATH), "args": os.path.join(gen, "sim2d.json"),
            "inputs": {"cmd_vel": "cmd_gate/cmd_vel", "tick": "dora/timer/millis/50"},
            "outputs": ["map_base", "scan", "sim_state"] + (["scan_sensor"] if scan else []) + (["odom"] if odom else [])}


def nav_subst(robot, site, modules):
    """The placeholders of `modules` run in the nav flow on `site` (L2's simulation, L1-loc's replay; nav modules P3):
    @ROBOT_ID@, @FLOW_MODE@ nav, empty @MAP_OUT@, the default @MAP_ORIGIN@, the site's @MAP_PCD@ when it has one, and
    each map bundle the modules need resolved to its verified version directory (resolve_site; None: no site)."""
    res = resolve_site(site, _site_file(site), modules, "nav") if site is not None else {"resources": {}}
    subst = {"@ROBOT_ID@": robot["robot_id"], "@FLOW_MODE@": "nav", "@MAP_OUT@": "", "@MAP_ORIGIN@": origin_text(None, "nav")}
    if site is not None and site["map"].get("pcd") is not None:
        subst["@MAP_PCD@"] = site["map"]["pcd"]
    subst.update({placeholder(t): d for t, d in res["resources"].items()})
    return subst


def assemble_sim_mapping(robot, site, layout, core, gen, map_dir):
    """SimAssembly(nodes, ports, localization = the mapper's name, in_loop True) of a simulated mapping run
    (make_sim_map, nav modules P3): sim2d on the site's world, driven by the conformance kit's sim_tour (its cmd_vel
    input is "sim_tour/cmd_vel"; the caller adds that node), and the profile's mapper (plan's mapping flow) with its
    inputs on sim2d's ports. The mapper's description must have sim:. The mapping starts at the site's start_pose,
    which is also the map origin (@MAP_ORIGIN@), so the map's frame T puts the new map into the site's frame;
    @MAP_OUT@ is map_dir, @FLOW_MODE@ mapping."""
    p = plan(robot, layout, "mapping")
    mapper = dict(p.chosen).get("mapper")
    if mapper is None:
        raise ProfileError("robots/%s/robot.yaml: the mapping flow has no mapper" % robot["robot"])
    if not mapper.get("sim"):
        raise ProfileError("%s: sim: the mapper %s has no sim: -- it cannot map in the simulator"
                           % (mapper["_file"], mapper["module"]))
    scan, odom = sim_needs(mapper)
    ports = sim_ports(scan, odom)
    sp = site["start_pose"]
    subst = {"@ROBOT_ID@": robot["robot_id"], "@FLOW_MODE@": "mapping", "@MAP_OUT@": map_dir,
             "@MAP_ORIGIN@": origin_text((sp["x"], sp["y"], sp["yaw_deg"]), "mapping")}
    sim = _sim2d_node(core, gen, scan, odom)
    sim["inputs"]["cmd_vel"] = "sim_tour/cmd_vel"
    return SimAssembly([sim] + expand_module(layout, robot, mapper, ports, gen, "mapping", core, subst), ports,
                       mapper["module"], True)


def assemble_sim(robot, site, repo, core, gen, pipeline=None):
    """SimAssembly(nodes, ports, localization, in_loop) of a profile's simulation (see the module docstring). core: the
    Dora Nav checkout whose build/ the nodes run from; gen: the absolute directory of the rendered node configs
    (render.py --configs-only), sim2d.json among them."""
    p = plan(robot, repo, "nav", pipeline)
    layout = p.layout
    chosen = dict((r, m) for r, m in p.chosen)
    loc = chosen.get("localization")
    scan, odom = sim_needs(loc)
    in_loop = loc is not None and bool(loc.get("sim"))
    if not in_loop:
        loc = resolve_when(load_module(layout, SIM_TRUTH, p.types), robot)
    modules = [loc] + [chosen[r] for r in SIM_ROLES[1:] if r in chosen]
    ports = collect_ports(modules, {}, {})
    ports.update(sim_ports(scan, odom))

    subst = nav_subst(robot, site, modules)
    nodes = [_sim2d_node(core, gen, scan, odom)]
    for m in modules:
        expanded = expand_module(layout, robot, m, ports, gen, "nav", core, subst)
        if m.get("role") == "spine.gate" and gate_needs_scan(robot):
            sp = ports.get("obstacle.scan")
            if sp is not None:
                for n in expanded:
                    n["inputs"] = dict(n.get("inputs") or {}, scan={"source": sp.source, "queue_size": 2})
        nodes += expanded
    return SimAssembly(nodes, ports, loc["module"], in_loop)
