"""L2 pure part: what Studio's dviz_probe should see from the bridge, and the bridge config for a conf-* sim
dataflow, both derived from the robot profile's generated bridge.json. No I/O."""
import copy

SIM_WIRED = {"pose", "path", "goal", "goal_status", "scan", "trust", "refine_state", "gate_state", "costmap"}
LIVE_WIRED = SIM_WIRED | {"cloud", "chassis"}

RATE_MARGIN = 1.1            # the design's rate cap x 1.1 (Studio replay/expect.json)
MAX_TOTAL_BYTES_PER_S = 1000000

# Bridge defaults for keys missing from bridge.json: dorobot-studio runtime/nav-bridge/src/config.rs
# (Rates::default, BridgeConfig::default).
DEFAULT_RATES_HZ = {"pose": 20.0, "cloud": 5.0, "scan": 10.0, "trail": 2.0, "status": 5.0, "costmap": 1.0}
DEFAULT_CLOUD_MAX_POINTS = 5000
DEFAULT_MAP_CLOUD_MAX_POINTS = 50000

# entity -> (needs, rate rule, max_points key). needs: ("input", key) | ("config", key) | None (always).
# rate rule: float = fixed max_hz; str = rates_hz key (x RATE_MARGIN); None = no cap.
ENTITY_RULES = {
    "map/grid": (("config", "map_yaml"), 0.22, None),
    "map/cloud": (("config", "map_pcd"), 0.11, "map_cloud_max_points"),
    "robot/pose": (("input", "pose"), "pose", None),
    "robot/footprint": (("input", "pose"), "pose", None),
    "nav/plan": (("input", "path"), None, None),
    "nav/trail": (("input", "pose"), "trail", None),
    "nav/goal": (("input", "goal"), 0.55, None),
    "sensors/scan": (("input", "scan"), "scan", None),
    "sensors/cloud": (("input", "cloud"), "cloud", "cloud_max_points"),
    "nav/status": (None, 10.0, None),
    "costmap/global": (("input", "costmap"), "costmap", None),
}


def _rate(bridge_cfg, key):
    return (bridge_cfg.get("rates_hz") or {}).get(key, DEFAULT_RATES_HZ[key])


def _max_points(bridge_cfg, key):
    default = DEFAULT_CLOUD_MAX_POINTS if key == "cloud_max_points" else DEFAULT_MAP_CLOUD_MAX_POINTS
    return bridge_cfg.get(key, default)


def derive_expect(bridge_cfg, wired):
    """The expect.json dviz_probe reads: an entity is expected when its input is wired (and, for the map layers,
    the map file is configured)."""
    entities = {}
    for name, (needs, rate, points) in ENTITY_RULES.items():
        if needs is not None:
            kind, key = needs
            if kind == "input" and key not in wired:
                continue
            if kind == "config" and not bridge_cfg.get(key):
                continue
        entry = {"required": True}
        if rate is not None:
            entry["max_hz"] = rate if isinstance(rate, float) else round(_rate(bridge_cfg, rate) * RATE_MARGIN, 9)
        if points is not None:
            entry["max_points"] = _max_points(bridge_cfg, points)
        entities[name] = entry
    return {"max_total_bytes_per_s": MAX_TOTAL_BYTES_PER_S, "entities": entities}


def sim_bridge_config(bridge_cfg, listen_port, nav_port, token_file, wired):
    """bridge.json for the sim bridge: own port on loopback only (every client -- dviz_cmd, dviz_probe -- is on this
    host), command forwarding to the test nav_command, only the wired inputs. Everything else (robot_id, footprint,
    model, maps) is kept. bridge_cfg is not modified."""
    cfg = copy.deepcopy(bridge_cfg)
    cfg["listen"] = ["tcp/127.0.0.1:%d" % listen_port]
    cmd = cfg.setdefault("cmd", {})
    cmd["forward"] = "127.0.0.1:%d" % nav_port
    cmd["goal_enabled"] = True
    cmd["token_file"] = token_file
    cfg["inputs"] = {k: v for k, v in cfg.get("inputs", {}).items() if k in wired}
    return cfg


def allow_event_publishes(expect, entity, n_events, seconds):
    """A copy of expect whose entity may send n_events more messages in seconds than its periodic cap: max_hz +=
    n_events / seconds. For publishes the bridge makes on events on top of its period, e.g. nav/goal (dorobot-studio
    runtime/nav-bridge/src/worker.rs: GOAL_HZ 0.5 resend, plus send_goal at once in on_goal for a new goal and in
    on_goal_status when the current goal ends -- two per accepted goal). An entity that is not expected, or has no
    max_hz, is left as it is. expect is not modified."""
    if not seconds > 0:
        raise ValueError("seconds must be > 0, got %r" % (seconds,))
    out = copy.deepcopy(expect)
    entry = out.get("entities", {}).get(entity)
    if n_events and entry is not None and "max_hz" in entry:
        entry["max_hz"] = round(entry["max_hz"] + n_events / float(seconds), 9)
    return out
