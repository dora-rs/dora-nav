"""The simulation tour shared by make_dataset.py and make_sim_map.py (nav modules P3): the sim_tour node of a
dataflow, reading its done line, and refusing a tour that hit the world (a dataset or a map made through walls is
wrong; P2 minor 9)."""
import json
import os
import re
import time

from conflib.report import EnvError

NODES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "nodes")
DONE_RE = re.compile(r"sim_tour: done, collisions (\d+), min_clearance (\S+) m")


def tour_node(waypoints, final_yaw_deg=None, hold_s=0.0, ready=None):
    """sim_tour's node: drives sim2d (its cmd_vel goes to sim2d's cmd_vel) around waypoints [(x, y), ...], then turns
    to final_yaw_deg when given. It first stands still: hold_s after `ready` (a loc.state/v1 source, the mapper's
    state) says TRACKING when given, else hold_s after its first sim_state."""
    env = {"SIM_TOUR_WAYPOINTS": json.dumps([[float(x), float(y)] for x, y in waypoints])}
    if final_yaw_deg is not None:
        env["SIM_TOUR_FINAL_YAW_DEG"] = "%.10g" % final_yaw_deg
    if hold_s:
        env["SIM_TOUR_HOLD_S"] = "%g" % hold_s
    inputs = {"tick": "dora/timer/millis/50", "sim_state": "sim2d/sim_state"}
    if ready:
        inputs["ready"] = ready
        env["SIM_TOUR_WAIT_READY"] = "1"
    return {"id": "sim_tour", "path": os.path.join(NODES, "sim_tour.py"), "env": env, "inputs": inputs,
            "outputs": ["cmd_vel"]}


def read_tour_log(text):
    """(done, collisions, min_clearance) from sim_tour's log text: (False, None, None) before its done line."""
    m = DONE_RE.search(text)
    if not m:
        return False, None, None
    c = float(m.group(2))
    return True, int(m.group(1)), None if c != c else c


def wait_tour(log_path, seconds, poll_s=1.0, clock=time.monotonic, sleep=time.sleep):
    """read_tour_log of log_path once the tour is done, polled every poll_s; (False, None, None) after `seconds`."""
    t0 = clock()
    while True:
        if os.path.exists(log_path):
            with open(log_path, errors="replace") as f:
                out = read_tour_log(f.read())
            if out[0]:
                return out
        if clock() - t0 >= seconds:
            return False, None, None
        sleep(poll_s)


def check_tour(done, collisions, min_clearance, what):
    """EnvError when the tour hit the world (collisions > 0); a tour that did not finish is the caller's to report."""
    if done and collisions:
        raise EnvError("%s: the tour hit the world %d time(s) (min clearance %s m); choose waypoints with more "
                       "clearance" % (what, collisions, "%.2f" % min_clearance if min_clearance is not None else "?"))
