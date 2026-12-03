"""sim_mission -- scenario driver for the sim2d_dora closed loop (Plan 7 M4).

Sends navigation goals one after another (the next one dwell_s after the previous SUCCEEDED, also when it succeeded
as a goal_resume resend "<id>-r<n>"), arms the gate, and stands in for loc_trust (status) and loc_refine (state) with
scripted events. Every input and every sent message is logged as JSON lines with this node's monotonic time.

env SCENARIO: JSON file
  {"goals": [{"id","x","y","yaw"?}], "start_delay_s": 1.0, "dwell_s": 2.0, "arm_at_s": 0.5, "timeout_s": 240,
   "trust_period_s": 0.1, "refine_period_s": 0.5, "give_up_s": 30, "stand_in_loc": true,
   "events": [{"name", "goal": <id> , "after_s": <s after that goal's first ACTIVE> | "t": <s>,
               "set": {"trust": 0|2, "trust_silent": bool, "refine": "TRACKING"|..., "estop": bool, "arm": bool}}]}
stand_in_loc false: never sends trust / refine_state (L2 since nav modules P2: sim_truth or the module in the loop
provides them; the events' trust / refine settings then change nothing).
env OUT_DIR: log.jsonl and done.json (written once when every goal ended or on timeout) go here.
inputs : tick (timer), goal_status (controller), sim_state, gate_cmd (cmd_gate/cmd_vel), gate_state, cancel (cmd_gate),
         fwd_goal (goal_resume/goal)
outputs: goal, trust, refine_state, arm, estop
"""
import json
import os
import time

import numpy as np
import pyarrow as pa
from dora import Node

sc = json.load(open(os.environ["SCENARIO"]))
out_dir = os.environ.get("OUT_DIR")
log = open(os.path.join(out_dir, "log.jsonl"), "w") if out_dir else None
node = Node()
t0 = time.monotonic()
goals = sc["goals"]
state = {"trust": 0, "trust_silent": False, "refine": "TRACKING"}
gi, sent_at, active_at, done_at = 0, {}, {}, {}
next_goal_t = sc.get("start_delay_s", 1.0)
pending = [dict(e) for e in sc.get("events", [])]
last_trust = last_refine = -1e9
armed_sent = finished = False
stand_in = sc.get("stand_in_loc", True)    # the trust / refine_state stand-in (false in L2 since nav modules P2)


def now():
    return time.monotonic() - t0


def rec(kind, msg):
    if log:
        log.write(json.dumps({"t": round(now(), 4), "id": kind, "msg": msg}) + "\n")


def send(out, msg):
    node.send_output(out, pa.array(np.frombuffer(json.dumps(msg).encode(), np.uint8)))
    if out not in ("trust", "refine_state"):
        rec("sent:" + out, msg)


def base(gid):
    return gid.split("-r")[0]


for ev in node:
    if ev["type"] != "INPUT":
        continue
    t = now()
    i = ev["id"]
    if i != "tick":
        raw = bytes(ev["value"].to_numpy())
        try:
            msg = json.loads(raw) if raw else None
        except ValueError:
            msg = None
        rec(i, msg)
        if i == "goal_status" and msg:
            g = base(msg["id"])
            if msg["state"] == "ACTIVE" and g not in active_at:
                active_at[g] = t
            if msg["state"] == "SUCCEEDED" and g not in done_at:
                done_at[g] = ("SUCCEEDED", t, msg["id"])
        continue
    # --- tick ---
    if not armed_sent and t >= sc.get("arm_at_s", 0.5):
        send("arm", {"arm": True}); armed_sent = True
    for e in list(pending):
        due = e["t"] if "t" in e else (active_at[e["goal"]] + e["after_s"] if e.get("goal") in active_at else None)
        if due is not None and t >= due:
            pending.remove(e)
            rec("event", {"name": e.get("name", ""), "set": e["set"]})
            for k, v in e["set"].items():
                if k in ("estop", "arm"):
                    send(k, {k: v})
                else:
                    state[k] = v
                    if k in ("trust", "trust_silent"):
                        last_trust = -1e9   # a changed status goes out on this tick, not at the next period
                    if k == "refine":
                        last_refine = -1e9
    if stand_in and not state["trust_silent"] and t - last_trust >= sc.get("trust_period_s", 0.1) - 1e-6:
        send("trust", {"timestamp": t, "status": state["trust"], "reason": "sim_mission"}); last_trust = t
    if stand_in and t - last_refine >= sc.get("refine_period_s", 0.5) - 1e-6:
        send("refine_state", {"timestamp": t, "state": state["refine"], "reason": "sim_mission"}); last_refine = t
    # goals: next one dwell_s after the previous ended; a goal that never succeeds is given up after give_up_s
    if gi < len(goals):
        g = goals[gi]
        if g["id"] not in sent_at and t >= next_goal_t:
            send("goal", {k: g[k] for k in ("id", "x", "y", "yaw") if k in g} | {"source": "user"}); sent_at[g["id"]] = t
        elif g["id"] in done_at:
            gi += 1; next_goal_t = t + sc.get("dwell_s", 2.0)
        elif g["id"] in sent_at and t - sent_at[g["id"]] > sc.get("give_up_s", 60):
            done_at[g["id"]] = ("GAVE_UP", t, g["id"]); gi += 1; next_goal_t = t + sc.get("dwell_s", 2.0)
    if not finished and (gi >= len(goals) and t >= next_goal_t or t > sc.get("timeout_s", 240)):
        finished = True
        summary = {"t": t, "timeout": t > sc.get("timeout_s", 240), "goals": {k: list(v) for k, v in done_at.items()},
                   "sent_at": sent_at, "active_at": active_at}
        rec("done", summary)
        if log:
            log.flush()
        if out_dir:
            json.dump(summary, open(os.path.join(out_dir, "done.json"), "w"))
if log:
    log.close()
