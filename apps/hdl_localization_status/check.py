"""Independent wire assertions. One outstanding event allows either port order."""

import json, math
from pathlib import Path


def verify(pair, kind, t, i, gen, count, corrected, skips, legacy, limit, edges=False):
    reset = kind == "reset"
    bad = kind == "bad"
    if not legacy:
        s = pair["status"]
        h = s["header"]
        assert s["schema"] == "hdl.localization_status/v1"
        assert s["event"] == ("reset" if reset else "cloud")
        assert h["frame_id"] == "none" and h["source"] == "hdl"
        assert h["header_seq"] == i + 1 and h["stamp_ns"] == round(t * 1e9)
        assert h["clock_domain"] == ("reset_message" if reset else "scan")
        for key, val in dict(
            generation=gen,
            processed=count,
            corrected=corrected,
            dropped=int(edges and i >= 2),
            consecutive_skips=skips,
        ).items():
            assert type(s[key]) is int and s[key] == val, (key, s)
        if kind in {"crop", "wait"}:
            assert (
                s["reason"]
                == h["reason"]
                == ("empty_filtered_cloud" if kind == "crop" else "waiting_initialpose")
            )
            assert s["state"] == ("degraded" if kind == "crop" else "initializing")
            assert (
                s["fitness"] is None
                and s["correction"] == "none"
                and s["converged"] is False
            )
            assert h["validity"] == "invalid"
            return
        lost = skips >= 3
        state = (
            "relocalizing"
            if reset
            else "lost" if lost else "degraded" if bad else "converged"
        )
        assert s["state"] == state, s
        assert h["validity"] == (
            "invalid" if reset or lost else "low_confidence" if bad else "ok"
        )
        assert type(s["converged"]) is bool
        reason = (
            "reset_accepted"
            if reset
            else (
                ("high_fitness" if s["converged"] else "ndt_not_converged")
                if bad
                else None
            )
        )
        assert s["reason"] == h["reason"] == reason
        if reset:
            assert (
                not s["converged"]
                and s["fitness"] is None
                and s["correction"] == "none"
            )
            return
        assert s["correction"] == (
            ("skip_fitness" if s["converged"] else "not_converged")
            if bad
            else "corrected"
        )
        assert math.isfinite(s["processing_ms"]) and s["processing_ms"] >= 0
        if s["converged"]:
            assert (
                math.isfinite(s["fitness"])
                and s["fitness"] >= 0
                and (s["fitness"] > limit) == bad
            )
        else:
            assert bad and s["fitness"] is None
    p = pair["pose"]
    ph = p["header"]
    assert (
        ph["frame_id"] == "map"
        and ph["timestamp"] == t + (0.05 if edges else 0)
        and ph["seq"] == (0 if edges else count - 1)
    )
    if legacy:
        assert (
            not {"header_seq", "validity", "stamp_ns", "reason", "generation"}
            & ph.keys()
        )
        assert p["status"] == "CORRECTED" and math.isfinite(p["fitness"])
    else:
        assert ph["generation"] == gen
        assert all(ph[k] == v for k, v in h.items() if k != "frame_id")
        assert (
            p["status"] == s["correction"].upper() and p.get("fitness") == s["fitness"]
        )
        assert ("fitness" in p) == s["converged"]
    pose = p["pose"]
    assert math.dist([pose["position"][k] for k in "xyz"], [0, 0, 0]) < 0.15
    q = [pose["orientation"][k] for k in "wxyz"]
    assert abs(math.hypot(*q) - 1) < 1e-5 and abs(q[0]) > 0.999
    assert all(math.isfinite(p[k]) and p[k] >= 0 for k in ("std_xy", "std_yaw_deg"))


def main():
    import pyarrow as pa
    from dora import Node

    plan = json.loads(Path("plan.json").read_text())
    config = json.loads(Path("config.json").read_text())
    edges = config["output"]["publish_aligned_points"]
    legacy = not config["output"]["publish_status"]
    node = Node()
    i = gen = count = corrected = skips = 0
    pair = {}
    for e in node:
        if e["type"] != "INPUT":
            continue
        port = e["id"]
        assert i < len(plan) and port not in pair
        assert e["value"].type == pa.uint8()
        pair[port] = json.loads(bytes(e["value"].to_pylist()).decode("utf-8"))
        with open("received.jsonl", "a") as f:
            print(json.dumps({port: pair[port]}, allow_nan=False), file=f)
        kind, t = plan[i]
        need = (
            {"status"}
            if kind in {"reset", "crop", "wait"}
            else {"pose"} if legacy else {"pose", "status"}
        )
        if edges and kind == "good":
            need.add("aligned_points")
        assert pair.keys() <= need
        if pair.keys() != need:
            continue
        gen += kind == "reset"
        count += kind != "reset"
        corrected += kind == "good"
        skips = skips + 1 if kind in {"bad", "crop"} else 0
        verify(
            pair,
            kind,
            t,
            i,
            gen,
            count,
            corrected,
            skips,
            legacy,
            config["ndt"]["max_fitness_score"],
            edges,
        )
        Path(f"ack-{i}").touch(exist_ok=False)
        pair = {}
        i += 1
    assert not pair and i == len(plan)
    Path("checked").touch()


if __name__ == "__main__":
    main()
