"""Evaluate a fixed indoor scan schedule against independently aligned truth."""

import argparse, bisect, csv, json, math, sys
from collections import Counter
from pathlib import Path
import numpy as np


def read(path, kind):
    rows = []
    seen = set()
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            t = int(r["stamp_ns"])
            g = 0 if kind == "truth" else int(r["generation"])
            if not 0 < t < 2**63 or g < 0:
                raise ValueError("timestamp/generation")
            if rows and ((g, t) <= rows[-1]["key"] or t <= rows[-1]["t"]):
                raise ValueError("duplicate or unordered times")
            row = dict(
                key=(g, t),
                t=t,
                scene=r.get("scene", "all"),
                frame=(r["frame_id"], r["child_frame"], r["clock_domain"]),
            )
            if not all(row["frame"]):
                raise ValueError("missing reference")
            numeric = True
            if kind == "estimate":
                seq = int(r["header_seq"])
                if seq <= 0 or seq in seen or (rows and rows[-1]["seq"] >= seq):
                    raise ValueError("header_seq")
                seen.add(seq)
                row.update(seq=seq, state=r["state"], validity=r["validity"])
                if r["state"] not in {
                    "converged",
                    "degraded",
                    "lost",
                    "initializing",
                    "relocalizing",
                } or r["validity"] not in {"ok", "invalid", "low_confidence"}:
                    raise ValueError("state/validity")
                numeric = r["validity"] != "invalid" or any(
                    r.get(k) for k in ("x_m", "y_m", "z_m", "qw", "qx", "qy", "qz")
                )
            if kind != "expected" and numeric:
                p = np.array([float(r[k + "_m"]) for k in "xyz"])
                q = np.array([float(r["q" + k]) for k in "wxyz"])
                if not np.isfinite(p).all() or not math.isclose(
                    math.hypot(*q), 1, abs_tol=0.001
                ):
                    raise ValueError("pose")
                row.update(p=p, q=q / np.linalg.norm(q))
            rows.append(row)
    return rows


def slerp(a, b, u):
    dot = float(a @ b)
    if dot < 0:
        b = -b
        dot = -dot
    if dot > 0.999999:
        q = (1 - u) * a + u * b
    else:
        angle = math.acos(dot)
        q = math.sin((1 - u) * angle) * a + math.sin(u * angle) * b
    return q / np.linalg.norm(q)


def lookup(truth, times, t, gap):
    i = bisect.bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return truth[i]["p"], truth[i]["q"]
    if not i or i == len(times):
        return "outside_truth"
    a, b = truth[i - 1], truth[i]
    length = b["t"] - a["t"]
    if length > gap:
        return "truth_gap"
    u = (t - a["t"]) / length
    return (1 - u) * a["p"] + u * b["p"], slerp(a["q"], b["q"], u)


def yaw(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def errors(p, q, ref, orient):
    d = p - ref
    angle = yaw(q) - yaw(orient)
    return dict(
        dx=d[0],
        dy=d[1],
        dz=d[2],
        xy_m=math.hypot(*d[:2]),
        xyz_m=math.hypot(*d),
        yaw_deg=abs(math.degrees(math.atan2(math.sin(angle), math.cos(angle)))),
    )


def stats(rows):
    paired = [r for r in rows if "xyz_m" in r]
    usable = [r for r in paired if r["reason"] == ""]
    n = len(rows)
    result = dict(
        total=n,
        associated=len(paired),
        usable=len(usable),
        coverage=len(usable) / n if n else None,
        reasons=dict(Counter(r["reason"] for r in rows if r["reason"])),
        joint_pass_rate=sum(r["pass"] for r in rows) / n if n else None,
    )
    for key, limit in (("xy_m", 0.15), ("xyz_m", 0.15), ("yaw_deg", 5)):
        a = np.array([r[key] for r in paired])
        if len(a):
            result[key] = dict(
                mean=a.mean(),
                rmse=np.sqrt(np.mean(a * a)),
                p50=np.median(a),
                p95=np.percentile(a, 95),
                maximum=a.max(),
                exceeded=[r["stamp_ns"] for r in paired if r[key] > limit + 1e-12],
            )
    return result


def evaluate(truth, estimates, expected, gap, out):
    if not truth:
        return 3
    if not expected or not math.isfinite(gap) or gap <= 0:
        raise ValueError("schedule or gap")
    refs = {r["frame"] for group in (truth, estimates, expected) for r in group}
    if len(refs) != 1 or next(iter(refs))[0] != "map":
        raise ValueError("frame or clock mismatch")
    times = [r["t"] for r in truth]
    data = {r["key"]: r for r in estimates}
    rows = []
    for scan in expected:
        g, t = scan["key"]
        e = data.pop((g, t), None)
        row = dict(
            stamp_ns=t,
            generation=g,
            scene=scan["scene"],
            reason="",
            header_seq="",
            state="",
            validity="",
            **{"pass": False}
        )
        rows.append(row)
        ref = lookup(truth, times, t, gap)
        if not isinstance(ref, str):
            row.update(truth_x=ref[0][0], truth_y=ref[0][1])
        if e is None:
            row["reason"] = "missing_estimate"
            continue
        row.update(header_seq=e["seq"], state=e["state"], validity=e["validity"])
        if e["state"] in {"lost", "initializing", "relocalizing"}:
            row["reason"] = e["state"]
        elif e["validity"] == "invalid":
            row["reason"] = "invalid"
        if "p" in e:
            row.update(x=e["p"][0], y=e["p"][1])
        if isinstance(ref, str):
            row["reason"] = row["reason"] or ref
        elif "p" in e:
            row.update(errors(e["p"], e["q"], *ref))
            row["pass"] = (
                not row["reason"]
                and row["xyz_m"] <= 0.15 + 1e-12
                and row["yaw_deg"] <= 5 + 1e-12
            )
    if data:
        raise ValueError("unscheduled estimate")
    out.mkdir(exist_ok=True, parents=True)
    with (out / "frames.csv").open("w", newline="") as f:
        writer = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for r in rows for k in r))
        )
        writer.writeheader()
        writer.writerows(rows)
    report = dict(
        overall=stats(rows),
        scenes={
            s: stats([r for r in rows if r["scene"] == s])
            for s in sorted(set(r["scene"] for r in rows))
        },
        validity={
            v: stats([r for r in rows if r["validity"] == v])
            for v in ["ok", "low_confidence", "invalid"]
        },
        usable=stats([r for r in rows if not r["reason"]]),
        max_gap_ns=gap,
    )
    (out / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    if not report["overall"]["associated"]:
        return 4
    if report["overall"]["coverage"] < 1:
        return 5
    return 0 if all(r["pass"] for r in rows) else 6


def main():
    p = argparse.ArgumentParser()
    for name in ("truth", "estimates", "expected", "out"):
        p.add_argument("--" + name, type=Path, required=True)
    p.add_argument("--max-gap-ms", type=float, required=True)
    a = p.parse_args()
    if not a.truth.is_file():
        return 3
    try:
        return evaluate(
            read(a.truth, "truth"),
            read(a.estimates, "estimate"),
            read(a.expected, "expected"),
            a.max_gap_ms * 1e6,
            a.out,
        )
    except (KeyError, ValueError, TypeError, OSError, OverflowError, csv.Error) as exc:
        print(exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
