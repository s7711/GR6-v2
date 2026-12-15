"""Gaps between usable vision fixes - what decides how long vision alone
can hold the INS (2026-12-13: the GNSS-off grid handed back to GNSS at every
gap of 2-3 s; misses come in runs, 92 % of missed frames in runs of 4+).

A fix is usable when live.py would have sent it: solved, at least
MIN_SEND_INLIERS inliers, and (with --gate, which needs a trustworthy INS)
no further from the INS than live's gate. Each frame's INS pose and heading
come from its recording's frames.jsonl, so frames that failed still have a
place and a direction.

Reports, per input: the share of time inside gaps longer than 2 s, the
number of gaps over 3 s and 5 s, the longest, fixes per minute; then the
usable share by heading sector. --out writes per-cell (CELL_M squares,
SECTORS headings) counts for comparing maps cell by cell (gaps_compare.py).

Inputs: replay_*.json from localise.py (run with --max-wz 1000 so turning
frames count), or a live log (data/logs/*.jsonl; data/logs/live/ before 2026-12-15).

Usage: gaps.py <input> [<input> ...] [--gate] [--rec R ...] [--after GPS_S] [--before GPS_S] [--out F]
"""
import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

MIN_SEND_INLIERS = 30      # as live.py
GATE_SD, GATE_M = 3.0, 2.0
POSITION_SD_M, LOW_INLIERS_REF = 0.15, 150
BREAK_S = 3.0              # frames further apart than this: the recording paused, start a new stretch
MATCH_S = 0.6              # nearest recorded frame (2 Hz) gives the INS pose; 0.6 s at 0.3 m/s is ~18 cm
GAP_S = (2.0, 3.0, 5.0)
CELL_M = 0.5
SECTORS = 8
GPS_WEEK_S = 604800


def position_sd(inliers):
    return POSITION_SD_M * max(1.0, LOW_INLIERS_REF / max(inliers, 1))


def read_input(path):
    """-> list of dicts: gps_s, ok, inliers, err (horizontal m vs INS or None), rec (or None)."""
    path = Path(path)
    out = []
    if path.suffix == ".json":
        for r in json.loads(path.read_text()):
            e = r.get("err_ned")
            out.append(dict(gps_s=r["gps_s"], ok=bool(r.get("ok")), inliers=r.get("inliers") or 0,
                            err=math.hypot(e[0], e[1]) if e else None, rec=r.get("rec")))
    else:
        for line in path.read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if "gps" not in r or r.get("reason") == "no nav":
                continue
            out.append(dict(gps_s=r["gps"][0] * GPS_WEEK_S + r["gps"][1], ok=bool(r.get("ok")),
                            inliers=r.get("inliers") or 0, err=r.get("d_horiz"), rec=None))
    return out


def recording_index(needed_s):
    """Recording frames (gps_s, nav) covering the needed times, sorted by time."""
    lo, hi = min(needed_s) - 5, max(needed_s) + 5
    lat0, lon0 = common.ned_origin()
    t, rows = [], []
    for d in sorted(common.RECORDINGS.iterdir()):
        meta = d / "meta.json"
        if not meta.exists() or not (d / "frames.jsonl").exists():
            continue
        m = json.loads(meta.read_text())
        start = m.get("start_gps_s")
        if start is None or start > hi:
            continue
        for line in (d / "frames.jsonl").read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if r.get("nav") is None or not lo <= r["gps_s"] <= hi:
                continue
            p, _ = common.camera_pose(r["nav"], lat0, lon0)
            t.append(r["gps_s"])
            rows.append(dict(rec=d.name, p=p, heading=r["nav"]["Heading"] % 360,
                             acc=max(r["nav"].get("NorthAcc", 9), r["nav"].get("EastAcc", 9)),
                             exposure_us=r.get("exposure_us"), gain=r.get("gain")))
    order = np.argsort(t)
    return np.array(t)[order], [rows[i] for i in order]


def score(frames, gate):
    """Adds 'usable' to each frame; returns the gap summary over time."""
    for f in frames:
        u = f["ok"] and f["inliers"] >= MIN_SEND_INLIERS
        if u and gate and f["err"] is not None:
            u = f["err"] <= min(GATE_M, GATE_SD * position_sd(f["inliers"]))
        f["usable"] = u
    t = np.array([f["gps_s"] for f in frames])
    u = np.array([f["usable"] for f in frames])
    # stretches of continuous frames; inside each, gaps between usable fixes
    # (from the stretch start to the first fix, and from the last fix to its end, count too)
    total, gaps = 0.0, []
    starts = np.r_[0, np.where(np.diff(t) > BREAK_S)[0] + 1]
    ends = np.r_[starts[1:], len(t)]
    for a, b in zip(starts, ends):
        ts = t[a:b]
        total += ts[-1] - ts[0]
        fix = ts[u[a:b]]
        edges = np.r_[ts[0], fix, ts[-1]]
        gaps += [g for g in np.diff(edges) if g > 0]
    gaps = np.array(gaps) if gaps else np.zeros(1)
    s = dict(frames=len(frames), usable_pct=100 * u.mean(), minutes=total / 60,
             fixes_per_min=u.sum() / max(total / 60, 1e-9), longest_s=float(gaps.max()))
    s["time_in_gaps_over_2s_pct"] = 100 * gaps[gaps > 2.0].sum() / max(total, 1e-9)
    for g in GAP_S[1:]:
        s[f"gaps_over_{g:g}s"] = int((gaps > g).sum())
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--gate", action="store_true", help="apply live's gate against the INS (only if the INS was good)")
    ap.add_argument("--rec", nargs="*", help="only frames from these recordings")
    ap.add_argument("--after", type=float, help="GPS seconds")
    ap.add_argument("--before", type=float, help="GPS seconds")
    ap.add_argument("--out", type=Path, help="write per-cell counts (json) for gaps_compare.py")
    a = ap.parse_args()

    frames = []
    for p in a.inputs:
        frames += read_input(p)
    frames = [f for f in frames if (a.after is None or f["gps_s"] >= a.after) and (a.before is None or f["gps_s"] <= a.before)]
    frames.sort(key=lambda f: f["gps_s"])
    t_idx, rows = recording_index([f["gps_s"] for f in frames])
    kept = []
    for f in frames:
        i = int(np.clip(np.searchsorted(t_idx, f["gps_s"]), 1, len(t_idx) - 1))
        i = i if abs(t_idx[i] - f["gps_s"]) < abs(t_idx[i - 1] - f["gps_s"]) else i - 1
        if abs(t_idx[i] - f["gps_s"]) > MATCH_S:
            continue                       # no recorded frame: can't place it
        f.update(rows[i])
        if a.rec and f["rec"] not in a.rec:
            continue
        kept.append(f)
    if not kept:
        sys.exit("no frames matched a recording")
    s = score(kept, a.gate)
    print(f"{s['frames']} frames, {s['minutes']:.1f} min, usable {s['usable_pct']:.0f} %, {s['fixes_per_min']:.0f} fixes/min")
    print(f"time in gaps > 2 s: {s['time_in_gaps_over_2s_pct']:.0f} %; gaps > 3 s: {s['gaps_over_3s']}, "
          f"> 5 s: {s['gaps_over_5s']}; longest {s['longest_s']:.1f} s")
    print("by heading (deg):  " + "  ".join(
        f"{k * 360 // SECTORS:3d}: {100 * np.mean([f['usable'] for f in kept if int(f['heading'] // (360 / SECTORS)) == k]):3.0f}%"
        for k in range(SECTORS) if any(int(f['heading'] // (360 / SECTORS)) == k for f in kept)))
    if a.out:
        cells = defaultdict(lambda: [0, 0])
        for f in kept:
            key = f"{math.floor(f['p'][0] / CELL_M)},{math.floor(f['p'][1] / CELL_M)},{int(f['heading'] // (360 / SECTORS))}"
            cells[key][0] += 1
            cells[key][1] += int(f["usable"])
        a.out.write_text(json.dumps(dict(inputs=a.inputs, gate=a.gate, cell_m=CELL_M, sectors=SECTORS,
                                         summary=s, cells=cells), indent=1))
        print(f"cells -> {a.out}")


if __name__ == "__main__":
    main()
