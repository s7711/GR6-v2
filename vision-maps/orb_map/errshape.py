"""Shape of the vision position error against the INS - not how big it is,
but what kind: offsets, how long errors last, whether they are tied to
places, how outliers come, and whether the covariance live sends is honest
(Ben, 2026-12-22: white vs correlated and offsets matter more than cm).

Judges the fixes live.py would have sent: solved, at least MIN_SEND_INLIERS
inliers, and (with --gate) within live's gate of the INS. --solved judges
every solved frame instead. The covariance is the one live sends: the pose
covariance with landmark covariances (cov_p_lm in the replay) x COV_K^2,
plus COV_FLOOR_M^2 per axis; the isotropic fallback when it is missing.

Reports, per input (one replay = one run):
  sent      share of frames live would send
  mean/sd   horizontal N, E error of sent fixes under OUTLIER_M (cm)
  acf       correlation of that error with itself LAGS_S later (0 = white)
  out       sent fixes over OUTLIER_M: count / separate events / longest event (frames)
  cov       share of sent fixes inside the 1-, 2- and 3-sigma ellipse (39, 86, 99 % if
            honest) and beyond 5 sigma (~0 if Gaussian: the heavy tail)
then, over all inputs, error tied to places: CELL_M squares crossed by at
least MIN_RUNS runs; the spread of their mean errors (map distortion, plus
the INS's own slow errors) against the run-to-run scatter inside a cell.

The INS is the reference, and it has several cm of slow, non-white error of
its own: correlation at long lags and cm-level offsets are a ceiling, not
the vision error alone.

Inputs: replay_*.json from localise.py (run with --max-wz 1000 so turning frames count).

Usage: errshape.py <replay.json> [...] [--gate] [--solved]
"""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

MIN_SEND_INLIERS = 30      # as live.py
GATE_SD, GATE_M = 3.0, 2.0
POSITION_SD_M, LOW_INLIERS_REF = 0.15, 150
COV_K, COV_FLOOR_M = 20.0, 0.03
OUTLIER_M = 0.5
LAGS_S = (0.2, 1.0, 5.0, 20.0)
CELL_M = 1.0
MIN_RUNS, MIN_CELL_FRAMES = 3, 5
CHI2_2D = (1.0, 4.0, 9.0, 25.0)   # 1, 2, 3, 5 sigma in 2-D: inside 39.3, 86.5, 98.9, ~100 %


def position_sd(inliers):
    return POSITION_SD_M * max(1.0, LOW_INLIERS_REF / max(inliers, 1))


def sent_cov(r):
    """2 x 2 horizontal covariance live would send for this frame."""
    c = r.get("cov_p_lm")
    if c is None:
        return np.eye(2) * position_sd(r["inliers"]) ** 2
    return COV_K ** 2 * np.array(c)[:2, :2] + COV_FLOOR_M ** 2 * np.eye(2)


def events(mask):
    """Lengths of runs of True."""
    out, n = [], 0
    for v in mask:
        if v:
            n += 1
        elif n:
            out.append(n)
            n = 0
    return out + [n] if n else out


def lag_corr(e, lag):
    """Mean over N and E of the correlation between e[i] and e[i + lag], NaN pairs skipped."""
    vals = []
    for ax in (0, 1):
        a, b = e[:-lag, ax], e[lag:, ax]
        s = ~np.isnan(a) & ~np.isnan(b)
        if s.sum() > 50:
            vals.append(np.corrcoef(a[s], b[s])[0, 1])
    return float(np.mean(vals)) if vals else float("nan")


def analyse(rows, gate, solved, cells, name):
    t = np.array([r["gps_s"] for r in rows])
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.2
    e = np.full((len(rows), 2), np.nan)
    sent = np.zeros(len(rows), bool)
    chi2 = []
    for i, r in enumerate(rows):
        if not r.get("ok") or r.get("err_ned") is None:
            continue
        err = np.array(r["err_ned"][:2])
        h = math.hypot(*err)
        s = solved or r["inliers"] >= MIN_SEND_INLIERS
        if s and gate and not solved:
            s = h <= min(GATE_M, GATE_SD * position_sd(r["inliers"]))
        if not s:
            continue
        sent[i] = True
        e[i] = err
        chi2.append(float(err @ np.linalg.solve(sent_cov(r), err)))
    h = np.hypot(e[:, 0], e[:, 1])
    out = sent & (h >= OUTLIER_M)
    inl = e.copy()
    inl[~sent | out] = np.nan
    for i in np.where(sent & ~out)[0]:
        p = rows[i]["ins"]
        cells[(math.floor(p[0] / CELL_M), math.floor(p[1] / CELL_M))][name].append(e[i])
    ev = events(out)
    chi2 = np.array(chi2)
    return dict(frames=len(rows), sent_pct=100 * sent.mean(), mean=np.nanmean(inl, axis=0), sd=np.nanstd(inl, axis=0),
                acf=[lag_corr(inl, max(1, int(round(L / dt)))) for L in LAGS_S],
                out=int(out.sum()), out_events=len(ev), out_longest=max(ev) if ev else 0,
                inside=[100 * np.mean(chi2 < c) for c in CHI2_2D[:3]] if len(chi2) else [np.nan] * 3,
                beyond5=100 * np.mean(chi2 > CHI2_2D[3]) if len(chi2) else np.nan, n_sent=int(sent.sum()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--gate", action="store_true", help="apply live's gate against the INS (only if the INS was good)")
    ap.add_argument("--solved", action="store_true", help="judge every solved frame, not only those live would send")
    a = ap.parse_args()

    cells = defaultdict(lambda: defaultdict(list))
    tot = defaultdict(float)
    print(f"{'input':34s} {'sent':>5s}  {'mean N,E cm':>11s}  {'sd N,E cm':>9s}  "
          f"acf {' '.join(f'{L:g}s' for L in LAGS_S):17s}  {'out/ev/max':>10s}  cov in 1/2/3 sig  >5 sig")
    for p in a.inputs:
        rows = json.loads(Path(p).read_text())
        name = Path(p).stem.removeprefix("replay_").split("_sigma")[0]
        s = analyse(rows, a.gate, a.solved, cells, name)
        print(f"{name[:34]:34s}{s['sent_pct']:4.0f}%  {100 * s['mean'][0]:+5.1f} {100 * s['mean'][1]:+5.1f}  "
              f"{100 * s['sd'][0]:4.1f} {100 * s['sd'][1]:4.1f}  "
              f"    {' '.join(f'{c:5.2f}' for c in s['acf'])}  {s['out']:4d}/{s['out_events']:3d}/{s['out_longest']:2d}  "
              f"{s['inside'][0]:3.0f} {s['inside'][1]:3.0f} {s['inside'][2]:5.1f}%  {s['beyond5']:5.2f}%")
        tot["sent"] += s["n_sent"]
        tot["out"] += s["out"]
        tot["beyond5"] += s["beyond5"] * s["n_sent"] / 100
    if tot["sent"]:
        print(f"all: {int(tot['sent'])} sent fixes, {100 * tot['out'] / tot['sent']:.2f} % over {OUTLIER_M} m, "
              f"{100 * tot['beyond5'] / tot['sent']:.2f} % beyond 5 sigma")

    means, scatter = [], []
    for byrun in cells.values():
        m = [np.mean(v, axis=0) for v in byrun.values() if len(v) >= MIN_CELL_FRAMES]
        if len(m) >= MIN_RUNS:
            means.append(np.mean(m, axis=0))
            scatter.append(np.std(m, axis=0))
    if means:
        means, scatter = np.array(means), np.array(scatter)
        print(f"places: {len(means)} {CELL_M:g} m cells crossed by >= {MIN_RUNS} runs; their mean errors spread "
              f"(sd N, E) {100 * means[:, 0].std():.1f}, {100 * means[:, 1].std():.1f} cm, against run-to-run scatter "
              f"inside a cell {100 * np.median(scatter[:, 0]):.1f}, {100 * np.median(scatter[:, 1]):.1f} cm; "
              f"cells off by > 5 cm: {100 * np.mean(np.hypot(means[:, 0], means[:, 1]) > 0.05):.0f} %")
    else:
        print(f"places: no {CELL_M:g} m cell crossed by >= {MIN_RUNS} runs")


if __name__ == "__main__":
    main()
