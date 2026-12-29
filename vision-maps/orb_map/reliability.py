"""Landmark reliability: how often each landmark is found when it should be,
from the landmark logs that localise.py --log-landmarks writes beside a map.

An opportunity is a landmark, in a good frame (solved, within GOOD_HERR_M of
the INS), seen from near its mean viewing direction and inside its observed
range span (both from the map's own observations), with a detected feature
near where the vision pose projects it - the detector fired there, so only the
match was left to win. "Near": DETECT_PX for the pose and keypoint, plus the
landmark's own uncertainty seen from there (fx x sigma_max / range), at most
DETECT_MAX_PX. A hit is an opportunity where the
landmark ended up a pose inlier. Detection alone is not scored: XFeat keeps
only its top_k strongest features and 5,000-15,000 landmarks are viewable from
a frame, so most landmarks lose the detection draw on any one frame.

Consecutive frames are not independent, so opportunities are grouped into
visits (one recording, VISIT_S-second windows): each visit counts once, with
its share of hits. The score is pessimistic: the value the landmark's hit rate
is at least, with CONFIDENCE, under a Beta(a + hits, b + misses) posterior.
The prior Beta(a, b) is fitted to all tested landmarks (beta-binomial maximum
likelihood, "empirical Bayes"), so a landmark starts at the map's typical hit
rate - a few percent, set by the detection budget - and its own visits move it
from there. With a flat prior instead, one missed visit scored 0.05, above a
landmark hit 6 % of the time over 100 visits. NaN = never tested.
Also saved: mean, the expected hit rate (posterior mean; untested = the prior
mean) - for ranking candidates (localise.py --rank mean), where "unknown"
must not sort below "proven poor" as it does under the pessimistic score.

Usage: reliability.py <map> [logs...] [--with-map-recordings] [--with-held-out] [--angle DEG]
  [--range-factor F] [--detect-px PX] [--detect-max-px PX] [--visit-s S] [--out NAME]
  logs: landmark logs (default: every landmarks_*.npz in the map folder).
  Recordings the map was built from are skipped unless --with-map-recordings,
  and held-out ones (common.py held_out data sets) unless --with-held-out.
  Writes reliability.npz (or --out) into the map folder (rel, mean, prior, hits, visits) for the Map page.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.special import betaln
from scipy.stats import beta

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common as bench  # noqa: E402
from localise import viewing_geometry  # noqa: E402

GOOD_HERR_M = 0.25      # frames further than this from the INS are not judged
ANGLE_DEG = 30.0        # opportunity: within this of the landmark's mean viewing direction
RANGE_FACTOR = 1.25     # ...and within [nearest / F, furthest x F] of the ranges it was seen from
DETECT_PX = 2.0         # ...and a detected feature within this of its projection (pose + keypoint error),
DETECT_MAX_PX = 5.0     # widened by the landmark's projected uncertainty up to this
VISIT_S = 10.0          # opportunities in one recording within this window count as one visit
CONFIDENCE = 0.9        # score = the hit rate's lower bound at this confidence


def fit_prior(h, v):
    """Beta(a, b) maximising the beta-binomial likelihood of h hits in v visits."""
    def nll(x):
        a, b = np.exp(x)
        return -np.sum(betaln(a + h, b + v - h) - betaln(a, b))
    r = minimize(nll, np.log([0.5, 5.0]), method="Nelder-Mead")
    return tuple(float(x) for x in np.exp(r.x))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("logs", nargs="*", type=Path)
    ap.add_argument("--with-map-recordings", action="store_true", help="also score the recordings the map was built from")
    ap.add_argument("--with-held-out", action="store_true", help="also score held-out recordings (common.py; normally test only)")
    ap.add_argument("--angle", type=float, default=ANGLE_DEG)
    ap.add_argument("--range-factor", type=float, default=RANGE_FACTOR)
    ap.add_argument("--detect-px", type=float, default=DETECT_PX)
    ap.add_argument("--detect-max-px", type=float, default=DETECT_MAX_PX)
    ap.add_argument("--visit-s", type=float, default=VISIT_S)
    ap.add_argument("--out", default="reliability.npz", help="output name in the map folder (default reliability.npz, which the Map page shows)")
    a = ap.parse_args()

    d = bench.map_dir(a.map)
    m = np.load(d / "map.npz")
    n_lm = len(m["points"])
    _, r_min, r_max = viewing_geometry(m)
    fx = bench.map_lens(m)[0][0, 0]
    sig = m["sigma_max"].astype(np.float32)
    inl_all = inl_near = 0
    map_recs = set(map(str, m["kf_rec"]))
    held = set() if a.with_held_out else bench.held_out_recordings()
    logs = a.logs or sorted(d.glob("landmarks_*.npz"))
    hits = np.zeros(n_lm)          # sum over visits of the visit's hit share
    visits = np.zeros(n_lm)        # visits with at least one opportunity
    raw_opp = np.zeros(n_lm, np.int64); raw_hit = np.zeros(n_lm, np.int64)
    used = []
    for path in logs:
        z = np.load(path)
        recs = z["frame_rec"].astype(str)
        if not a.with_map_recordings and set(recs) <= map_recs:
            print(f"skip {path.name} (map recording)")
            continue
        if set(recs) & held:
            print(f"skip {path.name} (held out)")
            continue
        count = z["count"]
        fr = np.repeat(np.arange(len(count)), count)                     # entry -> frame
        good = z["frame_ok"] & (z["frame_herr"] < GOOD_HERR_M)
        if not a.with_map_recordings:
            good &= ~np.isin(recs, list(map_recs))
        lm, ang, rng = z["lm"].astype(np.int64), z["angle"].astype(np.float32), z["range"].astype(np.float32)
        nn, flag = z["nn_px"].astype(np.float32), z["flag"]
        radius = np.minimum(np.hypot(a.detect_px, fx * sig[lm] / np.maximum(rng, 0.1)), max(a.detect_px, a.detect_max_px))
        view = good[fr] & (ang <= a.angle) & (rng >= r_min[lm] / a.range_factor) & (rng <= r_max[lm] * a.range_factor)
        opp = view & (nn <= radius)
        inl_all += int((view & (flag == 2)).sum()); inl_near += int((opp & (flag == 2)).sum())
        lm, hit = lm[opp], (flag[opp] == 2)
        rec_id = np.unique(recs, return_inverse=True)[1]
        visit = rec_id[fr[opp]].astype(np.int64) * 10_000_000 + np.floor(z["frame_gps"][fr[opp]] / a.visit_s).astype(np.int64)
        np.add.at(raw_opp, lm, 1); np.add.at(raw_hit, lm, hit)
        key, inv = np.unique(np.c_[lm, visit], axis=0, return_inverse=True)
        inv = inv.ravel()
        n_k = np.bincount(inv); h_k = np.bincount(inv, weights=hit)
        np.add.at(hits, key[:, 0], h_k / n_k); np.add.at(visits, key[:, 0], 1)
        used.append(path.name)
        print(f"{path.name}: {good.sum()} good frames, {opp.sum()} opportunities, {hit.sum()} hits")

    tested = visits > 0
    rel = np.full(n_lm, np.nan, np.float32)
    pa, pb = fit_prior(hits[tested], visits[tested]) if tested.any() else (1.0, 1.0)
    rel[tested] = beta.ppf(1 - CONFIDENCE, pa + hits[tested], pb + visits[tested] - hits[tested])
    mean = np.full(n_lm, pa / (pa + pb), np.float32)                # expected hit rate; untested = the prior's
    mean[tested] = (pa + hits[tested]) / (pa + pb + visits[tested])
    np.savez_compressed(d / a.out, rel=rel, mean=mean, prior=np.array([pa, pb]), hits=hits.astype(np.float32),
                        visits=visits.astype(np.float32), raw_opportunities=raw_opp, raw_hits=raw_hit)

    print(f"\nprior Beta({pa:.3f}, {pb:.3f}): mean hit rate {pa / (pa + pb):.3f}, "
          f"worth {pa + pb:.1f} visits; untested-alike score {beta.ppf(1 - CONFIDENCE, pa, pb):.4f}")
    print(f"inliers inside the viewpoint test that also pass the detection radius: {100 * inl_near / max(inl_all, 1):.0f}%")
    print(f"{n_lm} landmarks; tested {tested.sum()} ({100 * tested.mean():.0f}%); "
          f"with sigma < 10 cm: {(sig < 0.1).sum()}, tested {(tested & (sig < 0.1)).sum()}")
    if tested.any():
        r = rel[tested]
        print("reliability deciles (tested): " + " ".join(f"{x:.3f}" for x in np.percentile(r, np.arange(10, 100, 10))))
        print("visits per tested landmark: median {:.0f}, p90 {:.0f}".format(np.median(visits[tested]), np.percentile(visits[tested], 90)))
        for lo, hi in ((0, 0.03), (0.03, 0.05), (0.05, 0.1), (0.1, np.inf)):
            k = tested & (sig >= lo) & (sig < hi)
            if k.any():
                print(f"  sigma {100 * lo:.0f}-{100 * hi:.0f} cm: {k.sum()} tested, median reliability {np.median(rel[k]):.3f}")
    a.logs = [str(p) for p in a.logs]                   # info.json is JSON
    bench.record_step(d, "reliability.py", a, {
        "logs": used, "landmarks": int(n_lm), "tested": int(tested.sum()),
        "rel_deciles": [round(float(x), 3) for x in np.percentile(rel[tested], np.arange(10, 100, 10))] if tested.any() else [],
        "rule": {"good_herr_m": GOOD_HERR_M, "angle_deg": a.angle, "range_factor": a.range_factor,
                 "detect_px": a.detect_px, "detect_max_px": a.detect_max_px, "visit_s": a.visit_s, "confidence": CONFIDENCE,
                 "prior_a": round(pa, 4), "prior_b": round(pb, 4)}})


if __name__ == "__main__":
    main()
