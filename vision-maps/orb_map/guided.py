"""Guided matching ("search by projection", as ORB-SLAM grows its tracks):
re-find every landmark of a map in every keyframe that should see it.

For each keyframe, each landmark in view is projected with the keyframe's
INS pose. The keyframe's ORB features inside a window around that point
are candidates. The window radius is 3 sigma of: the landmark's own
covariance projected into the image, INS attitude error (ATT_SIGMA_DEG)
and INS position error (POS_SIGMA_M), capped at MAX_WINDOW_PX.

A candidate must also be at the pyramid octave the range predicts (the
landmark's scale is learnt from its existing observations), within one
level. The best candidate is accepted if its Hamming distance to the
landmark's descriptor is <= MAX_HAMMING and clearly beats the runner-up
(RATIO). A feature claimed by two landmarks goes to the closer
descriptor.

Output is a tracks file (same format as tracks.py), so triangulate.py
can re-solve every landmark from its new, longer observation list.

Usage: guided.py <map> <base> <out> [--trace LANDMARK] [--max-hamming N] [--ratio R]
  <map>: folder whose map.npz gives the seeds.
  <base>: folder made by tracks.py (keyframe poses, ORB settings); ORB
    features per keyframe are cached there as features.npz.
  <out>: new folder; gets tracks.npz, for triangulate.py.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

ATT_SIGMA_DEG = 0.5
POS_SIGMA_M = 0.03
MAX_WINDOW_PX = 25.0
MAX_HAMMING = 80          # the "g" step of map names; other limits are named, e.g. g64
RATIO = 0.8
MAX_RANGE_M = 40.0
SEED_MAX_SIGMA_M = 0.5       # seeds this uncertain project too vaguely to search for
LOG12 = math.log(1.2)


def features(base, z, K, D):
    """ORB on every keyframe (masked as in tracks.py), cached in the base folder."""
    cache = common.map_dir(base) / "features.npz"
    if cache.exists():
        f = np.load(cache)
        return f["start"], f["px"], f["xn"], f["oct"], f["des"]
    files = list(z["kf_file"]) if "kf_file" in z.files else common.frame_files(z["kf_rec"], z["kf_gps_s"])
    orb = common.orb_for(z)
    scale = common.orb_scale_of(z)
    px, xn, octv, des, start = [], [], [], [], [0]
    t0 = time.time()
    for k, f in enumerate(files):
        g = cv2.imread(str(common.RECORDINGS / str(z["kf_rec"][k]) / f), cv2.IMREAD_GRAYSCALE) if f else None
        if g is not None:
            p, o, d = common.orb_features(orb, g, common.horizon_mask(g.shape, z["kf_R_nC"][k], K, D), scale)
        else:
            p, o, d = np.zeros((0, 2), np.float32), np.zeros(0, np.int8), np.zeros((0, 32), np.uint8)
        px.append(p); octv.append(o); des.append(d)
        xn.append(common.normalised(p, K, D) if len(p) else np.zeros((0, 2), np.float32))
        start.append(start[-1] + len(p))
    out = dict(start=np.array(start), px=np.concatenate(px), xn=np.concatenate(xn),
               oct=np.concatenate(octv), des=np.concatenate(des))
    np.savez(cache, **out)
    print(f"features: {time.time() - t0:.0f}s, cached to {cache}", flush=True)
    return out["start"], out["px"], out["xn"], out["oct"], out["des"]


POPCOUNT = np.unpackbits(np.arange(256, dtype=np.uint8)[:, None], axis=1).sum(axis=1).astype(np.uint16)


def hamming(a, b):
    """Bit distance between ORB descriptors along the last axis."""
    return POPCOUNT[a ^ b].sum(axis=-1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("base")
    ap.add_argument("out")
    ap.add_argument("--trace", type=int, help="print what happens to this landmark")
    ap.add_argument("--max-hamming", type=int, default=MAX_HAMMING)
    ap.add_argument("--ratio", type=float, default=RATIO)
    a = ap.parse_args()
    cv2.setNumThreads(1)
    K, D = common.load_cal(0.5)
    m, z = np.load(common.map_dir(a.map) / "map.npz"), np.load(common.map_dir(a.base) / "tracks.npz")
    F = float(z["F"])
    R_nC, C = z["kf_R_nC"], z["kf_p_cam"]
    nkf = len(C)
    f_start, f_px, f_xn, f_oct, f_des = features(a.base, z, K, D)

    seeds = np.where(m["sigma_max"] < SEED_MAX_SIGMA_M)[0]
    X, cov = m["points"][seeds], m["cov"][seeds]
    S = len(seeds)
    seed_of = np.full(len(m["points"]), -1); seed_of[seeds] = np.arange(S)
    # each landmark's scale range: octave + log1.2(range) over its observations
    ol, ok_ = m["obs_landmark"], m["obs_kf"]
    rng = np.linalg.norm(m["points"][ol] - C[ok_], axis=1)
    s_all = m["obs_octave"] + np.log(rng) / LOG12
    si = seed_of[ol]; on = si >= 0
    scale_lo = np.full(S, np.inf); np.minimum.at(scale_lo, si[on], s_all[on])
    scale_hi = np.full(S, -np.inf); np.maximum.at(scale_hi, si[on], s_all[on])
    # descriptors: one per octave the landmark has been seen at (a merged landmark spans several),
    # else just the map's medoid
    des_set = np.zeros((S, 8, 32), np.uint8); des_ok = np.zeros((S, 8), bool)
    if "obs_des" in m.files:
        o = np.where(on)[0]
        o = o[np.lexsort((m["obs_err_px"][o], m["obs_octave"][o], si[o]))]      # best residual first per (seed, octave)
        key = si[o] * 8 + m["obs_octave"][o]
        firsts = o[np.r_[True, key[1:] != key[:-1]]]
        des_set[si[firsts], m["obs_octave"][firsts]] = m["obs_des"][firsts]
        des_ok[si[firsts], m["obs_octave"][firsts]] = True
    else:
        des_set[:, 0] = m["descriptors"][seeds]; des_ok[:, 0] = True
    print(f"descriptors per seed: median {np.median(des_ok.sum(1)):.0f}, max {des_ok.sum(1).max()}")
    trace = None
    if a.trace is not None:
        hit = np.where(seeds == a.trace)[0]
        trace = int(hit[0]) if len(hit) else None
        print(f"trace: landmark {a.trace} -> seed {trace}")
    print(f"{len(seeds)} seeds (of {len(m['points'])} landmarks, sigma < {SEED_MAX_SIGMA_M} m), {nkf} keyframes", flush=True)

    sig_att = F * math.radians(ATT_SIGMA_DEG)
    obs_l, obs_f, obs_k, obs_d = [], [], [], []
    stats = dict(in_view=0, with_candidates=0, accepted=0, ratio_fail=0, ham_fail=0, conflicts=0)
    lim = common.view_limits(K, D)
    t0 = time.time()
    for k in range(nkf):
        fs, fe = f_start[k], f_start[k + 1]
        if fe - fs < 2:
            continue
        Xc = (X - C[k]) @ R_nC[k]
        r = np.linalg.norm(Xc, axis=1)
        vis = np.where(common.in_view_cone(Xc, lim) & (r < MAX_RANGE_M))[0]
        if not len(vis):
            continue
        uv = cv2.projectPoints(Xc[vis], np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < 640) & (uv[:, 1] >= 0) & (uv[:, 1] < 480)
        vis, uv = vis[inside], uv[inside]
        if not len(vis):
            continue
        stats["in_view"] += len(vis)
        # window: landmark covariance projected, plus INS attitude and position
        x, y, zc = Xc[vis, 0], Xc[vis, 1], Xc[vis, 2]
        J = np.zeros((len(vis), 2, 3))
        J[:, 0, 0] = F / zc; J[:, 0, 2] = -F * x / zc ** 2
        J[:, 1, 1] = F / zc; J[:, 1, 2] = -F * y / zc ** 2
        J = J @ R_nC[k].T
        Spx = J @ cov[vis] @ np.transpose(J, (0, 2, 1))
        var = np.trace(Spx, axis1=1, axis2=2) / 2 + sig_att ** 2 + (F * POS_SIGMA_M / zc) ** 2
        radius = np.minimum(3 * np.sqrt(var), MAX_WINDOW_PX)
        tree = cKDTree(f_px[fs:fe])
        cand = tree.query_ball_point(uv, radius)
        n_c = np.array([len(c) for c in cand])
        if not n_c.sum():
            continue
        li = np.repeat(np.arange(len(vis)), n_c)                     # index into vis
        fi = np.concatenate([np.asarray(c, int) for c in cand if len(c)])
        # octave predicted from range, over the landmark's whole scale range
        lr = np.log(r[vis[li]]) / LOG12
        fo = f_oct[fs + fi]
        good_oct = (fo >= scale_lo[vis[li]] - lr - 1.5) & (fo <= scale_hi[vis[li]] - lr + 1.5)
        li, fi = li[good_oct], fi[good_oct]
        if not len(li):
            continue
        # Hamming to the closest of the landmark's per-octave descriptors
        dd = hamming(des_set[vis[li]], f_des[fs + fi][:, None, :])
        d = np.where(des_ok[vis[li]], dd, 999).min(axis=1)
        # best and second best per landmark
        o = np.lexsort((d, li))
        li, fi, d = li[o], fi[o], d[o]
        first = np.r_[True, li[1:] != li[:-1]]
        idx_first = np.where(first)[0]
        has_second = np.r_[idx_first[1:], len(li)] - idx_first > 1
        second = np.where(has_second, d[np.minimum(idx_first + 1, len(d) - 1)], 999)
        best_d = d[idx_first]
        stats["with_candidates"] += len(idx_first)
        ok_h = best_d <= a.max_hamming
        ok_r = best_d < a.ratio * second
        stats["ham_fail"] += int((~ok_h).sum()); stats["ratio_fail"] += int((ok_h & ~ok_r).sum())
        acc = idx_first[ok_h & ok_r]
        L, Fi, Dd = vis[li[acc]], fi[acc], d[acc]
        # one landmark per feature: the closest descriptor wins
        o = np.lexsort((Dd, Fi))
        L, Fi, Dd = L[o], Fi[o], Dd[o]
        keep = np.ones(len(Fi), bool)                # (np.r_[True, ...] is length 1 when nothing was accepted)
        keep[1:] = Fi[1:] != Fi[:-1]
        stats["conflicts"] += int((~keep).sum())
        L, Fi, Dd = L[keep], Fi[keep], Dd[keep]
        stats["accepted"] += len(L)
        obs_l.append(L); obs_f.append(fs + Fi); obs_k.append(np.full(len(L), k)); obs_d.append(Dd)
        if trace is not None and trace in vis:
            j = np.where(vis == trace)[0][0]
            got = np.where(L == trace)[0]
            print(f"  kf {k}: proj ({uv[j][0]:.0f},{uv[j][1]:.0f}) r {radius[j]:.0f}px, "
                  + (f"ACCEPTED feature {Fi[got[0]]} ham {Dd[got[0]]}" if len(got) else "no match"))
        if k % 100 == 0:
            print(f"  kf {k}/{nkf}  {time.time() - t0:.0f}s  accepted so far {stats['accepted']}", flush=True)
    L, Fi, Kf, Hd = map(np.concatenate, (obs_l, obs_f, obs_k, obs_d))
    n_per = np.bincount(L, minlength=S)
    print(f"guided matching {time.time() - t0:.0f}s:", stats)
    print(f"observations per seed: before median {np.median(m['n_obs'][seeds]):.0f} p90 {np.percentile(m['n_obs'][seeds], 90):.0f}; "
          f"after median {np.median(n_per):.0f} p90 {np.percentile(n_per, 90):.0f}, max {n_per.max()}")
    out = common.map_dir(a.out)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out / "tracks.npz", obs_track=L, obs_kf=Kf, obs_xn=f_xn[Fi], obs_px=f_px[Fi], obs_octave=f_oct[Fi], obs_des=f_des[Fi], obs_ham=Hd,
        seed_landmark=seeds, **{k: z[k] for k in z.files if k.startswith("kf_")}, F=F)
    print("saved", out / "tracks.npz")
    common.record_step(out, "guided.py", a, {
        "seeds": S, "counts": {k: int(v) for k, v in stats.items()},
        "obs_per_seed_before_median": float(np.median(m["n_obs"][seeds])),
        "obs_per_seed_after_median": float(np.median(n_per))}, inputs=(a.map, a.base), start=True, inherit=a.map)


if __name__ == "__main__":
    main()
