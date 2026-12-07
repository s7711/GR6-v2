"""Merge duplicate landmarks: one physical corner that ORB detected at
several pyramid octaves. Each detection has its own descriptor, built from
a different-sized patch, so the octaves never match each other. Each one
grew its own track and became its own landmark, holding part of the
corner's sightings. (Ben spotted it on the wall light, 2026-12-06: 9 map
landmarks within 14 cm, several at the same pixel in the same keyframes.)

Two landmarks are the same corner if their observations coincide (within
COINCIDE_PX) in at least MIN_SHARED keyframes, they are within MAX_MERGE_M
of each other, and no image contradicts it: wherever both groups have
sightings in one keyframe, all of them must coincide. Pairs are merged
strongest first. Each group becomes one track holding all its
members' observations, one per keyframe (the finest octave), ready for
triangulate.py to re-solve and re-check.

Usage: merge.py <map> <out>
  <map>: folder with map.npz and the tracks.npz it was triangulated from
    (which holds each observation's normalised point and descriptor, via
    obs_index).
  <out>: new folder; gets tracks.npz, for triangulate.py.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

COINCIDE_PX = 3.0
MIN_SHARED = 2
MAX_MERGE_M = 0.3          # duplicates seen so far were up to 14 cm apart


class UF:
    def __init__(self, n):
        self.p = np.arange(n)

    def find(self, a):
        p = self.p
        r = a
        while p[r] != r:
            r = p[r]
        while p[a] != r:
            p[a], a = r, p[a]
        return r

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[max(ra, rb)] = min(ra, rb)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("out")
    a = ap.parse_args()
    t0 = time.time()
    src_dir = common.map_dir(a.map)
    m, z = np.load(src_dir / "map.npz"), np.load(src_dir / "tracks.npz")
    if "obs_index" not in m.files:
        sys.exit("map has no obs_index - re-run triangulate.py")
    lm, kf, px, octv = m["obs_landmark"], m["obs_kf"], m["obs_px"], m["obs_octave"]
    src = m["obs_index"]                       # row in map_tracks for each map observation
    L = len(m["points"])

    # 1. coinciding observations of different landmarks, per keyframe
    pair_a, pair_b = [], []
    order = np.argsort(kf, kind="stable")
    starts = np.searchsorted(kf[order], np.arange(kf.max() + 2))
    for k in range(kf.max() + 1):
        o = order[starts[k]:starts[k + 1]]
        if len(o) < 2:
            continue
        pr = cKDTree(px[o]).query_pairs(COINCIDE_PX, output_type="ndarray")
        if len(pr):
            a_, b_ = lm[o[pr[:, 0]]], lm[o[pr[:, 1]]]
            diff = a_ != b_
            pair_a.append(np.minimum(a_, b_)[diff]); pair_b.append(np.maximum(a_, b_)[diff])
    pa, pb = np.concatenate(pair_a), np.concatenate(pair_b)
    key = pa.astype(np.int64) * L + pb
    uk, cnt = np.unique(key, return_counts=True)
    strong = uk[cnt >= MIN_SHARED]
    print(f"{len(pa)} coinciding observation pairs; {len(uk)} landmark pairs, {len(strong)} coincide in >= {MIN_SHARED} keyframes")

    # 2. groups, strongest pairs first. A merge is refused if it would contradict any image: in
    # every keyframe where both groups have sightings, all of them must coincide. Without this,
    # busy texture chains different points together (first try: groups of 1,300 spread over metres).
    P = m["points"]
    strong_cnt = cnt[cnt >= MIN_SHARED]
    strong = strong[np.argsort(-strong_cnt, kind="stable")]
    obs_of = [dict() for _ in range(L)]                 # group root -> {kf: [px, ...]}
    for j in range(len(lm)):
        obs_of[lm[j]].setdefault(int(kf[j]), []).append(px[j])
    uf = UF(L)
    refused_far = refused_contra = 0
    for k_ in strong:
        a_, b_ = int(k_ // L), int(k_ % L)
        if np.linalg.norm(P[a_] - P[b_]) > MAX_MERGE_M:
            refused_far += 1
            continue
        ra, rb = uf.find(a_), uf.find(b_)
        if ra == rb:
            continue
        A, B = obs_of[ra], obs_of[rb]
        if len(A) > len(B):
            A, B = B, A
        ok = True
        for kk, pts in A.items():
            other = B.get(kk)
            if other is not None and max(np.hypot(*(p - q)) for p in pts for q in other) > COINCIDE_PX:
                ok = False
                break
        if not ok:
            refused_contra += 1
            continue
        uf.union(ra, rb)
        r = uf.find(ra)
        merged = obs_of[ra] if len(obs_of[ra]) >= len(obs_of[rb]) else obs_of[rb]
        small = obs_of[rb] if merged is obs_of[ra] else obs_of[ra]
        for kk, pts in small.items():
            merged.setdefault(kk, []).extend(pts)
        obs_of[r] = merged
    print(f"merges refused: {refused_far} too far apart (> {MAX_MERGE_M} m), {refused_contra} contradicted by an image")
    root = np.array([uf.find(i) for i in range(L)])
    _, group = np.unique(root, return_inverse=True)
    sizes = np.bincount(group)
    print(f"{L} landmarks -> {len(sizes)} groups; groups of 2+: {(sizes > 1).sum()} "
          f"(holding {sizes[sizes > 1].sum()} landmarks), largest {sizes.max()}")
    # spatial spread of merged groups - a sanity check on chaining
    cen = np.zeros((len(sizes), 3)); np.add.at(cen, group, P); cen /= sizes[:, None]
    spread = np.zeros(len(sizes)); np.maximum.at(spread, group, np.linalg.norm(P - cen[group], axis=1))
    big = sizes > 1
    print(f"merged groups: spread (max distance from group centre) median {100 * np.median(spread[big]):.1f} cm, "
          f"p90 {100 * np.percentile(spread[big], 90):.1f} cm")

    # 3. one observation per (group, keyframe): finest octave, then lowest residual
    g = group[lm]
    o = np.lexsort((m["obs_err_px"], octv, kf, g))
    first = np.r_[True, (g[o][1:] != g[o][:-1]) | (kf[o][1:] != kf[o][:-1])]
    keep = o[first]
    print(f"observations: {len(lm)} -> {len(keep)} (one per landmark per keyframe); "
          f"per landmark median {np.median(np.bincount(g[keep])):.0f}, p90 {np.percentile(np.bincount(g[keep]), 90):.0f}")
    s = src[keep]
    out = common.map_dir(a.out)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "tracks.npz", obs_track=g[keep], obs_kf=kf[keep], obs_xn=z["obs_xn"][s], obs_px=z["obs_px"][s],
                        obs_octave=z["obs_octave"][s], obs_des=z["obs_des"][s],
                        **{k: z[k] for k in z.files if k.startswith("kf_")}, F=z["F"])
    print(f"saved {out / 'tracks.npz'} ({time.time() - t0:.0f}s)")
    common.record_step(out, "merge.py", a, {
        "landmark_pairs_coinciding_2plus": int(len(strong)), "refused_far": refused_far,
        "refused_contradicted": refused_contra, "landmarks_in": int(L), "groups": int(len(sizes)),
        "groups_of_2plus": int((sizes > 1).sum()), "largest_group": int(sizes.max()),
        "observations_in": int(len(lm)), "observations_out": int(len(keep))},
        inputs=(a.map,), start=True, inherit=a.map)


if __name__ == "__main__":
    main()
