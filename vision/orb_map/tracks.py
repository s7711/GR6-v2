"""Stage 1 of the map: keyframes, masked ORB, pair matching checked
against the INS relative pose, conflict-aware union-find into tracks.
Saves everything stage 2 (triangulate.py) needs, so triangulation can be
iterated without re-matching.

Usage: tracks.py <map> [--data NAME] [--before NAME] [--after NAME] [--job JOB]
         [--orb-scale S] [--fast-threshold T]
  <map>: map folder name (under data/maps) or path; writes tracks.npz there
    and starts the folder's info.json.
  --data: a named data set (common.DATASETS), e.g. grid1.
  --job: keep only recordings whose summary lists this job.
"""
import argparse
import json
import math
import time
from collections import defaultdict

import cv2
import numpy as np

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common as bench  # noqa: E402

KF_MOVE_M = 0.15
KF_TURN_DEG = 3.0
NEXT_SAME = 10            # pair each keyframe with this many following ones in its recording
NEAR_OTHER = 8            # ... and this many nearest from other passes
OTHER_PASS_S = 20.0       # same recording but this far apart in time counts as another pass
OTHER_MAX_M = 3.0
PAIR_MAX_HDG = 30.0
EPI_PX = 3.0
MIN_OBS = 3


def select_keyframes(rows):
    kfs, last = [], {}
    for r in rows:
        prev = last.get(r["rec"])
        if prev is not None:
            moved = np.linalg.norm(r["p_cam"] - prev["p_cam"])
            turned = abs((r["nav"]["Heading"] - prev["nav"]["Heading"] + 180) % 360 - 180)
            if moved < KF_MOVE_M and turned < KF_TURN_DEG:
                continue
        last[r["rec"]] = r
        kfs.append(r)
    return kfs


def pair_list(kfs):
    P = np.array([k["p_cam"][:2] for k in kfs])
    H = np.array([k["nav"]["Heading"] for k in kfs])
    recs = np.array([k["rec"] for k in kfs])
    T = np.array([k["gps_s"] for k in kfs], float)
    pairs = set()
    for i in range(len(kfs)):
        n = 0
        for j in range(i + 1, len(kfs)):
            if recs[j] != recs[i] or n >= NEXT_SAME:
                break
            if abs((H[j] - H[i] + 180) % 360 - 180) < PAIR_MAX_HDG:
                pairs.add((i, j)); n += 1
        d = np.linalg.norm(P - P[i], axis=1)
        dh = np.abs((H - H[i] + 180) % 360 - 180)
        other = (recs != recs[i]) | (np.abs(T - T[i]) > OTHER_PASS_S)   # another recording, or a later/earlier pass
        cand = np.where(other & (d < OTHER_MAX_M) & (dh < PAIR_MAX_HDG))[0]
        for j in cand[np.argsort(d[cand])][:NEAR_OTHER]:
            pairs.add((min(i, j), max(i, j)))
    return sorted(pairs)


def consistent(x1, x2, r1, r2, f):
    """INS-consistency of matched normalised points: epipolar when the
    baseline is useful, rotation-only (with parallax allowance) when not."""
    base = np.linalg.norm(r1["p_cam"] - r2["p_cam"])
    if base >= 0.1:
        return bench.epipolar_px(x1, x2, r1, r2, f) < EPI_PX
    R = r2["R_nC"].T @ r1["R_nC"]
    b1 = np.c_[x1, np.ones(len(x1))]; b1 /= np.linalg.norm(b1, axis=1, keepdims=True)
    b2 = np.c_[x2, np.ones(len(x2))]; b2 /= np.linalg.norm(b2, axis=1, keepdims=True)
    ang = np.arccos(np.clip(np.sum((b1 @ R.T) * b2, axis=1), -1, 1))
    return ang < math.radians(0.5) + base / 3.0


class UnionFind:
    """Union-find over (keyframe, keypoint) nodes that refuses a merge
    putting two keypoints of one keyframe into a track."""
    def __init__(self):
        self.p = {}
        self.kfs = {}
        self.refused = 0

    def find(self, a):
        p = self.p
        if a not in p:
            p[a] = a
            self.kfs[a] = {a[0]}
        while p[a] != a:
            p[a] = p[p[a]]
            a = p[a]
        return a

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra == rb:
            return
        if self.kfs[ra] & self.kfs[rb]:
            self.refused += 1
            return
        if len(self.kfs[ra]) > len(self.kfs[rb]):
            ra, rb = rb, ra
        self.p[ra] = rb
        self.kfs[rb] |= self.kfs.pop(ra)


def recordings_for_job(job):
    names = set()
    for d in bench.RECORDINGS.iterdir():
        m = d / "meta.json"
        if not m.exists():
            continue
        summ = json.loads(m.read_text()).get("summary") or {}
        if job in (summ.get("jobs") or []):
            names.add(d.name)
    return names


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--data", choices=sorted(bench.DATASETS))
    ap.add_argument("--before")
    ap.add_argument("--after")
    ap.add_argument("--job")
    ap.add_argument("--orb-scale", type=float, default=1.0, help="shrink frames before ORB (0.5: 320x240)")
    ap.add_argument("--fast-threshold", type=int, default=bench.ORB_FAST, help="ORB's FAST corner threshold")
    ap.add_argument("--quality", action="store_true",
                    help="only frames with a good real-time INS and enough light (common.good_frame)")
    a = ap.parse_args()
    cv2.setNumThreads(1)

    K, D = bench.load_cal(0.5)
    F = K[0, 0]
    names = recordings_for_job(a.job) if a.job else None
    windows = None
    if a.data:
        names = set(bench.DATASETS[a.data]["recordings"]) & (names if names is not None else set(bench.DATASETS[a.data]["recordings"]))
        windows = bench.DATASETS[a.data].get("windows")
    # turning frames allowed (2026-12-12): with short exposures the blur limit is
    # what matters, and rolling shutter was negligible (test 17)
    rows = bench.load_rows(names=names, max_blur_px=bench.MAX_BLUR_PX, max_wz=float("inf"), windows=windows, quality=a.quality)
    if a.before:
        rows = [r for r in rows if r["rec"] < a.before]
    if a.after:
        rows = [r for r in rows if r["rec"] >= a.after]
    rows = [r for r in rows if r["path"].exists()]   # recorder-dropped frames are listed but not written
    kfs = select_keyframes(rows)
    print(f"{len(rows)} usable frames -> {len(kfs)} keyframes from {len(set(k['rec'] for k in kfs))} recordings", flush=True)

    orb = bench.orb_for(fast=a.fast_threshold)
    t0 = time.time()
    des, xn, octv, px = [], [], [], []
    for k in kfs:
        g = cv2.imread(str(k["path"]), cv2.IMREAD_GRAYSCALE)
        pts, o, d = bench.orb_features(orb, g, bench.horizon_mask(g.shape, k["R_nC"], K, D), a.orb_scale)
        px.append(pts)
        octv.append(o)
        des.append(d)
        xn.append(bench.normalised(pts, K, D) if len(pts) else np.zeros((0, 2)))
    print(f"features: {time.time() - t0:.0f}s, median {np.median([len(p) for p in px]):.0f} per keyframe", flush=True)

    pairs = pair_list(kfs)
    print(f"{len(pairs)} keyframe pairs", flush=True)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    uf = UnionFind()
    t0 = time.time()
    n_links = 0
    for i, j in pairs:
        if len(des[i]) < 2 or len(des[j]) < 2:
            continue
        knn = bf.knnMatch(des[i], des[j], k=2)
        m = np.array([(x[0].queryIdx, x[0].trainIdx) for x in knn if len(x) == 2 and x[0].distance < 0.8 * x[1].distance], int).reshape(-1, 2)
        if not len(m):
            continue
        ok = consistent(xn[i][m[:, 0]], xn[j][m[:, 1]], kfs[i], kfs[j], F)
        for a_, b_ in m[ok]:
            uf.union((i, int(a_)), (j, int(b_)))
            n_links += 1
    print(f"matching: {time.time() - t0:.0f}s, {n_links} consistent links, {uf.refused} conflicting merges refused", flush=True)

    groups = defaultdict(list)
    for node in list(uf.p):
        groups[uf.find(node)].append(node)
    obs_t, obs_k, obs_p = [], [], []
    t = 0
    for g in groups.values():
        if len(g) < MIN_OBS:
            continue
        for k, p in g:
            obs_t.append(t); obs_k.append(k); obs_p.append(p)
        t += 1
    obs_t, obs_k, obs_p = map(np.array, (obs_t, obs_k, obs_p))
    print(f"{t} tracks with >= {MIN_OBS} keyframes, {len(obs_t)} observations", flush=True)

    out = bench.map_dir(a.map)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out / "tracks.npz",
        obs_track=obs_t, obs_kf=obs_k,
        obs_xn=np.array([xn[k][p] for k, p in zip(obs_k, obs_p)]),
        obs_px=np.array([px[k][p] for k, p in zip(obs_k, obs_p)]),
        obs_octave=np.array([octv[k][p] for k, p in zip(obs_k, obs_p)]),
        obs_des=np.array([des[k][p] for k, p in zip(obs_k, obs_p)]),
        kf_R_nC=np.array([k["R_nC"] for k in kfs]),
        kf_p_cam=np.array([k["p_cam"] for k in kfs]),
        kf_rec=np.array([k["rec"] for k in kfs]),
        kf_gps_s=np.array([k.get("gps_s", np.nan) for k in kfs], float),
        kf_file=np.array([k["file"] for k in kfs]),
        kf_orb_scale=np.full(len(kfs), a.orb_scale),
        kf_orb_fast=np.full(len(kfs), a.fast_threshold),
        F=F,
    )
    bench.record_step(out, "tracks.py", a, {
        "frames": len(rows), "keyframes": len(kfs), "recordings": sorted(set(k["rec"] for k in kfs)),
        "features_per_keyframe_median": float(np.median([len(p) for p in px])),
        "consistent_links": n_links, "tracks": t, "observations": len(obs_t)}, start=True)
    print("saved", out / "tracks.npz", flush=True)


if __name__ == "__main__":
    main()
