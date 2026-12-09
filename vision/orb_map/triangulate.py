"""Stage 2 of the map: triangulate every track at once (numpy, no
per-track Python loop), INS camera poses held fixed.

1. Linear first guess: the point nearest all the track's rays.
2. Gauss-Newton on reprojection error in normalised image coordinates,
   each observation weighted by 1/sigma^2.
3. Outliers: while a track's worst observation is beyond GATE sigma,
   drop it and re-solve. Tracks left with < MIN_OBS die.
4. Covariance of each landmark = inverse of the final normal matrix
   (a priori: from the assumed pixel sigmas, INS pose error ignored).

Pixel sigma per observation:
  --sigma flat   : SIGMA0_PX at every ORB level (old behaviour)
  --sigma octave : SIGMA0_PX * 1.2^octave (ORB's pyramid scale factor)

Usage: triangulate.py <map> [--sigma flat|octave] [--sigma0 PX] [--gate N] [--min-obs N]
  <map>: map folder; reads its tracks.npz, writes its map.npz.
"""
import argparse
import time

import cv2
import numpy as np

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

MIN_OBS = 3
MIN_DEPTH_M, MAX_DEPTH_M = 1.0, 80.0
GN_ITERS = 6
SCALE = 1.2              # ORB pyramid scale factor


def bincount3(idx, v, T):
    """Sum v (N, ...) into T bins by idx."""
    out = np.zeros((T,) + v.shape[1:])
    np.add.at(out, idx, v)
    return out


class Problem:
    def __init__(self, z, sigma_mode, sigma0_px):
        self.t = z["obs_track"]
        self.T = int(self.t.max()) + 1
        self.kf = z["obs_kf"]
        self.xn = z["obs_xn"].astype(float)
        self.oct = z["obs_octave"].astype(int)
        self.F = float(z["F"])
        R_nC = z["kf_R_nC"]
        self.R_Cn = np.transpose(R_nC, (0, 2, 1))[self.kf]          # (N,3,3)
        self.c = z["kf_p_cam"][self.kf]                             # (N,3)
        self.d = np.einsum("nij,nj->ni", R_nC[self.kf], np.c_[self.xn, np.ones(len(self.xn))])
        self.d /= np.linalg.norm(self.d, axis=1, keepdims=True)
        sig_px = sigma0_px * (SCALE ** self.oct if sigma_mode == "octave" else np.ones(len(self.oct)))
        if "kf_orb_scale" in z.files:                               # octaves of a shrunk frame are coarser
            sig_px = sig_px / z["kf_orb_scale"][self.kf]
        self.sig_px = sig_px
        self.w = (self.F / sig_px) ** 2                             # weight in normalised units
        self.active = np.ones(len(self.t), bool)

    def linear(self):
        a = self.active[:, None, None]
        Pm = (np.eye(3)[None] - self.d[:, :, None] * self.d[:, None, :]) * a
        A = bincount3(self.t, Pm, self.T) + 1e-9 * np.eye(3)
        b = bincount3(self.t, np.einsum("nij,nj->ni", Pm, self.c), self.T)
        return np.linalg.solve(A, b[:, :, None])[:, :, 0]

    def residuals(self, X):
        Xc = np.einsum("nij,nj->ni", self.R_Cn, X[self.t] - self.c)
        z = Xc[:, 2]
        zs = np.where(np.abs(z) < 1e-6, 1e-6, z)
        u = Xc[:, :2] / zs[:, None]
        return u - self.xn, Xc, zs

    def gauss_newton(self, X):
        for _ in range(GN_ITERS):
            r, Xc, z = self.residuals(X)
            J = np.zeros((len(z), 2, 3))
            J[:, 0, 0] = 1 / z
            J[:, 0, 2] = -Xc[:, 0] / z ** 2
            J[:, 1, 1] = 1 / z
            J[:, 1, 2] = -Xc[:, 1] / z ** 2
            J = J @ self.R_Cn
            w = (self.w * self.active)[:, None, None]
            H = bincount3(self.t, np.transpose(J, (0, 2, 1)) @ (w * J), self.T)
            # damping scaled to each H: a point almost in a camera's plane (z ~ 0) gives a huge,
            # rank-deficient H that a fixed 1e-12 can't regularise (singular-matrix crash, 2026-12-09);
            # such tracks fail the gates later anyway
            H = H + (1e-9 * np.trace(H, axis1=1, axis2=2)[:, None, None] + 1e-12) * np.eye(3)
            g = bincount3(self.t, np.einsum("nji,nj->ni", J, r * w[:, :, 0]), self.T)
            X = X - np.linalg.solve(H, g[:, :, None])[:, :, 0]
        return X, H


def main():
    global MIN_OBS
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--sigma", choices=("flat", "octave"), default="octave")
    ap.add_argument("--sigma0", type=float, default=1.0)
    ap.add_argument("--gate", type=float, default=2.5, help="drop observations beyond this many sigma")
    ap.add_argument("--min-angle", type=float, default=0.0, help="optional triangulation-angle filter (deg)")
    ap.add_argument("--min-obs", type=int, default=MIN_OBS, help="landmarks need at least this many observations")
    a = ap.parse_args()
    MIN_OBS = a.min_obs

    d = common.map_dir(a.map)
    z = np.load(d / "tracks.npz")
    t0 = time.time()
    pb = Problem(z, a.sigma, a.sigma0)
    X = pb.linear()
    rounds = 0
    while True:
        X, H = pb.gauss_newton(X)
        r, Xc, depth = pb.residuals(X)
        e = np.linalg.norm(r, axis=1) * pb.F / pb.sig_px               # error in sigma
        bad = pb.active & ((e > a.gate) | (depth <= 0))
        if not bad.any() or rounds > 60:
            break
        if rounds < 30:
            # drop each track's single worst bad observation (one bad one can drag the point and make good ones look bad)
            score = np.where(bad, np.where(depth <= 0, 1e9, e), -1.0)
            worst = np.full(pb.T, -1.0)
            np.maximum.at(worst, pb.t, score)
            drop = bad & (score == worst[pb.t])
        else:
            drop = bad        # long junk tracks: drop every remaining outlier at once
        pb.active &= ~drop
        rounds += 1
    n_act = np.bincount(pb.t, weights=pb.active, minlength=pb.T)
    elapsed = time.time() - t0

    # filters
    dep_min = np.full(pb.T, np.inf); np.minimum.at(dep_min, pb.t[pb.active], depth[pb.active])
    dep_max = np.full(pb.T, -np.inf); np.maximum.at(dep_max, pb.t[pb.active], depth[pb.active])
    cov = np.linalg.inv(H)
    ev = np.linalg.eigvalsh(cov)
    sig_max = np.sqrt(np.clip(ev[:, 2], 0, None))
    sig_min = np.sqrt(np.clip(ev[:, 0], 0, None))
    # max triangulation angle per track (vectorised: angle of each ray to the track's mean ray, x2 bound -> use extremes)
    rays = X[pb.t] - pb.c
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    mean = bincount3(pb.t, rays * pb.active[:, None], pb.T)
    mean /= np.maximum(np.linalg.norm(mean, axis=1, keepdims=True), 1e-12)
    off = np.degrees(np.arccos(np.clip(np.sum(rays * mean[pb.t], axis=1), -1, 1))) * pb.active
    spread = np.zeros(pb.T); np.maximum.at(spread, pb.t, off)
    tri_angle = 2 * spread          # approx max pairwise angle

    reasons = {
        "too few obs left": n_act < MIN_OBS,
        "depth near": (n_act >= MIN_OBS) & (dep_min < MIN_DEPTH_M),
        "depth far": (n_act >= MIN_OBS) & (dep_min >= MIN_DEPTH_M) & (dep_max > MAX_DEPTH_M),
    }
    keep = (n_act >= MIN_OBS) & (dep_min >= MIN_DEPTH_M) & (dep_max <= MAX_DEPTH_M)
    if a.min_angle:
        reasons["angle"] = keep & (tri_angle < a.min_angle)
        keep &= tri_angle >= a.min_angle
    print(f"still beyond gate at the end: {int(bad.sum())} obs")
    print(f"{pb.T} tracks, {len(pb.t)} obs; sigma={a.sigma} sigma0={a.sigma0}px gate={a.gate}sigma; "
          f"{rounds} drop rounds, {elapsed:.1f}s")
    print("rejected:", {k: int(v.sum()) for k, v in reasons.items()}, f"-> kept {keep.sum()}")

    # --- diagnostics by ORB octave ---
    px_err = np.linalg.norm(r, axis=1) * pb.F
    kept_obs = keep[pb.t]
    print("by ORB octave (observations of tracks that reached >=3 obs):")
    print("  oct   obs   dropped%   kept-obs median px   p90 px")
    for o in range(8):
        sel = (pb.oct == o) & (n_act[pb.t] >= MIN_OBS)
        if sel.sum() < 50:
            continue
        act = sel & pb.active
        print(f"  {o:3d} {sel.sum():6d}   {100 * (1 - act.sum() / sel.sum()):6.1f}     "
              f"{np.median(px_err[act]):8.2f}          {np.percentile(px_err[act], 90):6.2f}")
    allsel = n_act[pb.t] >= 0
    print(f"  all-track drop rate {100 * (1 - pb.active.sum() / len(pb.active)):.1f}%  "
          f"(tracks dead: {(n_act < MIN_OBS).sum()} of {pb.T})")

    k = keep
    print(f"landmark sigma, worst axis: p10 {np.percentile(sig_max[k], 10):.3f}  median {np.median(sig_max[k]):.3f}  "
          f"p90 {np.percentile(sig_max[k], 90):.3f} m;  best axis median {np.median(sig_min[k]):.4f} m")
    print(f"tri angle median {np.median(tri_angle[k]):.1f} deg; range median {np.median(dep_max[k]):.1f} m")

    # outputs, map format used by localise.py
    idx = np.where(keep)[0]
    order = np.argsort(pb.t, kind="stable")
    starts = np.searchsorted(pb.t[order], np.arange(pb.T + 1))
    des = z["obs_des"]
    kf_rec = z["kf_rec"]
    pdes, nobs, nrec, rep = [], [], [], []
    for t in idx:
        o = order[starts[t]:starts[t + 1]]
        o = o[pb.active[o]]
        ds = des[o]
        if len(ds) <= 2:
            pdes.append(ds[0])
        else:
            Dm = np.unpackbits((ds[:, None, :] ^ ds[None, :, :]), axis=2).sum(axis=2)
            pdes.append(ds[int(np.argmin(Dm.sum(axis=1)))])
        nobs.append(len(o))
        nrec.append(len(set(kf_rec[pb.kf[o]])))
        rep.append(px_err[o].mean())
    # which observations made each landmark (for the map viewer): kept obs of kept tracks
    lm_of_track = np.full(pb.T, -1); lm_of_track[idx] = np.arange(len(idx))
    o = np.where(pb.active & keep[pb.t])[0]
    o = o[np.argsort(lm_of_track[pb.t[o]], kind="stable")]
    extra = {k: z[k] for k in ("kf_R_nC", "kf_p_cam", "kf_rec", "kf_gps_s", "kf_file", "kf_orb_scale", "kf_orb_fast", "kf_R_ins", "kf_p_ins", "K", "D") if k in z.files}
    np.savez_compressed(d / "map.npz", points=X[idx], descriptors=np.array(pdes), cov=cov[idx], sigma_max=sig_max[idx],
                        n_obs=np.array(nobs), n_recordings=np.array(nrec), reproj=np.array(rep),
                        tri_angle=tri_angle[idx],
                        obs_landmark=lm_of_track[pb.t[o]], obs_kf=pb.kf[o], obs_px=z["obs_px"][o],
                        obs_octave=pb.oct[o], obs_err_px=px_err[o].astype(np.float32),
                        track_of_landmark=idx, obs_index=o, obs_des=z["obs_des"][o], **extra)
    print(f"saved {d / 'map.npz'}: {len(idx)} landmarks, seen in >=2 recordings {(np.array(nrec) >= 2).sum()}, "
          f"median reproj {np.median(rep):.2f}px, median obs {np.median(nobs):.0f}")
    common.record_step(d, "triangulate.py", a, {
        "landmarks": len(idx), "obs_median": float(np.median(nobs)), "reproj_px_median": float(np.median(rep)),
        "sigma_worst_m": {"p10": float(np.percentile(sig_max[k], 10)), "median": float(np.median(sig_max[k])),
                          "p90": float(np.percentile(sig_max[k], 90))},
        "tri_angle_deg_median": float(np.median(tri_angle[k])),
        "rejected": {k_: int(v.sum()) for k_, v in reasons.items()}, "tracks_in": int(pb.T), "drop_rounds": rounds, "seconds": round(elapsed)})


if __name__ == "__main__":
    main()
