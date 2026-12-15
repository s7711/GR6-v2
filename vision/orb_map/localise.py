"""Replay recorded frames against a landmark map: features, match to
the landmarks the INS pose says should be in view, PnP RANSAC with NO
initial guess (the pose is from vision alone), compare with the INS.

Features: masked ORB for ORB maps; XFeat for maps with XFeat landmark
descriptors (colmap/xfeat_landmarks.py), matched by mutual nearest
neighbour on cosine, as the map was built. Times each stage per frame
(features, matching, pose) - run it on the robot's Pi for real figures.

Usage: localise.py <map> [--data NAME | --rec NAME | --after/--before NAME | --job JOB] [--max-sigma M]
                   [--every N] [--top-k K] [--threads T] [--onnx MODEL]
  <map>: map folder; writes replay_<label>.json/.png there and adds the
    result to its info.json.
"""
import argparse
import json
import time

import cv2
import numpy as np
from scipy.spatial import cKDTree

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common as bench  # noqa: E402
from tracks import recordings_for_job

VIEW_MARGIN_PX = 40
MAX_RANGE_M = 60.0
RATIO = 0.8
RANSAC_PX = 3.0
MIN_INLIERS = 12
XFEAT_MIN_COS = 0.82          # as xfeat_import.py's matching
PX_SIGMA_FLOOR = 0.5          # pose_covariance: pixel noise at least this (px)
PX_SIGMA_KEYPOINT = 1.0       # pose_covariance with the landmarks' map covariance: keypoint noise alone (px per axis)
XFEAT = Path.home() / "xfeat"


class XFeatFrames:
    """XFeat on a frame and mutual-nearest matching to landmark descriptors."""
    def __init__(self, top_k, threads, onnx=None):
        self.onnx, self.torch, self.xf, self.top_k = None, None, None, top_k
        if onnx:          # no torch needed (the robot's services venv has none)
            from xfeat_onnx import XFeatOnnx
            self.onnx = XFeatOnnx(onnx, top_k, threads)
            return
        import torch
        torch.set_num_threads(threads)
        sys.path.insert(0, str(XFEAT))
        from modules.xfeat import XFeat
        self.torch, self.xf = torch, XFeat(top_k=top_k)

    def features(self, path):
        img = cv2.imread(str(path))
        if img is None:
            return None, None
        if self.onnx:
            return self.onnx.detect_and_compute(img)
        with self.torch.inference_mode():
            out = self.xf.detectAndCompute(img, top_k=self.top_k)[0]
        return out["keypoints"].numpy().astype(np.float32), out["descriptors"].numpy().astype(np.float32)

    @staticmethod
    def match(des, Dm):
        """(query index, landmark row) pairs: mutual nearest, cosine >= XFEAT_MIN_COS.
        The landmark side's best feature is found only for the landmarks some
        feature chose (at most top_k of ~7,500): a column argmax over all of S
        reads it with a stride and took ~100 ms of ~260 on the Pi 4. Same
        matches as the full check."""
        S = des @ Dm.T
        q = np.arange(len(des))
        j = S.argmax(1)
        keep = S[q, j] >= XFEAT_MIN_COS
        q, j = q[keep], j[keep]
        ju, inv = np.unique(j, return_inverse=True)
        ok = S[:, ju].argmax(0)[inv] == q
        return list(zip(q[ok].tolist(), j[ok].tolist()))

    @staticmethod
    def match_gated(kp, des, uv, radius, Dv):
        """As match(), but each feature is compared only with the landmarks
        the prior pose projects within that landmark's radius (px) of it;
        mutual nearest within those pairs. With radii covering the whole
        image it gives match()'s result."""
        tree = cKDTree(uv)
        near = tree.query_ball_point(kp, r=float(radius.max()))
        n = np.fromiter((len(x) for x in near), int, len(near))
        if n.sum() == 0:
            return []
        q = np.repeat(np.arange(len(kp)), n)
        j = np.fromiter((i for x in near for i in x), int, n.sum())
        keep = np.linalg.norm(kp[q] - uv[j], axis=1) <= radius[j]
        q, j = q[keep], j[keep]
        s = np.einsum("ij,ij->i", des[q], Dv[j])
        best_q = np.full(len(kp), -1); best_j = np.full(len(Dv), -1)
        o = np.lexsort((-s, q)); first = np.r_[True, q[o][1:] != q[o][:-1]]
        best_q[q[o][first]] = o[first]                 # pair index of each feature's best landmark
        o = np.lexsort((-s, j)); first = np.r_[True, j[o][1:] != j[o][:-1]]
        best_j[j[o][first]] = o[first]                 # pair index of each landmark's best feature
        k = best_q[best_q >= 0]
        k = k[(best_j[j[k]] == k) & (s[k] >= XFEAT_MIN_COS)]
        return list(zip(q[k].tolist(), j[k].tolist()))


def position_only(X, xn, R_nC, F, rng=np.random.default_rng(0), iters=200, tol_px=RANSAC_PX):
    """Camera position with the attitude held at the INS's: each match says
    the landmark lies along the ray R_nC.[x, y, 1] from the camera, which
    is linear in the position. RANSAC on pairs, then least squares on the
    inliers. Returns (p, inlier mask) or (None, None)."""
    d = np.c_[xn, np.ones(len(xn))] @ R_nC.T
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    Pm = np.eye(3)[None] - d[:, :, None] * d[:, None, :]

    def solve(sel):
        A = Pm[sel].sum(axis=0)
        b = np.einsum("nij,nj->i", Pm[sel], X[sel])
        return np.linalg.lstsq(A, b, rcond=None)[0]

    def errs(p):
        v = X - p
        along = np.sum(v * d, axis=1)
        perp = np.linalg.norm(v - along[:, None] * d, axis=1)
        return np.where(along > 0, perp / np.maximum(along, 1e-6) * F, 1e9)

    best = None
    for _ in range(iters):
        sel = rng.choice(len(X), 2, replace=False)
        ok = errs(solve(sel)) < tol_px
        if best is None or ok.sum() > best.sum():
            best = ok
    if best is None or best.sum() < MIN_INLIERS:
        return None, None
    ok = errs(solve(best)) < tol_px
    return (solve(ok), ok) if ok.sum() >= MIN_INLIERS else (None, None)


def _skew(v):
    """[v]x for each row of v (n x 3 -> n x 3 x 3): [v]x @ w = v x w."""
    z = np.zeros(len(v))
    return np.stack([np.stack([z, -v[:, 2], v[:, 1]], -1),
                     np.stack([v[:, 2], z, -v[:, 0]], -1),
                     np.stack([-v[:, 1], v[:, 0], z], -1)], 1)


def pose_covariance(X, xn, R_Cn, p, F, X_cov=None, px_sigma=None, px_floor=PX_SIGMA_FLOOR):
    """Covariance of a PnP pose from its inliers (Gauss-Newton at the solution).
    X: landmarks (n x 3, map NED); xn: their normalised image points; R_Cn, p:
    the pose (camera position p, map NED); F: focal length (px).
    State: [dp (3, NED m), dtheta (3, NED rad, a small rotation of the camera
    in the map frame: R_nC_est = (I + [dtheta]x) R_nC)]; dtheta[2] is the
    heading error.
    Pixel noise per axis: px_sigma if given, else the inliers' own rms
    reprojection residual (at least px_floor). With X_cov (n x 3 x 3) each
    landmark's map covariance, projected into the image, is added - give
    px_sigma then, as the residual already holds the landmark errors.
    Returns (6 x 6 covariance, rms residual px per axis) or (None, rms)."""
    v = X - p
    xc = v @ R_Cn.T
    z = xc[:, 2]
    r = xn - xc[:, :2] / z[:, None]
    n = len(X)
    rms_px = float(np.sqrt(np.sum(r ** 2) / max(2 * n - 6, 1)) * F)
    s2 = ((px_sigma if px_sigma is not None else max(rms_px, px_floor)) / F) ** 2
    Jpi = np.zeros((n, 2, 3))
    Jpi[:, 0, 0] = Jpi[:, 1, 1] = 1.0 / z
    Jpi[:, 0, 2] = -xc[:, 0] / z ** 2
    Jpi[:, 1, 2] = -xc[:, 1] / z ** 2
    A = Jpi @ R_Cn                                      # d(image point)/d(landmark), NED
    J = np.concatenate([-A, A @ _skew(v)], axis=2)      # d(image point)/d[dp, dtheta]
    # solvePnPRefineLM minimises the UNWEIGHTED reprojection error, so its covariance is the
    # sandwich H^-1 M H^-1 (H = sum J'J, M = sum J' S J), not the inverse of the weighted information
    H = np.einsum("nki,nkj->ij", J, J)
    if X_cov is None:
        M = s2 * H
    else:
        S = s2 * np.eye(2) + A @ X_cov @ A.transpose(0, 2, 1)
        M = np.einsum("nki,nkl,nlj->ij", J, S, J)
    try:
        Hi = np.linalg.inv(H)
    except np.linalg.LinAlgError:
        return None, rms_px
    return Hi @ M @ Hi, rms_px


def locate(kp, P, K, D, xn_lim, p_prior, R_nC_prior, match_fn, max_range=MAX_RANGE_M, W=640, H=480):
    """One frame's camera pose from its features, by vision alone. The prior
    (camera position, R_nC) only picks the landmarks that should be in
    view; match_fn(idx, uv, Xc) pairs features with them ((feature, landmark
    index) pairs); PnP RANSAC with no initial guess, then LM refinement on
    the inliers. Shared by the replay below and the live loop (live.py).
    Returns a dict: candidates, matches, t_match/t_pose (s), and when solved
    ok=True with inliers, p (camera position, map NED), R_Cn, hpr (vehicle
    heading/pitch/roll, deg - camera mounting from common.cfg_hpr_cb), and
    X/xn/inl (matched landmarks, normalised image points, inlier indices)."""
    t1 = time.perf_counter()
    res = {"ok": False}
    R_Cn = R_nC_prior.T
    Xc = (P - p_prior) @ R_Cn.T
    front = bench.in_view_cone(Xc, xn_lim) & (np.linalg.norm(Xc, axis=1) < max_range)   # also skips ~60% of projectPoints
    uv = np.full((len(P), 2), -1e9)
    if front.any():
        uv[front] = cv2.projectPoints(Xc[front], np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
    vis = front & (uv[:, 0] > -VIEW_MARGIN_PX) & (uv[:, 0] < W + VIEW_MARGIN_PX) & (uv[:, 1] > -VIEW_MARGIN_PX) & (uv[:, 1] < H + VIEW_MARGIN_PX)
    idx = np.where(vis)[0]
    res["candidates"] = int(len(idx))
    if len(idx) < MIN_INLIERS:
        return res
    mm = match_fn(idx, uv, Xc)
    t2 = time.perf_counter()
    res.update(matches=len(mm), t_match=t2 - t1)
    if len(mm) < MIN_INLIERS:
        return res
    pts2 = kp[[q for q, _ in mm]].astype(np.float32)
    xn = bench.normalised(pts2, K, D)
    X = P[[p for _, p in mm]].astype(np.float64)
    try:
        ok, rvec, tvec, inl = cv2.solvePnPRansac(X, xn.astype(np.float64), np.eye(3), None,
                                                 reprojectionError=RANSAC_PX / K[0, 0], iterationsCount=500,
                                                 confidence=0.999, flags=cv2.SOLVEPNP_AP3P)
    except cv2.error:
        ok, inl = False, None
    res["t_pose"] = time.perf_counter() - t2
    if not ok or inl is None or len(inl) < MIN_INLIERS:
        res["inliers"] = 0 if inl is None else int(len(inl))
        return res
    inl = inl.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(X[inl], xn[inl].astype(np.float64), np.eye(3), None, rvec, tvec)
    R_Cn_v = cv2.Rodrigues(rvec)[0]
    p_v = -R_Cn_v.T @ tvec.ravel()
    hpr = bench.coords.dcm_to_hpr(R_Cn_v.T @ bench.coords.C_Cc @ bench.coords.hpr_to_dcm(*bench.cfg_hpr_cb))
    res.update(ok=True, inliers=int(len(inl)), p=p_v, R_Cn=R_Cn_v, hpr=[float(x) for x in hpr],
               X=X, xn=xn.astype(np.float64), inl=inl, mm=mm, t_pose=time.perf_counter() - t2)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--data", choices=sorted(bench.DATASETS))
    ap.add_argument("--after")
    ap.add_argument("--before")
    ap.add_argument("--job")
    ap.add_argument("--rec", help="only this recording")
    ap.add_argument("--max-sigma", type=float, help="use only landmarks with worst-axis sigma below this (m)")
    ap.add_argument("--every", type=int, default=1, help="replay every Nth frame")
    ap.add_argument("--limit", type=int, help="stop after this many frames (timing runs)")
    ap.add_argument("--top-k", type=int, help="XFeat features per frame (default: the map's)")
    ap.add_argument("--threads", type=int, default=4, help="torch threads for XFeat")
    ap.add_argument("--gate-px", type=float, help="XFeat: compare each feature only with landmarks the INS pose projects within "
                    "GATE_PX + fx * GATE_POS / depth pixels of it (attitude and position allowance); default: all in view")
    ap.add_argument("--gate-pos", type=float, default=0.1, help="position uncertainty (m) for --gate-px (default 0.1)")
    ap.add_argument("--prior-offset", type=float, nargs=3, metavar=("N", "E", "YAW_DEG"), default=(0.0, 0.0, 0.0),
                    help="offset the INS pose used to pick candidate landmarks (a drifted INS); errors are still against the INS")
    ap.add_argument("--max-range", type=float, default=MAX_RANGE_M, help=f"ignore landmarks further than this (m, default {MAX_RANGE_M:g})")
    ap.add_argument("--max-wz", type=float, default=bench.MAX_WZ,
                    help=f"skip frames turning faster than this (deg/s, default {bench.MAX_WZ:g}; GAD replays keep turns)")
    ap.add_argument("--onnx", type=Path, help="XFeat through ONNX Runtime with this model (xfeat_onnx.py); its name goes into the output label")
    a = ap.parse_args()
    cv2.setNumThreads(1)

    W, H = 640, 480
    d = bench.map_dir(a.map)
    m = np.load(d / "map.npz")
    K, D = bench.map_lens(m)
    F = K[0, 0]
    print(f"lens: {'the map' if 'K' in m.files else 'calibration'}'s, fx {K[0, 0]:.2f} fy {K[1, 1]:.2f}")
    use_xfeat = "xfeat_des" in m.files
    P, Dm = m["points"], (m["xfeat_des"].astype(np.float32) if use_xfeat else m["descriptors"])
    if a.max_sigma:
        keep = m["sigma_max"] < a.max_sigma
        P, Dm = P[keep], Dm[keep]
    P_cov = m["cov"][keep] if a.max_sigma else m["cov"]
    print(f"{len(P)} landmarks in use")
    names = {a.rec} if a.rec else (recordings_for_job(a.job) if a.job else None)
    if a.data:
        names = set(bench.DATASETS[a.data]["recordings"])
    rows = bench.load_rows(names=names, max_wz=a.max_wz)
    if a.after:
        rows = [r for r in rows if r["rec"] >= a.after]
    if a.before:
        rows = [r for r in rows if r["rec"] < a.before]
    rows = rows[::a.every][:a.limit]
    if use_xfeat:
        a.top_k = a.top_k or int(m["xfeat_top_k"])
        xfeat = XFeatFrames(a.top_k, a.threads, a.onnx)
        print(f"XFeat top_k {a.top_k}, {a.threads} threads" + (f", ONNX {a.onnx.name}" if a.onnx else ", PyTorch"))
    else:
        orb = bench.orb_for(m)
        scale = bench.orb_scale_of(m)
        print(f"ORB input scale {scale}, FAST threshold {orb.getFastThreshold()}")
        bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    if a.gate_px is not None and not use_xfeat:
        sys.exit("--gate-px is for XFeat maps")
    xn_lim = bench.view_limits(K, D, W, H, VIEW_MARGIN_PX)
    p_off = np.array([a.prior_offset[0], a.prior_offset[1], 0.0])
    yaw_off = np.radians(a.prior_offset[2])
    Rz_off = np.array([[np.cos(yaw_off), -np.sin(yaw_off), 0], [np.sin(yaw_off), np.cos(yaw_off), 0], [0, 0, 1]])
    if a.gate_px is not None or any(a.prior_offset):
        print(f"gate {a.gate_px} px + fx x {a.gate_pos} m / depth; prior offset N {p_off[0]:+.2f} E {p_off[1]:+.2f} m, yaw {a.prior_offset[2]:+.1f} deg")
    out, t_all, t_stage = [], [], {"features": [], "matching": [], "pose": []}
    for r in rows:
        t0 = time.perf_counter()
        if use_xfeat:
            kp, des = xfeat.features(r["path"])
            if kp is None:
                continue
        else:
            g = cv2.imread(str(r["path"]), cv2.IMREAD_GRAYSCALE)
            if g is None:
                continue              # frame listed but never written (recorder dropped it)
            kp, _, des = bench.orb_features(orb, g, bench.horizon_mask(g.shape, r["R_nC"], K, D), scale)
        t1 = time.perf_counter()
        t_stage["features"].append(t1 - t0)
        rec = {"rec": r["rec"], "gps_s": r["gps_s"], "ins": r["p_cam"].tolist(), "ok": False}
        if des is None or len(kp) < MIN_INLIERS:
            out.append(rec); continue
        R_nC_prior = r["R_nC"] if not yaw_off else Rz_off @ r["R_nC"]
        if use_xfeat and a.gate_px is not None:
            def match_fn(idx, uv, Xc):
                radius = a.gate_px + K[0, 0] * a.gate_pos / Xc[idx, 2]
                return [(q, idx[j]) for q, j in XFeatFrames.match_gated(kp, des, uv[idx], radius, Dm[idx])]
        elif use_xfeat:
            def match_fn(idx, uv, Xc):
                return [(q, idx[j]) for q, j in XFeatFrames.match(des, Dm[idx])]
        else:
            def match_fn(idx, uv, Xc):
                knn = bf.knnMatch(des, Dm[idx], k=2)
                return [(x[0].queryIdx, idx[x[0].trainIdx]) for x in knn if len(x) == 2 and x[0].distance < RATIO * x[1].distance]
        res = locate(kp, P, K, D, xn_lim, r["p_cam"] + p_off, R_nC_prior, match_fn, a.max_range, W, H)
        for k in ("candidates", "matches"):
            if k in res:
                rec[k] = res[k]
        if "t_match" in res:
            t_stage["matching"].append(res["t_match"])
        if "t_pose" in res:
            t_all.append(time.perf_counter() - t0)
            t_stage["pose"].append(res["t_pose"])
        if not res["ok"]:
            if "inliers" in res:
                rec["inliers"] = res["inliers"]
            out.append(rec); continue
        X, xn, inl, R_Cn_v, p_v = res["X"], res["xn"], res["inl"], res["R_Cn"], res["p"]
        dR = R_Cn_v.T @ r["R_nC"].T
        rv = np.degrees(cv2.Rodrigues(dR)[0].ravel())
        err = p_v - r["p_cam"]
        p_fix, ok_fix = position_only(X, xn.astype(np.float64), r["R_nC"], F)
        if p_fix is not None:
            rec.update(err_fixed=(p_fix - r["p_cam"]).tolist(), inliers_fixed=int(ok_fix.sum()))
        lm = [int(res["mm"][i][1]) for i in inl]
        cov, rms_px = pose_covariance(X[inl], xn[inl], R_Cn_v, p_v, F)
        cov_lm, _ = pose_covariance(X[inl], xn[inl], R_Cn_v, p_v, F, P_cov[lm], px_sigma=PX_SIGMA_KEYPOINT)
        if cov is not None and cov_lm is not None:
            # position 3 x 3 (m^2, NED) and heading variance (deg^2); residual-only and with the map's landmark covariance
            rec.update(rms_px=round(rms_px, 3), cov_p=cov[:3, :3].round(8).tolist(), var_hdg=float(np.degrees(np.sqrt(cov[5, 5])) ** 2),
                       cov_p_lm=cov_lm[:3, :3].round(8).tolist(), var_hdg_lm=float(np.degrees(np.sqrt(cov_lm[5, 5])) ** 2))
        rng = np.linalg.norm(X[inl] - p_v, axis=1)
        rec.update(ok=True, inliers=int(len(inl)), vision=p_v.tolist(), vision_hpr=res["hpr"], err_ned=err.tolist(), dR_ned_deg=rv.tolist(),
                   err_cam=(r["R_nC"].T @ err).tolist(),
                   median_range=float(np.median(rng)), landmarks=lm)
        out.append(rec)

    ok = [o for o in out if o["ok"]]
    E = np.array([o["err_ned"] for o in ok])
    A = np.array([o["dR_ned_deg"] for o in ok])
    print(f"{len(out)} frames, solved {len(ok)} ({100 * len(ok) / len(out):.0f}%); time/frame median {1000 * np.median(t_all):.0f} ms")
    ms = {k: round(1000 * float(np.median(v))) for k, v in t_stage.items() if v}
    print("median ms per stage: " + ", ".join(f"{k} {v}" for k, v in ms.items()))
    if len(ok):
        hz = np.hypot(E[:, 0], E[:, 1])
        print(f"horizontal error: median {np.median(hz):.3f} m, p90 {np.percentile(hz, 90):.3f} m; "
              f"N bias {np.median(E[:, 0]):+.3f}, E bias {np.median(E[:, 1]):+.3f}, D bias {np.median(E[:, 2]):+.3f} m")
        Ec = np.array([o["err_cam"] for o in ok])
        print(f"bias in camera axes (median): forward {np.median(Ec[:, 2]):+.3f}, right {np.median(Ec[:, 0]):+.3f}, "
              f"down {np.median(Ec[:, 1]):+.3f} m")
        print(f"horizontal error: mean {np.mean(hz):.3f} m, rms {np.sqrt(np.mean(hz ** 2)):.3f} m, "
              f"p95 {np.percentile(hz, 95):.3f} m, max {np.max(hz):.3f} m")
        print(f"heading diff median {np.median(A[:, 2]):+.2f} deg, IQR {np.subtract(*np.percentile(A[:, 2], [75, 25])):.2f}; "
              f"inliers median {np.median([o['inliers'] for o in ok]):.0f}")
        for lim in (0.05, 0.1, 0.25, 0.5):
            print(f"  within {lim:.2f} m: {100 * (hz < lim).mean():.0f}%")
        fx = [o for o in out if "err_fixed" in o]
        if fx:
            Ef = np.array([o["err_fixed"] for o in fx])
            hf = np.hypot(Ef[:, 0], Ef[:, 1])
            print(f"ATTITUDE FROM INS, position only: {len(fx)} frames; horizontal error median {np.median(hf):.3f} m, p90 {np.percentile(hf, 90):.3f} m")
    label = (a.data or a.rec or a.job or "all") + (f"_sigma{a.max_sigma:g}" if a.max_sigma else "") + \
        (f"_every{a.every}" if a.every > 1 else "") + (f"_first{a.limit}" if a.limit else "") + \
        (f"_{a.onnx.stem}" if a.onnx else "") + \
        (f"_topk{a.top_k}" if use_xfeat and a.top_k != int(m["xfeat_top_k"]) else "") + \
        (f"_range{a.max_range:g}" if a.max_range != MAX_RANGE_M else "") + \
        (f"_gate{a.gate_px:g}+{a.gate_pos:g}m" if a.gate_px is not None else "") + \
        (f"_wz{a.max_wz:g}" if a.max_wz != bench.MAX_WZ else "") + \
        ("_prior{:+g},{:+g},{:+g}".format(*a.prior_offset) if any(a.prior_offset) else "")
    stem = d / f"replay_{label}"
    # not with_suffix: labels hold dots (sigma0.1, gate20+0.3m) and it would cut the name there
    with open(f"{stem}.json", "w") as f:
        json.dump(out, f)
    plot(out, f"{stem}.png")
    summary = {"replay": label, "frames": len(out), "solved": len(ok), "landmarks_used": int(len(P)),
               "ms_per_frame_median": round(1000 * float(np.median(t_all))), "ms_per_stage_median": ms}
    if len(ok):
        summary.update(horizontal_err_m_median=float(np.median(hz)), horizontal_err_m_p90=float(np.percentile(hz, 90)),
                       horizontal_err_m_mean=float(np.mean(hz)), horizontal_err_m_rms=float(np.sqrt(np.mean(hz ** 2))),
                       horizontal_err_m_p95=float(np.percentile(hz, 95)), horizontal_err_m_max=float(np.max(hz)),
                       within_10cm_pct=round(100 * float((hz < 0.1).mean())), within_25cm_pct=round(100 * float((hz < 0.25).mean())),
                       heading_diff_deg_iqr=float(np.subtract(*np.percentile(A[:, 2], [75, 25]))))
    bench.record_step(d, "localise.py", a, summary)


def plot(out, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ok = [o for o in out if o["ok"]]
    ins = np.array([o["ins"] for o in out])
    fig, ax = plt.subplots(1, 2, figsize=(15, 7))
    ax[0].plot(ins[:, 1], ins[:, 0], ".", ms=2, color="0.75", label="INS (all frames)")
    if ok:
        V = np.array([o["vision"] for o in ok])
        I = np.array([o["ins"] for o in ok])
        hz = np.hypot(*(V - I)[:, :2].T)
        good = hz < 0.25
        ax[0].plot(V[good, 1], V[good, 0], ".", ms=3, color="tab:blue", label="vision, < 0.25 m from INS")
        ax[0].plot(V[~good, 1], V[~good, 0], "x", ms=4, color="tab:red", label="vision, >= 0.25 m")
        t0 = out[0]["gps_s"]
        t = np.array([o["gps_s"] - t0 for o in ok])
        E = V - I
        ax[1].plot(t, E[:, 0], ".", ms=3, label="north error")
        ax[1].plot(t, E[:, 1], ".", ms=3, label="east error")
        ax[1].set_ylim(-0.5, 0.5)
        ax[1].set_xlabel("seconds from start")
        ax[1].set_ylabel("vision - INS (m)")
        ax[1].grid(True)
        ax[1].legend()
    pad = 2.0
    ax[0].set_xlim(ins[:, 1].min() - pad, ins[:, 1].max() + pad)
    ax[0].set_ylim(ins[:, 0].min() - pad, ins[:, 0].max() + pad)
    ax[0].set_aspect("equal")
    ax[0].set_xlabel("east (m)")
    ax[0].set_ylabel("north (m)")
    ax[0].legend(loc="best", fontsize=8)
    ax[0].set_title("camera position")
    ax[1].set_title("vision pose minus INS, solved frames (clipped at +/-0.5 m)")
    fig.tight_layout()
    fig.savefig(path, dpi=80)


if __name__ == "__main__":
    main()
