"""Stage 4: put the phone model in the map frame (NED metres from
common.ned_origin(), the frame every map shares). Two ways, chosen by
walk.json "anchor":

  "robot"  Video frames (every --every'th) are located in an existing
           robot map (walk.json "robot_map"; XFeat + PnP with the frame's
           SfM lens) and a similarity is fitted to them by RANSAC (as the
           2026-12-30 pool walk). Ground under each camera: the robot map's.
  "gps"    No robot map there yet (as the 2026-12-31 front walk):
           - up = normal of the plane of the camera centres, signed by the
             phones' own up (phonelib.walk_up);
           - scale from laser distances (walk.json "laser": endpoints as an
             image of the walk and a pixel in it, plus the measured metres),
             else from the GPS (warned: the phone's GPS lag made the front
             walk 12 % small);
           - heading and position from GPS-tagged stills (<walk>/gps-stills,
             located in the model), rotation + translation only, worst ones
             dropped (the first photo after a corner is often metres off);
           - heights: the camera's height above the ground from the ground
             peak (or walk.json "cam_height_m"), and the ground's altitude
             from walk.json "ground_alt_m" (map frame: down = -altitude),
             else the stills' GPS altitude (warned).

Writes <ws>/anchor.json: the similarity (s, R, t: map = s R model + t),
how the ground is found, and the fit's numbers.

    ~/venv-torch/bin/python anchor.py <ws> <walk_dir> [--every 4]
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "orb_map"))
import common  # noqa: E402
import phonelib  # noqa: E402

ROBOT_CAM_H_M = 0.135           # robot camera above the ground (map_layer.CAM_H_M)
LOCATE_RANSAC_M = 0.4           # robot anchor: frames within this of the fit count as consistent
LASER_SNAP_PX = 20.0            # a laser endpoint uses landmarks seen within this of the pixel
GPS_MIN_STILLS = 4


class Model:
    def __init__(self, path):
        z = np.load(path)
        self.names = [str(n) for n in z["names"]]
        self.R, self.t, self.cam, self.wh = z["R_cw"], z["t_cw"], z["cam"], z["wh"]
        self.C = np.einsum("nji,nj->ni", self.R, -self.t)          # centres: -R^T t
        self.up = self.R[:, 1, :] * -1.0                          # image -y in the world: R^T (0,-1,0)
        self.X, self.err = z["points"], z["err"]
        self.op, self.oi, self.ok, self.oxy = z["obs_point"], z["obs_image"], z["obs_kp"], z["obs_xy"]
        self.index = {n: k for k, n in enumerate(self.names)}

    def landmarks(self, ws, min_track=3):
        """Points seen >= min_track times, each with the XFeat descriptor of
        its first observation (from the feature cache)."""
        n = np.bincount(self.op, minlength=len(self.X))
        first = {}
        for j in np.argsort(self.op, kind="stable"):
            first.setdefault(int(self.op[j]), j)
        keep = [p for p in range(len(self.X)) if n[p] >= min_track]
        cache, D = {}, []
        for p in keep:
            j = first[p]
            im = int(self.oi[j])
            if im not in cache:
                cache[im] = np.load(Path(ws) / "xfeat" / (self.names[im] + ".npz"))["des"].astype(np.float32)
            D.append(cache[im][self.ok[j]])
        return self.X[keep], np.array(D, np.float32)


def chunk_match(des, Dm, min_cos, chunk=40000):
    """Mutual nearest neighbours, cosine >= min_cos, against a big landmark set."""
    best_v = np.full(len(des), -2.0, np.float32)
    best_j = np.zeros(len(des), np.int64)
    for k in range(0, len(Dm), chunk):
        S = des @ Dm[k:k + chunk].T
        j = S.argmax(1)
        v = S[np.arange(len(des)), j]
        b = v > best_v
        best_v[b], best_j[b] = v[b], j[b] + k
    q = np.arange(len(des))
    keep = best_v >= min_cos
    q, j = q[keep], best_j[keep]
    if len(q) == 0:
        return q, j
    ju, inv = np.unique(j, return_inverse=True)
    ok = (des @ Dm[ju].T).argmax(0)[inv] == q
    return q[ok], j[ok]


def pnp_known_focal(kp, X, f, cx, cy, min_inliers=15):
    from phone_locate import solve
    r = solve(kp.astype(np.float64), X.astype(np.float64), f, cx, cy)
    if r is None or r["inliers"] < min_inliers:
        return None
    R = cv2.Rodrigues(r["rvec"])[0]
    return (-R.T @ r["tvec"]).ravel(), r["inliers"]


def pnp_focal_search(kp, X, w, h, fracs=np.arange(0.60, 1.21, 0.04)):
    """PnP for a photo of unknown focal length: the focal (as a fraction of
    the width) with the most inliers. Returns centre, inliers, fraction."""
    best = None
    for frac in fracs:
        f = frac * w
        xn = np.column_stack([(kp[:, 0] - (w - 1) / 2) / f, (kp[:, 1] - (h - 1) / 2) / f]).astype(np.float64)
        ok, rv, tv, inl = cv2.solvePnPRansac(X.astype(np.float64), xn, np.eye(3), None, reprojectionError=3.0 / f,
                                             iterationsCount=3000, confidence=0.999, flags=cv2.SOLVEPNP_AP3P)
        if ok and inl is not None and (best is None or len(inl) > best[0]):
            best = (len(inl), frac, rv, tv, inl.ravel(), xn)
    if best is None or best[0] < 20:
        return None
    n, frac, rv, tv, inl, xn = best
    rv, tv = cv2.solvePnPRefineLM(X[inl].astype(np.float64), xn[inl], np.eye(3), None, rv, tv)
    R = cv2.Rodrigues(rv)[0]
    return (-R.T @ tv).ravel(), int(n), float(frac)


def anchor_robot(m, ws, cfg, every):
    from localise import XFEAT_MIN_COS, XFeatFrames
    name = cfg["robot_map"]
    rm = np.load(common.map_dir(name) / "map.npz")
    P, Dm = rm["points"].astype(np.float64), rm["xfeat_des"].astype(np.float32)
    xf = XFeatFrames(4096, 6)
    vids = [k for k, n in enumerate(m.names) if phonelib.video_frame(n)][::every]
    A, B, inl = [], [], []
    for c, k in enumerate(vids):
        kp, des = xf.features(Path(ws) / "images" / m.names[k])
        q, j = chunk_match(des, Dm, XFEAT_MIN_COS)
        if len(q) < 15:
            continue
        f, cx, cy = m.cam[k][:3]
        r = pnp_known_focal(kp[q], P[j], f, cx, cy)
        if r is None:
            continue
        A.append(m.C[k])
        B.append(r[0])
        inl.append(r[1])
        if c % 50 == 0:
            print(f"locate {c}/{len(vids)} {m.names[k]}: {r[1]} inliers", flush=True)
    A, B = np.array(A), np.array(B)
    sim, ok, e = phonelib.ransac_fit(A, B, LOCATE_RANSAC_M)
    stats = {"robot_map": name, "frames_tried": len(vids), "located": len(A), "consistent": int(ok.sum()),
             "median_m": round(float(np.median(e[ok])), 3), "p90_m": round(float(np.percentile(e[ok], 90)), 3),
             "all_located_median_m": round(float(np.median(e)), 3),
             "all_located_p90_m": round(float(np.percentile(e, 90)), 3), "all_located_over_1m": int((e > 1).sum())}
    print("robot anchor:", json.dumps(stats), flush=True)
    return sim, {"kind": "robot_map", "map": name}, stats


def exif_gps(path):
    from PIL import Image
    ex = Image.open(path)._getexif() or {}
    g = ex.get(34853)
    if not g or 2 not in g or 4 not in g:
        return None

    def dms(v):
        return float(v[0]) + float(v[1]) / 60 + float(v[2]) / 3600
    lat = dms(g[2]) * (1 if g.get(1, "N") == "N" else -1)
    lon = dms(g[4]) * (1 if g.get(3, "E") == "E" else -1)
    if not np.isfinite(lat) or not np.isfinite(lon):
        return None
    alt = float(g[6]) if 6 in g else None
    return lat, lon, alt


def laser_points(m, endpoint):
    """3D model point for a laser endpoint {image, px}: the landmarks seen in
    that image nearest the pixel (within LASER_SNAP_PX), their median."""
    k = m.index[endpoint["image"]]
    sel = np.where(m.oi == k)[0]
    d = np.linalg.norm(m.oxy[sel] - np.asarray(endpoint["px"], np.float32), axis=1)
    near = sel[np.argsort(d)[:3]]
    near = near[np.linalg.norm(m.oxy[near] - np.asarray(endpoint["px"]), axis=1) <= LASER_SNAP_PX]
    if len(near) == 0:
        raise SystemExit(f"no landmark within {LASER_SNAP_PX} px of {endpoint}")
    return np.median(m.X[m.op[near]], axis=0)


def laser_scale(m, laser):
    """Metres per model unit from laser distances; the mean and each one."""
    each = [L["m"] / np.linalg.norm(laser_points(m, L["a"]) - laser_points(m, L["b"])) for L in laser]
    return float(np.mean(each)), [round(float(x), 4) for x in each]


def anchor_gps(m, ws, walk, cfg):
    from localise import XFEAT_MIN_COS, XFeatFrames
    lat0, lon0 = common.ned_origin()
    up, tilt = phonelib.walk_up(m.C, m.up)
    R0 = phonelib.level_rotation(up)
    mc = m.C.mean(0)
    print(f"up: walk plane vs phones' up {tilt:.1f} deg", flush=True)
    X, D = m.landmarks(ws)
    xf = XFeatFrames(4096, 6)
    tmp = Path(ws) / "_locate.jpg"
    rows = []
    for p in sorted((Path(walk) / "gps-stills").glob("*")):
        if p.suffix.lower() not in (".jpg", ".jpeg"):
            continue
        g = exif_gps(p)
        if g is None:
            print(f"{p.name}: no GPS", flush=True)
            continue
        img = cv2.imread(str(p))
        s = 1280 / max(img.shape[:2])
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(tmp), img)
        kp, des = xf.features(tmp)
        q, j = chunk_match(des, D, XFEAT_MIN_COS)
        r = pnp_focal_search(kp[q], X[j], img.shape[1], img.shape[0]) if len(q) >= 20 else None
        if r is None:
            print(f"{p.name}: not located ({len(q)} matches)", flush=True)
            continue
        rows.append((p.name, r[0], phonelib.ned_from_latlon(g[0], g[1], lat0, lon0), g[2]))
    tmp.unlink(missing_ok=True)
    if len(rows) < GPS_MIN_STILLS:
        raise SystemExit(f"only {len(rows)} GPS stills located; need {GPS_MIN_STILLS}")
    Hm = np.array([(R0 @ (c - mc))[:2] for _, c, _, _ in rows])     # level, model units
    G = np.array([g for _, _, g, _ in rows])
    gsim, gkeep, _ = phonelib.fit_2d_robust(Hm, G, scale=True, min_keep_m=1.0)
    stats = {"gps_stills_located": len(rows), "tilt_deg": round(tilt, 2), "gps_m_per_unit": round(float(gsim[0]), 4)}
    if cfg.get("laser"):
        s, each = laser_scale(m, cfg["laser"])
        stats.update(scale="laser", laser_m_per_unit=each, gps_vs_laser=round(float(gsim[0]) / s, 3))
    else:
        s = float(gsim[0])
        stats["scale"] = "gps"
        print("WARNING: scale from the phone GPS (no laser distances) - expect it a few % to 15 % small", flush=True)
    (_, R2, t2), keep, r = phonelib.fit_2d_robust(s * Hm, G)
    stats.update(stills_kept=int(keep.sum()), residual_median_m=round(float(np.median(r[keep])), 2),
                 residual_max_kept_m=round(float(r[keep].max()), 2),
                 dropped=[[rows[k][0], round(float(r[k]), 1)] for k in np.where(~keep)[0]])
    R3 = np.eye(3)
    R3[:2, :2] = R2
    R = R3 @ R0
    t = np.array([t2[0], t2[1], 0.0]) - s * R @ mc                     # heights set below
    Cm = m.C @ (s * R).T + t
    Pm = m.X @ (s * R).T + t
    from scipy.spatial import cKDTree
    dist, idx = cKDTree(Cm[:, :2]).query(Pm[:, :2])
    near = dist < 2.5
    h = cfg.get("cam_height_m") or phonelib.ground_peak(Pm[near, 2] - Cm[idx[near], 2])
    if h is None:
        raise SystemExit("no clear ground below the cameras; give walk.json cam_height_m")
    if cfg.get("ground_alt_m") is not None:
        ground_d = -float(cfg["ground_alt_m"])
        stats["ground"] = "walk.json ground_alt_m"
    else:
        alts = [a for *_, a in rows if a is not None]
        if not alts:
            raise SystemExit("no ground_alt_m in walk.json and no GPS altitude in the stills")
        ground_d = -float(np.median(alts))
        stats["ground"] = "GPS altitude of the stills (rough)"
        print("WARNING: ground height from the phone GPS altitude - give walk.json ground_alt_m", flush=True)
    t[2] += ground_d - h - Cm[:, 2].mean()                          # mean camera = ground - camera height
    stats.update(cam_height_m=round(float(h), 3), heading_deg=round(float(np.degrees(np.arctan2(R2[1, 0], R2[0, 0]))), 2))
    print("gps anchor:", json.dumps(stats), flush=True)
    return (s, R, t), {"kind": "height", "cam_height_m": float(h)}, stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ws")
    ap.add_argument("walk")
    ap.add_argument("--every", type=int, default=4, help="robot anchor: locate every Nth video frame (each takes ~10 s against a 300k-landmark map)")
    a = ap.parse_args()
    ws, walk = Path(a.ws), Path(a.walk)
    cfg = json.loads((walk / "walk.json").read_text())
    m = Model(ws / "model.npz")
    if cfg["anchor"] == "robot":
        sim, ground, stats = anchor_robot(m, ws, cfg, a.every)
    elif cfg["anchor"] == "gps":
        sim, ground, stats = anchor_gps(m, ws, walk, cfg)
    else:
        raise SystemExit(f"unknown anchor {cfg['anchor']!r}")
    s, R, t = sim
    (ws / "anchor.json").write_text(json.dumps({"mode": cfg["anchor"], "s": float(s), "R": np.asarray(R).tolist(),
                                                "t": np.asarray(t).tolist(), "ground": ground, "stats": stats}, indent=1))


if __name__ == "__main__":
    main()
