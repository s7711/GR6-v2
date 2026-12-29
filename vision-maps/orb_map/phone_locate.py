"""Locate a phone photo against an XFeat landmark map: where it was taken,
which way it pointed, and where its centre ray meets the ground - for the
planner's "add a plant" photos, whose phone GNSS/compass are metres and
tens of degrees out (planner/planner-prd.md). A metre is good enough here.

No prior pose (match against every landmark, mutual nearest on cosine as
localise.py does) and no calibration (the phone's focal length is found by
trying a range and keeping the one with the most PnP inliers; no lens
distortion - fine at this accuracy).

Usage: phone_locate.py <map> <photo.jpg>... [--long-px 800] [--top-k 4096]
       [--origin LAT0 LON0]   (radians; default: common.ned_origin())
Prints one JSON line per photo.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import common as bench  # noqa: E402
from localise import XFeatFrames  # noqa: E402

FOCAL_FRACTIONS = np.arange(0.55, 1.36, 0.05)   # focal length / long side: phones are ~0.7-1.0 (26 mm-equiv ~0.73 of the long side... ~1.0 for cropped modes)
RANSAC_PX = 4.0
MIN_INLIERS = 15
CAMERA_HEIGHT_ROBOT_M = 0.135                   # robot camera above the ground (obstacle-geometry) - gives the ground's z in the map


def solve(kp, X, f, cx, cy):
    xn = np.column_stack([(kp[:, 0] - cx) / f, (kp[:, 1] - cy) / f])
    try:
        ok, rvec, tvec, inl = cv2.solvePnPRansac(X, xn, np.eye(3), None, reprojectionError=RANSAC_PX / f,
                                                 iterationsCount=2000, confidence=0.999, flags=cv2.SOLVEPNP_AP3P)
    except cv2.error:
        return None
    if not ok or inl is None or len(inl) < MIN_INLIERS:
        return None
    inl = inl.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(X[inl], xn[inl], np.eye(3), None, rvec, tvec)
    return {"f": f, "inliers": int(len(inl)), "rvec": rvec, "tvec": tvec}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("photos", nargs="+", type=Path)
    ap.add_argument("--long-px", type=int, default=800, help="shrink the photo to this on its long side")
    ap.add_argument("--top-k", type=int, default=4096)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--focal", type=float, nargs="+", help="focal length / long side to try (default: a range 0.55-1.35)")
    ap.add_argument("--stand-off", type=float, default=2.0, help="target = camera + this along the photo's heading (m)")
    ap.add_argument("--origin", type=float, nargs=2, metavar=("LAT0", "LON0"), help="map NED origin, radians")
    a = ap.parse_args()
    d = bench.map_dir(a.map)
    m = np.load(d / "map.npz")
    P, Dm = m["points"].astype(np.float64), m["xfeat_des"].astype(np.float32)
    ground_z = float(np.median(m["kf_p_cam"][:, 2])) + CAMERA_HEIGHT_ROBOT_M   # NED: z down
    lat0, lon0 = a.origin if a.origin else bench.ned_origin()
    xf = XFeatFrames(a.top_k, a.threads)
    tmp = Path("/tmp/phone_locate_in.jpg")
    for photo in a.photos:
        img = cv2.imread(str(photo))
        s = a.long_px / max(img.shape[:2])
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(tmp), img)
        kp, des = xf.features(tmp)
        h, w = img.shape[:2]
        mm = XFeatFrames.match(des, Dm)
        out = {"photo": photo.name, "map": d.name, "features": int(len(kp)), "matches": len(mm)}
        if len(mm) < MIN_INLIERS:
            print(json.dumps({**out, "ok": False}), flush=True)
            continue
        q = np.array([i for i, _ in mm]); j = np.array([k for _, k in mm])
        kq, X = kp[q].astype(np.float64), P[j]
        best = None
        for frac in (a.focal or FOCAL_FRACTIONS):
            r = solve(kq, X, frac * max(w, h), (w - 1) / 2, (h - 1) / 2)
            if r and (best is None or r["inliers"] > best["inliers"]):
                best = r
        if best is None:
            print(json.dumps({**out, "ok": False}), flush=True)
            continue
        R_Cn = cv2.Rodrigues(best["rvec"])[0]
        p = (-R_Cn.T @ best["tvec"]).ravel()
        axis = R_Cn.T @ np.array([0.0, 0.0, 1.0])            # optical axis, NED
        heading = math.degrees(math.atan2(axis[1], axis[0])) % 360
        pitch = math.degrees(math.asin(-axis[2]))
        lat, lon, _ = bench.ned_to_geodetic(p, lat0, lon0)
        res = {**out, "ok": True, "inliers": best["inliers"], "focal_frac": round(best["f"] / max(w, h), 2),
               "cam_lat": math.degrees(lat), "cam_lon": math.degrees(lon), "cam_height_m": round(ground_z - p[2], 2),
               "heading_deg": round(heading, 1), "pitch_deg": round(pitch, 1)}
        h = math.radians(heading)
        so = p + a.stand_off * np.array([math.cos(h), math.sin(h), 0.0])
        slat, slon, _ = bench.ned_to_geodetic(so, lat0, lon0)
        res.update(standoff_lat=math.degrees(slat), standoff_lon=math.degrees(slon))
        if axis[2] > 0.02:                                   # centre ray meets the ground
            t = (ground_z - p[2]) / axis[2]
            g = p + t * axis
            glat, glon, _ = bench.ned_to_geodetic(g, lat0, lon0)
            res.update(target_lat=math.degrees(glat), target_lon=math.degrees(glon), target_range_m=round(float(t), 2))
        print(json.dumps(res), flush=True)


if __name__ == "__main__":
    main()
