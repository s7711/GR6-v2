"""Where the target is on the ground, and where to park to water it.

ground_point: Claude gives the pixel where the target meets the ground
(gr6-ai /api/find); this turns it into a position, with the camera
calibration, the camera mounting (services.aruco.camera_extrinsics, as
aruco, the recorder and obstacle-geometry use it), the INS attitude at the
frame, and flat ground at the body-frame height obstacle-geometry measured
(height.GROUND_Z_B). The ground is taken as the plane under the robot's
wheels (body frame), so a gentle slope the robot is on is followed.

The camera is only ~13.5 cm above the ground, so range is sensitive to the
angle below the horizon: at 2.5 m, 0.1 deg of pitch (or about one pixel)
moves the point ~5 cm, and the error grows with the square of the range.
range_sigma() gives that. Bearing (from the pixel's x) is good at any
range, so the planner drives along the bearing and looks again: at ~2.5 m
the range is good to ~0.3 m, and the park point is ~1.2 m short of the
target on nearly the same line, where it's good to ~0.07 m - so the last
look, just before the turn, is the one that sets the park pose.

park_pose: the water lands to the robot's right (planner-prd.md "Spout"),
so the robot parks alongside: the pose that puts the landing spot on the
target, with the robot side-on to the line it approached along. It drives
along that line, stops, turns left 90 deg, waters, then turns right 90 deg
to face the target for the after photo.
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "aruco"))
import coords  # noqa: E402

GROUND_Z_B = 0.065        # ground below the IMU, body z down (m) - obstacle-geometry/height.py
PIXEL_SIGMA = 3.0         # Claude's base pixel, 1 sigma (px) - a guess until the robot tests
PITCH_SIGMA_DEG = 2.0     # camera/INS pitch + ground-slope error, 1 sigma - 12-29: the robot pitched -5.0 deg at the route end vs ~-2.3 on the ground by the pots; a far look (1.5 m, base ~5 deg below the horizon) came out at 6 m. Was 0.2 (a guess)
MAX_FIX_SIGMA_M = 0.3     # a fix less sure than this: drive closer along the bearing and look again
R_EARTH = 6378137.0


def load_cal(path, width=640):
    """K, D for frames `width` wide (the calibration is at full resolution) -
    same scaling as obstacle-geometry/live.py's load_cal."""
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    K = fs.getNode("camera_matrix").mat().copy()
    D = fs.getNode("distortion_coefficients").mat().copy()
    full_w = int(fs.getNode("resolution").mat().ravel()[0])
    s = width / full_w
    K[0, 0] *= s
    K[1, 1] *= s
    K[0, 2] = (K[0, 2] + 0.5) * s - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * s - 0.5
    return K, D


class Camera:
    def __init__(self, K, D, hpr_cb, d_xc_b, ground_z_b=GROUND_Z_B):
        self.K, self.D = np.asarray(K, float), np.asarray(D, float)
        self.C_bc = coords.hpr_to_dcm(*hpr_cb).T @ coords.C_Cc.T     # raw camera -> body
        self.d_xc_b = np.asarray(d_xc_b, float)
        self.ground_z_b = ground_z_b

    def ray_b(self, u, v):
        """Unit ray from the camera through pixel (u, v), in the body frame."""
        xy = cv2.undistortPoints(np.array([[[float(u), float(v)]]]), self.K, self.D).ravel()
        r = self.C_bc @ np.array([xy[0], xy[1], 1.0])
        return r / np.linalg.norm(r)

    def ground_b(self, u, v):
        """Where the ray through (u, v) meets the ground plane, in the body frame
        (from the IMU, x forward, y right), or None if it's at or above the horizon."""
        r = self.ray_b(u, v)
        h = self.ground_z_b - self.d_xc_b[2]          # camera height above the ground
        if r[2] <= 1e-4:
            return None
        return self.d_xc_b + r * (h / r[2])

    def range_sigma(self, u, v):
        """1-sigma error (m) of ground_b's range, from pixel and pitch error."""
        p = self.ground_b(u, v)
        if p is None:
            return None
        h = self.ground_z_b - self.d_xc_b[2]
        rng = math.hypot(p[0] - self.d_xc_b[0], p[1] - self.d_xc_b[1])
        rad_per_px = 1.0 / self.K[1, 1]
        ang = math.hypot(PIXEL_SIGMA * rad_per_px, math.radians(PITCH_SIGMA_DEG))
        return rng * rng / h * ang                     # d(range)/d(angle) = range^2 / height


def ground_point(cam, u, v, nav):
    """The target's ground position from a pixel and the INS record at the
    frame (oxts-nav: Lat/Lon radians, Heading/Pitch/Roll degrees). Returns
    {"lat", "lon", "range_m", "sigma_m", "bearing_deg"} or None."""
    p_b = cam.ground_b(u, v)
    if p_b is None:
        return None
    C_nb = coords.hpr_to_dcm(nav["Heading"], nav["Pitch"], nav["Roll"])
    n, e, _ = C_nb @ p_b
    lat = nav["Lat"] + n / R_EARTH
    lon = nav["Lon"] + e / (R_EARTH * math.cos(nav["Lat"]))
    return {"lat": math.degrees(lat), "lon": math.degrees(lon),
            "range_m": round(float(math.hypot(n, e)), 3), "sigma_m": round(float(cam.range_sigma(u, v)), 3),
            "bearing_deg": round(math.degrees(math.atan2(e, n)) % 360, 1)}


def centre_fix(cam, find, ground, nav):
    """Claude's base pixel is the NEAR edge of the target's base, as seen; its
    centre is further along the line of sight by about half its width. Also
    the target's apparent height in metres (box height at this range), used
    to check looks against each other. Returns a copy of `ground` with
    lat/lon moved to the centre and "height_m", "width_m" added."""
    box = find.get("box")
    if not box or ground is None:
        return ground
    cam_range = ground["range_m"] - cam.d_xc_b[0]
    fx, fy = cam.K[0, 0], cam.K[1, 1]
    width = (box[2] - box[0]) * cam_range / fx
    height = (box[3] - box[1]) * cam_range / fy
    half = 0.4 * width                                  # base a little narrower than the rim
    b = math.radians(ground["bearing_deg"])
    lat = math.radians(ground["lat"]) + half * math.cos(b) / R_EARTH
    lon = math.radians(ground["lon"]) + half * math.sin(b) / (R_EARTH * math.cos(math.radians(ground["lat"])))
    return {**ground, "lat": math.degrees(lat), "lon": math.degrees(lon), "range_m": round(ground["range_m"] + half, 3),
            "width_m": round(width, 3), "height_m": round(height, 3), "near_edge": [ground["lat"], ground["lon"]]}


def combine(fixes, tol=0.15):
    """Fixes of one target from several looks: drop those whose apparent
    height is more than `tol` (fraction) from the median - a bad base pixel
    shows up as a wrong size - and take the inverse-variance mean of the
    rest. Returns (fix, kept, dropped)."""
    fixes = [f for f in fixes if f]
    hs = sorted(f["height_m"] for f in fixes if f.get("height_m"))
    if not hs:
        return None, [], fixes
    med = hs[len(hs) // 2] if len(hs) % 2 else 0.5 * (hs[len(hs) // 2 - 1] + hs[len(hs) // 2])
    kept = [f for f in fixes if f.get("height_m") and abs(f["height_m"] - med) <= tol * med] if len(fixes) >= 3 else fixes
    w = [1.0 / f["sigma_m"] ** 2 for f in kept]
    lat = sum(f["lat"] * wi for f, wi in zip(kept, w)) / sum(w)
    lon = sum(f["lon"] * wi for f, wi in zip(kept, w)) / sum(w)
    return ({"lat": lat, "lon": lon, "sigma_m": round(sum(w) ** -0.5, 3), "height_m": round(med, 3), "n": len(kept)},
            kept, [f for f in fixes if f not in kept])


def park_pose(target_ne, approach_bearing_deg, landing_m):
    """Where the xNAV should be, and which way the robot should face, so the
    water lands on the target. landing_m = (forward, right) of the landing
    spot from the xNAV, e.g. (-0.308, 1.205). The robot approaches along
    approach_bearing_deg (towards the target) and parks facing 90 deg left
    of it, so the target is on its right. Returns ((n, e), heading_deg)."""
    b = math.radians(approach_bearing_deg)
    h = b - math.pi / 2
    fwd = np.array([math.cos(h), math.sin(h)])
    right = np.array([math.cos(b), math.sin(b)])
    p = np.asarray(target_ne, float) - landing_m[0] * fwd - landing_m[1] * right
    return (float(p[0]), float(p[1])), math.degrees(h) % 360


def drive_point(park_ne, park_heading_deg, approach_heading_deg, axle_behind_m):
    """Where the xNAV should stop, still facing the approach heading, so that
    after turning in place (about the axle centre, axle_behind_m behind the
    xNAV - config wheelspeed.axle_behind_imu_m) to the park heading it ends
    at park_ne. A 90 deg turn moves the xNAV ~0.12 m otherwise."""
    def fwd(h):
        r = math.radians(h)
        return np.array([math.cos(r), math.sin(r)])
    axle = np.asarray(park_ne, float) - axle_behind_m * fwd(park_heading_deg)
    p = axle + axle_behind_m * fwd(approach_heading_deg)
    return float(p[0]), float(p[1])


# --- sightings from several sides (12-29) ---
# Haiku's horizontal position in the frame gives a good bearing; the ground
# point's range does not at a distance (a low camera on sloping ground). Rays
# from two or more well-separated viewpoints fix the target without the
# ground plane.

BEARING_SIGMA_DEG = 1.5   # one sighting's bearing, 1 sigma: box centre vs target centre, heading, calibration


def sight_ray(cam, find, nav):
    """The ray from the camera through the middle of Claude's box at its base
    row: {"lat", "lon" (camera), "az_deg"}, or None."""
    box = find.get("box")
    if not box:
        return None
    u = 0.5 * (box[0] + box[2])
    v = find.get("base_y", box[3])
    C_nb = coords.hpr_to_dcm(nav["Heading"], nav["Pitch"], nav["Roll"])
    r_n = C_nb @ cam.ray_b(u, v)
    o_n = C_nb @ cam.d_xc_b
    lat = math.degrees(nav["Lat"] + o_n[0] / R_EARTH)
    lon = math.degrees(nav["Lon"] + o_n[1] / (R_EARTH * math.cos(nav["Lat"])))
    return {"lat": lat, "lon": lon, "az_deg": math.degrees(math.atan2(r_n[1], r_n[0])) % 360}


def triangulate(rays, ranges=(), prior=None, bearing_sigma_deg=BEARING_SIGMA_DEG):
    """Inverse-variance fix from sighting rays, plus optional range terms
    ({"lat", "lon" of the ray origin, "az_deg", "range_m", "sigma_m"}) and an
    optional prior ({"lat", "lon", "sigma_m"}). Each ray's cross-track sigma
    is its range times the bearing sigma, so it is re-weighted a few times.
    Returns {"lat", "lon", "sigma_m" (worst axis), "spread_deg", "n"} or None."""
    rays = [r for r in rays if r]
    if not rays and not prior:
        return None
    lat0 = rays[0]["lat"] if rays else prior["lat"]
    lon0 = rays[0]["lon"] if rays else prior["lon"]
    k = math.cos(math.radians(lat0))

    def ne(p):
        return np.array([(p["lat"] - lat0) * math.pi / 180 * R_EARTH, (p["lon"] - lon0) * math.pi / 180 * R_EARTH * k])

    x = ne(prior) if prior else None
    sb = math.radians(bearing_sigma_deg)
    for _ in range(6):
        A, b, w = [], [], []
        for r in rays:
            o, a = ne(r), math.radians(r["az_deg"])
            n = np.array([-math.sin(a), math.cos(a)])
            dist = max(float(np.linalg.norm(x - o)), 0.3) if x is not None else 2.0
            A.append(n); b.append(n @ o); w.append((dist * sb) ** -2)
        for r in ranges:
            o, a = ne(r), math.radians(r["az_deg"])
            d = np.array([math.cos(a), math.sin(a)])
            A.append(d); b.append(d @ o + r["range_m"]); w.append(r["sigma_m"] ** -2)
        if prior:
            for e in (np.array([1.0, 0.0]), np.array([0.0, 1.0])):
                A.append(e); b.append(e @ ne(prior)); w.append(prior["sigma_m"] ** -2)
        A, b, W = np.array(A), np.array(b), np.diag(w)
        N = A.T @ W @ A
        if np.linalg.cond(N) > 1e9:
            return None
        x = np.linalg.solve(N, A.T @ W @ b)
    cov = np.linalg.inv(N)
    azs = [r["az_deg"] for r in rays]
    spread = max((abs(((p - q) + 180) % 360 - 180) for p in azs for q in azs), default=0.0)
    return {"lat": float(lat0 + x[0] / R_EARTH * 180 / math.pi), "lon": float(lon0 + x[1] / (R_EARTH * k) * 180 / math.pi),
            "sigma_m": round(float(math.sqrt(max(np.linalg.eigvalsh(cov)))), 3), "spread_deg": round(spread, 1),
            "n": len(rays)}
