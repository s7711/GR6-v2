"""Shared helpers for vision map-making: camera calibration (scaled to
the recorder's frame size), recorded frames with their INS camera poses,
and the INS horizon mask. Used by every map-making method under vision-maps/.
See vision-maps/vision-maps-prd.md.
"""

import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parent.parent
DATA = REPO / "vision-maps/data"          # git-ignored: maps hold real garden positions
sys.path.append(str(REPO / "aruco"))
import coords  # noqa: E402

RECORDINGS = REPO / "recorder/data/recordings"
MAPS = DATA / "maps"                 # one folder per map: map.npz, tracks.npz, info.json, caches

# Named data sets: the recordings a map is built from, or frames are replayed from.
DATASETS = {
    "grid1": {"recordings": ["261206_101653"], "note": "Vision grid stables, 0.3 m/s, 2026-12-06 (gloomy)"},
    "fig8": {"recordings": ["261206_100947"], "note": "figure-8s before grid1, 2026-12-06"},
    "grid2": {"recordings": ["261206_111552", "261206_120314"], "note": "Vision grid stables again, slower, 2026-12-06 (after grid1)"},
    "grid3": {"recordings": ["261210_124252", "261210_124739", "261210_132437", "261210_132842", "261210_133115",
                             "261210_135255", "261210_135633", "261210_140054", "261210_140144"],
              "note": "Vision grid Stables large map boundary (72 m2, 45 deg, 0.75 m, 0.2 m/s), 2026-12-10; sun then cloud, "
                      "several stops (end-of-turn stalls, a hose, a stone, one GNSS hold)"},
    "grid4": {"recordings": ["261210_143328", "261210_145207", "261210_145250", "261210_150244", "261210_150332",
                             "261210_151135", "261210_151524", "261210_151708", "261210_152543"],
              "note": "Vision grid Stables large map boundary again (20 deg turns), 2026-12-10 after grid3; getting dark "
                      "(exposures to ~30 ms), stalls at starts on gravel (mostly right wheel), legs 0-105 of 106"},
    "grid5": {"recordings": ["261211_114439", "261211_115605", "261211_115659", "261211_121047", "261211_121312",
                             "261211_122049"],
              "note": "Vision grid Stables large map boundary re-planned (60 deg, 1 m, 0.3 m/s, 61 legs - new lines and "
                      "two new directions vs grid3/4), 2026-12-11 bright sun, new speed-loop gains (Kf 1.8, Ki 1.5); "
                      "EV +0.7 Normal still; stops: a wheel spinning in a rut, a leg entry after a 324 deg turn drifted "
                      "0.5 m, a stone (stall cutoff), a rut again (Ben raked, resumed at step 135); some cars moved"},
    "grid6": {"recordings": ["261211_131259", "261211_133603", "261211_133625"],
              "note": "grid5's plan again with the new camera settings (EV 0, Short, analogue gain fixed at 4: "
                      "exposures ~2-3 ms in sun vs ~10 ms), 2026-12-11 afternoon, firmware 261211#2 (breakaway boost); "
                      "xNAV reset before it after it went wrong at ~12:50 and Ben says it wasn't happy again during "
                      "this run - check the INS accuracy before trusting any of it; stall cutoff twice at step 101 "
                      "(left wheel), resumed, finished"},
    # 2026-12-13 overcast, grid5/6's plan. 261213_093305 starts with the GNSS-off (vision GAD) run,
    # so only from the GNSS-only grid's start (09:48:33); the stall at step 101 split it into 100538/100649.
    "grid7": {"recordings": ["261213_093305", "261213_100538", "261213_100649"],
              "windows": {"261213_093305": [1481190531.5, None]},
              "note": "Vision grid Stables large map boundary, GNSS only (vision GAD off), 2026-12-13 overcast, flat light; "
                      "camera gain stepping 8/12, exposures ~3 ms; stall cutoff at step 101 (left wheel, as grid6), resumed"},
    # 2026-12-14 morning, the last drives with amundsen. HELD OUT: in no map, so they test area1
    # (PRD test 23) - keep them out of map builds.
    "grid8": {"recordings": ["261214_085602", "261214_085651", "261214_085904"],
              "held_out": True,
              "note": "Large-area grid, live vision with grid3_c4p2fns2, GNSS on (PRD test 21), 2026-12-14; held out"},
    "grid9": {"recordings": ["261214_095649", "261214_095751", "261214_101933"],
              "held_out": True,
              "note": "Large-area grid, vision GAD with GNSS switched off ~85 % of the time (PRD test 22), "
                      "2026-12-14; stone stalled the right wheel at step 127, two parts; held out"},
    # 2026-12-15, the first drives with hassel (Pi 5), live vision on area1 (sigma < 10 cm) logging, not sending.
    # HELD OUT like grid8/grid9. The scene has changed since area1: a new beige car, others moved.
    "grid10": {"recordings": ["261215_123933", "261215_124032", "261215_124906"],
               "held_out": True,
               "note": "Large-area grid, GNSS on, xNAV still learning the antenna angle (AtH -178.96 -> -179.72), "
                       "2026-12-15; right wheel stalled at step 67, two parts; held out"},
    "grid11": {"recordings": ["261215_132508"],
               "held_out": True,
               "note": "Large-area grid, GNSS on, after the reset with att -179.72 / ata 0.2, 2026-12-15; "
                       "stopped at step 48 of 159 (a car had to move); held out"},
    # 2026-12-19, pool area: "Obstacle approaches pool" (22 approaches at 15 deg steps to three plant
    # pots, labels in each recording's obstacles.json), sunny with strong shadows. Runs 1 and 2;
    # 261219_110800 is 2 Hz, the rest 5 Hz. For an area map whose walls and edges can score the
    # obstacle detector (Ben).
    "pool1": {"recordings": ["261219_110800", "261219_110946", "261219_111911", "261219_113810"],
              "note": "Pool area obstacle approaches, runs 1 and 2, 2026-12-19 (sunny)"},
    # 2026-12-19 15:02-15:39, "Pool sweep" job: four passes over the whole pool area (east-west,
    # north-south, both diagonals), 1.2 m line spacing, stop-and-turn at the line ends, pots
    # still in place. Ben: map the area from this evenly spaced set, not the obstacle approaches.
    # The three 55-65 frame recordings between these two are the jam recovery and are left out.
    "pool3": {"recordings": ["261219_150258", "261219_151157", "261220_105826"],
              "note": "Both pool sweeps: 2026-12-19 (low sun, fading) and 2026-12-20 (late morning, sunny spells)"},
    # Ben 2026-12-21: the sweeps plus the boundary approaches (good edge coverage); NOT the pot
    # runs or the objects run. 261220_145908 (third sweep, objects removed) is the held-out test.
    "pool4": {"recordings": ["261219_150258", "261219_151157", "261220_105826", "261220_103057", "261220_103751"],
              "note": "pool3's sweeps + the 2026-12-20 boundary approaches (morning, partial cloud)"},
    "pool2": {"recordings": ["261219_150258", "261219_151157"],
              "note": "Pool sweep, four passes over the pool area, 2026-12-19 (low sun)"},
    # The pool's held-out test: in no map and no reliability scoring. The only run that reaches the
    # west end (E < -12 m) and north side (N > 6 m) of the pool area.
    "pooltest": {"recordings": ["261220_145908"],
                 "held_out": True,
                 "note": "Third pool sweep, objects removed, 2026-12-20 afternoon; held out"},
}


def held_out_recordings():
    """Recordings of the held-out data sets: test only - never in a map or in reliability scoring."""
    return {r for d in DATASETS.values() if d.get("held_out") for r in d["recordings"]}


# Combined data sets for maps of the large area (Ben, 2026-12-13): areaN, see glossary.md.
# Only use with quality=True (tracks.py --quality), so frames with a doubtful INS or poor
# light stay out.
DATASETS["area1"] = {"recordings": DATASETS["grid3"]["recordings"] + DATASETS["grid7"]["recordings"],
                      "windows": DATASETS["grid7"]["windows"],
                      "note": "grid3 (12-10) and grid7 (12-13); built and scored as grid37 until 2026-12-14"}
# Frame quality for mapping (quality=True): the real-time INS had to be good - the frames carry the
# xNAV's own accuracy - and the light not too poor. Exposure x analogue gain (ms): grid1/2/3/5/6/7
# are under ~60 at their 95th percentile, grid4's dusk 487, 12-12's fading afternoon 386.
MAX_INS_ACC_M = 0.03           # NorthAcc and EastAcc
MAX_EXPOSURE_GAIN = 60.0       # exposure_us / 1000 x gain
MAX_WZ = 5.0         # deg/s - beyond this a 30 ms exposure smears; replay default
                      # only - mapping (tracks.py) uses the blur limit instead
# Rotation blur (Ben, 2026-12-10: dim light, ~28 ms exposures, about half the
# frames visibly smeared): |INS angular rate| x exposure x focal length, in
# pixels at 640x480. Catches pitch/roll from bumps, which MAX_WZ (yaw only)
# doesn't. Used for choosing mapping keyframes (tracks.py), not localisation.
MAX_BLUR_PX = 2.0
BLUR_F_PX = 633.0     # calibration fx at 640x480
R_EARTH = 6378137.0

cfg_hpr_cb = (1.12, 2.86, 0.04)
cfg_d_xc_b = np.array([0.0775, 0.002, -0.07])


def load_cal(scale):
    fs = cv2.FileStorage(str(REPO / "shared/camera-cal.yaml"), cv2.FILE_STORAGE_READ)
    K = fs.getNode("camera_matrix").mat().copy()
    D = fs.getNode("distortion_coefficients").mat().copy()
    K[0, 0] *= scale
    K[1, 1] *= scale
    K[0, 2] = (K[0, 2] + 0.5) * scale - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * scale - 0.5
    return K, D


def colmap_lens(params):
    """COLMAP FULL_OPENCV camera params (fx fy cx cy k1 k2 p1 p2 k3 k4 k5 k6;
    pixel centres at +0.5) -> OpenCV K, D for the same image size."""
    p = np.asarray(params, float)
    K = np.array([[p[0], 0, p[2] - 0.5], [0, p[1], p[3] - 0.5], [0, 0, 1]])
    return K, p[4:12].reshape(1, -1)


def view_limits(K, D, W=640, H=480, margin_px=40, slack=1.1):
    """|x/z|, |y/z| limits (camera axes) beyond which a point can't be in
    the W x H image (plus margin_px): the image border undistorted, widened
    by slack. Check these BEFORE trusting cv2.projectPoints: the lens's
    distortion polynomial folds back at wide angles (map lens: x/z 0.8 ->
    u 784, 1.0 -> 732, back inside the margin), so points ~45-50 deg off
    axis, well outside the ~32 deg half-angle, projected into the image.
    17% of localise's "visible" landmarks were such points (2026-12-11)."""
    n = 50
    xs, ys = np.linspace(-margin_px, W + margin_px, n), np.linspace(-margin_px, H + margin_px, n)
    edge = np.concatenate([np.c_[xs, np.full(n, ys[0])], np.c_[xs, np.full(n, ys[-1])],
                           np.c_[np.full(n, xs[0]), ys], np.c_[np.full(n, xs[-1]), ys]]).astype(np.float64)
    xn = cv2.undistortPoints(edge.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    return slack * np.abs(xn).max(0)


def in_view_cone(Xc, lim, min_depth=0.5):
    """Camera-axes points in front (z > min_depth) and inside view_limits."""
    z = Xc[..., 2]
    return (z > min_depth) & (np.abs(Xc[..., 0]) < lim[0] * z) & (np.abs(Xc[..., 1]) < lim[1] * z)


def map_lens(z):
    """A map's own lens (K, D, saved by colmap/to_map.py and carried on by
    triangulate.py) if it has one, else the calibration at 640x480. Maps
    whose lens was refined in bundle adjustment must be used with it."""
    if "K" in z.files:
        return z["K"].astype(np.float64), z["D"].astype(np.float64)
    return load_cal(0.5)


def blur_px(r):
    """Estimated rotation blur of a frame, pixels at 640x480 (see MAX_BLUR_PX)."""
    n = r["nav"]
    w = math.radians(math.sqrt(n.get("Wx", 0.0) ** 2 + n.get("Wy", 0.0) ** 2 + n.get("Wz", 0.0) ** 2))
    return w * r.get("exposure_us", 0) * 1e-6 * BLUR_F_PX


def good_frame(r):
    """Mapping frame quality (see MAX_INS_ACC_M): INS locked, GNSS in use
    (not disabled for a vision-only run), its own horizontal accuracy within
    MAX_INS_ACC_M, and exposure x gain within MAX_EXPOSURE_GAIN."""
    n = r["nav"]
    return (n.get("InsNavMode") == 4 and n.get("GnssPosMode", 0) != 0
            and max(n.get("NorthAcc", 9.0), n.get("EastAcc", 9.0)) <= MAX_INS_ACC_M
            and r.get("exposure_us", 1e9) / 1000 * r.get("gain", 1.0) <= MAX_EXPOSURE_GAIN)


def load_rows(rec_dir=RECORDINGS, names=None, max_blur_px=None, max_wz=MAX_WZ, windows=None, quality=False):
    """Frames with nav and |Wz| <= MAX_WZ. NED origin = first frame of ALL
    recordings, so maps and replays share it. `names`: optional set of
    recording names to keep (origin still from all). `max_blur_px`: also
    drop frames whose blur_px() is above it (mapping uses MAX_BLUR_PX).
    `max_wz`: yaw-rate limit, deg/s (default MAX_WZ). `windows`: optional
    {recording: [gps_s from or None, to or None]} - only those frames of it
    (a data set's "windows"). `quality`: only good_frame()s."""
    rows = []
    for d in sorted(Path(rec_dir).iterdir()):
        f = d / "frames.jsonl"
        if not f.exists():
            continue
        for i, line in enumerate(f.read_text().splitlines()):
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue          # torn last line of a recording still being written
            if r.get("nav") is None:
                continue
            r["rec"] = d.name
            r["idx"] = i
            r["path"] = d / r["file"]
            rows.append(r)
    lat0, lon0 = rows[0]["nav"]["Lat"], rows[0]["nav"]["Lon"]   # = ned_origin(rec_dir)
    rows = [r for r in rows if abs(r["nav"].get("Wz", 0.0)) <= max_wz and (names is None or r["rec"] in names)]
    if windows:
        def inside(r):
            lo, hi = windows.get(r["rec"], (None, None))
            return (lo is None or r["gps_s"] >= lo) and (hi is None or r["gps_s"] <= hi)
        rows = [r for r in rows if inside(r)]
    if quality:
        rows = [r for r in rows if good_frame(r)]
    if max_blur_px is not None:
        rows = [r for r in rows if blur_px(r) <= max_blur_px]
    for r in rows:
        r["p_cam"], r["R_nC"] = camera_pose(r["nav"], lat0, lon0)
    return rows


def ned_origin(rec_dir=RECORDINGS):
    """(lat0, lon0), radians: the first frame with nav of all recordings -
    the origin every map and replay shares (see load_rows)."""
    for d in sorted(Path(rec_dir).iterdir()):
        f = d / "frames.jsonl"
        if not f.exists():
            continue
        for line in f.read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if r.get("nav") is not None:
                return r["nav"]["Lat"], r["nav"]["Lon"]
    raise FileNotFoundError(f"no frame with nav under {rec_dir}")


def camera_pose(nav, lat0, lon0):
    """Camera position (map NED, flat earth from the origin) and R_nC from
    an INS nav (Lat/Lon radians, Alt, Heading/Pitch/Roll degrees)."""
    C_nb = coords.hpr_to_dcm(nav["Heading"], nav["Pitch"], nav["Roll"])
    p_nav = np.array([(nav["Lat"] - lat0) * R_EARTH, (nav["Lon"] - lon0) * R_EARTH * math.cos(lat0), -nav["Alt"]])
    return p_nav + C_nb @ cfg_d_xc_b, C_nb @ coords.hpr_to_dcm(*cfg_hpr_cb).T @ coords.C_Cc.T


def ned_to_geodetic(p, lat0, lon0):
    """Inverse of camera_pose's position: (lat, lon) radians and Alt (m)."""
    return lat0 + p[0] / R_EARTH, lon0 + p[1] / (R_EARTH * math.cos(lat0)), -p[2]


def normalised(pts, K, D):
    return cv2.undistortPoints(np.asarray(pts, np.float32).reshape(-1, 1, 2), K, D).reshape(-1, 2)


def elevation_deg(xn, R_nC):
    rays = np.c_[xn, np.ones(len(xn))] @ R_nC.T
    return np.degrees(np.arcsin(-rays[:, 2] / np.linalg.norm(rays, axis=1)))


def epipolar_px(x1, x2, r1, r2, f):
    R = r2["R_nC"].T @ r1["R_nC"]
    t = r2["R_nC"].T @ (r1["p_cam"] - r2["p_cam"])
    if np.linalg.norm(t) < 0.02:
        return None
    t = t / np.linalg.norm(t)
    E = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]]) @ R
    h1 = np.c_[x1, np.ones(len(x1))]
    h2 = np.c_[x2, np.ones(len(x2))]
    Ex1 = h1 @ E.T
    Etx2 = h2 @ E
    num = np.sum(h2 * Ex1, axis=1)
    sampson = num ** 2 / (Ex1[:, 0] ** 2 + Ex1[:, 1] ** 2 + Etx2[:, 0] ** 2 + Etx2[:, 1] ** 2)
    return np.sqrt(sampson) * f


_grid_cache = {}


def horizon_mask(shape, R_nC, K, D, min_elev_deg=0.0, step=8):
    """255 where the pixel's ray points above min_elev_deg (from the INS
    attitude), 0 below - computed on a coarse grid, then scaled up."""
    h, w = shape
    key = (h, w, step)
    if key not in _grid_cache:
        ys, xs = np.mgrid[step // 2:h:step, step // 2:w:step]
        pts = np.c_[xs.ravel(), ys.ravel()].astype(np.float32)
        _grid_cache[key] = (normalised(pts, K, D), ys.shape)
    xn, gshape = _grid_cache[key]
    small = (elevation_deg(xn, R_nC) > min_elev_deg).reshape(gshape).astype(np.uint8) * 255
    return cv2.resize(small, (w, h), interpolation=cv2.INTER_NEAREST)


ORB_FEATURES = 1500
ORB_FAST = 20                # OpenCV's default FAST threshold


def orb_scale_of(z):
    """The ORB input scale a tracks or map file was made with (1.0 if unrecorded)."""
    return float(z["kf_orb_scale"][0]) if "kf_orb_scale" in z.files else 1.0


def orb_for(z=None, fast=None):
    """The ORB detector a tracks or map file was made with (its FAST
    threshold is stored as kf_orb_fast; older files used the default)."""
    if fast is None:
        fast = int(z["kf_orb_fast"][0]) if z is not None and "kf_orb_fast" in z.files else ORB_FAST
    return cv2.ORB_create(nfeatures=ORB_FEATURES, fastThreshold=int(fast))


def orb_features(orb, gray, mask, scale=1.0, compute=True):
    """ORB on the frame shrunk by `scale` (0.5: 320x240), keypoints given in
    full-frame pixels. Octaves are ORB's own, at the shrunk size; a full-frame
    pixel sigma is then 1.2^octave / scale. Returns (px (N,2) float32, octave
    (N,) int8, descriptors (N,32) uint8, or None if not computed)."""
    if scale != 1.0:
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, (gray.shape[1], gray.shape[0]), interpolation=cv2.INTER_NEAREST)
    if compute:
        kp, des = orb.detectAndCompute(gray, mask)
        if des is None:
            kp, des = [], np.zeros((0, 32), np.uint8)
    else:
        kp, des = orb.detect(gray, mask), None
    px = np.array([k.pt for k in kp], np.float32).reshape(-1, 2)
    if scale != 1.0:
        px = (px + 0.5) / scale - 0.5                 # pixel-centre convention
    return px, np.array([k.octave for k in kp], np.int8), des


def frame_files(kf_rec, kf_gps_s):
    """Frame file (relative to its recording) for each keyframe, looked up
    by recording and GPS time - for maps made before tracks.py saved
    kf_file. None where the frame can't be found."""
    look = {}
    for rec in sorted(set(map(str, kf_rec))):
        for line in (RECORDINGS / rec / "frames.jsonl").read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            look[(rec, round(r["gps_s"], 3))] = r["file"]
    return [look.get((str(r), round(float(t), 3))) for r, t in zip(kf_rec, kf_gps_s)]


_swapped = {}


def rb_swapped(rec) -> bool:
    """True if a recording's frames have red and blue swapped: everything
    recorded before the recorder fix of 2026-12-06 (see recorder/frames.py).
    ORB works on greyscale, so maps are only slightly affected; this is
    for showing true colours. Phone walks (kf_rec "phone-walk-...", frames
    kept in the map's own frames/ folder) were never swapped."""
    rec = str(rec)
    if rec.startswith("phone-walk"):
        return False
    if rec not in _swapped:
        try:
            meta = json.loads((RECORDINGS / rec / "meta.json").read_text())
        except (OSError, json.JSONDecodeError):
            meta = {}
        _swapped[rec] = meta.get("rb_swapped", True)
    return _swapped[rec]


# ---- map folders and their history (info.json) ----

def map_dir(name):
    """A map folder from a name (under MAPS) or a path."""
    p = Path(name)
    return p if p.is_absolute() or len(p.parts) > 1 else MAPS / p


# Camera auto-exposure before recordings saved it (recorder, 2026-12-11):
# unchanged since the camera service started in 2026-07.
CAMERA_SETTINGS_BEFORE_RECORDED = {"exposure_value": 0.7, "ae_exposure_mode": "Normal", "analogue_gain": None}


def recording_camera(rec):
    """A recording's camera auto-exposure settings (from meta.json, or the
    old fixed ones if it predates them being saved) and its frames'
    exposure (ms) and analogue gain: median and 5th-95th percentile."""
    folder = RECORDINGS / rec
    try:
        meta = json.loads((folder / "meta.json").read_text())
    except (OSError, ValueError):
        meta = {}
    settings = (meta.get("camera") or {}).get("settings")
    out = {"recording": rec, "settings_recorded": settings is not None,
           **{k: v for k, v in (settings or CAMERA_SETTINGS_BEFORE_RECORDED).items() if k != "fps"}}
    exp, gain = [], []
    try:
        with open(folder / "frames.jsonl") as f:
            for line in f:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue          # torn last line of a recording still being written
                if r.get("exposure_us"):
                    exp.append(r["exposure_us"] / 1000)
                if r.get("gain"):
                    gain.append(r["gain"])
    except OSError:
        pass
    out["frames"] = len(exp)
    for name, v in (("exposure_ms", exp), ("gain", gain)):
        if v:
            out[name] = [round(float(x), 2) for x in np.percentile(v, [50, 5, 95])]
    return out


def read_info(d):
    f = map_dir(d) / "info.json"
    return json.loads(f.read_text()) if f.exists() else {}


def write_info(d, info):
    f = map_dir(d) / "info.json"
    tmp = f.with_suffix(".tmp")
    tmp.write_text(json.dumps(info, indent=1, default=_json_default))
    tmp.replace(f)


def _json_default(o):
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def record_step(d, script, args, summary, inputs=(), start=False, inherit=None):
    """Add one processing step to a map folder's info.json.

    start: this step makes the folder's tracks.npz, so it begins the
      folder's history afresh (keeping any comment): the steps of `inherit`
      (the map it was derived from), then this one.
    Otherwise the step is appended (triangulate, replays)."""
    import datetime
    d = map_dir(d)
    d.mkdir(parents=True, exist_ok=True)
    now = datetime.datetime.now().isoformat(timespec="seconds")
    info = read_info(d)
    if start or not info:
        steps = []
        if inherit is not None:
            parent = read_info(inherit)
            steps = [dict(s, map=s.get("map", parent.get("name"))) for s in parent.get("steps", [])]
        info = {"name": d.name, "created": now, "comment": info.get("comment", ""),
                "derived_from": map_dir(inherit).name if inherit is not None else None, "steps": steps}
    info["steps"].append({"map": d.name, "time": now, "script": script, "command": " ".join(sys.argv),
                          "settings": {k: v for k, v in vars(args).items()}, "inputs": [str(i) for i in inputs],
                          "summary": summary})
    write_info(d, info)
