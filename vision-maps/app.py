"""vision-maps service: web front end for the vision map tools. Its Map page
is a 3-D view of a landmark map with the keyframe cameras that made it.
Click a landmark to see the images that observed it; click an image to
see its ORB features, the map's observations in it, and every landmark
projected with the INS pose.

Maps are folders under vision-maps/data/maps/<name>/: map.npz (triangulate.py
output), info.json (how it was made, and a comment), cached colours, and
reliability.npz if orb_map/reliability.py has scored the map. A map made
outside the robot's recordings (the phone walk, map pool-phone1) keeps its
images in its own frames/ folder, with a lens per keyframe (kf_K, kf_D).
Kept out of aruco on purpose: loading a map takes hundreds of MB, and the
first colour pass is CPU-heavy - not for the live pose service. See
vision-maps/vision-maps-prd.md.
"""
import json
import logging
import os

# Before numpy loads: OpenBLAS would otherwise start a thread per core for the live
# matching (a matrix product) on top of XFeat's own threads - vision took ~3.5 of
# hassel's 4 cores on the 12-15 drive. See live.THREADS.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import sys
import threading
import time
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
import requests
import yaml
from flask import Flask, Response, abort, jsonify, request
from flask_sock import Sock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import capture_grid  # noqa: E402
import common  # noqa: E402
from shared.config import load_config  # noqa: E402
from shared import events  # noqa: E402 - the manager's event log, see shared/events.py
from shared.machines import peer_url  # noqa: E402 - see shared/machines.py
from shared.web import register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

PAGES_DIR = HERE / "templates" / "pages"

MAPS = common.DATA / "maps"
PROJECT_MAX_RANGE_M = 40.0

app = Flask(__name__)
sock = Sock(app)
use_shared_templates(app)
use_shared_static(app)
_lock = threading.Lock()


def _created(d):
    return common.read_info(d).get("created") or ""


def list_maps():
    """Map folder names, newest first (the page's default is the first)."""
    dirs = [d for d in MAPS.iterdir() if (d / "map.npz").exists()] if MAPS.exists() else []
    return [d.name for d in sorted(dirs, key=lambda d: (_created(d), d.name), reverse=True)]


class Map:
    def __init__(self, name):
        z = np.load(MAPS / name / "map.npz")
        if "obs_landmark" not in z.files:
            raise ValueError(f"{name} has no observation lists - re-run triangulate.py")
        self.name = name
        self.P = z["points"].astype(np.float64)
        self.sigma = z["sigma_max"].astype(np.float32)
        self.tri = z["tri_angle"].astype(np.float32)
        self.n_obs = z["n_obs"]
        self.obs_lm, self.obs_kf = z["obs_landmark"], z["obs_kf"]
        self.obs_px, self.obs_oct, self.obs_err = z["obs_px"], z["obs_octave"], z["obs_err_px"]
        self.starts = np.searchsorted(self.obs_lm, np.arange(len(self.P) + 1))
        self.kf_R_nC, self.kf_p = z["kf_R_nC"], z["kf_p_cam"]
        self.K, self.D = common.map_lens(z)
        self.kf_p_ins = z["kf_p_ins"] if "kf_p_ins" in z.files else None   # maps with their own poses (COLMAP)
        self.own_frames = MAPS / name / "frames"     # images kept with the map (not from robot recordings)
        if not self.own_frames.is_dir():
            self.own_frames = None
        self.kf_K = z["kf_K"] if "kf_K" in z.files else None   # lens per keyframe (phone video vs stills)
        self.kf_D = z["kf_D"] if "kf_D" in z.files else None
        # the detector the map was built with: ORB maps' features can be re-found here; COLMAP maps'
        # (SIFT, XFeat) can't, so the overlay shows only their observations
        steps = common.read_info(name).get("steps") or [{}]
        self.detector = ("orb" if self.kf_p_ins is None and self.own_frames is None
                         else steps[0].get("settings", {}).get("detector", "sift"))
        self.orb_scale = common.orb_scale_of(z)
        self.orb = common.orb_for(z)
        self.kf_rec, self.kf_t = z["kf_rec"], z["kf_gps_s"]
        if "kf_file" in z.files:
            self.kf_file = list(z["kf_file"])
        else:
            self.kf_file = common.frame_files(self.kf_rec, self.kf_t)
        # obs per keyframe, for the image overlay
        order = np.argsort(self.obs_kf, kind="stable")
        self.kf_obs = order
        self.kf_starts = np.searchsorted(self.obs_kf[order], np.arange(len(self.kf_p) + 1))
        self.centre = np.median(self.kf_p, axis=0)
        self.colours = self._colours()
        rp = MAPS / name / "reliability.npz"           # orb_map/reliability.py; NaN = never tested
        if rp.exists():
            with np.load(rp) as r:
                self.rel, self.rel_visits, self.rel_hits = r["rel"].astype(np.float32), r["visits"], r["hits"]
        else:
            self.rel = self.rel_visits = self.rel_hits = None

    def frame_path(self, kf):
        f = self.kf_file[kf]
        if f is None:
            return None
        return self.own_frames / f if self.own_frames else common.RECORDINGS / self.kf_rec[kf] / f

    def lens(self, kf):
        """(K, D) for one keyframe: its own if the map has a lens per keyframe."""
        if self.kf_K is not None:
            return self.kf_K[kf].astype(np.float64), self.kf_D[kf].astype(np.float64)
        return self.K, self.D

    def _colours(self):
        """Mean RGB of a 3x3 patch at each landmark's observations; cached."""
        cache = MAPS / self.name / "colours.npy"
        if cache.exists():
            return np.load(cache)
        acc = np.zeros((len(self.P), 3)); cnt = np.zeros(len(self.P))
        for kf in range(len(self.kf_p)):
            o = self.kf_obs[self.kf_starts[kf]:self.kf_starts[kf + 1]]
            p = self.frame_path(kf)
            img = cv2.imread(str(p)) if p is not None and len(o) else None
            if img is None:
                continue
            if common.rb_swapped(self.kf_rec[kf]):
                img = img[:, :, ::-1]
            img = cv2.blur(img, (3, 3))
            xy = np.clip(np.round(self.obs_px[o]).astype(int), 0, [img.shape[1] - 1, img.shape[0] - 1])
            np.add.at(acc, self.obs_lm[o], img[xy[:, 1], xy[:, 0], ::-1])
            np.add.at(cnt, self.obs_lm[o], 1)
        col = (acc / np.maximum(cnt, 1)[:, None]).clip(0, 255).astype(np.uint8)
        np.save(cache, col)
        return col


@lru_cache(maxsize=2)
def get_map(name):
    if name not in list_maps():
        abort(404)
    with _lock:
        return Map(name)


def _map():
    return get_map(request.args.get("map") or list_maps()[0])


@app.context_processor
def inject_urls():
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": service_url(browser_host, "manager") + "/",
        # the shared header's status badges - see shared/web/static/sysstatus.js
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",
    }


@app.route("/api/maps")
def api_maps():
    return jsonify(list_maps())


@app.route("/api/info")
def api_info():
    """A map's info.json: when and how it was made, step by step, and its comment."""
    name = request.args.get("map") or ""
    if name not in list_maps():
        abort(404)
    info = common.read_info(name)
    info["files"] = sorted(p.name for p in (MAPS / name).iterdir() if p.is_file())
    info["recordings"] = _map_recordings_camera(name)
    return jsonify(info)


def _map_recordings_camera(name):
    """Camera settings and exposure/gain of the recordings a map's keyframes
    came from (its kf_rec), for the info dialog; [] if the map has none."""
    try:
        with np.load(MAPS / name / "map.npz") as m:
            recs = sorted(set(m["kf_rec"].tolist())) if "kf_rec" in m.files else []
    except (OSError, ValueError):
        return []
    return [common.recording_camera(r) for r in recs]


@app.route("/api/info/comment", methods=["POST"])
def api_info_comment():
    body = request.get_json(silent=True) or {}
    name = body.get("map") or ""
    if name not in list_maps():
        abort(404)
    with _lock:
        info = common.read_info(name)
        info["comment"] = str(body.get("comment", ""))[:4000]
        common.write_info(name, info)
    return jsonify(ok=True)


@app.route("/api/map")
def api_map():
    m = _map()
    fwd = m.kf_R_nC[:, :, 2]                       # camera z axis in NED
    return jsonify(name=m.name, n=len(m.P), n_kf=len(m.kf_p), centre=m.centre.tolist(),
                   cams=(m.kf_p - m.centre).round(3).tolist(), fwd=fwd.round(3).tolist(),
                   kf_rec=list(map(str, m.kf_rec)), has_reliability=m.rel is not None,
                   cams_ins=None if m.kf_p_ins is None else (m.kf_p_ins - m.centre).round(3).tolist())


def _bin(arr):
    return Response(np.ascontiguousarray(arr).tobytes(), mimetype="application/octet-stream")


@app.route("/api/points.bin")
def api_points():
    m = _map()
    return _bin((m.P - m.centre).astype(np.float32))


@app.route("/api/colours.bin")
def api_colours():
    return _bin(_map().colours)


@app.route("/api/attrs.bin")
def api_attrs():
    """Per landmark: sigma_max (m), n_obs, tri angle (deg) as float32 triples."""
    m = _map()
    return _bin(np.c_[m.sigma, m.n_obs, m.tri].astype(np.float32))


@app.route("/api/reliability.bin")
def api_reliability():
    """Per landmark reliability (float32, 0-1, NaN = never tested); 404 if the map has none."""
    m = _map()
    if m.rel is None:
        abort(404)
    return _bin(m.rel)


@app.route("/api/landmark/<int:i>")
def api_landmark(i):
    m = _map()
    if not 0 <= i < len(m.P):
        abort(404)
    o = np.arange(m.starts[i], m.starts[i + 1])
    obs = [{"kf": int(m.obs_kf[j]), "px": m.obs_px[j].round(1).tolist(), "octave": int(m.obs_oct[j]),
            "err_px": round(float(m.obs_err[j]), 2), "rec": str(m.kf_rec[m.obs_kf[j]]),
            "range_m": round(float(np.linalg.norm(m.P[i] - m.kf_p[m.obs_kf[j]])), 2)} for j in o]
    obs.sort(key=lambda r: m.kf_t[r["kf"]])
    return jsonify(i=i, point=(m.P[i] - m.centre).round(3).tolist(), sigma_max=round(float(m.sigma[i]), 3),
                   tri_angle=round(float(m.tri[i]), 1), n_obs=int(m.n_obs[i]), obs=obs,
                   reliability=None if m.rel is None or not np.isfinite(m.rel[i]) else
                   {"score": float(f"{m.rel[i]:.3g}"), "hits": round(float(m.rel_hits[i]), 1), "visits": int(m.rel_visits[i])})


@app.route("/api/frame/<int:kf>.jpg")
def api_frame(kf):
    m = _map()
    p = m.frame_path(kf) if 0 <= kf < len(m.kf_p) else None
    if p is None or not p.exists():
        abort(404)
    w = request.args.get("w", type=int)
    swapped = common.rb_swapped(m.kf_rec[kf])
    if not w and not swapped:
        return Response(p.read_bytes(), mimetype="image/jpeg")
    img = cv2.imread(str(p))
    if swapped:                                   # recorded before the recorder's colour fix
        img = np.ascontiguousarray(img[:, :, ::-1])
    if w:
        img = cv2.resize(img, (w, int(w * img.shape[0] / img.shape[1])), interpolation=cv2.INTER_AREA)
    return Response(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(), mimetype="image/jpeg")


@app.route("/api/frame/<int:kf>/overlay")
def api_overlay(kf):
    """For ORB maps, ORB features found in this image now (masked as when
    mapping); the map observations made from it; and every landmark in
    view projected with the keyframe's pose - the INS's for ORB maps,
    COLMAP's (aligned to the INS) for COLMAP maps. The legend's wording
    comes with it, as it depends on the map."""
    m = _map()
    p = m.frame_path(kf) if 0 <= kf < len(m.kf_p) else None
    if p is None or not p.exists():
        abort(404)
    g = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
    R_nC = m.kf_R_nC[kf]
    K, D = m.lens(kf)
    H_img, W_img = g.shape
    feats = None
    if m.detector == "orb":
        kp, octv, _ = common.orb_features(m.orb, g, common.horizon_mask(g.shape, R_nC, K, D), m.orb_scale, compute=False)
        feats = [[round(float(x), 1), round(float(y), 1), int(o)] for (x, y), o in zip(kp, octv)]
    o = m.kf_obs[m.kf_starts[kf]:m.kf_starts[kf + 1]]
    Xc = (m.P - m.kf_p[kf]) @ R_nC              # landmarks in camera axes
    front = common.in_view_cone(Xc, common.view_limits(K, D, W_img, H_img)) & (np.linalg.norm(Xc, axis=1) < PROJECT_MAX_RANGE_M)
    idx = np.where(front)[0]
    uv = cv2.projectPoints(Xc[idx], np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2) if len(idx) else np.zeros((0, 2))
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < W_img) & (uv[:, 1] >= 0) & (uv[:, 1] < H_img)
    proj = {int(i): uv[k].round(1).tolist() for k, (i, ok) in enumerate(zip(idx, inside)) if ok}
    observed = [{"lm": int(m.obs_lm[j]), "px": m.obs_px[j].round(1).tolist(), "err_px": round(float(m.obs_err[j]), 2),
                 "proj": proj.get(int(m.obs_lm[j]))} for j in o]
    seen = {r["lm"] for r in observed}
    others = [[i, *xy] for i, xy in proj.items() if i not in seen]
    n = m.kf_rec[kf]
    det = {"orb": "ORB", "sift": "SIFT", "xfeat": "XFeat"}.get(m.detector, m.detector)
    return jsonify(kf=kf, rec=str(n), file=m.kf_file[kf], features=feats, observed=observed, projected_only=others,
                   detector=det, observation_label=f"map observation ({det})",
                   projection_label="landmark projected by INS" if m.detector == "orb"
                   else "landmark projected with COLMAP's camera pose")


# --- Capture grid page: plan and save a vision capture job (capture_grid.py) ---
_cfg = load_config()["services"]
NAVIGATE_PATHS_DIR = HERE.parent / _cfg["navigate"]["paths_dir"]
NAVIGATE_URL = peer_url("navigate")   # server-to-server, as aruco does
JOBS_URL = peer_url("jobs")


def boundary_names():
    """navigate's saved paths, newest first (as the Bore-sight page), without the grid's own legs."""
    files = sorted(NAVIGATE_PATHS_DIR.glob("*.yaml"), key=lambda f: f.stat().st_mtime, reverse=True)
    return [f.stem for f in files if not f.stem.startswith(capture_grid.JOB_PREFIX + " ")]


def _grid_plan(body):
    name = str(body.get("boundary", ""))
    if name not in boundary_names():
        abort(404)
    pts = yaml.safe_load((NAVIGATE_PATHS_DIR / f"{name}.yaml").read_text())
    fe = body.get("first_edge")
    return capture_grid.plan(name, pts, float(body.get("spacing", 0.5)), float(body.get("speed", 0.3)),
                             int(body.get("step_deg", 45)), None if fe in (None, "") else int(fe))


def _job_running(job):
    """Refuse to rewrite a job (or its legs) while jobs is running it, or
    while it's stopped part-way with a resume point (resuming a rewritten
    job would start at the wrong leg)."""
    st = requests.get(f"{JOBS_URL}/control/status", timeout=5).json()
    return st.get("job_name") == job and (st.get("state") == "running" or bool(st.get("resume_point")))


def _old_legs(boundary):
    prefix = capture_grid.job_name(boundary) + " leg "
    listed = requests.get(f"{NAVIGATE_URL}/api/paths", timeout=10).json()
    return [e["name"] for e in listed if e["name"].startswith(prefix)]


@app.route("/api/grid/plan", methods=["POST"])
def api_grid_plan():
    r = _grid_plan(request.get_json(force=True))
    r.pop("leg_paths", None); r.pop("steps", None)
    return jsonify(r)


@app.route("/api/grid/save", methods=["POST"])
def api_grid_save():
    r = _grid_plan(request.get_json(force=True))
    if not r["ok"]:
        return jsonify(ok=False, error="; ".join(r["problems"])), 400
    if _job_running(r["job"]):
        return jsonify(ok=False, error=f"'{r['job']}' is running or waiting to resume - stop or finish it before saving over it"), 409
    keep = {name for name, _ in r["leg_paths"]}
    removed = 0
    for name in _old_legs(r["boundary"]):               # legs from an earlier, longer plan
        if name not in keep:
            requests.delete(f"{NAVIGATE_URL}/api/paths/{name}", timeout=10).raise_for_status()
            removed += 1
    for name, pts in r["leg_paths"]:
        requests.post(f"{NAVIGATE_URL}/api/paths/{name}", json={"points": pts}, timeout=10).raise_for_status()
    requests.post(f"{JOBS_URL}/api/jobs/{r['job']}", json={"steps": r["steps"]}, timeout=10).raise_for_status()
    return jsonify(ok=True, job=r["job"], legs=len(r["leg_paths"]), removed_old_legs=removed)


@app.route("/api/grid/delete", methods=["POST"])
def api_grid_delete():
    name = str(request.get_json(force=True).get("boundary", ""))
    job = capture_grid.job_name(name)
    if _job_running(job):
        return jsonify(ok=False, error=f"'{job}' is running or waiting to resume - stop or finish it first"), 409
    r = requests.delete(f"{JOBS_URL}/api/jobs/{job}", timeout=10)   # job first: never a job without its legs
    if r.status_code != 404:
        r.raise_for_status()
    legs = _old_legs(name)
    for leg in legs:
        requests.delete(f"{NAVIGATE_URL}/api/paths/{leg}", timeout=10).raise_for_status()
    return jsonify(ok=True, job_removed=r.status_code != 404, legs_removed=len(legs))


register_pages(app, PAGES_DIR, index_slug="map", context_providers={
    "map": lambda: {"maps": list_maps()},
    "capture": lambda: {"boundaries": boundary_names(), "steps_deg": capture_grid.STEPS_DEG},
    "live": lambda: {"maps": [n for n in list_maps() if "xfeat" in n],   # live needs an XFeat map
                     "default_map": LIVE_DEFAULT_MAP}})



# --- Live localisation -> GAD (live.py): off until started ---
LIVE_DEFAULT_MAP = "area1_colmap4p2fs2-xfeat1024_sfm"   # grid3 + grid7, 2026-12-14 (was grid1_c4p2fns2)
_live = None


def _live_obj():
    global _live
    with _lock:
        if _live is None:
            import live
            _live = live.LiveVision(load_config())
        return _live


@app.get("/api/live")
def api_live():
    return jsonify(_live.status() if _live is not None else {"running": False, "sending": False, "map": None})


@sock.route("/ws/live")
def ws_live(ws):
    """Live status at 2 Hz, for the header's "V" badge (shared sysstatus.js) -
    a websocket because the badge reads it from every service's pages, cross-port."""
    while True:
        ws.send(json.dumps(_live.status() if _live is not None else {"running": False, "sending": False, "map": None}))
        time.sleep(0.5)


@app.post("/api/live")
def api_live_set():
    """{"run": bool, "send": bool, "map": name, "max_sigma": m, "min_interval_s": s} -
    run localises frames, at most one per min_interval_s (default live.MIN_INTERVAL_S,
    0 = every frame it can); send also sends GAD to the xNAV (needs run); max_sigma
    keeps only landmarks with worst-axis sigma below it (default live.MAX_SIGMA_M)."""
    body = request.get_json(silent=True) or {}
    lv = _live_obj()
    who = str(body.get("by") or "User")
    if not body.get("run", True):
        lv.stop()
        events.note("vision-maps", who, "vision positioning off")
        return jsonify(lv.status())
    name = body.get("map") or LIVE_DEFAULT_MAP
    d = MAPS / name
    if not (d / "map.npz").exists():
        abort(404)
    try:
        lv.start(d, bool(body.get("send", False)), body.get("max_sigma"), body.get("min_interval_s"))
    except ValueError as e:
        return jsonify({"error": str(e)}), 400
    events.note("vision-maps", who, f"vision positioning on, map '{name}'"
                + (", sending to the xNAV" if body.get("send") else ", not sending to the xNAV"))
    return jsonify(lv.status())

@app.get("/api/live/history")
def api_live_history():
    """Recent per-frame results (wall time t) newer than ?after=, for the Live page chart."""
    if _live is None:
        return jsonify([])
    return jsonify(_live.history(request.args.get("after", 0.0, type=float)))


@app.get("/api/live/frame.jpg")
def api_live_frame():
    """The latest live frame with its inliers (green) and other matches (red)."""
    jpg = _live.view_jpeg() if _live is not None else None
    if jpg is None:
        abort(404)
    return Response(jpg, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


def _draw_missing_map_layers():
    """Background images for viewer's Map page (map_layer.py), for maps that
    don't have one yet - its own low-priority thread, never in a request."""
    try:
        os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)
        import map_layer
        map_layer.render_missing()
    except Exception:  # noqa: BLE001
        logging.exception("[vision-maps] Drawing map layers failed")


if __name__ == "__main__":
    cfg = load_config()["services"]["vision-maps"]
    threading.Thread(target=_draw_missing_map_layers, daemon=True).start()
    events.start()
    app.run(host=cfg["host"], port=cfg["port"], threaded=True)
