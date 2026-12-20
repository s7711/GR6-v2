"""Live obstacle grid: each new camera frame is paired with an earlier one
the robot has moved far enough from, heights above the ground come from
the pair (height.py) - or, with LINKS > 0, from every frame each point can
be followed back to through the last LINKS pairs (multiframe.py, a longer
baseline for the same flow) - and they vote into a rolling world-frame grid
around the robot (grid.py). Observe only: nothing reads the grid yet
except the Live page and the log.

Runs from service start (DIS flow takes ~0.19 s of one core per pair on
a Pi 5); a pair at most every MIN_INTERVAL_S of camera time. Each pair's
summary goes to data/logs/ (hourly jsonl, so the viewer finds it).
"""
import collections
import logging
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "aruco"))
import coords  # noqa: E402
import grid as G  # noqa: E402
import height as Hm  # noqa: E402
import multiframe as MF  # noqa: E402
from shared.feed_client import FeedClient  # noqa: E402
from shared.frame_ipc import FrameReader  # noqa: E402
from shared.frame_remote import RemoteFrameReader  # noqa: E402
from shared.machines import peer_url, runs_here  # noqa: E402
from shared.nav_buffer import NavBuffer  # noqa: E402
from shared.rotating_jsonl_log import RotatingJsonlLog  # noqa: E402
from shared.layers import Layer  # noqa: E402 - map layers, see viewer/viewer-prd.md

W, H = 640, 480
R_EARTH = 6378137.0
CAL_FILE = HERE.parent / "shared/camera-cal.yaml"   # the active calibration (camera/calibration.py ACTIVE_CAL_PATH)
CAL_SESSIONS = HERE.parent / "camera/data"           # cal_<stamp>/calibration.yaml, if none is active
GROUND_Z_B = Hm.GROUND_Z_B
MIN_INTERVAL_S = 0.4        # at most one pair per this much camera time
INTERVAL_SLACK_S = 0.02
MIN_BASELINE_M = 0.04       # pair a frame with the newest earlier one at least this far away...
MAX_PAIR_AGE_S = 1.2        # ...and no older than this
FRAME_KEEP_S = 1.5
CORRIDOR_HALF_M = 0.25      # "nearest obstacle ahead": within this of the robot's centre line
NEAR_M = 1.2                # ahead()'s "near" cells: within this of the IMU (navigate's turn check needs ~0.7)
CAMERA_STALE_S = 5.0
NAV_POLL_HZ = 50
NAV_WAIT_S = 0.5
LINKS = MF.MAX_LINKS        # multi-frame triangulation over this many pairs; 0 = each pair alone
CV_THREADS = 2              # leaves cores for vision and the rest
LOG_DIR = HERE / "data" / "logs"
LAYER_EVERY_S = 10.0          # obstacles map layer: append cells seen since the last write, at most this often
RATE_WINDOW_S = 10.0


def cal_path():
    """The active calibration, else the newest finished calibration session."""
    if CAL_FILE.exists():
        return CAL_FILE
    sessions = sorted(CAL_SESSIONS.glob("cal_*/calibration.yaml"))
    if not sessions:
        raise FileNotFoundError(f"no camera calibration: {CAL_FILE} missing and none in {CAL_SESSIONS}")
    return sessions[-1]


def load_cal(path=None, width=W):
    path = path or cal_path()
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


class Poses:
    """INS nav -> IMU and camera poses in a flat NED frame around an origin."""

    def __init__(self, hpr_cb, d_xc_b):
        self.C_bc = coords.hpr_to_dcm(*hpr_cb).T @ coords.C_Cc.T
        self.d_xc_b = np.asarray(d_xc_b, float)
        self.origin = None

    def imu(self, nav):
        if self.origin is None:
            self.origin = (nav["Lat"], nav["Lon"])
        lat0, lon0 = self.origin
        p = np.array([(nav["Lat"] - lat0) * R_EARTH, (nav["Lon"] - lon0) * R_EARTH * math.cos(lat0), -nav["Alt"]])
        return p, coords.hpr_to_dcm(nav["Heading"], nav["Pitch"], nav["Roll"])

    def camera(self, p_imu, C_nb):
        return p_imu + C_nb @ self.d_xc_b, C_nb @ self.C_bc


def nearest_ahead(cells, p, heading_deg, half_width=CORRIDOR_HALF_M):
    """Distance (m) ahead of the IMU to the nearest obstacle cell in the
    robot's corridor, or None."""
    h = math.radians(heading_deg)
    ch, sh = math.cos(h), math.sin(h)
    best = None
    for n, e, st, _ in cells:
        if not st:
            continue
        dn, de = n - p[0], e - p[1]
        fwd, right = dn * ch + de * sh, -dn * sh + de * ch
        if fwd > 0 and abs(right) <= half_width and (best is None or fwd < best):
            best = fwd
    return None if best is None else round(best, 2)


class LiveObstacles:
    def __init__(self, cfg):
        services = cfg["services"]
        cam = services["aruco"]["camera_extrinsics"]      # the camera mounting, as aruco and the recorder use it
        self.poses = Poses(cam["hpr_cb"], cam["d_xc_b"])
        self.shm_name = services["camera"]["camera_shm_name"]
        self.frames_url = None if runs_here("camera") else peer_url("camera", "ws") + "/ws/frames"
        self.nav_client = FeedClient(services["oxts-nav"]["nav_feed_socket"],
                                     default={"nav": {}, "status": {}, "connection": {}})
        self.nav_buffer = NavBuffer()
        self.cal_file = cal_path()
        self.K, self.D = load_cal(self.cal_file)
        self.grid = G.ObstacleGrid()
        self.chain = MF.Chain(max_links=max(LINKS, 1))
        self._frames = collections.deque()     # (t, gray, camera pose)
        self._lock = threading.Lock()
        self._run = threading.Event()
        self._status = {"running": False}
        self._history = collections.deque(maxlen=200)
        self._robot = None                     # (north, east, heading) of the IMU, latest pair
        self._robot_at = None                  # time.time() of that pose, for ahead()'s age
        self._last_view = None                 # (gray B, px, heights, voting mask)
        self._log = RotatingJsonlLog(LOG_DIR, 3600, 14)
        self._started = False
        self._layer = Layer(HERE / "data", "obstacles", title="Obstacles seen", kind="cells", color="#dc3545",
                            cell_m=G.CELL_M, order=40)
        self._layer_at = 0.0                   # time.time() of the last layer write
        self._layer_t = None                   # newest cell update time (frame clock) already written
        cv2.setNumThreads(CV_THREADS)

    # --- control ---

    def start(self):
        if not self._started:
            self._started = True
            self.nav_client.start()
            self._log.start()
            threading.Thread(target=self._nav_loop, daemon=True).start()
            threading.Thread(target=self._frame_loop, daemon=True).start()
        with self._lock:
            self._status.update(running=True)
        self._run.set()

    def stop(self):
        self._run.clear()
        with self._lock:
            self._status.update(running=False)
            self._frames.clear()
            self.chain.clear()

    def clear(self):
        with self._lock:
            self.grid.clear()

    def status(self):
        with self._lock:
            s = dict(self._status)
            now = time.time()
            recent = [r for r in self._history if r["t"] > now - RATE_WINDOW_S]
        s["calibration"] = str(self.cal_file.relative_to(HERE.parent))
        s["rate_hz"] = round(len(recent) / RATE_WINDOW_S, 2)
        s["ms_median"] = int(np.median([r["ms"] for r in recent])) if recent else None
        return s

    def snapshot(self):
        """Robot pose and grid cells relative to the robot, for the page:
        {"robot": {"heading"}, "cells": [[north_cm, east_cm, state, height_cm], ...], "ahead_m"}."""
        with self._lock:
            robot = self._robot
            cells = self.grid.snapshot() if robot else []
        if robot is None:
            return {"robot": None, "cells": []}
        n0, e0, hdg = robot
        out = [[round((n - n0) * 100), round((e - e0) * 100), st, round(hm * 100)] for n, e, st, hm in cells]
        return {"robot": {"heading": round(hdg, 1)}, "cell_cm": round(G.CELL_M * 100),
                "cells": out, "ahead_m": nearest_ahead(cells, (n0, e0), hdg)}

    def ahead(self):
        """Nearest obstacle cell ahead of the robot, for navigate's obstacle
        stop: {"ahead_m": m or None, "near": [[north, east] (m) of each
        obstacle cell within NEAR_M, relative to the IMU] - for its turn
        check - and "age_s": age of the robot pose it's
        measured from, or None}. The pose updates every frame, moving or
        not, so a stale age means this service has stopped, not the robot."""
        with self._lock:
            robot, at = self._robot, self._robot_at
            cells = self.grid.snapshot() if robot else []
        if robot is None:
            return {"ahead_m": None, "near": [], "age_s": None}
        n0, e0 = robot[:2]
        near = [[round(n - n0, 3), round(e - e0, 3)] for n, e, st, _ in cells
                if st and (n - n0) ** 2 + (e - e0) ** 2 <= NEAR_M ** 2]
        return {"ahead_m": nearest_ahead(cells, robot[:2], robot[2]), "near": near, "age_s": round(time.time() - at, 2)}

    def view_jpeg(self):
        with self._lock:
            v = self._last_view
        if v is None:
            return None
        gray, px, h, vote = v
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for (u, vv), hh, ok in zip(px, h, vote):
            if ok:
                c = (0, 190, 0) if hh < G.FREE_H_M else (0, 220, 220) if hh < G.OBS_H_M else (0, 0, 255)
                cv2.circle(img, (int(u), int(vv)), 2, c, -1)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        return buf.tobytes() if ok else None

    # --- loops ---

    def _nav_loop(self):
        while True:
            time.sleep(1.0 / NAV_POLL_HZ)
            payload = self.nav_client.latest()
            self.nav_buffer.add(payload.get("nav", {}), payload.get("status", {}),
                                payload.get("connection", {}).get("timeOffset"))

    def _time_offset(self):
        return self.nav_client.latest().get("connection", {}).get("timeOffset")

    def _frame_loop(self):
        reader, last_seq, last_new, last_done_t = None, None, time.monotonic(), None
        while True:
            if not self._run.is_set():
                self._run.wait()
                last_new = time.monotonic()
            if reader is None:
                try:
                    reader = (FrameReader(self.shm_name) if self.frames_url is None else
                              RemoteFrameReader(self.frames_url, self._time_offset))
                    last_new = time.monotonic()
                except OSError:
                    self._set(error="camera service not running")
                    time.sleep(2.0)
                    continue
            read = reader.read()
            if read is None or read["sequence"] == last_seq:
                if time.monotonic() - last_new > CAMERA_STALE_S:
                    logging.info("[obstacles] No new camera frame for 5 s - reattaching")
                    try:
                        reader.close()
                    except (BufferError, ValueError):
                        pass
                    reader = None
                time.sleep(0.02)
                continue
            last_seq, last_new = read["sequence"], time.monotonic()
            if last_done_t is not None and 0 <= read["timestamp"] - last_done_t < MIN_INTERVAL_S - INTERVAL_SLACK_S:
                continue
            last_done_t = read["timestamp"]
            try:
                self._one(read)
            except Exception:  # noqa: BLE001 - one bad frame mustn't end the loop
                logging.exception("[obstacles] frame failed")

    def _nav_at(self, t):
        deadline = time.monotonic() + NAV_WAIT_S
        while True:
            nav = self.nav_buffer.at(t)
            if nav is not None or self.nav_buffer.newest() > t or time.monotonic() > deadline:
                return nav
            time.sleep(0.02)

    # --- one frame ---

    def _one(self, read):
        t0 = time.perf_counter()
        t = read["timestamp"]
        img = read["frame"]
        if img.shape[:2] != (H, W):
            img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)   # as the recorder's saved frames
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        nav = self._nav_at(t)
        if nav is None:
            return self._finish({"reason": "no nav"}, t0)
        p_imu, C_nb = self.poses.imu(nav)
        pose_b = self.poses.camera(p_imu, C_nb)
        with self._lock:
            while self._frames and t - self._frames[0][0] > FRAME_KEEP_S:
                self._frames.popleft()
            pair = None
            for ta, ga, pose_a in reversed(self._frames):
                if t - ta > MAX_PAIR_AGE_S:
                    break
                if np.linalg.norm(pose_b[0] - pose_a[0]) >= MIN_BASELINE_M:
                    pair = (ta, ga, pose_a)
                    break
            self._frames.append((t, gray, pose_b))
            self._robot = (p_imu[0], p_imu[1], nav["Heading"])
            self._robot_at = time.time()
            self.grid.prune(p_imu, nav["Heading"])
        if pair is None:
            return self._finish({"reason": "not moving"}, t0)
        ta, ga, pose_a = pair
        P = Hm.points(ga, gray, pose_a, pose_b, self.K, self.D)
        if LINKS > 0:
            self.chain.add(ta, t, P, pose_a)
            if P["good"]:
                M = self.chain.points(P["px"], pose_b, self.K, self.D)
                P = dict(P, X=M["X"], sigma=M["sigma"], sigma_z=M["sigma_z"], range_m=M["range_m"], n_rays=M["n_rays"])
        h, _, plane, how = Hm.heights(P, p_imu, C_nb, GROUND_Z_B)
        vote = (P["sigma_z"] < G.MAX_SIGMA_M) & (P["range_m"] < G.MAX_RANGE_M) & (P["range_m"] > G.MIN_RANGE_M)
        rec = {"dt": round(t - ta, 3), "baseline": round(float(np.linalg.norm(pose_b[0] - pose_a[0])), 3),
               "flow": len(P["px"]), "fit": round(P["fit"][1], 3), "plane": how,
               "rot_deg": round(float(np.linalg.norm(P["omega_deg"][:3])), 3),
               "dir_deg": round(float(np.linalg.norm(P["omega_deg"][3:])), 2), "used": P["good"]}
        if "n_rays" in P and len(P["n_rays"]):
            rec["links"] = len(self.chain.links)
            rec["rays"] = round(float(np.mean(P["n_rays"][P["n_rays"] > 0])), 2) if (P["n_rays"] > 0).any() else 0
        with self._lock:
            self._last_view = (gray, P["px"], h, vote & P["good"])
            if P["good"]:
                rec["obs_pts"], rec["free_pts"] = self.grid.update(P["X"], h, P["sigma_z"], P["range_m"], t,
                                                                   ground_only=(how == "robot"))
            cells = self.grid.snapshot()
            new = self._new_obstacle_cells() if time.time() - self._layer_at >= LAYER_EVERY_S else None
        if new:
            self._layer.append({"t": time.time(), "points": new})
        rec["cells_obs"] = sum(1 for c in cells if c[2])
        rec["ahead_m"] = nearest_ahead(cells, p_imu, nav["Heading"])
        if not P["good"]:
            rec["reason"] = "pair refused"
        return self._finish(rec, t0)

    def _new_obstacle_cells(self):
        """[[lat, lon, height], ...] (degrees, m) of obstacle cells updated
        since the last layer write - under self._lock. Lat/lon from the grid's
        flat frame around self.poses.origin (radians)."""
        self._layer_at = time.time()
        if self.poses.origin is None:
            return None
        lat0, lon0 = self.poses.origin
        newest = self._layer_t
        out = []
        for (i, j), (L, hmax, t) in self.grid.cells.items():
            if L < G.L_SHOW_OBS or (self._layer_t is not None and t <= self._layer_t):
                continue
            lat = lat0 + (i + 0.5) * G.CELL_M / R_EARTH
            lon = lon0 + (j + 0.5) * G.CELL_M / (R_EARTH * math.cos(lat0))
            out.append([round(math.degrees(lat), 8), round(math.degrees(lon), 8), round(hmax, 2)])
            newest = t if newest is None else max(newest, t)
        self._layer_t = newest
        return out

    def _finish(self, rec, t0):
        rec["ms"] = round(1000 * (time.perf_counter() - t0))
        if rec.get("reason") != "not moving":       # a parked robot would fill the log with nothing
            self._log.append(rec)
        with self._lock:
            if "used" in rec:
                self._history.append({"t": time.time(), "ms": rec["ms"]})
            s = self._status
            s["frames"] = s.get("frames", 0) + 1
            s["pairs"] = s.get("pairs", 0) + int("used" in rec)
            s["used"] = s.get("used", 0) + int(bool(rec.get("used")))
            s["last"] = {k: rec.get(k) for k in ("reason", "used", "fit", "dir_deg", "rot_deg", "plane",
                                                 "obs_pts", "free_pts", "cells_obs", "ahead_m", "ms", "baseline",
                                                 "links", "rays")}
            s["last_time"] = time.time()
            s.pop("error", None)

    def _set(self, **kw):
        with self._lock:
            self._status.update(kw)
