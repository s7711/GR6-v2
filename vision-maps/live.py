"""Live vision localisation: each new camera frame is located against a
landmark map (orb_map/localise.py's locate(), the same code the replays
use) and, when switched on, sent to the xNAV as GAD position + heading.

Off until started (POST /api/live) - XFeat takes ~0.2 s of CPU per frame on hassel; frames are processed at most every MIN_INTERVAL_S (2 Hz by default since 2026-12-18).
Position covariance (since 2026-12-18, Ben chose "lm10_f3", then K 20, from the
2026-12-15 overnight replay sweep): each frame's own PnP pose covariance
with the map's landmark covariances (localise.pose_covariance), times
COV_K^2 (the raw value is ~10x too small: map errors are correlated
between landmarks, the formula takes them as independent), plus
COV_FLOOR_M^2 per axis. Full 3 x 3, so a frame's ellipse keeps its shape.
Replays: grid10 median 4.9 cm / worst 44 cm, against 6.4 / 148 with the
old isotropic 15 cm x max(1, LOW_INLIERS_REF / inliers) - still used as
a fallback when the covariance can't be computed, and for the gate.
Heading sd 10 deg (effectively off until the camera boresight is done); no roll/pitch (Ben: non-white attitude errors
corrupt the accelerometer biases - same rule as aruco). A fix is not sent
if it has fewer than MIN_SEND_INLIERS inliers or is further than GATE_SD
of its own sd (and never more than GATE_M) from the INS's own position -
the INS still has GNSS for now, so a big disagreement is a vision
failure. 2026-12-12: with a fixed 2 m gate, three 0.6-1.5 m fixes (at
0.15-0.3 m sd, 76-207 inliers) were sent and the xNAV took them - each
pulled the INS off and showed up as a GNSS disagreement a second later. GAD streams 140 (position) and 141
(heading) - the xNAV's mobile.cfg needs -gad_on140 and -gad_on141.

The INS pose at the frame's exposure (NavBuffer, as the recorder) only
picks the landmarks that should be in view; the pose itself is vision's.
Every frame's result goes to data/logs/ (hourly jsonl, so the viewer finds it;
data/logs/live/ before 2026-12-15) with flat dN/dE/dD/dHdg (vision - INS) for
plotting. The Live page (pages/live.html) shows the latest frame with its
inliers, those differences and the frame rate.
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
import oxts_sdk

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "orb_map"))
sys.path.insert(0, str(HERE.parent / "oxts-nav"))
import common  # noqa: E402
from localise import PX_SIGMA_KEYPOINT, XFeatFrames, locate, pose_covariance  # noqa: E402
from ncomrx import machine_time_to_gps  # noqa: E402
from shared.feed_client import FeedClient  # noqa: E402
from shared.frame_ipc import FrameReader  # noqa: E402
from shared.frame_remote import RemoteFrameReader  # noqa: E402
from shared.machines import peer_url, runs_here  # noqa: E402
from shared.nav_buffer import NavBuffer  # noqa: E402
from shared.rotating_jsonl_log import RotatingJsonlLog  # noqa: E402
from xfeat_onnx import XFeatOnnx  # noqa: E402

W, H = 640, 480
ONNX_MODEL = common.DATA / "models" / "xfeat_640_int8.onnx"
THREADS = 3                 # leaves a core for the other services
MAX_SIGMA_M = 0.10          # use only landmarks whose worst-axis sigma is below this (as localise.py --max-sigma):
                            # halves area1's candidates and matching time, same gaps on held-out grid8/9 (2026-12-15)
POSITION_STREAM_ID = 140
HEADING_STREAM_ID = 141
POSITION_SD_M = 0.15
LOW_INLIERS_REF = 150       # sd x max(1, this / inliers)
COV_K = 20.0                # pose covariance x COV_K^2 - see the docstring (10 until 2026-12-18 midday: Ben, from the xNAV's vision innovations - the errors are heavy-tailed, so more fixes at a larger sd)
COV_FLOOR_M = 0.03          # ...plus this^2 per axis
HEADING_SD_DEG = 10.0  # default for config gad_heading_sd_deg (vision-maps section). 261212: vision heading read 2.4 deg below the INS from 261212 (0.3 deg on 261211), cause unknown - keep it loose
ALIGNMENT_VAR = [0.01, 0.01, 0.01]   # hpr_ib is the configured mounting; camera mounting is calibrated
LEVER_ARM_VAR = [1e-4, 1e-4, 1e-4]
MIN_SEND_INLIERS = 30
GATE_SD = 3.0               # don't send a fix further than this many of its own sd from the INS
GATE_M = 2.0                # ...or than this, whatever its sd
CAMERA_STALE_S = 5.0        # no new frame for this long: reattach (camera restarted) - as recorder/aruco
NAV_POLL_HZ = 50            # as the recorder: faster than the nav feed, so NavBuffer misses nothing
NAV_WAIT_S = 0.5            # a frame newer than the newest nav waits this long for nav to bracket it
LOG_DIR = common.DATA / "logs"   # the viewer reads <service>/data/logs/*.jsonl (not subfolders)
HISTORY_LEN = 1500              # frames kept in memory for the Live page chart (~5 min at 5 Hz)
RATE_WINDOW_S = 10.0            # frame rate and median time over this many seconds
MIN_INTERVAL_S = 0.5            # process a frame only this long after the last processed one (camera time):
                                # 2 Hz, i.e. every 3rd frame at 5 fps (Ben, 2026-12-18 - save CPU if 4 Hz isn't
                                # needed). Per run: POST /api/live "min_interval_s" (0 = every frame it can)
INTERVAL_SLACK_S = 0.02         # frame timestamps jitter; don't let 0.49 s skip a frame


def _position_sd(inliers):
    return POSITION_SD_M * max(1.0, LOW_INLIERS_REF / max(inliers, 1))


def _position_var(inliers):
    return _position_sd(inliers) ** 2


class LiveVision:
    def __init__(self, cfg):
        services = cfg["services"]
        self.shm_name = services["camera"]["camera_shm_name"]
        # Camera on another machine (vision on hassel): its /ws/frames - see shared/frame_remote.py
        self.frames_url = None if runs_here("camera") else peer_url("camera", "ws") + "/ws/frames"
        self.hpr_ib = tuple(services["oxts-nav"]["hpr_ib"])
        self.lever_i = (common.coords.hpr_to_dcm(*self.hpr_ib) @ common.cfg_d_xc_b).tolist()
        self.nav_client = FeedClient(services["oxts-nav"]["nav_feed_socket"],
                                     default={"nav": {}, "status": {}, "connection": {}})
        self.nav_buffer = NavBuffer()
        self.xnav_ip = cfg["xnav_ip"]
        # GAD heading sd (deg). 261220 replays: ~0.5 deg offset, 0.7 deg minute scatter - but slow, not white,
        # and sent at up to 5 Hz, so a tight value makes the Kalman filter over-trust it. Ben: leave at 10.
        self.heading_sd_deg = float(services.get("vision-maps", {}).get("gad_heading_sd_deg", HEADING_SD_DEG))
        self._gad = None
        self._lock = threading.Lock()
        self._run = threading.Event()
        self._send = False
        self._map_name = None
        self._map = None            # (P, Dm, K, D, xn_lim, top_k, P_cov)
        self._xfeat = None
        self._origin = None
        self._status = {"running": False, "sending": False, "map": None}
        self._log = RotatingJsonlLog(LOG_DIR, 3600, 14)
        self._history = collections.deque(maxlen=HISTORY_LEN)   # compact records for the Live page
        self._last_view = None      # (image, inlier pixels, other match pixels) of the latest frame
        self._max_sigma = MAX_SIGMA_M
        self._min_interval = MIN_INTERVAL_S
        self._started = False

    # --- control ---

    def start(self, map_dir, send, max_sigma=None, min_interval_s=None):
        """Run against map_dir; send GAD if `send`. Uses only landmarks with
        worst-axis sigma below max_sigma (m; default MAX_SIGMA_M). Loads the
        map when the map or max_sigma changes. Processes a frame at most every
        min_interval_s (default MIN_INTERVAL_S; 0 = every frame it can)."""
        map_dir = Path(map_dir)
        max_sigma = float(max_sigma) if max_sigma else MAX_SIGMA_M
        with self._lock:
            if self._map_name != map_dir.name or self._max_sigma != max_sigma:
                m = np.load(map_dir / "map.npz")
                if "xfeat_des" not in m.files:
                    raise ValueError(f"{map_dir.name} is not an XFeat map")
                K, D = common.map_lens(m)
                top_k = int(m["xfeat_top_k"])
                keep = m["sigma_max"] < max_sigma
                self._map = (m["points"][keep], m["xfeat_des"][keep].astype(np.float32), K, D,
                             common.view_limits(K, D, W, H, 40), top_k, m["cov"][keep])
                if self._xfeat is None or self._xfeat.top_k != top_k:
                    self._xfeat = XFeatOnnx(ONNX_MODEL, top_k, THREADS)
                self._map_name, self._max_sigma = map_dir.name, max_sigma
            if self._origin is None:
                self._origin = common.ned_origin()
            self._send = bool(send)
            self._min_interval = MIN_INTERVAL_S if min_interval_s is None else max(0.0, float(min_interval_s))
            self._status.update(running=True, sending=self._send, map=self._map_name, landmarks=int(len(self._map[0])),
                                max_sigma=self._max_sigma, min_interval_s=self._min_interval)
        if not self._started:
            self._started = True
            self.nav_client.start()
            self._log.start()
            threading.Thread(target=self._nav_loop, daemon=True).start()
            threading.Thread(target=self._frame_loop, daemon=True).start()
        self._run.set()

    def stop(self):
        self._run.clear()
        with self._lock:
            self._send = False
            self._status.update(running=False, sending=False)

    def history(self, after=0.0):
        """Compact records (wall time t) newer than `after`, for the Live page chart."""
        with self._lock:
            return [r for r in self._history if r["t"] > after]

    def view_jpeg(self):
        """The latest frame as JPEG with its inliers (green) and other matches (red), or None."""
        with self._lock:
            v = self._last_view
        if v is None:
            return None
        img, inl, other = v
        img = img.copy()
        for x, y in other:
            cv2.circle(img, (int(x), int(y)), 3, (0, 0, 255), 1)
        for x, y in inl:
            cv2.circle(img, (int(x), int(y)), 3, (0, 255, 0), -1)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None

    def status(self):
        with self._lock:
            s = dict(self._status)
            now = time.time()
            recent = [r for r in self._history if r["t"] > now - RATE_WINDOW_S]
        s["rate_hz"] = round(len(recent) / RATE_WINDOW_S, 2)
        s["sent_age_s"] = round(now - s["last_sent_time"], 1) if s.get("last_sent_time") else None
        s["ms_median"] = int(np.median([r["ms"] for r in recent])) if recent else None
        return s

    # --- loops ---

    def _nav_loop(self):
        while True:
            time.sleep(1.0 / NAV_POLL_HZ)
            payload = self.nav_client.latest()
            self.nav_buffer.add(payload.get("nav", {}), payload.get("status", {}),
                                payload.get("connection", {}).get("timeOffset"))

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
                except OSError:   # FileNotFoundError: no shared memory; ConnectionError: no remote camera
                    self._set(error="camera service not running")
                    time.sleep(2.0)
                    continue
            read = reader.read()
            if read is None or read["sequence"] == last_seq:
                if time.monotonic() - last_new > CAMERA_STALE_S:
                    logging.info("[vision live] No new camera frame for 5 s - reattaching")
                    try:
                        reader.close()
                    except (BufferError, ValueError):
                        pass
                    reader = None
                time.sleep(0.02)
                continue
            last_seq, last_new = read["sequence"], time.monotonic()
            if last_done_t is not None and 0 <= read["timestamp"] - last_done_t < self._min_interval - INTERVAL_SLACK_S:
                continue          # rate limit - see MIN_INTERVAL_S
            last_done_t = read["timestamp"]
            try:
                self._one(read)
            except Exception:  # noqa: BLE001 - one bad frame mustn't end the loop
                logging.exception("[vision live] frame failed")

    def _time_offset(self):
        return self.nav_client.latest().get("connection", {}).get("timeOffset")

    # --- one frame ---

    def _nav_at(self, t):
        deadline = time.monotonic() + NAV_WAIT_S
        while True:
            nav = self.nav_buffer.at(t)
            if nav is not None or self.nav_buffer.newest() > t or time.monotonic() > deadline:
                return nav
            time.sleep(0.02)

    def _one(self, read):
        t0 = time.perf_counter()
        t = read["timestamp"]
        img = read["frame"]
        if img.shape[:2] != (H, W):
            img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)   # as the recorder's saved frames
        nav = self._nav_at(t)
        conn = self.nav_client.latest().get("connection", {})
        gps = machine_time_to_gps(t, conn.get("timeOffset"))
        rec = {"t_cam": t, "gps": list(gps) if gps else None, "seq": read["sequence"], "ok": False, "sent": False}
        if nav is None or gps is None:
            rec["reason"] = "no nav" if nav is None else "no GPS time"
            return self._finish(rec, t0)
        with self._lock:
            P, Dm, K, D, xn_lim, _, P_cov = self._map
            xfeat, (lat0, lon0), send = self._xfeat, self._origin, self._send
        p_ins, R_nC = common.camera_pose(nav, lat0, lon0)
        kp, des = xfeat.detect_and_compute(img)
        rec["features_ms"] = round(1000 * (time.perf_counter() - t0))
        if des is None or len(kp) < 12:
            rec["reason"] = "few features"
            return self._finish(rec, t0)
        res = locate(kp, P, K, D, xn_lim, p_ins, R_nC,
                     lambda idx, uv, Xc: [(q, idx[j]) for q, j in XFeatFrames.match(des, Dm[idx])], W=W, H=H)
        rec.update({k: res[k] for k in ("candidates", "matches", "inliers") if k in res})
        if res.get("mm"):
            inl = set(res["inl"].tolist())
            q_in = [q for i, (q, _) in enumerate(res["mm"]) if i in inl]
            q_out = [q for i, (q, _) in enumerate(res["mm"]) if i not in inl]
            view = (img, kp[q_in].tolist(), kp[q_out].tolist())
        else:
            view = (img, [], [])
        with self._lock:
            self._last_view = view
        if not res["ok"]:
            rec["reason"] = "no pose"
            return self._finish(rec, t0)
        p = res["p"]
        d = p - p_ins
        rec.update(ok=True, ned=p.round(4).tolist(), hpr=[round(x, 3) for x in res["hpr"]],
                   ins_ned=p_ins.round(4).tolist(), ins_hpr=[nav["Heading"], nav["Pitch"], nav["Roll"]],
                   dN=round(float(d[0]), 4), dE=round(float(d[1]), 4), dD=round(float(d[2]), 4),
                   d_horiz=round(float(math.hypot(d[0], d[1])), 4),
                   d_heading=round(float((res["hpr"][0] - nav["Heading"] + 180) % 360 - 180), 3))
        rec["dHdg"] = rec["d_heading"]
        if res["inliers"] < MIN_SEND_INLIERS:
            rec["reason"] = "few inliers"
        elif rec["d_horiz"] > min(GATE_M, GATE_SD * _position_sd(res["inliers"])):
            rec["reason"] = "far from INS"
        elif send:
            C = self._position_cov(res, K, P_cov)
            rec["cov_from_pose"] = C is not None
            if C is None:
                C = np.eye(3) * _position_var(res["inliers"])
            self._send_gad(p, res["hpr"][0], C, gps, lat0, lon0)
            rec["sent"] = True
            rec["sd"] = round(math.sqrt((C[0, 0] + C[1, 1]) / 2), 3)   # horizontal, rms of N and E
            rec["cov"] = C.round(6).tolist()
        return self._finish(rec, t0)

    @staticmethod
    def _position_cov(res, K, P_cov):
        """3 x 3 position covariance (m^2, map NED) to send, or None - see the docstring."""
        inl = res["inl"]
        lm = [int(res["mm"][i][1]) for i in inl]
        cov, _ = pose_covariance(res["X"][inl], res["xn"][inl], res["R_Cn"], res["p"], K[0, 0], P_cov[lm],
                                 px_sigma=PX_SIGMA_KEYPOINT)
        if cov is None:
            return None
        return COV_K ** 2 * cov[:3, :3] + COV_FLOOR_M ** 2 * np.eye(3)

    def _send_gad(self, p, heading, C, gps, lat0, lon0):
        if self._gad is None:
            self._gad = oxts_sdk.GadHandler()
            self._gad.set_encoder_to_bin()
            self._gad.set_output_mode_to_udp(self.xnav_ip)
        lat, lon, alt = common.ned_to_geodetic(p, lat0, lon0)
        gp = oxts_sdk.GadPosition(POSITION_STREAM_ID)
        gp.pos_geodetic = [math.degrees(lat), math.degrees(lon), alt]
        gp.pos_geodetic_var = [C[0, 0], C[1, 1], C[2, 2], C[0, 1], C[0, 2], C[1, 2]]   # N E D, NE ND ED (as the replays' .gad)
        gp.time_gps = [int(gps[0]), float(gps[1])]
        gp.aiding_lever_arm_fixed = self.lever_i
        gp.aiding_lever_arm_var = LEVER_ARM_VAR
        self._gad.send_packet(gp)
        gh = oxts_sdk.GadHeading(HEADING_STREAM_ID)
        gh.heading = heading % 360.0
        gh.heading_var = self.heading_sd_deg ** 2
        gh.time_gps = [int(gps[0]), float(gps[1])]
        gh.aiding_alignment_fixed = list(self.hpr_ib)
        gh.aiding_alignment_var = ALIGNMENT_VAR
        self._gad.send_packet(gh)

    def _finish(self, rec, t0):
        rec["ms"] = round(1000 * (time.perf_counter() - t0))
        self._log.append(rec)
        compact = {k: rec.get(k) for k in ("ok", "sent", "inliers", "dN", "dE", "dD", "dHdg", "ms")}
        compact["t"] = time.time()
        with self._lock:
            self._history.append(compact)
            s = self._status
            s["frames"] = s.get("frames", 0) + 1
            s["solved"] = s.get("solved", 0) + int(rec["ok"])
            s["sent_count"] = s.get("sent_count", 0) + int(rec["sent"])
            s["last"] = {k: rec.get(k) for k in ("ok", "sent", "reason", "inliers", "candidates", "d_horiz", "d_heading", "ms", "sd")}
            s["last_time"] = time.time()
            if rec["sent"]:
                s["last_sent_time"] = s["last_time"]   # for the header's "V" badge
            s.pop("error", None)

    def _set(self, **kw):
        with self._lock:
            self._status.update(kw)
