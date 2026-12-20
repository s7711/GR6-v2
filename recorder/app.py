"""GR6-v2 recorder: records drives - camera frames with an interpolated
xNAV pose, drive's feed, what was running, and the raw NCOM - whenever
navigate is driving, or the manual switch is on. See recorder-prd.md.

A one-way consumer of the oxts-nav, drive and navigate feeds, the camera
frames and jobs'/missions' status. It never sends a command to anything.

Built so far: recording, the disk guard, the R badge, and the page's
list with pin / backed-up marks. Not yet: the curator, the album and
expiry - see recorder-prd.md's "Keeping, curating, purging".
"""

import json
import logging
import os
import shutil
import signal
import sys
import threading
import time
from pathlib import Path

import requests
from flask import Flask, abort, jsonify, request
from flask_sock import Sock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared.machines import peer_url  # noqa: E402 - see shared/machines.py
from shared.feed_client import FeedClient  # noqa: E402
from shared.frame_ipc import FrameReader  # noqa: E402
from shared.nav_buffer import NavBuffer  # noqa: E402
from shared.queued_writer import QueuedWriter  # noqa: E402
from shared.web import register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402
import track_layer  # noqa: E402 - driven tracks for viewer's Map page

sys.path.append(str(Path(__file__).resolve().parent.parent / "camera"))  # appended: camera has its own app.py
import calibrations  # noqa: E402

import frames  # noqa: E402
import ncom_copy  # noqa: E402
import recording  # noqa: E402
from timebase import mono_to_gps_s, stamp  # noqa: E402
from trigger import RecordingTrigger, navigate_active  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parent.parent
PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"

cfg = load_config()
service_cfg = cfg["services"]["recorder"]
oxtsnav_cfg = cfg["services"]["oxts-nav"]
drive_cfg = cfg["services"]["drive"]
navigate_cfg = cfg["services"]["navigate"]
camera_cfg = cfg["services"]["camera"]
aruco_cfg = cfg["services"]["aruco"]

DATA_DIR = REPO_ROOT / service_cfg["data_dir"]
RECORDINGS_DIR = DATA_DIR / "recordings"
tracks = track_layer.layer(DATA_DIR)
RAW_NCOM_DIR = REPO_ROOT / "oxts-nav" / "data" / "raw-logs"
CAMERA_CAL_DIR = REPO_ROOT / "camera" / "data"
CAMERA_ACTIVE_CAL = REPO_ROOT / "shared" / "camera-cal.yaml"
JOBS_STATUS_URL = peer_url("jobs") + "/control/status"
CAMERA_SETTINGS_URL = peer_url("camera") + "/settings"
MISSIONS_STATUS_URL = peer_url("missions") + "/control/status"

TICK_HZ = 20                # drive's feed rate - every drive sample gets its row
NAV_POLL_HZ = 50            # faster than the 20 Hz nav feed, so NavBuffer misses no sample
STATUS_POLL_S = 1.0         # jobs/missions status, while recording
DISK_CHECK_S = 5.0
PENDING_FRAME_MAX_S = 2.0   # a frame whose nav hasn't arrived by then is kept without it
CAMERA_STALE_S = 5.0        # no new frame for this long: reattach (the camera service restarted)
NCOM_SWEEP_S = 30.0

# status fields carried with each frame's interpolated nav: accuracies,
# modes and GNSS rejections, enough to judge a frame's pose later
FRAME_STATUS_FIELDS = (
    "NorthAcc", "EastAcc", "AltAcc", "VnAcc", "VeAcc", "VdAcc",
    "HeadingAcc", "PitchAcc", "RollAcc",
    "GnssPosMode", "GnssVelMode", "GnssAttMode", "InsNavMode",
    "GnssPosReject", "GnssVelReject", "GnssAttReject",
    "AtH", "AtHAcc",
)
# drive's feed minus the PID tuning constants and firmware strings,
# which never change during a drive
DRIVE_SKIP_PREFIXES = ("tuning_", "firmware")

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)

nav_client = FeedClient(oxtsnav_cfg["nav_feed_socket"], default={"nav": {}, "status": {}, "connection": {}})
drive_client = FeedClient(drive_cfg["drive_feed_socket"], default={})
navigate_client = FeedClient(navigate_cfg["navigate_feed_socket"], default={"state": "idle"})

nav_buffer = NavBuffer(status_fields=FRAME_STATUS_FIELDS)
log_writer = QueuedWriter("recorder")
frame_writer = recording.FrameWriter()
trigger = RecordingTrigger(service_cfg["linger_s"])

_lock = threading.RLock()
_manual = False           # in-memory only, starts off - like the other services' logging switches
_guard_tripped = False
_free_bytes = None
_current = None           # the open recording's state dict, or None
_pending_frames = []      # [(read_meta, jpeg_bytes, stamp)] waiting for nav to bracket them


# --- clocks ---


def _time_offset():
    return nav_client.latest().get("connection", {}).get("timeOffset")


def _now_stamp(mono=None):
    mono = time.monotonic() if mono is None else mono
    return stamp(mono, _time_offset(), time.time())


# --- recording lifecycle ---


def _camera_info():
    try:
        calibration = calibrations.active_name(CAMERA_CAL_DIR, CAMERA_ACTIVE_CAL)
    except OSError:
        calibration = None
    extrinsics = aruco_cfg.get("camera_extrinsics", {})
    return {"calibration": calibration, "hpr_cb": extrinsics.get("hpr_cb"), "d_xc_b": extrinsics.get("d_xc_b"),
            "settings": _camera_settings()}


def _camera_settings():
    """The camera service's auto-exposure settings as it is running them
    (its GET /settings), or None if it can't be asked. Recordings before
    2026-12-11 have no "settings": they were all EV +0.7, mode Normal."""
    try:
        r = requests.get(CAMERA_SETTINGS_URL, timeout=1.0)
        r.raise_for_status()
        return r.json()
    except (requests.RequestException, ValueError):
        logging.warning("[recorder] Couldn't read the camera's settings from %s", CAMERA_SETTINGS_URL)
        return None


def _start_recording(reason):
    global _current
    now = time.time()
    folder = recording.new_recording_dir(RECORDINGS_DIR, now)
    t = _now_stamp()
    camera = _camera_info()
    meta = {
        "start_wall": now, "start_mono": t["mono"], "start_gps_s": t["gps_s"],
        "end_wall": None, "started_by": reason,
        "frame_hz": service_cfg["frame_hz"],
        "frame_size": [service_cfg["frame_width"], service_cfg["frame_height"]],
        "jpeg_quality": service_cfg["jpeg_quality"],
        "rb_swapped": False,      # frames before 2026-12-06 had red and blue swapped - see frames.py
        "camera": camera,
        "pinned": False, "curated": False, "backed_up": False,
    }
    recording.write_meta(folder, meta)
    with _lock:
        _current = {"folder": folder, "meta": meta, "camera": camera,
                    "frames": 0, "frames_without_nav": 0, "frame_bytes": 0,
                    "drive_rows": 0, "events": 0, "last_drive_ts": None,
                    "dropped_at_start": frame_writer.dropped}
    _event("recording", action="start", reason=reason, name=folder.name)
    logging.info("[recorder] Recording %s started (%s)", folder.name, reason)


def _stop_recording(reason):
    global _current
    _flush_pending_frames(force=True)
    _event("recording", action="stop", reason=reason)
    with _lock:
        cur, _current = _current, None
    if cur is None:
        return
    t = _now_stamp()
    meta = {
        **cur["meta"],
        "end_wall": time.time(), "end_mono": t["mono"], "end_gps_s": t["gps_s"],
        "stopped_by": reason,
        "frames": cur["frames"], "frames_without_nav": cur["frames_without_nav"],
        "frames_dropped": frame_writer.dropped - cur["dropped_at_start"],
        "drive_rows": cur["drive_rows"], "events": cur["events"],
        # frames still queued for the card are on their way; the true
        # size is filled in after the NCOM copy, which comes later anyway
        "bytes": cur["frame_bytes"],
    }
    recording.write_meta(cur["folder"], meta)
    logging.info("[recorder] Recording %s stopped (%s): %d frames", cur["folder"].name, reason, cur["frames"])


def _write_line(filename, record):
    with _lock:
        cur = _current
    if cur is None:
        return False
    log_writer.put(cur["folder"] / filename, json.dumps(record, default=str) + "\n")
    return True


def _event(kind, **fields):
    if _write_line("events.jsonl", {**_now_stamp(), "event": kind, **fields}):
        with _lock:
            if _current is not None:
                _current["events"] += 1


# --- frames ---


def _frame_loop():
    reader = None
    last_seq = None
    last_new = time.monotonic()
    period = 1.0 / service_cfg["frame_hz"]
    while True:
        time.sleep(period)
        with _lock:
            recording_now = _current is not None
        if not recording_now:
            continue
        if reader is None:
            try:
                reader = FrameReader(camera_cfg["camera_shm_name"])
                last_new = time.monotonic()
            except FileNotFoundError:
                continue  # camera service not running - record everything else anyway
        read = reader.read()
        if read is None or read["sequence"] == last_seq:
            if time.monotonic() - last_new > CAMERA_STALE_S:
                reader.close()
                reader = None  # camera restarted with a new segment; reattach
            continue
        last_seq = read["sequence"]
        last_new = time.monotonic()
        try:
            jpeg = frames.encode_jpeg(read["frame"], service_cfg["frame_width"], service_cfg["frame_height"],
                                      service_cfg["jpeg_quality"])
        except Exception:  # noqa: BLE001 - one bad frame mustn't end the loop
            logging.exception("[recorder] Frame encode failed")
            continue
        meta = {k: read[k] for k in ("sequence", "exposure_us", "gain", "width", "height", "timestamp")}
        with _lock:
            _pending_frames.append((meta, jpeg, stamp(read["timestamp"], _time_offset(), time.time())))


def _flush_pending_frames(force=False):
    """Write each pending frame once NavBuffer can bracket its exposure
    time - or, past PENDING_FRAME_MAX_S (or when the recording ends),
    without a nav."""
    now = time.monotonic()
    with _lock:
        pending = list(_pending_frames)
        cur = _current
    if not pending:
        return
    keep = []
    for meta, jpeg, st in pending:
        nav = nav_buffer.at(meta["timestamp"])
        if nav is None and not force and nav_buffer.newest() < meta["timestamp"] \
                and now - meta["timestamp"] < PENDING_FRAME_MAX_S:
            keep.append((meta, jpeg, st))
            continue
        if cur is None:
            continue
        filename = frames.frame_filename(st["gps_s"], st["mono"])
        frame_writer.put(cur["folder"] / "frames" / filename, jpeg)
        log_writer.put(cur["folder"] / "frames.jsonl",
                       json.dumps(frames.frame_record(meta, st, filename, nav, cur["camera"])) + "\n")
        with _lock:
            cur["frames"] += 1
            cur["frame_bytes"] += len(jpeg)
            if nav is None:
                cur["frames_without_nav"] += 1
    with _lock:
        _pending_frames[:] = keep


# --- nav, drive, navigate, jobs/missions ---


def _nav_loop():
    period = 1.0 / NAV_POLL_HZ
    while True:
        payload = nav_client.latest()
        nav_buffer.add(payload.get("nav", {}), payload.get("status", {}),
                       payload.get("connection", {}).get("timeOffset"))
        time.sleep(period)


def _drive_row(snapshot):
    row = {k: v for k, v in snapshot.items() if not k.startswith(DRIVE_SKIP_PREFIXES)}
    mono = snapshot.get("FV_timestamp")
    return {"t": time.time(), "mono": mono, "gps_s": mono_to_gps_s(mono, _time_offset()), **row}


def _record_drive():
    snapshot = drive_client.latest()
    ts = snapshot.get("FV_timestamp")
    with _lock:
        cur = _current
        if cur is None or ts is None or ts == cur["last_drive_ts"]:
            return
        cur["last_drive_ts"] = ts
        cur["drive_rows"] += 1
    _write_line("drive.jsonl", _drive_row(snapshot))


NAVIGATE_EVENT_KEYS = ("state", "path_name", "abort_reason", "gnss_hold")
_last_navigate = {}


def _record_navigate_changes(status):
    global _last_navigate
    summary = {k: status.get(k) for k in NAVIGATE_EVENT_KEYS}
    if summary != _last_navigate:
        _last_navigate = summary
        _event("navigate", **summary)


def _status_summary(status, name_key):
    log = status.get("step_log") or []
    return {
        "state": status.get("state"), name_key: status.get(name_key),
        "current_step_index": status.get("current_step_index"), "step_count": status.get("step_count"),
        "abort_reason": status.get("abort_reason"), "last_step": log[-1] if log else None,
    }


def _status_poll_loop():
    """jobs and missions publish no feed; their /control/status is polled
    once a second, and only while recording."""
    last = {"job": None, "mission": None}
    while True:
        time.sleep(STATUS_POLL_S)
        with _lock:
            recording_now = _current is not None
        if not recording_now:
            last = {"job": None, "mission": None}
            continue
        for kind, url, name_key in (("job", JOBS_STATUS_URL, "job_name"), ("mission", MISSIONS_STATUS_URL, "mission_name")):
            try:
                summary = _status_summary(requests.get(url, timeout=1.0).json(), name_key)
            except (requests.RequestException, ValueError):
                continue  # service not running - nothing to say
            if summary != last[kind]:
                last[kind] = summary
                _event(kind, **summary)


# --- disk guard ---


def _check_disk():
    """Trip below min_free_gb, clear again above resume_free_gb. Never
    deletes anything - see recorder-prd.md's "Disk guard"."""
    global _guard_tripped, _free_bytes
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(DATA_DIR).free
    with _lock:
        _free_bytes = free
        was = _guard_tripped
        if free < service_cfg["min_free_gb"] * 1e9:
            _guard_tripped = True
        elif free > service_cfg["resume_free_gb"] * 1e9:
            _guard_tripped = False
        now = _guard_tripped
    if now != was:
        logging.warning("[recorder] Disk guard %s: %.1f GB free", "TRIPPED" if now else "cleared", free / 1e9)


# --- main tick ---


def set_manual(enabled: bool):
    global _manual
    with _lock:
        _manual = bool(enabled)
    _event("manual", enabled=bool(enabled))


def _tick():
    navigate_status = navigate_client.latest()
    with _lock:
        manual, blocked = _manual, _guard_tripped
    active = manual or navigate_active(navigate_status)
    action = trigger.update(active, time.monotonic(), blocked=blocked)
    if action == "start":
        _start_recording("manual" if manual else "navigate")
    elif action == "stop":
        _stop_recording("disk_guard" if blocked else "idle")
    with _lock:
        recording_now = _current is not None
    if recording_now:
        _record_navigate_changes(navigate_status)
        _record_drive()
        _flush_pending_frames()
    else:
        _last_navigate.clear()


def _tick_loop():
    period = 1.0 / TICK_HZ
    last_disk = 0.0
    while True:
        try:
            if time.monotonic() - last_disk > DISK_CHECK_S:
                _check_disk()
                last_disk = time.monotonic()
            _tick()
        except Exception:  # noqa: BLE001 - keep recording whatever one tick hit
            logging.exception("[recorder] Tick failed")
        time.sleep(period)


# --- NCOM copy, in the background after each recording ---


def _ncom_due(meta, now):
    return (meta.get("end_wall") is not None and "ncom" not in meta
            and meta.get("start_gps_s") is not None and meta.get("end_gps_s") is not None
            and now - meta["end_wall"] > service_cfg["ncom_copy_delay_s"])


def _copy_ncom(name):
    folder = RECORDINGS_DIR / name
    meta = recording.read_meta(folder)
    margin = service_cfg["ncom_margin_s"]
    files = ncom_copy.overlapping_files(RAW_NCOM_DIR, meta["start_wall"] - margin, meta["end_wall"] + margin)
    result = ncom_copy.copy_span(files, folder / "ncom" / f"{name}.ncom",
                                 meta["start_gps_s"] - margin, meta["end_gps_s"] + margin)
    meta = recording.read_meta(folder)  # re-read: a flag may have been set meanwhile
    meta["ncom"] = result
    meta["bytes"] = recording.folder_size(folder)
    recording.write_meta(folder, meta)
    logging.info("[recorder] Copied %d NCOM packets into %s", result["packets"], name)


SUMMARY_DELAY_S = 5.0  # let the queued writer finish events.jsonl first


def _summary_due(meta, now):
    return meta.get("end_wall") is not None and "summary" not in meta and now - meta["end_wall"] > SUMMARY_DELAY_S


def _write_summary(name):
    folder = RECORDINGS_DIR / name
    summary = recording.summarise_recording(folder)
    meta = recording.read_meta(folder)
    meta["summary"] = summary
    recording.write_meta(folder, meta)
    feat = track_layer.track_feature(folder, meta)       # the driven track, for viewer's Map page
    if feat:
        tracks.append(feat)


def _ncom_loop():
    """Background work on finished recordings: the summary of what ran
    (cheap, so first) and the NCOM copy."""
    try:
        os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)  # this thread only
    except OSError:
        pass
    while True:
        time.sleep(NCOM_SWEEP_S)
        now = time.time()
        for meta in recording.list_recordings(RECORDINGS_DIR):
            if _summary_due(meta, now):
                try:
                    _write_summary(meta["name"])
                except Exception:  # noqa: BLE001
                    logging.exception("[recorder] Summary failed for %s", meta["name"])
            if _ncom_due(meta, now):
                try:
                    _copy_ncom(meta["name"])
                except Exception:  # noqa: BLE001
                    logging.exception("[recorder] NCOM copy failed for %s", meta["name"])


# --- web ---


@app.context_processor
def inject_urls():
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": service_url(browser_host, "manager") + "/",
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",
    }


def _status():
    with _lock:
        cur = _current
        status = {
            "recording": cur is not None,
            "manual": _manual,
            "guard_tripped": _guard_tripped,
            "free_gb": None if _free_bytes is None else round(_free_bytes / 1e9, 2),
            "min_free_gb": service_cfg["min_free_gb"],
            "navigate_state": navigate_client.latest().get("state"),
        }
        if cur is not None:
            status.update({
                "current": cur["folder"].name,
                "duration_s": round(time.time() - cur["meta"]["start_wall"], 1),
                "frames": cur["frames"],
                "frames_without_nav": cur["frames_without_nav"],
                "megabytes": round(cur["frame_bytes"] / 1e6, 1),
            })
    return status


@sock.route("/ws/recorder")
def ws_recorder(ws):
    period = 1.0 / service_cfg["status_hz"]
    while True:
        ws.send(json.dumps(_status()))
        time.sleep(period)


@app.route("/manual", methods=["POST"])
def manual():
    set_manual(bool(request.get_json(force=True)["enabled"]))
    return jsonify(_status())


@app.route("/api/recordings")
def api_recordings():
    return jsonify(recording.list_recordings(RECORDINGS_DIR))


@app.route("/api/recordings/<name>/flag", methods=["POST"])
def api_set_flag(name):
    payload = request.get_json(force=True)
    try:
        meta = recording.set_flag(RECORDINGS_DIR, name, payload["flag"], payload["value"])
    except ValueError:
        abort(400)
    except FileNotFoundError:
        abort(404)
    return jsonify(meta)


register_pages(app, PAGES_DIR, index_slug="home",
               context_providers={"home": lambda: {"linger_s": service_cfg["linger_s"]}})


def _shutdown(signum, _frame):
    """systemctl stop: close the open recording properly rather than
    leave it for close_interrupted to tidy up on the next start."""
    with _lock:
        open_now = _current is not None
    if open_now:
        _stop_recording("shutdown")
        time.sleep(1.0)  # let the writer threads empty their queues
    sys.exit(0)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
    recording.close_interrupted(RECORDINGS_DIR)
    log_writer.start()
    frame_writer.start()
    nav_client.start()
    drive_client.start()
    navigate_client.start()
    signal.signal(signal.SIGTERM, _shutdown)
    for target in (_nav_loop, _tick_loop, _frame_loop, _status_poll_loop, _ncom_loop):
        threading.Thread(target=target, daemon=True, name=target.__name__).start()
    app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
