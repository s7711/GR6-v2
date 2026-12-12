"""GR6-v2 camera: captures frames from the Pi camera and publishes them
for any other service to consume (shared memory), plus a small web UI
for a live preview and basic status.

See camera-prd.md for the requirements this implements.
"""

import io
import json
import logging
import subprocess
import sys
import threading
import time
from pathlib import Path

import requests
from flask import Flask, Response, abort, jsonify, request
from flask_sock import Sock
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared.machines import peer_url  # noqa: E402 - see shared/machines.py
from shared.frame_ipc import FrameWriter  # noqa: E402
from shared.feed_client import FeedClient  # noqa: E402
from shared.stream_jpeg import encode_jpeg, encode_stream_jpeg  # noqa: E402
from shared.web import manager_url, register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

from bg_camera import (DEFAULT_AE_EXPOSURE_MODE, DEFAULT_EXPOSURE_VALUE, DEFAULT_GAIN_LOWER_BELOW_MS,  # noqa: E402
                       DEFAULT_GAIN_RAISE_ABOVE_MS, RESOLUTION, BgCamera)
import calibrations  # noqa: E402
from calibration import ACTIVE_CAL_PATH, DATA_DIR, CalibrationSession  # noqa: E402

PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"
CAMERA_STATUS_HZ = 2  # Stat readouts refresh rate — independent of capture rate
CALIBRATE_STATUS_HZ = 2

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)

cfg = load_config()
service_cfg = cfg["services"]["camera"]
camera_fps = service_cfg["camera_fps"]

# What this process actually applied - config.yaml is only read at startup,
# so the recorder asks here (GET /settings) rather than reading config.
camera_settings = {"fps": camera_fps,
                   "exposure_value": float(service_cfg.get("exposure_value", DEFAULT_EXPOSURE_VALUE)),
                   "ae_exposure_mode": service_cfg.get("ae_exposure_mode", DEFAULT_AE_EXPOSURE_MODE),
                   "analogue_gain": service_cfg.get("analogue_gain"),       # None: automatic
                   "max_analogue_gain": service_cfg.get("max_analogue_gain"),  # None: analogue_gain stays fixed
                   "gain_raise_above_ms": float(service_cfg.get("gain_raise_above_ms", DEFAULT_GAIN_RAISE_ABOVE_MS)),
                   "gain_lower_below_ms": float(service_cfg.get("gain_lower_below_ms", DEFAULT_GAIN_LOWER_BELOW_MS))}
cam = BgCamera(fps=camera_fps, **{k: v for k, v in camera_settings.items() if k != "fps"})
camera_settings["analogue_gain_limits"] = list(cam.gain_limits)   # the sensor's range, as libcamera reports it
writer = FrameWriter(service_cfg["camera_shm_name"], *RESOLUTION)
# /ws/frames: GPS time for each frame, from this machine's own oxts-nav
nav_client = FeedClient(cfg["services"]["oxts-nav"]["nav_feed_socket"], default={"connection": {}})
nav_client.start()
recorder_cfg = cfg["services"]["recorder"]   # /ws/frames sends frames as the recorder saves them
calibration_session = CalibrationSession(cam)


def publish_loop():
    while True:
        frame, timestamp, exposure_us, gain, _sequence = cam.latest()
        writer.publish(frame, timestamp, exposure_us or 0, gain or 0.0)


@app.context_processor
def inject_manager_url():
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": manager_url(browser_host),
        # For the shared header's GNSS/Aruco status badges — see
        # shared/web/static/sysstatus.js.
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",  # battery badge - see sysstatus.js
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",  # "W" badge - see sysstatus.js
    }


def mjpeg_generator():
    while True:
        frame, _timestamp, _exposure_us, _gain, _sequence = cam.latest()
        # Scaled/compressed for the browser only (see shared/stream_jpeg.py,
        # which also does the BGR->RGB reversal picamera2's "RGB888" needs).
        jpeg = encode_stream_jpeg(frame, service_cfg["stream_width"], service_cfg["stream_jpeg_quality"])
        yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"


@app.route("/settings")
def settings():
    """The auto-exposure settings this camera process started with (the recorder saves them in each recording's meta.json)."""
    return jsonify(camera_settings)


@app.route("/camera.mjpg")
def camera_mjpg():
    # direct_passthrough=True is required for an infinite generator response
    # — without it, Werkzeug tries to buffer/measure the whole body first
    # (to set Content-Length), which never returns for a stream like this.
    return Response(
        mjpeg_generator(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        direct_passthrough=True,
    )


def calibration_mjpeg_generator():
    while True:
        frame = calibration_session.overlay_frame()
        buf = io.BytesIO()
        Image.fromarray(frame[:, :, ::-1]).save(buf, format="JPEG")
        yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + buf.getvalue() + b"\r\n"


@app.route("/calibration.mjpg")
def calibration_mjpg():
    return Response(
        calibration_mjpeg_generator(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        direct_passthrough=True,
    )


@app.route("/calibrate/start", methods=["POST"])
def calibrate_start():
    calibration_session.start()
    return "", 204


@app.route("/calibrate/abort", methods=["POST"])
def calibrate_abort():
    calibration_session.abort()
    return "", 204


# --- Calibrations page: list, note, make active, delete ---
#
# aruco reads shared/camera-cal.yaml once, at startup, so making a
# calibration active restarts aruco if it's running - through manager's
# own /services/<name>/restart, the same thing the Services page's
# button does. If aruco is stopped it stays stopped and reads the new
# file when next started. See camera-prd.md ("Calibrations page").

MANAGER_BASE_URL = peer_url("manager")  # server-to-server
ARUCO_UNIT = cfg["services"]["aruco"]["unit"]
MANAGER_TIMEOUT_S = 30  # a restart waits for aruco to stop; its frame loop can take a few seconds


def _restart_aruco_if_running():
    """Returns a sentence for the page saying what happened to aruco,
    and whether that went as intended."""
    state = subprocess.run(["systemctl", "is-active", ARUCO_UNIT], capture_output=True, text=True).stdout.strip()
    if state != "active":
        return True, "aruco isn't running; it will use this calibration when it's next started."
    try:
        resp = requests.post(f"{MANAGER_BASE_URL}/services/aruco/restart", timeout=MANAGER_TIMEOUT_S)
        resp.raise_for_status()
    except requests.exceptions.RequestException as e:
        logging.warning("[camera] Couldn't restart aruco through manager: %s", e)
        return False, (
            "Couldn't restart aruco (is the manager running?), so it's still using the old calibration. "
            "Restart aruco from the Services page."
        )
    state = subprocess.run(["systemctl", "is-active", ARUCO_UNIT], capture_output=True, text=True).stdout.strip()
    if state != "active":
        return False, f"aruco was restarted but is now {state or 'not running'}. Check it on the Services page."
    return True, "aruco has been restarted and is now using it."


def _calibration_error(e):
    if isinstance(e, calibrations.InvalidName | FileNotFoundError):
        abort(404)
    return jsonify(ok=False, reason=str(e)), 409


@app.route("/calibrations/<name>/activate", methods=["POST"])
def calibrations_activate(name):
    note = (request.get_json(silent=True) or {}).get("note")
    try:
        if note is not None:
            calibrations.write_note(DATA_DIR, name, note)
        calibrations.activate(DATA_DIR, name, ACTIVE_CAL_PATH)
    except (calibrations.InvalidName, FileNotFoundError, calibrations.NotFinished) as e:
        return _calibration_error(e)
    ok, aruco_msg = _restart_aruco_if_running()
    return jsonify(ok=ok, active=name, reason=f"{name} is now the active calibration. {aruco_msg}")


@app.route("/calibrations/<name>/note", methods=["POST"])
def calibrations_note(name):
    try:
        calibrations.write_note(DATA_DIR, name, (request.get_json(silent=True) or {}).get("note", ""))
    except (calibrations.InvalidName, FileNotFoundError) as e:
        return _calibration_error(e)
    return jsonify(ok=True, reason="Note saved.")


@app.route("/calibrations/<name>", methods=["DELETE"])
def calibrations_delete(name):
    try:
        calibrations.delete(DATA_DIR, name, ACTIVE_CAL_PATH, busy_name=calibration_session.busy_session())
    except (calibrations.InvalidName, FileNotFoundError, calibrations.ActiveCalibration) as e:
        return _calibration_error(e)
    return jsonify(ok=True, reason=f"Deleted {name}.")


@sock.route("/ws/calibrate")
def ws_calibrate(ws):
    period = 1.0 / CALIBRATE_STATUS_HZ
    while True:
        ws.send(json.dumps(calibration_session.snapshot()))
        time.sleep(period)


def home_context():
    return {"camera_fps": camera_fps}


def calibrations_context():
    return {"sessions": calibrations.list_sessions(DATA_DIR, ACTIVE_CAL_PATH)}


def calibrate_context():
    return {"active_calibration": calibrations.active_name(DATA_DIR, ACTIVE_CAL_PATH)}


def config_context():
    return {"resolution": f"{RESOLUTION[0]}x{RESOLUTION[1]}", "camera_fps": camera_fps}


register_pages(
    app,
    PAGES_DIR,
    index_slug="home",
    context_providers={
        "home": home_context,
        "config": config_context,
        "calibrations": calibrations_context,
        "calibrate": calibrate_context,
    },
)


@sock.route("/ws/frames")
def ws_frames(ws):
    """Frames for a service on another machine (vision on hassel, 2026-
    12-12) - shared memory only reaches this machine. Pull: the client
    sends any text when it's ready, and gets the next frame as two
    messages, a JSON header then the JPEG, so frames are only encoded as
    fast as they're used.

    JPEG at the recorder's size and quality (shared/stream_jpeg.py's
    encode_jpeg), so live vision sees what the maps were built from. The
    capture time goes as GPS time (time.monotonic() + this machine's
    oxts-nav timeOffset): the other machine's monotonic clock is
    unrelated to ours, so it converts back with its own oxts-nav's
    offset. gps_time is None until the xNAV has given us an offset."""
    while ws.receive() is not None:
        frame, timestamp, exposure_us, gain, sequence = cam.latest()
        offset = nav_client.latest().get("connection", {}).get("timeOffset")
        ws.send(json.dumps({"sequence": sequence,
                            "gps_time": timestamp + offset if offset is not None else None,
                            "exposure_us": exposure_us or 0, "gain": gain or 0.0,
                            "width": frame.shape[1], "height": frame.shape[0]}))
        ws.send(encode_jpeg(frame, recorder_cfg["frame_width"], recorder_cfg["frame_height"],
                            recorder_cfg["jpeg_quality"]))


@sock.route("/ws/camera")
def ws_camera(ws):
    period = 1.0 / CAMERA_STATUS_HZ
    while True:
        ws.send(json.dumps(cam.snapshot()))
        time.sleep(period)


if __name__ == "__main__":
    threading.Thread(target=publish_loop, daemon=True).start()
    try:
        app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        # Without this, Ctrl+C leaves the shared memory segment unlinked
        # by us — harmless (resource_tracker unlinks it anyway, and the
        # next startup's unlink-if-stale handles it regardless), but it
        # prints a "leaked shared_memory" warning every time. Clean up
        # explicitly so that warning stops showing up at all.
        cam.stop()
        writer.close()
