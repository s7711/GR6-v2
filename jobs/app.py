"""GR6-v2 jobs: sequences saved navigate paths into a job —
drives navigate's existing HTTP API (load/start/stop) and watches its
navigate_feed for real status, same "one process per responsibility"
boundary every other service follows: jobs never talks to drive or
navigate's control loop directly. See jobs-prd.md for the
requirements this implements.
"""

import datetime
import json
import logging
import math
import re
import sys
import threading
import time
from pathlib import Path

import requests
from flask import Flask, abort, jsonify, request, send_file
from flask_sock import Sock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared import events  # noqa: E402 - the manager's event log, see shared/events.py
from shared.machines import peer_url  # noqa: E402 - see shared/machines.py
from shared.feed_client import FeedClient  # noqa: E402
from shared.queued_writer import QueuedWriter  # noqa: E402
from shared.web import register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

sys.path.append(str(Path(__file__).resolve().parent.parent / "navigate"))  # append, not insert(0) - see continuity.py's comment
import paths as navigate_paths  # noqa: E402

import continuity  # noqa: E402
import go_to_start  # noqa: E402
import jobs as jobs_module  # noqa: E402
from control import JobRunner  # noqa: E402

PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"
JOBS_STATUS_HZ = 2
# Was 2.0s. navigate's control endpoints normally answer in a few ms, but
# this robot's SD card was measured stalling a single small file write for
# up to 3.2s (2026-10-01), and anything synchronous on that path inherits
# the stall - at 2.0s that aborted two bore-sight runs whose step navigate
# had in fact already started. navigate no longer writes to disk inside
# /control/start or /control/turn; this extra margin is for whatever
# synchronous read/write is left (loading a path file, its flags).
NAVIGATE_TIMEOUT_S = 5.0
# Waterbutt's /go doesn't just ack the request - it blocks synchronously
# on QC_SETTLE_S (waterbutt/app.py, 5s as of 2026-09-14) letting its QC
# reading settle, then on send_open() reaching the ESP8266 valve (see
# waterbutt/app.py's VALVE_TIMEOUT_S=3.0) before it responds. A timeout
# here shorter than that just means jobs gives up on a perfectly good
# fill because the valve's first /open ping was slow, not because
# waterbutt or the valve actually failed (seen live 2026-09-10: jobs
# reported "couldn't reach waterbutt" and aborted the mission while the
# valve went on to open fine a few seconds later). Needs to comfortably
# clear QC_SETTLE_S + VALVE_TIMEOUT_S, not match NAVIGATE_TIMEOUT_S
# which is sized for navigate's much faster control-endpoint responses.
WATERBUTT_TIMEOUT_S = 12.0

cfg = load_config()
service_cfg = cfg["services"]["jobs"]
navigate_cfg = cfg["services"]["navigate"]
waterbutt_cfg = cfg["services"]["waterbutt"]
oxtsnav_cfg = cfg["services"]["oxts-nav"]

JOBS_DIR = Path(__file__).resolve().parent.parent / service_cfg["jobs_dir"]
LOGS_DIR = JOBS_DIR / "logs"
NAVIGATE_PATHS_DIR = Path(__file__).resolve().parent.parent / navigate_cfg["paths_dir"]
NAVIGATE_BASE_URL = peer_url("navigate")  # server-to-server, see navigate/app.py's own DRIVE_BASE_URL comment
WATERBUTT_BASE_URL = peer_url("waterbutt")  # server-to-server - "fill" steps talk to waterbutt directly, it's a peer service like navigate, not owned by navigate the way drive is
OXTSNAV_BASE_URL = peer_url("oxts-nav")  # server-to-server - a `pause` step's own aruco_priority flag calls oxts-nav's /gnss endpoints directly, same peer-service reasoning as WATERBUTT_BASE_URL above (oxts-nav, not navigate, is the sole owner of the actual GNSS state - see navigate/app.py's own "Aruco priority" comment)
CAMERA_BASE_URL = peer_url("camera") if "camera" in cfg["services"] else None  # `photo` steps - one frame from its MJPEG stream
PHOTOS_DIR = JOBS_DIR / "photos"
PHOTO_TIMEOUT_S = 5.0
PHOTO_NAME = re.compile(r"^[0-9]{6}_[0-9]{6}_[A-Za-z0-9_-]{0,40}\.jpg$")
OXTSNAV_TIMEOUT_S = 0.5  # matches navigate/app.py's own OXTSNAV_TIMEOUT_S for the same calls

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)

navigate_feed = FeedClient(navigate_cfg["navigate_feed_socket"], default={"state": "idle", "abort_reason": None})
# Only for "Go to start" (where the robot is now) - same feed navigate reads.
nav_feed = FeedClient(oxtsnav_cfg["nav_feed_socket"], default={"nav": {}})


def load_path(name):
    try:
        resp = requests.post(f"{NAVIGATE_BASE_URL}/control/load/{name}", timeout=NAVIGATE_TIMEOUT_S)
        return resp.json()
    except requests.exceptions.RequestException as e:
        # Logged with the real exception, not just a fixed string - see
        # waterbutt_go's own comment (2026-09-12) for why: a "couldn't
        # reach X" reason with nothing else logged is undiagnosable when
        # it actually happens (seen live 2026-09-13: a run_path step
        # failed this way and there was nothing to tell a timeout apart
        # from a genuine connection failure).
        logging.warning("[jobs] Couldn't reach navigate to load %r: %s", name, e)
        return {"ok": False, "reason": "couldn't reach navigate"}


def start_path():
    try:
        resp = requests.post(f"{NAVIGATE_BASE_URL}/control/start", timeout=NAVIGATE_TIMEOUT_S)
        return resp.json()
    except requests.exceptions.RequestException as e:
        logging.warning("[jobs] Couldn't reach navigate to start: %s", e)
        return {"ok": False, "reason": "couldn't reach navigate"}


def stop_path():
    try:
        requests.post(f"{NAVIGATE_BASE_URL}/control/stop", timeout=NAVIGATE_TIMEOUT_S)
    except requests.exceptions.RequestException as e:
        logging.warning("[jobs] Couldn't reach navigate to stop: %s", e)


def start_turn(heading_deg, tolerance_deg):
    """For `turn_to_heading` steps - navigate owns the actual turn-in-
    place control (see its /control/turn), jobs never talks to drive
    directly, same boundary as run_path steps. tolerance_deg of None
    (step didn't specify one) is dropped rather than sent as null, so
    navigate's own config default applies - see navigate-prd.md's "Turn
    in place"."""
    payload = {"heading_deg": heading_deg}
    if tolerance_deg is not None:
        payload["tolerance_deg"] = tolerance_deg
    try:
        resp = requests.post(f"{NAVIGATE_BASE_URL}/control/turn", json=payload, timeout=NAVIGATE_TIMEOUT_S)
        return resp.json()
    except requests.exceptions.RequestException as e:
        logging.warning("[jobs] Couldn't reach navigate to turn: %s", e)
        return {"ok": False, "reason": "couldn't reach navigate"}


def navigate_status():
    return navigate_feed.latest()


def pump_on(on):
    """For `water` steps - navigate owns the pump (see its /pump/manual),
    jobs never talks to drive directly, same boundary as run_path
    steps."""
    try:
        resp = requests.post(f"{NAVIGATE_BASE_URL}/pump/manual", json={"on": on}, timeout=NAVIGATE_TIMEOUT_S)
        return resp.json()
    except requests.exceptions.RequestException as e:
        logging.warning("[jobs] Couldn't reach navigate to set the pump: %s", e)
        return {"ok": False, "reason": "couldn't reach navigate"}


def waterbutt_go(duration_s):
    """For `fill` steps - waterbutt is a peer service (like navigate),
    not something owned by another service, so jobs can call it
    directly. No qc_threshold_m is sent - a fill step has no threshold
    selector of its own yet, so waterbutt's own default applies (see
    waterbutt-prd.md's "QC gating on fill")."""
    try:
        resp = requests.post(f"{WATERBUTT_BASE_URL}/go", json={"duration_s": duration_s}, timeout=WATERBUTT_TIMEOUT_S)
        if resp.status_code != 200:
            # e.g. the QC marker check refusing, or (added 2026-08-18)
            # the tank-level estimate saying it isn't confident the
            # butt is empty - surface that, not a generic message, so
            # the step log actually says why. `refused` (409
            # specifically, never any other status) lets JobRunner tell
            # either of those apart from a genuine failure (bad
            # request, waterbutt unreachable) - see control.py's fill
            # step handling.
            try:
                reason = resp.json().get("reason")
            except ValueError:
                reason = None
            return {
                "ok": False,
                "reason": reason or f"waterbutt refused duration_s={duration_s}",
                "refused": resp.status_code == 409,
            }
        return {"ok": True}
    except requests.exceptions.RequestException as e:
        # The step log only ever showed this same fixed string
        # regardless of what actually happened (timeout, connection
        # refused, DNS failure, ...) - logging the real exception here
        # too, so the next occurrence is diagnosable instead of another
        # guess (seen live 2026-09-12: a "couldn't reach waterbutt"
        # whose timing ruled out WATERBUTT_TIMEOUT_S being too short -
        # waterbutt's own log showed it handling a /go call successfully
        # within 50ms of this failure, so it was something else).
        logging.warning("[jobs] Couldn't reach waterbutt to start filling: %s", e)
        return {"ok": False, "reason": "couldn't reach waterbutt"}


def waterbutt_stop():
    try:
        requests.post(f"{WATERBUTT_BASE_URL}/stop", timeout=WATERBUTT_TIMEOUT_S)
    except requests.exceptions.RequestException as e:
        logging.warning("[jobs] Couldn't reach waterbutt to stop: %s", e)


def gnss_aruco_priority():
    """For a `pause` step's own aruco_priority flag - best-effort, same
    as navigate/app.py's _maybe_enter_aruco_priority: oxts-nav owns the
    actual GNSS state and already guarantees it can't be left off
    indefinitely (see its gnss_mode.py watchdog), so a pause never fails
    the job just because this couldn't be reached."""
    try:
        requests.post(f"{OXTSNAV_BASE_URL}/gnss/aruco-priority", timeout=OXTSNAV_TIMEOUT_S)
    except requests.exceptions.RequestException:
        logging.warning("[jobs] Couldn't reach oxts-nav to enter aruco-priority mode")


def gnss_normal():
    try:
        requests.post(f"{OXTSNAV_BASE_URL}/gnss/normal", timeout=OXTSNAV_TIMEOUT_S)
    except requests.exceptions.RequestException:
        logging.warning("[jobs] Couldn't reach oxts-nav to restore normal GNSS")


def _camera_jpeg():
    """One JPEG from the camera's MJPEG stream, or None - same as
    gr6-ai/robot_io.py's camera_jpeg."""
    if CAMERA_BASE_URL is None:
        return None
    with requests.get(f"{CAMERA_BASE_URL}/camera.mjpg", stream=True, timeout=PHOTO_TIMEOUT_S) as r:
        buf, t0 = b"", time.time()
        for chunk in r.iter_content(16384):
            buf += chunk
            a = buf.find(b"\xff\xd8")
            b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
            if b > 0:
                return buf[a:b + 2]
            if time.time() - t0 > PHOTO_TIMEOUT_S or len(buf) > 4_000_000:
                return None
    return None


def take_photo(label, job_name):
    """For `photo` steps: saves one camera frame as photos/<stamp>_<label>.jpg
    (served at /photos/<file>) - see control.py's module docstring."""
    try:
        jpeg = _camera_jpeg()
    except requests.exceptions.RequestException as e:
        return {"ok": False, "reason": f"couldn't reach the camera: {e}"}
    if not jpeg:
        return {"ok": False, "reason": "no frame from the camera"}
    safe = re.sub(r"[^A-Za-z0-9_-]+", "-", label)[:40]
    name = f"{datetime.datetime.now().strftime('%y%m%d_%H%M%S')}_{safe}.jpg"
    PHOTOS_DIR.mkdir(parents=True, exist_ok=True)
    (PHOTOS_DIR / name).write_bytes(jpeg)
    return {"ok": True, "file": name}


runner = JobRunner(
    load_path, start_path, stop_path, start_turn, navigate_status,
    pump_on, waterbutt_go, waterbutt_stop, gnss_aruco_priority, gnss_normal,
    take_photo=take_photo,
)

# Every log line goes through log_writer (shared/queued_writer.py) rather
# than being written here: _append_log runs in _tick_loop (the thread that
# notices a step has finished and starts the next) and in the /control/
# start and /control/stop handlers, which missions waits on. This SD card
# was measured stalling a file create for up to 4.2s (2026-10-01).
log_writer = QueuedWriter("jobs")
_log_path = None
_logged_step_count = 0


def _start_new_log(job_name):
    """Fresh log per job run, unlike navigate's own debug log
    (overwritten each run) — a job run isn't watched live the way a
    single path run is, so there's nothing to compare a stale file
    against; see jobs-prd.md's "Logging". The file itself is created
    by log_writer's thread, with its first line."""
    global _log_path, _logged_step_count
    timestamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
    _log_path = LOGS_DIR / f"{job_name}_{timestamp}.jsonl"
    _logged_step_count = 0
    _append_log({"event": "job_start", "job": job_name})


def _append_log(entry: dict):
    if _log_path is None:
        return
    log_writer.put(_log_path, json.dumps({"t": time.time(), **entry}, default=str) + "\n")


def _sweep_old_logs():
    """Run once at startup — logs accumulate (unlike navigate's single
    overwritten debug log), so old ones need actual cleanup. `photo`
    steps' pictures go the same way: whoever wants one (planner) copies
    it at the end of the job."""
    cutoff = time.time() - service_cfg["log_retention_days"] * 86400
    for folder, pattern in ((LOGS_DIR, "*.jsonl"), (PHOTOS_DIR, "*.jpg")):
        if not folder.exists():
            continue
        for file in folder.glob(pattern):
            if file.stat().st_mtime < cutoff:
                file.unlink()


# --- event log (shared/events.py): one section per job run ---
_job_event = None       # the open section's id


def _by(payload) -> str:
    """Who asked: the planner, GR6-AI and Claude say so; a page doesn't."""
    return str((payload or {}).get("by") or "User")


def _event_begin(by: str, text: str):
    """Call just after runner.go(), so the tick loop can't close the new
    section on the previous run's finished state."""
    global _job_event
    _event_end("replaced by a new run", None)
    _job_event = events.begin("jobs", by, text, link="jobs:/pages/run")


def _event_end(outcome: str, ok):
    global _job_event
    if _job_event:
        events.end(_job_event, "jobs", outcome, ok)
        _job_event = None


def _event_tick(status: dict, new_steps: list):
    """Called from the tick loop: notes steps that didn't go to plan, and
    closes the job's section once it isn't running any more."""
    if not _job_event:
        return
    for entry in new_steps:
        if entry.get("type") == "water" and entry.get("outcome") == "ok":
            events.note("jobs", "Jobs", f"watered for {entry.get('duration_s')} s", ok=True)
        elif entry.get("outcome") not in ("ok", "aborted", None):
            what = entry.get("type", "step")
            events.note("jobs", "Jobs", f"{what} step {entry.get('outcome')}: {entry.get('reason') or ''}".strip(" :"),
                        ok=False)
    state = status["state"]
    if state == "stopped_ok":
        _event_end("finished", True)
    elif state == "aborted":
        _event_end(f"aborted: {status.get('abort_reason')}", False)
    elif state == "idle":
        _event_end("stopped", None)


def _tick_loop():
    global _logged_step_count
    period = 1.0 / service_cfg["job_status_hz"]
    while True:
        runner.tick()
        status = runner.status()
        log = status["step_log"]
        for entry in log[_logged_step_count:]:
            _append_log({"event": "step_result", **entry})
        _event_tick(status, log[_logged_step_count:])
        _logged_step_count = len(log)
        time.sleep(period)


@app.context_processor
def inject_urls():
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": service_url(browser_host, "manager") + "/",
        # For the shared header's GNSS/Aruco/logging status badges — see
        # shared/web/static/sysstatus.js.
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",  # battery badge - see sysstatus.js
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",  # "W" badge - see sysstatus.js
    }


# --- Jog proxy (Run page) ---
#
# Proxies to navigate's own /jog/manual rather than talking to drive
# directly - same "jobs never talks to drive directly" boundary as
# pump_on() above, and it means the control arbiter's manual/auto
# lockout (see drive-prd.md's "Control arbitration") is enforced in
# exactly one place regardless of which page's joystick sent the
# command.


@app.route("/jog/manual", methods=["POST"])
def jog_manual():
    payload = request.get_json(force=True)
    try:
        resp = requests.post(
            f"{NAVIGATE_BASE_URL}/jog/manual",
            json={"left_mps": payload["left_mps"], "right_mps": payload["right_mps"]},
            timeout=NAVIGATE_TIMEOUT_S,
        )
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}

# Jog pad (shared/web/static/jog.js): passed straight through, one hop
# down - see navigate/jog_move.py for what the moves do.


@app.route("/jog/move", methods=["POST"])
def jog_move():
    return _jog_pass_through("/jog/move")


@app.route("/jog/release", methods=["POST"])
def jog_release():
    return _jog_pass_through("/jog/release")


def _jog_pass_through(path):
    try:
        resp = requests.post(f"{NAVIGATE_BASE_URL}{path}", json=request.get_json(silent=True) or {}, timeout=NAVIGATE_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


# --- Navigate paths proxy (Create/Edit job page's path dropdowns) ---
#
# The browser fetches this, not navigate directly — same reasoning as
# navigate's own /jog/manual proxy: a cross-origin fetch() is subject to
# CORS, and navigate doesn't send CORS headers. Proxying server-to-
# server avoids adding CORS as a second cross-service mechanism.


@app.route("/api/navigate-paths")
def api_navigate_paths():
    try:
        resp = requests.get(f"{NAVIGATE_BASE_URL}/api/paths", timeout=NAVIGATE_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


@app.route("/api/navigate-paths/<name>")
def api_navigate_path_points(name):
    """A step's actual lat/lon points, for the Create/Edit job map
    preview — same proxy reasoning as the list endpoint above."""
    try:
        resp = requests.get(f"{NAVIGATE_BASE_URL}/api/paths/{name}", timeout=NAVIGATE_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


# --- Job storage API ---


@app.route("/api/jobs")
def api_list_jobs():
    return jsonify(jobs_module.list_jobs(JOBS_DIR))


@app.route("/api/jobs/<name>")
def api_get_job(name):
    try:
        return jsonify(jobs_module.load_job(JOBS_DIR, name))
    except (FileNotFoundError, jobs_module.InvalidJobName):
        abort(404)


@app.route("/api/jobs/<name>", methods=["POST"])
def api_save_job(name):
    """Saves the job, and reports (but doesn't block on) any step
    pair that navigate's own entry logic wouldn't accept back-to-back —
    see jobs-prd.md's "Path continuity"."""
    payload = request.get_json(force=True)
    steps = payload["steps"]

    warnings = []
    for i in range(len(steps)):
        if steps[i].get("type", "run_path") != "run_path":
            continue
        # The next run_path step, skipping over any pause/water steps in
        # between - those don't move the robot, so continuity is really
        # between the two nearest run_path steps, not literally adjacent
        # ones. Found live 2026-08-10: a pause sitting between two
        # run_path steps let a genuine ~4.4m/143deg discontinuity through
        # unwarned at save time, only discovered when the job aborted.
        j = next(
            (k for k in range(i + 1, len(steps)) if steps[k].get("type", "run_path") == "run_path"), None
        )
        if j is None:
            continue
        from_path, to_path = steps[i]["path"], steps[j]["path"]
        try:
            points_a = navigate_paths.load_path(NAVIGATE_PATHS_DIR, from_path)
            points_b = navigate_paths.load_path(NAVIGATE_PATHS_DIR, to_path)
        except (FileNotFoundError, navigate_paths.InvalidPathName):
            continue
        result = continuity.check(
            points_a, points_b, navigate_cfg["entry_max_distance_m"], navigate_cfg["entry_max_heading_deg"],
            navigate_cfg["lookahead_distance_m"],
        )
        if not result["ok"]:
            warnings.append({"after_step": i, "before_step": j, "from_path": from_path, "to_path": to_path, **result})

    try:
        jobs_module.save_job(JOBS_DIR, name, steps)
    except jobs_module.InvalidJobName:
        abort(400)
    return jsonify({"warnings": warnings})


@app.route("/photos/<name>")
def photo_file(name):
    """A `photo` step's picture (take_photo)."""
    if not PHOTO_NAME.match(name) or not (PHOTOS_DIR / name).exists():
        abort(404)
    return send_file(PHOTOS_DIR / name, mimetype="image/jpeg", max_age=3600)


@app.route("/api/jobs/<name>", methods=["DELETE"])
def api_delete_job(name):
    try:
        jobs_module.delete_job(JOBS_DIR, name)
    except (FileNotFoundError, jobs_module.InvalidJobName):
        abort(404)
    return "", 204


# --- Job control ---


@app.route("/control/start", methods=["POST"])
def control_start():
    payload = request.get_json(force=True)
    name = payload["name"]
    start_index = int(payload.get("start_index", 0))
    # Never replace a running job: two controllers (GR6-AI and the planner)
    # both acted on one abort and GR6-AI's restart replaced the planner's
    # job mid-drive, leaving navigate on a path no job owned (2026-12-29).
    # Stop it first. Same as /control/resume.
    if runner.status()["state"] == "running":
        return jsonify({"ok": False, "reason": "a job is already running - stop it first"})
    try:
        job = jobs_module.load_job(JOBS_DIR, name)
    except (FileNotFoundError, jobs_module.InvalidJobName):
        abort(404)
    if not job["steps"]:
        return jsonify({"ok": False, "reason": "job has no steps"})
    if start_index < 0 or start_index >= len(job["steps"]):
        return jsonify({"ok": False, "reason": "invalid start_index"})
    _start_new_log(name)
    runner.go(name, job["steps"], start_index)
    _event_begin(_by(payload), f"started job '{name}'" + (f" from step {start_index + 1}" if start_index else ""))
    return jsonify(runner.status())


@app.route("/control/resume", methods=["POST"])
def control_resume():
    """Carries on a job that ended partway (aborted, or stopped) from
    runner.resume_point: the step that failed or was stopped. Refuses if
    the saved job no longer has that step there - it's been edited
    since. Same as missions' /control/resume."""
    status = runner.status()
    if status["state"] == "running":
        return jsonify({"ok": False, "reason": "a job is already running"})
    point = status["resume_point"]
    if not point:
        return jsonify({"ok": False, "reason": "nothing to resume"})
    name = status["job_name"]
    try:
        job = jobs_module.load_job(JOBS_DIR, name)
    except (FileNotFoundError, jobs_module.InvalidJobName):
        return jsonify({"ok": False, "reason": f"job {name!r} no longer exists"})
    steps = job["steps"]
    if point["step_index"] >= len(steps) or steps[point["step_index"]] != point["step"]:
        return jsonify({"ok": False, "reason": "the job has been edited since - choose a start step instead"})
    _start_new_log(name)
    _append_log({"event": "job_resume", "start_index": point["step_index"]})
    runner.go(name, steps, point["step_index"])
    _event_begin(_by(request.get_json(force=True, silent=True)), f"resumed job '{name}' at step {point['step_index'] + 1}")
    return jsonify(runner.status())


@app.route("/control/go-to-start", methods=["POST"])
def control_go_to_start():
    """Drive to the start of a path, or of a job's first path, and line
    up on it - see go_to_start.py. Body: {"path": name} or {"job": name}
    (+ optional "start_index": the first run_path from that step on),
    and "confirmed": true once the operator has agreed to a start more
    than go_to_start.CONFIRM_M away (the reply says needs_confirm)."""
    payload = request.get_json(force=True)
    status = runner.status()
    if status["state"] == "running":
        return jsonify({"ok": False, "reason": "a job is already running"})
    if navigate_status().get("state") == "running":
        return jsonify({"ok": False, "reason": "navigate is already running a path"})
    path_name = payload.get("path")
    if payload.get("job"):
        try:
            job = jobs_module.load_job(JOBS_DIR, payload["job"])
        except (FileNotFoundError, jobs_module.InvalidJobName):
            return jsonify({"ok": False, "reason": f"no job {payload['job']!r}"})
        start_index = int(payload.get("start_index") or 0)     # the step a run will start from
        path_name = go_to_start.first_path_of_job(job["steps"][start_index:])
        if path_name is None:
            return jsonify({"ok": False, "reason": "the job has no run_path step to go to"
                            + (f" from step {start_index}" if start_index else "")})
    if not path_name:
        return jsonify({"ok": False, "reason": "no path or job given"})
    try:
        points = navigate_paths.load_path(NAVIGATE_PATHS_DIR, path_name)
    except (FileNotFoundError, navigate_paths.InvalidPathName):
        return jsonify({"ok": False, "reason": f"no path {path_name!r}"})
    nav = nav_feed.latest().get("nav", {})
    if not all(k in nav for k in ("Lat", "Lon", "Heading")):
        return jsonify({"ok": False, "reason": "no position from the xNAV yet"})
    robot = {"lat": math.degrees(nav["Lat"]), "lon": math.degrees(nav["Lon"]), "heading_deg": nav["Heading"]}
    confirmed = bool(payload.get("confirmed"))
    plan = go_to_start.plan(robot, points, confirmed=confirmed)
    plan["target_path"] = path_name
    if status.get("resume_point") and not confirmed and (plan["ok"] or plan.get("needs_confirm")):
        # running Go to start replaces the job a stopped run would resume
        why = f"'{status['job_name']}' is waiting to resume - going to the start discards that"
        plan = {**plan, "ok": False, "needs_confirm": True,
                "reason": why if plan["ok"] else plan["reason"] + "; and " + why}
    if not plan["ok"]:
        return jsonify(plan)
    if not plan["steps"]:
        return jsonify({**plan, "ran": False, "reason": "already at the start, facing the right way"})
    if plan["path_points"]:
        try:
            resp = requests.post(f"{NAVIGATE_BASE_URL}/api/paths/{go_to_start.PATH_NAME}",
                                 json={"points": plan["path_points"]}, timeout=NAVIGATE_TIMEOUT_S)
            resp.raise_for_status()
        except requests.exceptions.RequestException as e:
            logging.warning("[jobs] Couldn't save the go-to-start path: %s", e)
            return jsonify({"ok": False, "reason": "couldn't reach navigate to save the path"})
    jobs_module.save_job(JOBS_DIR, go_to_start.JOB_NAME, plan["steps"])
    _start_new_log(go_to_start.JOB_NAME)
    _append_log({"event": "go_to_start", "target_path": path_name, "distance_m": plan["distance_m"]})
    runner.go(go_to_start.JOB_NAME, plan["steps"], 0)
    _event_begin(_by(payload), f"going to the start of '{path_name}' ({plan['distance_m']:.1f} m away)")
    return jsonify({**plan, "ran": True, "status": runner.status()})


@app.route("/control/stop", methods=["POST"])
def control_stop():
    _append_log({"event": "operator_stop"})
    runner.stop()
    _event_end(f"stopped by {_by(request.get_json(force=True, silent=True))}", None)
    return "", 204


@app.route("/control/status")
def control_status():
    """Plain synchronous status, for missions (see missions/control.py)
    to poll while a run_job step is in progress — jobs has no push feed
    of its own the way navigate does (nothing here needs one yet), so a
    direct request/response is simplest, and always reflects the true
    current state, not a cached snapshot."""
    return jsonify(runner.status())


@sock.route("/ws/jobs")
def ws_jobs(ws):
    period = 1.0 / JOBS_STATUS_HZ
    while True:
        ws.send(json.dumps(runner.status()))
        time.sleep(period)


# --- Pages ---


def run_context():
    return {"jobs": jobs_module.list_jobs(JOBS_DIR)}


def jobs_context():
    return {"jobs": jobs_module.list_jobs(JOBS_DIR)}


register_pages(
    app,
    PAGES_DIR,
    index_slug="run",
    context_providers={
        "run": run_context,
        "jobs": jobs_context,
    },
)


if __name__ == "__main__":
    _sweep_old_logs()
    log_writer.start()
    events.start("jobs")
    navigate_feed.start()
    nav_feed.start()
    threading.Thread(target=_tick_loop, daemon=True).start()

    app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
