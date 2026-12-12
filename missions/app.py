"""GR6-v2 missions: sequences saved jobs into a mission — drives
jobs' existing HTTP API (start/stop/status), same "one process per
responsibility" boundary every other service follows: missions never
talks to navigate or drive directly, only to jobs. See
missions-prd.md for the requirements this implements.
"""

import datetime
import json
import logging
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
from shared.queued_writer import QueuedWriter  # noqa: E402
from shared.web import register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

import missions as missions_module  # noqa: E402
from control import MissionRunner  # noqa: E402

PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"
MISSIONS_STATUS_HZ = 2
JOBS_TIMEOUT_S = 2.0  # /control/status - jobs answers that from memory
# jobs' /control/start runs the job's first step before it replies (see
# jobs' control_start -> JobRunner.go), and /control/stop stops whatever
# is running: either can mean a navigate load+start (5s timeout each) or a
# waterbutt fill (12s - see jobs/app.py's WATERBUTT_TIMEOUT_S). At 2s a
# job whose first step was a fill was reported "couldn't reach jobs", and
# the mission aborted, while jobs went on and ran it (found in review
# 2026-10-01).
JOBS_START_STOP_TIMEOUT_S = 20.0

cfg = load_config()
service_cfg = cfg["services"]["missions"]
jobs_cfg = cfg["services"]["jobs"]

MISSIONS_DIR = Path(__file__).resolve().parent.parent / service_cfg["missions_dir"]
LOGS_DIR = MISSIONS_DIR / "logs"
JOBS_BASE_URL = peer_url("jobs")  # server-to-server, see navigate/app.py's own DRIVE_BASE_URL comment

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)


def start_job(name, start_index=0):
    # jobs' own /control/start returns either {"ok": False, "reason":
    # ...} (refused before even trying - bad start_index, no steps) or
    # the full status dict with no "ok" key at all (go() was called,
    # whatever its outcome). Normalised here to the same {"ok": bool,
    # "reason": ...} shape every other injected start_* callable in
    # this project returns, so MissionRunner doesn't need to know about
    # jobs' particular response shape.
    try:
        resp = requests.post(f"{JOBS_BASE_URL}/control/start", json={"name": name, "start_index": start_index}, timeout=JOBS_START_STOP_TIMEOUT_S)
        data = resp.json()
    except requests.exceptions.RequestException:
        return {"ok": False, "reason": "couldn't reach jobs"}
    if data.get("ok") is False:
        return data
    if data.get("state") == "stopped_ok":
        # The job finished synchronously, inside this same call - e.g. a
        # single-step job whose only step was legitimately skipped (a
        # "fill" refused by waterbutt - see jobs-prd.md's "Water butt
        # fill refusal") rather than run. Not a failure to start: let
        # MissionRunner's own tick() pick this up as a normal completed
        # step, same as if it had watched the job run and finish. Found
        # live 2026-09-03 - "Fill with water" is exactly this shape, and
        # every refusal was aborting the whole mission over it.
        return {"ok": True}
    if data.get("state") != "running":
        # The job's own first step (or its own continuity/entry check)
        # already failed synchronously inside jobs' go() - surface that
        # as this step's own failure reason, same as a job step surfaces
        # navigate's own abort_reason.
        return {"ok": False, "reason": data.get("abort_reason") or f"jobs is unexpectedly {data.get('state')!r}"}
    return {"ok": True}


def stop_job():
    try:
        requests.post(f"{JOBS_BASE_URL}/control/stop", timeout=JOBS_START_STOP_TIMEOUT_S)
    except requests.exceptions.RequestException:
        logging.warning("[missions] Couldn't reach jobs to stop")


def job_status():
    try:
        resp = requests.get(f"{JOBS_BASE_URL}/control/status", timeout=JOBS_TIMEOUT_S)
        return resp.json()
    except requests.exceptions.RequestException:
        # Not "idle" - see control.py's JOBS_UNREACHABLE_ABORT_S.
        return {"state": "unreachable", "abort_reason": None}


runner = MissionRunner(start_job, stop_job, job_status)

# Through log_writer (shared/queued_writer.py), never written inline -
# _append_log runs in _tick_loop (which starts each next job) and in
# request handlers. Same reasoning as jobs/app.py's log_writer.
log_writer = QueuedWriter("missions")
_log_path = None
_logged_step_count = 0


def _start_new_log(mission_name):
    """Fresh log per mission run, same reasoning as jobs' own per-run
    log (see jobs-prd.md's "Logging") — an unattended mission-length
    run needs to be diagnosable after the fact, not just while someone
    happens to be watching."""
    global _log_path, _logged_step_count
    timestamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
    _log_path = LOGS_DIR / f"{mission_name}_{timestamp}.jsonl"
    _logged_step_count = 0
    _append_log({"event": "mission_start", "mission": mission_name})


def _append_log(entry: dict):
    if _log_path is None:
        return
    log_writer.put(_log_path, json.dumps({"t": time.time(), **entry}, default=str) + "\n")


def _sweep_old_logs():
    """Run once at startup — logs accumulate, so old ones need actual
    cleanup (see jobs/app.py's own version of this)."""
    if not LOGS_DIR.exists():
        return
    cutoff = time.time() - service_cfg["log_retention_days"] * 86400
    for file in LOGS_DIR.glob("*.jsonl"):
        if file.stat().st_mtime < cutoff:
            file.unlink()


def _tick_loop():
    global _logged_step_count
    period = 1.0 / service_cfg["mission_status_hz"]
    while True:
        runner.tick()
        status = runner.status()
        log = status["step_log"]
        for entry in log[_logged_step_count:]:
            _append_log({"event": "step_result", **entry})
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
# Proxies through jobs (which itself proxies to navigate) rather than
# talking to navigate directly - missions never skips a layer, same
# "one process per responsibility" boundary as everywhere else in this
# project (see jobs/app.py's own jog_manual for the next hop down).
# Needed for the same reason jobs grew one: lining the robot up at
# wherever the next job's own first path actually starts, which a
# mission spanning several jobs won't always leave the robot sitting
# at already.


@app.route("/jog/manual", methods=["POST"])
def jog_manual():
    payload = request.get_json(force=True)
    try:
        resp = requests.post(
            f"{JOBS_BASE_URL}/jog/manual",
            json={"left_mps": payload["left_mps"], "right_mps": payload["right_mps"]},
            timeout=JOBS_TIMEOUT_S,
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
        resp = requests.post(f"{JOBS_BASE_URL}{path}", json=request.get_json(silent=True) or {}, timeout=JOBS_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


# --- Jobs proxy (Create/Edit mission page's job dropdown, and the Run
# page's "next job" path preview) ---
#
# The browser fetches this, not jobs directly — same reasoning as
# jobs' own /api/navigate-paths proxy: a cross-origin fetch() is
# subject to CORS, and jobs doesn't send CORS headers.


@app.route("/api/available-jobs")
def api_available_jobs():
    try:
        resp = requests.get(f"{JOBS_BASE_URL}/api/jobs", timeout=JOBS_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


@app.route("/api/jobs/<name>")
def api_job(name):
    """A job's own steps, so the Run page can find its first run_path
    step and preview that path — the thing the robot actually needs to
    be lined up against before starting from this job."""
    try:
        resp = requests.get(f"{JOBS_BASE_URL}/api/jobs/{name}", timeout=JOBS_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


@app.route("/api/navigate-paths/<name>")
def api_navigate_path_points(name):
    """A path's actual lat/lon points, proxied one hop further through
    jobs' own already-existing proxy to navigate — same reasoning as
    api_job above."""
    try:
        resp = requests.get(f"{JOBS_BASE_URL}/api/navigate-paths/{name}", timeout=JOBS_TIMEOUT_S)
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


# --- Mission storage API ---


@app.route("/api/missions")
def api_list_missions():
    return jsonify(missions_module.list_missions(MISSIONS_DIR))


@app.route("/api/missions/<name>")
def api_get_mission(name):
    try:
        return jsonify(missions_module.load_mission(MISSIONS_DIR, name))
    except (FileNotFoundError, missions_module.InvalidMissionName):
        abort(404)


@app.route("/api/missions/<name>", methods=["POST"])
def api_save_mission(name):
    payload = request.get_json(force=True)
    steps = payload["steps"]
    try:
        missions_module.save_mission(MISSIONS_DIR, name, steps)
    except missions_module.InvalidMissionName:
        abort(400)
    return jsonify({"warnings": []})


@app.route("/api/missions/<name>", methods=["DELETE"])
def api_delete_mission(name):
    try:
        missions_module.delete_mission(MISSIONS_DIR, name)
    except (FileNotFoundError, missions_module.InvalidMissionName):
        abort(404)
    return "", 204


# --- Mission control ---


@app.route("/control/start", methods=["POST"])
def control_start():
    payload = request.get_json(force=True)
    name = payload["name"]
    start_index = int(payload.get("start_index", 0))
    try:
        mission = missions_module.load_mission(MISSIONS_DIR, name)
    except (FileNotFoundError, missions_module.InvalidMissionName):
        abort(404)
    if not mission["steps"]:
        return jsonify({"ok": False, "reason": "mission has no steps"})
    if start_index < 0 or start_index >= len(mission["steps"]):
        return jsonify({"ok": False, "reason": "invalid start_index"})
    # The first job's own step to start at (see MissionRunner.go) -
    # range-checked by jobs itself, which knows the job's length.
    job_start_index = int(payload.get("job_start_index", 0))
    if job_start_index < 0:
        return jsonify({"ok": False, "reason": "invalid job_start_index"})
    _start_new_log(name)
    if job_start_index:
        _append_log({"event": "mission_resume", "start_index": start_index, "job_start_index": job_start_index})
    runner.go(name, mission["steps"], start_index, job_start_index)
    return jsonify(runner.status())


@app.route("/go-to-start", methods=["POST"])
def go_to_start():
    """The Run page's "Go to start": the start of the mission's first job
    (or the chosen start job), handed to jobs' /control/go-to-start,
    which drives it (jobs/go_to_start.py). Body: {name, start_index,
    confirmed}."""
    payload = request.get_json(force=True)
    if runner.status()["state"] == "running":
        return jsonify({"ok": False, "reason": "a mission is already running"})
    try:
        mission = missions_module.load_mission(MISSIONS_DIR, payload.get("name", ""))
    except (FileNotFoundError, missions_module.InvalidMissionName):
        return jsonify({"ok": False, "reason": "no such mission"})
    start_index = int(payload.get("start_index") or 0)
    job = next((s.get("job") for s in mission["steps"][start_index:] if s.get("job")), None)
    if job is None:
        return jsonify({"ok": False, "reason": "the mission has no job to go to"})
    try:
        resp = requests.post(f"{JOBS_BASE_URL}/control/go-to-start",
                             json={"job": job, "confirmed": bool(payload.get("confirmed"))}, timeout=10)
    except requests.exceptions.RequestException:
        return jsonify({"ok": False, "reason": "couldn't reach the jobs service"})
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


@app.route("/control/resume", methods=["POST"])
def control_resume():
    """Carries on a mission that ended partway (aborted, or stopped)
    from runner.resume_point: the same job, at the step that failed or
    was stopped. Refuses if the saved mission no longer has that job at
    that position - it's been edited since, so the resume point no
    longer means what it did."""
    status = runner.status()
    if status["state"] == "running":
        return jsonify({"ok": False, "reason": "a mission is already running"})
    point = status["resume_point"]
    if not point:
        return jsonify({"ok": False, "reason": "nothing to resume"})
    name = status["mission_name"]
    try:
        mission = missions_module.load_mission(MISSIONS_DIR, name)
    except (FileNotFoundError, missions_module.InvalidMissionName):
        return jsonify({"ok": False, "reason": f"mission {name!r} no longer exists"})
    steps = mission["steps"]
    if point["step_index"] >= len(steps) or steps[point["step_index"]].get("job") != point["job"]:
        return jsonify({"ok": False, "reason": "the mission has been edited since - choose where to start instead"})
    _start_new_log(name)
    _append_log({"event": "mission_resume", "start_index": point["step_index"], "job_start_index": point["job_step_index"]})
    runner.go(name, steps, point["step_index"], point["job_step_index"])
    return jsonify(runner.status())


@app.route("/control/stop", methods=["POST"])
def control_stop():
    _append_log({"event": "operator_stop"})
    runner.stop()
    return "", 204


@app.route("/control/status")
def control_status():
    return jsonify(runner.status())


@sock.route("/ws/missions")
def ws_missions(ws):
    period = 1.0 / MISSIONS_STATUS_HZ
    while True:
        ws.send(json.dumps(runner.status()))
        time.sleep(period)


# --- Pages ---


def run_context():
    return {"missions": missions_module.list_missions(MISSIONS_DIR)}


def missions_context():
    return {"missions": missions_module.list_missions(MISSIONS_DIR)}


register_pages(
    app,
    PAGES_DIR,
    index_slug="run",
    context_providers={
        "run": run_context,
        "missions": missions_context,
    },
)


if __name__ == "__main__":
    _sweep_old_logs()
    log_writer.start()
    threading.Thread(target=_tick_loop, daemon=True).start()

    app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
