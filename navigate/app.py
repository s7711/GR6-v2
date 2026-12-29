"""GR6-v2 navigate: records and drives paths — pure-pursuit path
following against `drive`'s /command/auto, live position from
`oxts-nav`'s feed, per-segment clearance tolerance (not one fixed
global). See navigate-prd.md for the requirements this implements.
"""

import datetime
import json
import logging
import math
import queue
import sys
import threading
import time
from pathlib import Path

import requests
from flask import Flask, abort, jsonify, request
from flask_sock import Sock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared import events  # noqa: E402 - the manager's event log, see shared/events.py
from shared.machines import peer_url  # noqa: E402 - see shared/machines.py
from shared.feed_client import FeedClient  # noqa: E402
from shared.web import register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

import geometry  # noqa: E402
import paths  # noqa: E402
from control import PathRunner  # noqa: E402
from feed import NavigateFeedServer  # noqa: E402
from gnss_hold import GnssHold  # noqa: E402
from lost_hold import LostHold, ZeroVelocityGad  # noqa: E402
from obstacle_stop import ObstacleStop  # noqa: E402
from turn_control import TurnRunner  # noqa: E402
from jog_move import JogMover  # noqa: E402

PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"
NAVIGATE_STATUS_HZ = 5
DRIVE_TIMEOUT_S = 0.5
OXTSNAV_TIMEOUT_S = 0.5
MOVE_FORWARD_CLEARANCE_M = 0.5  # generous fixed clearance for this one internal segment — not authored into a saved path, so no need to prompt for it
MOVE_FORWARD_TIMEOUT_S = 20.0  # safety cap — should never actually take this long for a 2m nudge

# The run/create-path pages poll /control/entry-check while the operator
# is lining the robot up — same journal-flooding concern as drive's jog
# page (see drive/app.py). Drop routine 200s to WARNING.
logging.getLogger("werkzeug").setLevel(logging.WARNING)

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)

cfg = load_config()
service_cfg = cfg["services"]["navigate"]
drive_cfg = cfg["services"]["drive"]
oxtsnav_cfg = cfg["services"]["oxts-nav"]

PATHS_DIR = Path(__file__).resolve().parent.parent / service_cfg["paths_dir"]
DRIVE_BASE_URL = peer_url("drive")  # server-to-server (shared/machines.py) — not a browser-facing URL, see shared/web.py's service_url for that case
JOBS_BASE_URL = peer_url("jobs")  # only for the page's "Go to start" (proxied, no CORS)
OXTSNAV_BASE_URL = peer_url("oxts-nav")  # same — see "Aruco priority" in navigate-prd.md
LOGS_DIR = PATHS_DIR / "logs"  # one retained file per run — see jobs'/missions' identical convention; viewed via the "viewer" service now, see viewer-prd.md

# A separate, never-swept file (unlike LOGS_DIR's log_retention_days) - one
# line per detected control-loop stall, so "how often does this happen" can
# be answered weeks later. journald can't do this (Storage=volatile - wiped
# every reboot) and LOGS_DIR's per-run logs only last a couple of days.
# Found live 2026-09-07: a 1.43s gap in a run's debug log (no "no position"
# abort, so not oxts-nav feed loss - see _current_position()) coincided with
# a heading-error abort, most likely because drive kept executing its last
# commanded turn the whole time navigate itself wasn't ticking (drive has
# its own independent 2s command timeout - see pico/main.py's
# CMD_TIMEOUT_MS), sailing the robot straight through the target heading.
STALL_LOG_PATH = PATHS_DIR / "control_stall_log.jsonl"
STALL_THRESHOLD_S = 0.5  # 5x control_hz's own 0.1s period - well above normal scheduling jitter

# GNSS-rejection hold - see gnss_hold.py. One line when an event starts
# and one when it ends, in a never-swept file beside STALL_LOG_PATH's for
# the same reason: "how often does this happen" (Ben, 2026-10-02). Named
# here and joined to PATHS_DIR when written, so tests that point PATHS_DIR
# at a temp dir never write to this robot's real file.
GNSS_HOLD_LOG_NAME = "gnss_hold_log.jsonl"
gnss_hold = GnssHold(service_cfg["gnss_hold_reject_threshold"], service_cfg["gnss_hold_settle_s"])
GNSS_HOLD_MAX_S = service_cfg["gnss_hold_max_s"]
_gnss_hold_event = {}  # the current event's start details, for its "end" line

# Stop when lost - see lost_hold.py. Its own never-swept event log, as GNSS_HOLD_LOG_NAME.
LOST_HOLD_LOG_NAME = "lost_hold_log.jsonl"
lost_hold = LostHold(service_cfg["lost_hold_accuracy_m"], service_cfg["lost_hold_s"],
                     service_cfg["lost_hold_max_cycles"], service_cfg["lost_hold_zupt_hz"])
zero_velocity = ZeroVelocityGad(cfg["xnav_ip"], service_cfg["lost_hold_zupt_sd_mps"])

# Obstacle stop - see obstacle_stop.py. Off unless config says so; its
# own never-swept event log, as GNSS_HOLD_LOG_NAME.
OBSTACLE_STOP_LOG_NAME = "obstacle_stop_log.jsonl"
ROBOT_FOOTPRINT = {  # turn check's outline, from the axle centre (Ben, 2026-12-20)
    "front": service_cfg.get("robot_front_m", 0.18), "rear": service_cfg.get("robot_rear_m", 0.31),
    "half_width": service_cfg.get("robot_width_m", 0.467) / 2, "axle_back": service_cfg.get("axle_behind_imu_m", 0.083)}
obstacle_stop = ObstacleStop(service_cfg.get("obstacle_stop", False), service_cfg.get("obstacle_stop_m", 0.5),
                             service_cfg.get("obstacle_stop_max_age_s", 1.0), ROBOT_FOOTPRINT,
                             service_cfg.get("obstacle_turn_margin_m", 0.2),
                             service_cfg.get("obstacle_side_margin_m", 0.15))
OBSTACLE_POLL_HZ = 5
OBSTACLE_TIMEOUT_S = 0.3

CONTROL_CONFIG = {
    "entry_max_distance_m": service_cfg["entry_max_distance_m"],
    "entry_max_heading_deg": service_cfg["entry_max_heading_deg"],
    "lookahead_distance_m": service_cfg["lookahead_distance_m"],
    "heading_gain": service_cfg["heading_gain"],
    "cte_gain": service_cfg["cte_gain"],
    "localisation_accuracy_limit_m": service_cfg["localisation_accuracy_limit_m"],
    "max_heading_correction_deg": service_cfg["max_heading_correction_deg"],
    "wheel_base_m": drive_cfg["wheel_base_m"],
    "stall_check_window_s": service_cfg["stall_check_window_s"],
    "stall_min_distance_m": service_cfg["stall_min_distance_m"],
    "path_max_speed_mps": service_cfg["path_max_speed_mps"],
    "motor_max_speed_mps": service_cfg["motor_max_speed_mps"],
    # Corners: stop and turn (navigate-prd.md) - the turn uses the same
    # settings as a turn_to_heading step.
    "corner_turn_deg": service_cfg["corner_turn_deg"],
    "turn_tolerance_deg": service_cfg["turn_tolerance_deg"],
    "turn_gain": service_cfg["turn_gain"],
    "turn_max_rate_rad_s": service_cfg["turn_max_rate_rad_s"],
    "turn_max_mps": service_cfg["turn_max_mps"],
    "turn_stall_min_deg": service_cfg["turn_stall_min_deg"],
}

TURN_CONFIG = {
    "wheel_base_m": drive_cfg["wheel_base_m"],
    "turn_gain": service_cfg["turn_gain"],
    "turn_max_rate_rad_s": service_cfg["turn_max_rate_rad_s"],
    "turn_max_mps": service_cfg["turn_max_mps"],
    "stall_check_window_s": service_cfg["stall_check_window_s"],
    "turn_stall_min_deg": service_cfg["turn_stall_min_deg"],
}


def send_velocity(left_mps, right_mps):
    try:
        requests.post(
            f"{DRIVE_BASE_URL}/command/auto",
            json={"left_mps": left_mps, "right_mps": right_mps},
            timeout=DRIVE_TIMEOUT_S,
        )
    except requests.exceptions.RequestException:
        logging.warning("[navigate] Couldn't reach drive to send a velocity command")


def send_pump(on):
    try:
        requests.post(f"{DRIVE_BASE_URL}/pump", json={"on": on}, timeout=DRIVE_TIMEOUT_S)
    except requests.exceptions.RequestException:
        logging.warning("[navigate] Couldn't reach drive to send a pump command")


# --- Aruco priority (added 2026-08-14) — see navigate-prd.md ---
#
# oxts-nav owns the actual GNSS toggle and the 3s no-marker fallback
# (see its gnss_mode.py) - navigate's job is only to ask for it at the
# right moments: entering when a flagged path's run actually starts,
# leaving whenever that run ends, by whatever means (finished, aborted,
# or an operator Stop). _aruco_priority_active_for_run tracks whether
# *this* run is the one that asked, so an ordinary run never sends a
# spurious "back to normal" - though that call is harmless/idempotent
# either way (see gnss_mode.py's exit_aruco_priority).
_aruco_priority_active_for_run = False


def _maybe_enter_aruco_priority():
    global _aruco_priority_active_for_run
    if _current_path_name is None:
        return
    if not paths.load_flags(PATHS_DIR, _current_path_name).get("aruco_priority"):
        return
    _aruco_priority_active_for_run = True
    try:
        requests.post(f"{OXTSNAV_BASE_URL}/gnss/aruco-priority", timeout=OXTSNAV_TIMEOUT_S)
    except requests.exceptions.RequestException:
        logging.warning("[navigate] Couldn't reach oxts-nav to enter aruco-priority mode")


def _end_aruco_priority_if_active():
    global _aruco_priority_active_for_run
    if not _aruco_priority_active_for_run:
        return
    _aruco_priority_active_for_run = False
    try:
        requests.post(f"{OXTSNAV_BASE_URL}/gnss/normal", timeout=OXTSNAV_TIMEOUT_S)
    except requests.exceptions.RequestException:
        logging.warning("[navigate] Couldn't reach oxts-nav to restore normal GNSS")


nav_client = FeedClient(oxtsnav_cfg["nav_feed_socket"], default={"nav": {}, "status": {}, "connection": {}})
drive_client = FeedClient(drive_cfg["drive_feed_socket"], default={})
runner = PathRunner(CONTROL_CONFIG, send_velocity, send_pump)
turn_runner = TurnRunner(TURN_CONFIG, send_velocity)


def send_velocity_manual(left_mps, right_mps):
    """For jog-pad moves: drive's manual endpoint, so a jog takes over
    from a running job (and holds it off) exactly as the old joystick
    did - see drive's control.py ControlArbiter."""
    try:
        requests.post(
            f"{DRIVE_BASE_URL}/command/manual",
            json={"left_mps": left_mps, "right_mps": right_mps},
            timeout=DRIVE_TIMEOUT_S,
        )
    except requests.exceptions.RequestException:
        logging.warning("[navigate] Couldn't reach drive to send a jog command")


jog_mover = JogMover(CONTROL_CONFIG, TURN_CONFIG, send_velocity_manual)

_recording_lock = threading.Lock()
_recording_points = []

# Which saved path is currently loaded - PathRunner itself only ever
# sees raw points, not a name (see control.py), so this is tracked
# here instead, purely for display: the Run page's own dropdown/map
# only updated in response to *that page's own* Load button being
# clicked, so a path loaded a different way (the Paths page's own Run
# button, or a job driving navigate directly) left the page showing
# nothing useful despite navigate actually running something real.
# Published in the feed below so any page watching it can stay in sync
# regardless of how the path got loaded.
_current_path_name = None

# Which of runner/turn_runner is the one whose status/debug-log actually
# matters right now (added 2026-08-18 alongside turn_runner) - only one
# of the two is ever "running" at a time (both /control/start and
# /control/turn refuse to start while the other is), but once a run
# finishes its terminal state (stopped_ok/aborted) needs to keep being
# reported until something else starts, exactly like _current_path_name
# already does for path runs - this is that same idea, generalised to
# cover which *kind* of run it was.
_active_kind = "path"  # "path" | "turn"


def _current_position():
    """{"lat":, "lon":, "heading_deg":, "horizontal_accuracy_m":,
    "horizontal_speed_mps":, "wheel_left_mps":, "wheel_right_mps":}
    from oxts-nav's and drive's live feeds (Lat/Lon there are radians;
    converted to degrees here since that's what geometry.py/paths.py
    both expect), or None if no fix has been received yet.
    horizontal_speed_mps is the xNAV's own INS-derived ground speed
    (hypot of its Vn/Ve velocity components); wheel_left_mps/
    wheel_right_mps are drive's own real per-wheel measured speed
    (LM_vel_filt_mps/RM_vel_filt_mps, straight from the firmware's FV
    telemetry) - both logged purely for comparison against each other
    and against control.py's *commanded* left_mps/right_mps (see
    drive-prd.md/wheelspeed's counts_per_metre calibration question;
    note PathRunner.status()'s left_mps/right_mps below are the
    differential-drive *command*, not a measurement - don't confuse
    the two when reading a log). Not used for control.

    Raw GNSS fix-status fields (InsNavMode, GnssPosMode, etc) briefly
    lived here too (2026-09-07) as a stopgap while oxts-nav had no
    logging of its own — removed 2026-09-08 now that oxts-nav logs them
    continuously itself (see data_log.py); cross-reference that service's
    own log instead of expecting them in this one. The viewer's
    timescale/legend features were added the same day specifically to
    make that cross-referencing easy."""
    payload = nav_client.latest()
    nav = payload.get("nav", {})
    status = payload.get("status", {})
    if "Lat" not in nav or "Lon" not in nav or "Heading" not in nav:
        return None
    north_acc = status.get("NorthAcc")
    east_acc = status.get("EastAcc")
    horizontal_accuracy_m = (
        math.hypot(north_acc, east_acc) if north_acc is not None and east_acc is not None else None
    )
    vn = nav.get("Vn")
    ve = nav.get("Ve")
    horizontal_speed_mps = math.hypot(vn, ve) if vn is not None and ve is not None else None
    drive_state = drive_client.latest()
    return {
        "lat": math.degrees(nav["Lat"]),
        "lon": math.degrees(nav["Lon"]),
        "heading_deg": nav["Heading"],
        "horizontal_accuracy_m": horizontal_accuracy_m,
        "horizontal_speed_mps": horizontal_speed_mps,
        "wheel_left_mps": drive_state.get("LM_vel_filt_mps"),
        "wheel_right_mps": drive_state.get("RM_vel_filt_mps"),
        "gnss_pos_reject": status.get("GnssPosReject"),  # drives the GNSS-rejection hold - see gnss_hold.py
    }


_debug_log_path = None
_issued_debug_log_paths = set()  # see _start_new_debug_log


def _start_new_debug_log():
    """Called when a run starts — a fresh, retained file per run (see
    jobs'/missions' identical convention), not a single overwritten
    file, so past runs can be compared afterward. Filename is a
    yymmdd_hhmmss timestamp plus the path name (path names are already
    validated slash/dot-free on save — see paths.py's _validate_name —
    so no extra sanitising is needed here), so a plain `ls` already
    says what each file was without opening it. The path name is also
    written on every line below — that's the one an actual viewer
    should key off, since a filename could in principle collide or get
    truncated; the name in the filename is just a convenience mirror
    of it.

    Nothing stops this being called (a new /control/start or /control/
    turn) while a previous run's LOG_TAIL_AFTER_STOP_S tail is still
    being written - reassigning _debug_log_path here just means that
    tail's remaining lines never get queued, so the old run's log ends
    up shorter than a full tail (whatever had already been enqueued
    still lands in the right file - see _append_debug_log's own
    comment on why that can't cross-contaminate the new run's log)."""
    global _debug_log_path
    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
    # A turn has no path name of its own - label its log with the target
    # heading instead, same reasoning (a plain `ls` already says what it
    # was).
    if _active_kind == "turn" and turn_runner.target_heading_deg is not None:
        label = f"turn_{turn_runner.target_heading_deg:.0f}deg"
    else:
        label = _current_path_name
    stem = f"{timestamp}_{label}" if label else timestamp
    candidate = LOGS_DIR / f"{stem}.jsonl"
    suffix = 1
    while candidate.exists() or candidate in _issued_debug_log_paths:
        # Two starts within the same second (e.g. a quick real Start,
        # Stop, Start again, or two tests running fast) — never
        # silently overwrite an existing run's log. _issued_debug_log_paths
        # covers a file whose creation is still sitting in the queue.
        candidate = LOGS_DIR / f"{stem}_{suffix}.jsonl"
        suffix += 1
    _debug_log_path = candidate
    _issued_debug_log_paths.add(candidate)
    # Created by the writer thread, NOT here: this runs inside the
    # /control/start and /control/turn request handlers, and creating a
    # file on this SD card was measured taking up to 3.2s (2026-10-01).
    # jobs gives navigate 2s to reply, so a slow create made jobs report
    # "couldn't reach navigate" and abort a run that navigate had in fact
    # already started - twice in one afternoon's bore-sight runs.
    _debug_log_queue.put((candidate, ""))


# Every debug/stall log write funnels through this queue instead of
# opening/writing a file inline - found live 2026-09-09: this used to
# write to disk directly from _control_tick() (the same loop that also
# steps PathRunner/TurnRunner and sends drive commands), and a real SD
# card write stall there is indistinguishable, from the control loop's
# own perspective, from any other cause of a stalled tick. See
# _debug_log_writer_loop and control_stall_log.jsonl's own history of
# "Control loop stalled" warnings - some of those were probably this,
# not oxts-nav/wifi.
_debug_log_queue = queue.Queue()


def _write_debug_log_line(path, line):
    try:
        with open(path, "a") as f:
            f.write(line)
    except OSError as e:
        logging.warning("[navigate] Couldn't write debug log %s: %s", path, e)


def _debug_log_writer_loop():
    # Not critical - this thread exists so a slow disk write can never
    # delay _control_tick(). See _control_loop()'s CRITICAL THREAD note.
    while True:
        path, line = _debug_log_queue.get()
        _write_debug_log_line(path, line)


def _drain_debug_log_queue():
    """Synchronously flushes any pending debug/stall-log lines. Only
    used by tests: they call _append_debug_log()/_control_tick()
    directly without _debug_log_writer_loop running as a background
    thread, and need deterministic file contents right afterwards."""
    while not _debug_log_queue.empty():
        _write_debug_log_line(*_debug_log_queue.get_nowait())


def _append_debug_log(position):
    if _debug_log_path is None:
        return
    if _active_kind == "turn":
        entry = {"t": time.time(), "path_name": None, **position, **turn_runner.status()}
    else:
        entry = {"t": time.time(), "path_name": _current_path_name, **position, **runner.status()}
    # _debug_log_path is captured here, at enqueue time, so a run
    # starting a fresh log immediately after this tick can't redirect an
    # already-queued line onto the new file.
    _debug_log_queue.put((_debug_log_path, json.dumps(entry, default=str) + "\n"))


def _sweep_old_debug_logs():
    """Run once at startup, same as jobs'/missions' own sweep — logs
    accumulate now (one retained file per run), so old ones need
    actual cleanup."""
    if not LOGS_DIR.exists():
        return
    cutoff = time.time() - service_cfg["log_retention_days"] * 86400
    for file in LOGS_DIR.glob("*.jsonl"):
        if file.stat().st_mtime < cutoff:
            file.unlink()


_control_loop_last_state = "idle"
# Set the moment state leaves "running" (naturally finishing -> "stopped_ok",
# or aborting -> "aborted" - see control.py/turn_control.py). Used to bound
# the debug log's tail below - found live 2026-08-31 that neither of those
# states is "idle", and nothing else ever moves state back to idle on its
# own, so without this bound the log kept appending at control_hz forever
# (one file grew to 689k lines/~19 hours) until the next path was loaded.
# Only an operator-pressed Stop (PathRunner.stop()/TurnRunner.stop(), which
# set state straight to "idle") ever ended it before this fix.
_terminal_state_entered_at = None
LOG_TAIL_AFTER_STOP_S = 5.0  # raised from 2.0 (2026-09-14) - 2s cut off before the robot had actually settled after an abort; still deliberately short - "let me see what happens right after it stops", not an unbounded idle recording. If a new run starts before this tail elapses (nothing stops that - see _start_new_debug_log's docstring), the previous run's tail is simply cut short at that point, not corrupted or merged with the new run's own log.


def _write_gnss_hold_event(entry):
    _debug_log_queue.put((PATHS_DIR / GNSS_HOLD_LOG_NAME, json.dumps({"t": time.time(), **entry}, default=str) + "\n"))


def _active_run_label():
    """What was running when a GNSS-rejection event started - "path",
    "turn", or None - for its log line."""
    if _active_kind == "turn":
        return "turn" if turn_runner.status()["state"] == "running" else None
    return "path" if runner.status()["state"] == "running" else None


def _track_gnss_hold(position, now):
    """Updates gnss_hold from this tick's GnssPosReject and logs an
    event's start/end. Runs every tick with a position, whatever is
    running, so the log counts every event, not only ones that held a
    run."""
    global _gnss_hold_event
    change = gnss_hold.update(position.get("gnss_pos_reject"), now)
    if change == "started":
        running = _active_run_label()
        _gnss_hold_event = {
            "running": running,
            "path_name": _current_path_name if running == "path" else None,
            "held_run": False,
        }
        logging.warning(
            "[navigate] xNAV rejecting GNSS (GnssPosReject %s >= %s)%s",
            position.get("gnss_pos_reject"), gnss_hold.threshold,
            f" - holding the {running}" if running else "",
        )
        _write_gnss_hold_event({
            "event": "start", **_gnss_hold_event, "reject": position.get("gnss_pos_reject"),
            "lat": position["lat"], "lon": position["lon"],
        })
    elif change == "ended":
        duration_s = now - gnss_hold.started_at
        logging.warning("[navigate] GNSS settled after %.0fs - resuming", duration_s)
        _write_gnss_hold_event({
            "event": "end", **_gnss_hold_event, "duration_s": round(duration_s, 1),
            "peak_reject": gnss_hold.peak_reject, "relapses": gnss_hold.relapses,
            "lat": position["lat"], "lon": position["lon"],
        })
        _gnss_hold_event = {}


def _held_for_gnss(run, position, now):
    """True if `run` (runner or turn_runner) is running and the xNAV is
    rejecting GNSS: the run is held instead of stepped (stopped, still
    "running"), and aborted only if things haven't settled within
    gnss_hold_max_s (jobs has no step timeout of its own, so an event
    that never settled would otherwise wait forever). False means step
    it as normal. Jog-pad moves are never held (Ben, 2026-12-04): when
    GNSS misbehaves, a person may be exactly who needs to move it."""
    if not (gnss_hold.active and run.status()["state"] == "running"):
        return False
    duration_s = gnss_hold.duration_s(now)
    if duration_s > GNSS_HOLD_MAX_S:
        run.abort_if_running(
            f"GNSS still not settled after a {duration_s:.0f}s hold (gnss_hold_max_s {GNSS_HOLD_MAX_S:.0f})"
        )
        _write_gnss_hold_event({"event": "gave_up", **_gnss_hold_event, "duration_s": round(duration_s, 1)})
        return True
    remaining = gnss_hold.settle_remaining_s(now)
    if remaining is None:
        reason = f"xNAV rejecting GNSS (GnssPosReject {position.get('gnss_pos_reject')}) - holding"
    else:
        reason = f"GNSS settling - resuming in {remaining:.0f}s"
    run.hold(reason)
    _gnss_hold_event["held_run"] = True
    return True


def _write_lost_hold_event(entry):
    _debug_log_queue.put((PATHS_DIR / LOST_HOLD_LOG_NAME, json.dumps({"t": time.time(), **entry}, default=str) + "\n"))


def _send_zero_velocity(now_monotonic):
    """One zero-velocity GAD update stamped with GPS time now (navigate and
    oxts-nav share a machine's monotonic clock - see ncomrx.machine_time_to_gps)."""
    offset = nav_client.latest().get("connection", {}).get("timeOffset")
    if offset is None:
        return False
    gt = now_monotonic + offset
    return zero_velocity.send(int(gt // 604800), gt % 604800)


def _held_when_lost(run, position, now):
    """Stop when lost (lost_hold.py): True if `run` is running and held
    (stopped, still "running") because the xNAV's horizontal accuracy is
    poor, or was just aborted after lost_hold_max_cycles holds. False
    means step it as normal."""
    if run.status()["state"] != "running":
        lost_hold.reset()
        return False
    acc = position.get("horizontal_accuracy_m")
    change = lost_hold.update(acc, now)
    where = {"accuracy_m": None if acc is None else round(acc, 3), "lat": position["lat"], "lon": position["lon"],
             "running": _active_run_label(), "path_name": _current_path_name if _active_kind == "path" else None}
    if change in ("started", "again", "ended", "gave_up"):
        _write_lost_hold_event({"event": change, "cycle": lost_hold.cycle, "zupts_sent": lost_hold.zupts_sent, **where})
    acc_txt = "?" if acc is None else f"{acc:.2f}"
    if change == "started":
        logging.warning("[navigate] Lost: horizontal accuracy %.2f m > %.2f m - holding %.0f s with zero-velocity updates",
                        acc, lost_hold.accuracy_m, lost_hold.hold_s)
        events.note("navigate", "Navigate", f"xNAV accuracy {acc_txt} m - stopped and holding still", ok=False)
    elif change == "ended":
        logging.warning("[navigate] Accuracy back to %s m - resuming", acc_txt)
        events.note("navigate", "Navigate", f"xNAV accuracy back to {acc_txt} m - carrying on", ok=True)
        return False
    elif change == "gave_up":
        run.abort_if_running(f"still lost after {lost_hold.max_cycles} holds of {lost_hold.hold_s:.0f}s "
                             f"(horizontal accuracy {acc_txt} m > {lost_hold.accuracy_m:.2f} m)")
        return True
    if not lost_hold.active:
        return False
    if lost_hold.zupt_due(position.get("wheel_left_mps"), position.get("wheel_right_mps"), now):
        _send_zero_velocity(now)
    run.hold(f"lost (accuracy {acc_txt} m) - zero-velocity hold {lost_hold.cycle}/{lost_hold.max_cycles}, "
             f"{lost_hold.remaining_s(now):.0f}s left")
    return True


def _write_obstacle_stop_event(entry):
    _debug_log_queue.put((PATHS_DIR / OBSTACLE_STOP_LOG_NAME, json.dumps({"t": time.time(), **entry}, default=str) + "\n"))


def _stopped_for_obstacle(position, now):
    """Obstacle stop (obstacle_stop.py): True if the path run was just
    aborted for an obstacle ahead. Not during a corner's turn on the spot."""
    status = runner.status()
    if status["state"] != "running":
        return False
    if status.get("corner_turn") is not None:
        return _turn_blocked(runner, status["corner_turn"], position, now)
    reason = obstacle_stop.reason(now, position["heading_deg"])
    if reason is None:
        return False
    _write_obstacle_stop_event({"event": "stop", "ahead_m": obstacle_stop.last_ahead_m,
                                "stop_m": obstacle_stop.stop_m, "lat": position["lat"], "lon": position["lon"],
                                "heading_deg": position["heading_deg"], "path_name": _current_path_name})
    logging.warning("[navigate] Obstacle stop: %s", reason)
    events.note("navigate", "Navigate", f"obstacle stop: {reason}", ok=False)
    runner.abort_if_running(reason)
    return True


def _turn_blocked(run, target_heading_deg, position, now):
    """Turn check (obstacle_stop.py): True if this turn on the spot (to
    target, the short way, as the turn goes) was just aborted because it
    would sweep the robot too close to an obstacle."""
    turn_deg = geometry.angle_diff(target_heading_deg, position["heading_deg"])
    reason = obstacle_stop.turn_reason(position["heading_deg"], turn_deg, now)
    if reason is None:
        return False
    _write_obstacle_stop_event({"event": "turn", "turn_deg": round(turn_deg, 1), "lat": position["lat"],
                                "lon": position["lon"], "heading_deg": position["heading_deg"],
                                "running": _active_run_label(), "reason": reason,
                                # a turn job's turn isn't on a path; _current_path_name is the last path run
                                "path_name": _current_path_name if run is runner else None})
    logging.warning("[navigate] Obstacle turn check: %s", reason)
    events.note("navigate", "Navigate", f"obstacle stop before turning: {reason}", ok=False)
    run.abort_if_running(reason)
    return True


def _obstacle_poll_loop():
    """Polls obstacle-geometry's nearest obstacle ahead while the
    obstacle stop is on - its own thread, never the control loop's (a
    slow or absent obstacle-geometry must not stall a tick)."""
    url = None
    while True:
        if obstacle_stop.enabled:
            ahead_m = age_s = near = None
            try:
                url = url or peer_url("obstacle-geometry") + "/api/live/ahead"
                body = requests.get(url, timeout=OBSTACLE_TIMEOUT_S).json()
                ahead_m, age_s, near = body.get("ahead_m"), body.get("age_s"), body.get("near")
            except Exception:
                pass  # not running / not configured: no report, which obstacle_stop treats as stale
            obstacle_stop.report(ahead_m, age_s, time.monotonic(), near)
        time.sleep(1.0 / OBSTACLE_POLL_HZ)


def _step_path_run(position, now):
    if _stopped_for_obstacle(position, now):
        return
    if not _held_for_gnss(runner, position, now) and not _held_when_lost(runner, position, now):
        runner.step(position["lat"], position["lon"], position["heading_deg"], position["horizontal_accuracy_m"])


def _step_turn(position, now):
    if (turn_runner.status()["state"] == "running" and turn_runner.target_heading_deg is not None
            and _turn_blocked(turn_runner, turn_runner.target_heading_deg, position, now)):
        return
    if not _held_for_gnss(turn_runner, position, now) and not _held_when_lost(turn_runner, position, now):
        turn_runner.step(position["heading_deg"])


def _stall_fault_reason():
    """drive's stall cutoff (Pico firmware 261128+) has cut the motors:
    a wheel was driven hard but its encoder barely moved for 0.5 s. The
    Pico then ignores every nonzero command until a stop, so a run in
    progress can't continue - say so now, rather than 5 s later as the
    stall guard's "moved only 0.01m ... - stuck?". The abort's own zero
    command (SV 0 0) clears the latch. None if there's no fault."""
    drive_state = drive_client.latest()
    left, right = drive_state.get("LM_stall_fault"), drive_state.get("RM_stall_fault")
    if not (left or right):
        return None
    wheels = "both wheels" if left and right else ("left wheel" if left else "right wheel")
    return f"stall cutoff: {wheels} jammed, drive cut the motors"


def _control_tick():
    """One control-loop iteration, factored out of _control_loop so it
    can be called directly in tests without the thread/sleep."""
    global _control_loop_last_state, _terminal_state_entered_at
    stall = _stall_fault_reason()
    if stall is not None:
        # Each is a no-op unless actually running.
        runner.abort_if_running(stall)
        turn_runner.abort_if_running(stall)
        jog_mover.abort_if_running(stall)
    position = _current_position()
    # Jog-pad move, if one is running (see jog_move.py). Independent of
    # the path/turn runners below: its commands go to drive's manual
    # endpoint, which already wins over theirs.
    jog_mover.step(position)
    if position is not None:
        _track_gnss_hold(position, time.monotonic())
    if position is None:
        # oxts-nav's feed has gone stale (xNAV disconnected/rebooting) -
        # a run in progress used to just silently stop being stepped,
        # leaving it in "running" forever with drive still holding
        # whatever velocity was last commanded (drive has no watchdog of
        # its own for "auto" commands, unlike a manual jog - see
        # control.py's ControlArbiter). Abort it properly instead, same
        # as any other abort reason, so the robot actually stops.
        if _active_kind == "turn":
            turn_runner.abort_if_running("no position - oxts-nav feed is stale/lost")
            state = turn_runner.status()["state"]
        else:
            runner.abort_if_running("no position - oxts-nav feed is stale/lost")
            state = runner.status()["state"]
    elif _active_kind == "turn":
        _step_turn(position, time.monotonic())
        state = turn_runner.status()["state"]
    else:
        _step_path_run(position, time.monotonic())
        runner.preview(position["lat"], position["lon"], position["heading_deg"])
        state = runner.status()["state"]
    # A path/turn can end by finishing or aborting entirely inside
    # step() above, with no HTTP call marking the moment - /control/stop
    # covers the operator-Stop case, this edge detection covers the
    # other two, so aruco priority always gets switched off and the log
    # tail's clock starts however the run actually ended.
    if _control_loop_last_state == "running" and state != "running":
        _terminal_state_entered_at = time.time()
        _end_aruco_priority_if_active()
        if _active_kind == "path":
            st = runner.status()
            _path_event_end("finished" if state == "stopped_ok" else f"aborted: {st.get('abort_reason')}",
                            state == "stopped_ok")
    in_tail = (
        state not in ("idle", "running")
        and _terminal_state_entered_at is not None
        and time.time() - _terminal_state_entered_at <= LOG_TAIL_AFTER_STOP_S
    )
    # Every control tick while running (or briefly after), not a
    # throttled ~1Hz snapshot - this is now the data an analysis tool
    # compares runs with, so it needs the same resolution the control
    # loop itself acts at (see navigate-prd.md's "Debug log").
    if position is not None and (state == "running" or in_tail):
        _append_debug_log(position)
    _control_loop_last_state = state


def _record_stall(gap_s):
    logging.warning("[navigate] Control loop stalled for %.2fs (expected ~%.2fs)", gap_s, 1.0 / service_cfg["control_hz"])
    entry = {"t": time.time(), "gap_s": gap_s, "state": _control_loop_last_state}
    # Through the same queue/writer as the debug log - the whole point
    # of this stall log is to catch the control loop blocking on
    # something it shouldn't; writing it inline here would be exactly
    # that mistake, in the code whose entire job is to detect it.
    _debug_log_queue.put((STALL_LOG_PATH, json.dumps(entry) + "\n"))


def _control_loop():
    # CRITICAL THREAD: this loop calls PathRunner/TurnRunner.step(),
    # which sends the actual drive commands (see control.py's
    # send_velocity -> requests.post to drive's /command/auto) - a
    # stalled tick here means the robot keeps whatever velocity was last
    # commanded for that long (drive has no watchdog of its own for
    # "auto" commands - see _control_tick()'s "no position" comment).
    # Nothing slower than memory belongs directly in this loop or in
    # _control_tick(): all logging is queued to _debug_log_writer_loop
    # instead (found live 2026-09-09 - this used to write debug-log
    # lines to disk inline, on every tick, from here).
    period = 1.0 / service_cfg["control_hz"]
    last_tick = time.monotonic()
    while True:
        _control_tick()
        now = time.monotonic()
        gap = now - last_tick
        if gap > STALL_THRESHOLD_S:
            _record_stall(gap)
        last_tick = now
        time.sleep(period)


@app.context_processor
def inject_urls():
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": service_url(browser_host, "manager") + "/",
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        # For the shared header's Aruco status badge — see
        # shared/web/static/sysstatus.js.
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",  # battery badge - see sysstatus.js
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",  # "W" badge - see sysstatus.js
    }


# --- Jog proxy (create-path page) ---
#
# The browser posts here, not directly to drive — a cross-origin fetch()
# (unlike the WebSockets everything else uses) is subject to CORS, and
# drive doesn't send CORS headers. Proxying server-to-server through
# navigate's own backend (same requests-based pattern already used for
# the control loop's send_velocity/send_pump) avoids needing to add CORS
# as a second cross-service mechanism — see feedback_prefer_existing_
# mechanisms in project memory.


@app.route("/jog/manual", methods=["POST"])
def jog_manual():
    payload = request.get_json(force=True)
    try:
        resp = requests.post(
            f"{DRIVE_BASE_URL}/command/manual",
            json={"left_mps": payload["left_mps"], "right_mps": payload["right_mps"]},
            timeout=DRIVE_TIMEOUT_S,
        )
    except requests.exceptions.RequestException:
        abort(502)
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


# --- Jog pad (shared/web/static/jog.js) - see jog_move.py ---


@app.route("/jog/move", methods=["POST"])
def jog_move():
    """Sent every ~150ms while a jog-pad button is held. A new move_id
    starts that button's move; repeats of the same one keep it going."""
    payload = request.get_json(force=True)
    return jsonify(jog_mover.hold(str(payload["move_id"]), payload["move"], _current_position()))


@app.route("/jog/release", methods=["POST"])
def jog_release():
    return jsonify(jog_mover.release())


# --- Path storage API ---


@app.route("/api/paths")
def api_list_paths():
    return jsonify(paths.list_paths(PATHS_DIR))


@app.route("/api/paths/<name>")
def api_get_path(name):
    try:
        return jsonify(paths.load_path(PATHS_DIR, name))
    except (FileNotFoundError, paths.InvalidPathName):
        abort(404)


@app.route("/api/paths/<name>/flags")
def api_get_path_flags(name):
    try:
        return jsonify(paths.load_flags(PATHS_DIR, name))
    except paths.InvalidPathName:
        abort(404)


@app.route("/api/paths/<name>/flags", methods=["POST"])
def api_save_path_flags(name):
    payload = request.get_json(force=True)
    try:
        paths.save_flags(PATHS_DIR, name, payload)
    except paths.InvalidPathName:
        abort(400)
    return "", 204


@app.route("/api/paths/<name>", methods=["DELETE"])
def api_delete_path(name):
    try:
        paths.delete_path(PATHS_DIR, name)
    except (FileNotFoundError, paths.InvalidPathName):
        abort(404)
    return "", 204


@app.route("/api/paths/<name>", methods=["POST"])
def api_save_path(name):
    """Save (or overwrite) a path from the Edit map page's in-browser
    point array — the write-side counterpart to the GET/DELETE above.
    Unlike /record/save (which saves the server-side recording buffer),
    the edited points come entirely from the request body: the editor
    never uses the recording buffer at all."""
    payload = request.get_json(force=True)
    points = payload["points"]
    if len(points) < 2:
        abort(400)
    try:
        paths.save_path(PATHS_DIR, name, points)
    except paths.InvalidPathName:
        abort(400)
    return "", 204


@app.route("/api/project", methods=["POST"])
def api_project():
    """{lat, lon} -> {lat, lon}, projected bearing_deg/distance_m
    forward — thin wrapper over geometry.project_forward so the Edit
    map page's N/S/E/W buttons use exactly the same maths as every
    other manual path edit, rather than a second, JS-side
    approximation of it (see navigate-prd.md's "Path editing")."""
    payload = request.get_json(force=True)
    new_lat, new_lon = geometry.project_forward(
        float(payload["lat"]), float(payload["lon"]),
        float(payload["bearing_deg"]), float(payload["distance_m"]),
    )
    return jsonify({"lat": new_lat, "lon": new_lon})


# --- Recording (create-path page) ---


@app.route("/record/new", methods=["POST"])
def record_new():
    with _recording_lock:
        _recording_points.clear()
    return "", 204


@app.route("/record/drop", methods=["POST"])
def record_drop():
    position = _current_position()
    if position is None:
        abort(409)  # no position fix yet — nothing to drop
    payload = request.get_json(force=True)
    point = {
        "lat": position["lat"],
        "lon": position["lon"],
        "speed_mps": float(payload["speed_mps"]),
        "pump": bool(payload["pump"]),
        "clearance_m": float(payload["clearance_m"]),
    }
    with _recording_lock:
        _recording_points.append(point)
        count = len(_recording_points)
    return jsonify({"point_count": count, "point": point})


@app.route("/record/undo", methods=["POST"])
def record_undo():
    with _recording_lock:
        if _recording_points:
            _recording_points.pop()
        count = len(_recording_points)
    return jsonify({"point_count": count})


@app.route("/record/current")
def record_current():
    with _recording_lock:
        return jsonify(list(_recording_points))


@app.route("/record/save", methods=["POST"])
def record_save():
    payload = request.get_json(force=True)
    name = payload["name"]
    with _recording_lock:
        points = list(_recording_points)
    if len(points) < 2:
        abort(400)
    try:
        paths.save_path(PATHS_DIR, name, points)
    except paths.InvalidPathName:
        abort(400)
    return "", 204


@app.route("/record/forward", methods=["POST"])
def record_forward():
    """Drives forward `distance_m` in a straight line from the robot's
    current position/heading, under the same pure-pursuit control as a
    real path — much smoother than manual jogging for a precise nudge
    while recording. The synthetic path's actual endpoint is placed
    `distance_m + lookahead_distance_m` ahead, not just `distance_m`, so
    the controller has proper lookahead room throughout (a bare
    distance_m-long path would leave zero room for the shortest distance
    option, which is less than the configured lookahead distance) — see
    navigate-prd.md. The robot may therefore travel a little further
    than requested; that's fine, this doesn't need to be exact. Blocks
    until the maneuver finishes (aborts, completes, or times out) —
    the caller disables its button and shows a "moving" state meanwhile."""
    payload = request.get_json(force=True)
    distance_m = float(payload["distance_m"])
    speed_mps = float(payload["speed_mps"])

    position = _current_position()
    if position is None:
        return jsonify({"ok": False, "reason": "no position fix yet"})

    target_lat, target_lon = geometry.project_forward(
        position["lat"], position["lon"], position["heading_deg"],
        distance_m + service_cfg["lookahead_distance_m"],
    )
    synthetic_path = [
        {"lat": position["lat"], "lon": position["lon"],
         "speed_mps": speed_mps, "pump": False, "clearance_m": MOVE_FORWARD_CLEARANCE_M},
        {"lat": target_lat, "lon": target_lon,
         "speed_mps": speed_mps, "pump": False, "clearance_m": MOVE_FORWARD_CLEARANCE_M},
    ]

    nudge_runner = PathRunner(CONTROL_CONFIG, send_velocity, send_pump)
    nudge_runner.load_path(synthetic_path)
    start_result = nudge_runner.start(position["lat"], position["lon"], position["heading_deg"])
    if not start_result["ok"]:
        return jsonify(start_result)

    period = 1.0 / service_cfg["control_hz"]
    deadline = time.monotonic() + MOVE_FORWARD_TIMEOUT_S
    while nudge_runner.status()["state"] == "running" and time.monotonic() < deadline:
        time.sleep(period)
        current = _current_position()
        if current is not None:
            nudge_runner.step(current["lat"], current["lon"], current["heading_deg"], current["horizontal_accuracy_m"])

    result = nudge_runner.status()
    if result["state"] == "running":
        # Timed out — force stop. stop() resets state to "idle" and clears
        # abort_reason, so this must only run in the timeout case: calling
        # it unconditionally would overwrite a real "stopped_ok"/"aborted"
        # result the moment the loop above exits.
        nudge_runner.stop()
        result = nudge_runner.status()
    return jsonify(result)


# --- Path-following control ---


@app.route("/control/load/<name>", methods=["POST"])
def control_load(name):
    global _current_path_name
    try:
        points = paths.load_path(PATHS_DIR, name)
    except (FileNotFoundError, paths.InvalidPathName):
        abort(404)
    result = runner.load_path(points)
    if result["ok"]:
        _current_path_name = name
    return jsonify(result)


@app.route("/pump/manual", methods=["POST"])
def pump_manual():
    """Direct on/off outside of any path-following - for jobs'
    stationary "water" step (see jobs/control.py). Refuses while a
    path is actually running: that path's own step() is already
    resending pump commands every tick, and an out-of-band manual
    command here would just race it."""
    if runner.status()["state"] == "running":
        return jsonify({"ok": False, "reason": "a path is already running"})
    payload = request.get_json(force=True)
    send_pump(bool(payload["on"]))
    return jsonify({"ok": True})


@app.route("/go-to-start", methods=["POST"])
def go_to_start_proxy():
    """The Run page's "Go to start": the jobs service drives it (a turn,
    a straight run_path, a turn - jobs/go_to_start.py), since jobs is
    what runs step sequences. Proxied rather than fetched cross-origin,
    as jobs proxies navigate's /jog."""
    try:
        resp = requests.post(f"{JOBS_BASE_URL}/control/go-to-start", json=request.get_json(force=True), timeout=10)
    except requests.exceptions.RequestException:
        return jsonify({"ok": False, "reason": "couldn't reach the jobs service"})
    return resp.content, resp.status_code, {"Content-Type": "application/json"}


@app.route("/control/entry-check")
def control_entry_check():
    position = _current_position()
    if position is None:
        return jsonify({"ok": False, "reason": "no position fix yet"})
    return jsonify(runner.entry_check(position["lat"], position["lon"], position["heading_deg"]))


@app.route("/control/start", methods=["POST"])
def control_start():
    global _active_kind
    if turn_runner.status()["state"] == "running":
        return jsonify({"ok": False, "reason": "a turn is already running - stop it first"})
    position = _current_position()
    if position is None:
        return jsonify({"ok": False, "reason": "no position fix yet"})
    result = runner.start(position["lat"], position["lon"], position["heading_deg"])
    if result["ok"]:
        _active_kind = "path"
        _start_new_debug_log()
        _maybe_enter_aruco_priority()
        _path_event_begin()
    return jsonify(result)


# --- event log (shared/events.py): one section per path run. Only queues -
# safe from the control loop. Turns aren't logged (every job has several).
_path_event = None


def _path_event_begin():
    global _path_event
    _path_event_end("replaced by a new run", None)
    _path_event = events.begin("navigate", "Navigate", f"driving path '{_current_path_name}'", link="navigate:/")


def _path_event_end(outcome, ok):
    global _path_event
    if _path_event:
        events.end(_path_event, "navigate", outcome, ok)
        _path_event = None


@app.route("/control/turn", methods=["POST"])
def control_turn():
    """Turn-in-place to a target heading - see turn_control.py. For
    jobs' `turn_to_heading` step, but also directly usable on its own
    (see the Run page) - independent testability was the whole point,
    see navigate-prd.md's "Turn in place"."""
    global _active_kind
    if runner.status()["state"] == "running":
        return jsonify({"ok": False, "reason": "a path is already running - stop it first"})
    position = _current_position()
    if position is None:
        return jsonify({"ok": False, "reason": "no position fix yet"})
    payload = request.get_json(force=True)
    heading_deg = float(payload["heading_deg"])
    tolerance_deg = float(payload.get("tolerance_deg", service_cfg["turn_tolerance_deg"]))
    result = turn_runner.start(heading_deg, tolerance_deg, position["heading_deg"])
    if result["ok"]:
        _active_kind = "turn"
        _start_new_debug_log()
    return jsonify(result)


@app.route("/control/stop", methods=["POST"])
def control_stop():
    # Both, unconditionally - whichever wasn't running is a harmless
    # no-op (see PathRunner.stop()/TurnRunner.stop()), and the caller
    # shouldn't have to know which kind of run it's stopping.
    runner.stop()
    turn_runner.stop()
    jog_mover.release()
    _end_aruco_priority_if_active()
    _path_event_end("stopped", None)
    return "", 204


def _snapshot():
    # heading_deg (added 2026-09-13): jobs' own "water" step sweep needs
    # the robot's actual current heading to sweep around, and this feed
    # is the one jobs already subscribes to (navigate_feed_socket) for
    # run_path/turn_to_heading polling - piggybacking here avoids a
    # second feed subscription just for one number. None if no fix yet,
    # same as _current_position() itself.
    position = _current_position()
    heading_deg = position["heading_deg"] if position is not None else None
    extra = {"heading_deg": heading_deg, "obstacle_stop": obstacle_stop.status()}
    if _active_kind == "turn":
        return {**turn_runner.status(), "path_name": None, **extra}
    return {**runner.status(), "path_name": _current_path_name, **extra}


@app.route("/control/obstacle-stop", methods=["GET", "POST"])
def control_obstacle_stop():
    """GET: the obstacle stop's state. POST {"enabled": bool, "stop_m":
    optional}: switch it until navigate restarts (config.yaml's
    obstacle_stop is the default at start)."""
    if request.method == "POST":
        body = request.get_json(silent=True) or {}
        if "enabled" in body:
            obstacle_stop.enabled = bool(body["enabled"])
            if not obstacle_stop.enabled:
                obstacle_stop.report(None, None, time.monotonic())
        if body.get("stop_m") is not None:
            stop_m = float(body["stop_m"])
            if not 0.1 <= stop_m <= 3.0:
                abort(400)
            obstacle_stop.stop_m = stop_m
        logging.warning("[navigate] Obstacle stop %s (%.2f m)", "on" if obstacle_stop.enabled else "off", obstacle_stop.stop_m)
        events.note("navigate", str(body.get("by") or "User"),
                    f"obstacle stop {'on' if obstacle_stop.enabled else 'off'} ({obstacle_stop.stop_m:.2f} m)")
    return jsonify(obstacle_stop.status())


@sock.route("/ws/navigate")
def ws_navigate(ws):
    period = 1.0 / NAVIGATE_STATUS_HZ
    while True:
        ws.send(json.dumps(_snapshot()))
        time.sleep(period)



# --- Pages ---


def run_context():
    return {"paths": paths.list_paths(PATHS_DIR)}


def paths_context():
    return {"paths": paths.list_paths(PATHS_DIR)}


def config_context():
    return {
        "control_hz": service_cfg["control_hz"],
        "entry_max_distance_m": service_cfg["entry_max_distance_m"],
        "entry_max_heading_deg": service_cfg["entry_max_heading_deg"],
        "lookahead_distance_m": service_cfg["lookahead_distance_m"],
        "heading_gain": service_cfg["heading_gain"],
        "cte_gain": service_cfg["cte_gain"],
        "localisation_accuracy_limit_m": service_cfg["localisation_accuracy_limit_m"],
        "max_heading_correction_deg": service_cfg["max_heading_correction_deg"],
        "wheel_base_m": drive_cfg["wheel_base_m"],
        "paths_dir": service_cfg["paths_dir"],
    }


register_pages(
    app,
    PAGES_DIR,
    index_slug="run",
    context_providers={
        "run": run_context,
        "paths": paths_context,
        "config": config_context,
    },
)


if __name__ == "__main__":
    _sweep_old_debug_logs()
    events.start("navigate")
    nav_client.start()
    drive_client.start()
    threading.Thread(target=_control_loop, daemon=True).start()
    threading.Thread(target=_debug_log_writer_loop, daemon=True).start()
    threading.Thread(target=_obstacle_poll_loop, daemon=True).start()

    feed = NavigateFeedServer(service_cfg["navigate_feed_socket"], _snapshot, service_cfg["navigate_feed_hz"])
    feed.start()

    app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
