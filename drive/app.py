"""GR6-v2 drive: talks to the motor-controller microcontroller over USB
serial — motor velocity, water pump, ultrasonic ranges, encoder/PID
telemetry — plus a small web UI (manual jog, tuning, config) and a
Unix-socket feed for other services to consume.

See drive-prd.md for the requirements this implements.
"""

import json
import logging
import sys
import threading
import time
from pathlib import Path

from flask import Flask, abort, jsonify, request
from flask_sock import Sock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared.rotating_jsonl_log import RotatingJsonlLog  # noqa: E402
from shared.web import manager_url, register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

import protocol  # noqa: E402
from control import AUTO, ControlArbiter, MANUAL  # noqa: E402
from feed import DriveFeedServer  # noqa: E402
from serial_link import SerialLink, SerialWriteStalled  # noqa: E402

PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"
DRIVE_STATUS_HZ = 5
FIRMWARE_LOG_TIMEOUT = 5.0  # seconds to wait, in the background, before logging "no version seen"

LOGS_DIR = Path(__file__).resolve().parent / "data" / "logs"
LOG_HZ = 10  # matches the pico's own 100ms control-loop cadence, not drive_feed_hz (that's for other services' live consumers, not for debug logging)

# The jog page posts a command roughly every 150ms while held (see
# home.html) — still enough to flood the systemd journal via Flask/
# Werkzeug's default per-request access log ("POST /command/manual
# HTTP/1.1 200"). Drop those to WARNING; our own logging.warning() calls
# (e.g. a firmware version mismatch) still come through.
logging.getLogger("werkzeug").setLevel(logging.WARNING)

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)

cfg = load_config()
service_cfg = cfg["services"]["drive"]

COUNTS_PER_METRE = service_cfg["counts_per_metre"]
MAX_MOTOR_COUNTS_S = 200  # firmware's own clamp — see drive-prd.md
MAX_SPEED_MPS = MAX_MOTOR_COUNTS_S / COUNTS_PER_METRE

# Not constructed here — opening the serial port is a real, physical side
# effect (on this project's actual machine, a real Arduino with real motors
# attached to real hardware). Built in the `__main__` guard below for a real
# run; tests construct their own `SerialLink` with a fake serial object and
# assign it here before exercising routes, so importing this module never
# touches real hardware. See serial_link.py/test_app.py.
link: SerialLink = None
arbiter = ControlArbiter(hold_seconds=service_cfg["human_control_hold_ms"] / 1000.0)


def mps_to_counts_s(mps: float) -> float:
    return mps * COUNTS_PER_METRE


def counts_s_to_mps(counts_s: float) -> float:
    return counts_s / COUNTS_PER_METRE if COUNTS_PER_METRE else 0.0


def push_configured_tuning():
    for name, values in service_cfg.get("tuning", {}).items():
        if name not in protocol.ALL_TUNING_PARAMS:
            logging.warning("[drive] Ignoring unknown tuning parameter in config: %s", name)
            continue
        left, right = values
        link.send(protocol.encode_tuning(name, left, right))


TUNING_VERIFY_S = 30.0       # how long after startup configured tuning is checked against the pico's echo
TUNING_VERIFY_PERIOD_S = 3.0  # the echo cycles one parameter per ~2 s round, so give each a full round


def tuning_mismatches(configured: dict, snapshot: dict) -> list:
    """Configured tuning parameters whose echo from the pico (tuning_<N>_L/R)
    has arrived and differs from config - the echo is in hundredths for the
    scaled ones. Not yet echoed counts as fine (not known to be wrong)."""
    out = []
    for name, (left, right) in configured.items():
        if name not in protocol.ALL_TUNING_PARAMS:
            continue
        el, er = snapshot.get(f"tuning_{name}_L"), snapshot.get(f"tuning_{name}_R")
        if el is None or er is None:
            continue
        tol = 0.006 if name in protocol.SCALED_TUNING_PARAMS else 0.5
        if abs(el - left) > tol or abs(er - right) > tol:
            out.append(name)
    return out


def verify_configured_tuning():
    """Background, for TUNING_VERIFY_S after startup: re-send any configured
    value the pico's echo says didn't take. Found 2026-12-11: drive started
    a few seconds after a pico reset and the first value pushed (Kf) was
    lost while the pico was still booting - Ki, sent just after, took.
    Only the startup window: after it, a value changed live from the
    Tuning page is left alone."""
    configured = service_cfg.get("tuning", {})
    deadline = time.monotonic() + TUNING_VERIFY_S
    while configured and time.monotonic() < deadline:
        time.sleep(TUNING_VERIFY_PERIOD_S)
        for name in tuning_mismatches(configured, link.snapshot()):
            logging.warning("[drive] Pico tuning %s doesn't match config - sending it again", name)
            link.send(protocol.encode_tuning(name, *configured[name]))


def log_firmware_version_once():
    """Runs once in a background thread at startup, purely to log a
    warning early if something's off — doesn't gate startup and doesn't
    freeze its result. The firmware only reports its Version line once
    every ~1.8s (it's one of several telemetry tags cycled round-robin),
    so this can't be a quick blocking check without risking a false
    "not received" on nothing worse than bad luck in the cycle's timing
    — that was the bug that made drive's own Home page banner get stuck
    on "no version received" even after the real version had since
    arrived. The banner itself is computed fresh from live state every
    time (see `_snapshot`), so this function only needs to log, not
    store anything."""
    deadline = time.monotonic() + FIRMWARE_LOG_TIMEOUT
    while time.monotonic() < deadline:
        actual = link.snapshot().get("firmware_version")
        if actual is not None:
            expected = service_cfg.get("expected_firmware_version")
            if expected is not None and actual != expected:
                logging.warning("[drive] Firmware version mismatch: expected %s, got %s", expected, actual)
            return
        time.sleep(0.2)
    logging.warning(
        "[drive] No firmware Version telemetry received within %.1fs of startup", FIRMWARE_LOG_TIMEOUT
    )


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


# Fields that are firmware-native counts/counts-per-second, alongside the
# physical-unit (m or m/s) name added to the published snapshot. Kept
# alongside the raw fields, not replacing them — raw counts remain useful
# for hardware debugging, but every consumer outside `drive` should read
# the *_m/*_mps fields (see drive-prd.md, "Units").
_PHYSICAL_UNIT_FIELDS = {
    "LM_position": "LM_position_m",
    "RM_position": "RM_position_m",
    "LM_setvel": "LM_setvel_mps",
    "RM_setvel": "RM_setvel_mps",
    "LM_vel_filt": "LM_vel_filt_mps",
    "RM_vel_filt": "RM_vel_filt_mps",
    "LM_err": "LM_err_mps",
    "RM_err": "RM_err_mps",
}


def _firmware_status(state: dict) -> dict:
    actual = state.get("firmware_version")
    expected = service_cfg.get("expected_firmware_version")
    mismatch = actual is not None and expected is not None and actual != expected
    return {"expected": expected, "actual": actual, "mismatch": mismatch}


def _snapshot():
    state = link.snapshot()
    combined = dict(state)
    combined["control"] = arbiter.status()
    combined["firmware"] = _firmware_status(state)
    for raw_field, physical_field in _PHYSICAL_UNIT_FIELDS.items():
        if raw_field in state:
            combined[physical_field] = counts_s_to_mps(state[raw_field])
    # Passed through so the shared header's battery badge (any service's
    # page, not just drive's own) can colour itself without needing its
    # own copy of drive's config - see shared/web/static/sysstatus.js.
    combined["battery_low_voltage_v"] = service_cfg.get("battery_low_voltage_v")
    return combined


debug_log = RotatingJsonlLog(LOGS_DIR, service_cfg["log_rotate_s"], service_cfg["log_retention_days"])


def _log_loop():
    """Continuous, hour-aligned, same as oxts-nav/wheelspeed/network's own
    logs (see shared/rotating_jsonl_log.py) - switched from a self-
    triggered "only while moving" design 2026-09-08, once viewer's own
    timescale-selector (pick one file to set the chart's span, others
    clip to it) removed the original reason for keeping files short: a
    long, mostly-idle file is no longer a problem to page through, you
    just pick a shorter file as the reference. The idle rows this writes
    are the same tradeoff every other continuous log here already makes
    (see oxts-nav/wheelspeed) - a stationary robot's telemetry is rarely
    interesting, but it's cheap and bounded by log_retention_days, and
    "one predictable file per hour" beats a new file every time the
    motors twitch."""
    period = 1.0 / LOG_HZ
    while True:
        debug_log.append(_snapshot())
        time.sleep(period)


def _command(source: str):
    payload = request.get_json(force=True)
    left_mps = float(payload["left_mps"])
    right_mps = float(payload["right_mps"])
    accepted = arbiter.try_command(source)
    if accepted:
        link.send(protocol.encode_set_velocity(mps_to_counts_s(left_mps), mps_to_counts_s(right_mps)))
    return jsonify({"accepted": accepted})


@app.errorhandler(SerialWriteStalled)
def serial_write_stalled(e):
    # One line, not a traceback: during a USB stall this can fire several
    # times a second. 503 so a caller that checks (manager's power-off)
    # knows the command didn't reach the Pico.
    logging.warning("[drive] Serial write to the Pico stalled; dropped %r", str(e))
    return jsonify({"ok": False, "reason": "Serial write to the Pico stalled"}), 503


@app.route("/command/manual", methods=["POST"])
def command_manual():
    return _command(MANUAL)


@app.route("/command/auto", methods=["POST"])
def command_auto():
    return _command(AUTO)


@app.route("/pump", methods=["POST"])
def pump():
    payload = request.get_json(force=True)
    link.send(protocol.encode_pump(bool(payload["on"])))
    return "", 204


@app.route("/tuning", methods=["POST"])
def set_tuning():
    payload = request.get_json(force=True)
    name = payload["name"]
    if name not in protocol.ALL_TUNING_PARAMS:
        abort(400)
    link.send(protocol.encode_tuning(name, float(payload["left"]), float(payload["right"])))
    return "", 204


@app.route("/power-off", methods=["POST"])
def power_off():
    """Arms a delayed hard power cut on the pico - see protocol.py's
    encode_power_off(). No UI wired to this yet; the caller is expected
    to have the Pi itself well into a clean shutdown before delay_s
    elapses - there's no cancel command."""
    payload = request.get_json(force=True)
    link.send(protocol.encode_power_off(float(payload["delay_s"])))
    return "", 204


@sock.route("/ws/drive")
def ws_drive(ws):
    period = 1.0 / DRIVE_STATUS_HZ
    while True:
        ws.send(json.dumps(_snapshot()))
        time.sleep(period)


def home_context():
    return {"max_speed_mps": MAX_SPEED_MPS}


def tuning_context():
    return {"tuning_params": sorted(protocol.ALL_TUNING_PARAMS)}


def config_context():
    return {
        "serial_port": service_cfg["serial_port"],
        "baud": service_cfg["baud"],
        "counts_per_metre": COUNTS_PER_METRE,
        "human_control_hold_ms": service_cfg["human_control_hold_ms"],
        "expected_firmware_version": service_cfg.get("expected_firmware_version"),
        "tuning": service_cfg.get("tuning", {}),
    }


register_pages(
    app,
    PAGES_DIR,
    index_slug="home",
    context_providers={
        "home": home_context,
        "tuning": tuning_context,
        "config": config_context,
    },
)


if __name__ == "__main__":
    link = SerialLink(service_cfg["serial_port"], service_cfg["baud"])
    link.start()
    push_configured_tuning()
    threading.Thread(target=verify_configured_tuning, daemon=True).start()
    threading.Thread(target=log_firmware_version_once, daemon=True).start()
    debug_log.start()
    threading.Thread(target=_log_loop, daemon=True).start()

    feed = DriveFeedServer(service_cfg["drive_feed_socket"], _snapshot, service_cfg["drive_feed_hz"])
    feed.start()

    app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
