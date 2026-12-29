"""GR6-v2 manager: home icon-grid + services status/control page.

See manager-prd.md for the requirements this implements. A few details
were left "TBD" in the PRD and are pinned down here as first-draft
assumptions — flagged in the accompanying message, not repeated as
comments throughout the code.
"""

import datetime
import json
import logging
import subprocess
import sys
import threading
import time
from pathlib import Path

import requests
import yaml
from flask import Flask, abort, jsonify, render_template, request, send_from_directory
from flask_sock import Sock

import events as events_module

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import CONFIG_PATH, load_config  # noqa: E402
from shared.machines import machines, peer_url, runs_here, this_machine  # noqa: E402 - see shared/machines.py
from shared.sysstats import snapshot as sysstats_snapshot  # noqa: E402
from shared.queued_writer import QueuedWriter  # noqa: E402
from shared.web import manager_url, service_url, use_shared_static, use_shared_templates  # noqa: E402

ALLOWED_ACTIONS = {"start", "stop", "restart"}
STATUS_POLL_SECONDS = 2
SYSSTATS_POLL_SECONDS = 3
MANAGER_SERVICE_NAME = "manager"
CONFIG_BACKUP_DIR = Path(__file__).resolve().parent / "config-backup"
JOURNAL_LINES = 200
BSSID_NAMES = load_config()["services"]["network"].get("bssid_names") or {}  # the header's "Wifi(K)" access-point letter - see shared/sysstats.py read_wifi_ap
POWER_OFF_DELAY_S = 20  # gives the Pi's own clean shutdown this long before the pico physically cuts power - see drive-prd.md

EVENTS_DIR = Path(__file__).resolve().parent / "data" / "events"  # LAN only - see events.py
events_writer = QueuedWriter("manager-events")
event_log = events_module.EventLog(EVENTS_DIR, events_writer)

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
sock = Sock(app)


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


def services() -> dict:
    return load_config()["services"]


def local_services() -> dict:
    """The services this machine runs - the ones this manager controls
    (shared/machines.py). The others are another machine's manager's."""
    return {name: cfg for name, cfg in services().items() if runs_here(name)}


def other_machines() -> list[str]:
    return [m for m in machines() if m != this_machine()]


def icon_path(name: str) -> str | None:
    service_dir = Path(__file__).resolve().parent.parent / name
    for ext in ("svg", "png"):
        candidate = service_dir / f"icon.{ext}"
        if candidate.exists():
            return f"/icons/{name}/icon.{ext}"
    return None


def unit_status(unit: str) -> str:
    result = subprocess.run(
        ["systemctl", "is-active", unit],
        capture_output=True,
        text=True,
    )
    state = result.stdout.strip()
    if state == "active":
        return "running"
    if state == "failed":
        return "failed"
    return "stopped"


def control_unit(unit: str, action: str) -> None:
    subprocess.run(["sudo", "systemctl", action, unit], check=True)


@app.route("/")
def home():
    browser_host = request.host.split(":")[0]
    tiles = []
    for name, cfg in services().items():
        if name == MANAGER_SERVICE_NAME:
            continue
        tiles.append(
            {
                "name": name,
                "icon": icon_path(name),
                "url": service_url(browser_host, name) + "/" if cfg.get("web_ui") else None,
            }
        )
    return render_template("home.html", tiles=tiles, current_slug="home")


@app.route("/events")
def events_page():
    return render_template("events.html", current_slug="events", days=event_log.days())


@app.route("/api/events", methods=["GET"])
def events_get():
    """?day=YYMMDD (default today) &after=seq (only newer entries)."""
    day = request.args.get("day") or None
    if day is not None and not (len(day) == 6 and day.isdigit()):
        abort(400)
    d = event_log.get(day, int(request.args.get("after") or 0))
    browser_host = request.host.split(":")[0]
    known = services()
    out = []
    for e in d["entries"]:
        svc, sep, path = (e.get("link") or "").partition(":/")
        out.append({**e, "link": service_url(browser_host, svc) + "/" + path} if sep and svc in known else e)
    return jsonify({**d, "entries": out})


@app.route("/api/events", methods=["POST"])
def events_post():
    """One event from a service - see shared/events.py."""
    ev = request.get_json(force=True, silent=True)
    if not isinstance(ev, dict):
        return jsonify({"ok": False, "reason": "expected a JSON object"}), 400
    return jsonify(event_log.add(ev))


@app.route("/services")
def services_page():
    rows = []
    for name, cfg in local_services().items():
        rows.append({"name": name, "unit": cfg["unit"], "status": unit_status(cfg["unit"])})
    port = services()[MANAGER_SERVICE_NAME]["port"]
    others = [{"name": m, "url": f"http://{machines()[m]['browser']}:{port}/services"} for m in other_machines()]
    return render_template("services.html", rows=rows, machine=this_machine() if machines() else None,
                           others=others, current_slug="services")


@app.route("/icons/<name>/<filename>")
def icon(name, filename):
    if name not in services():
        abort(404)
    service_dir = Path(__file__).resolve().parent.parent / name
    return send_from_directory(service_dir, filename)


@app.route("/services/<name>/<action>", methods=["POST"])
def services_action(name, action):
    cfg = local_services().get(name)
    if cfg is None:
        abort(404)
    if action not in ALLOWED_ACTIONS:
        abort(400)
    control_unit(cfg["unit"], action)
    return "", 204


@app.route("/power-off", methods=["POST"])
def power_off():
    """Arms the pico's delayed hard power cut (the real safety net -
    see drive/protocol.py's encode_power_off), then starts a clean Pi
    shutdown. Order matters: arm the cutoff first, so a slow or stuck
    shutdown still gets forcibly cut after POWER_OFF_DELAY_S regardless
    of what the Pi itself manages to do. Requires `sudo shutdown`
    permitted in sudoers for this user, same as `sudo systemctl` already
    is for services_action above - not set up automatically here.

    If the cutoff can't be armed (drive not running, or it refused), this
    refuses to shut down at all and says why (changed 2026-11-28). A
    halted Pi with the 12V rail still latched on just sits there
    draining the battery, unreachable - which is how the button "failed"
    twice that day, silently. Returns {"ok": bool, "reason": str}.

    Since hassel (2026-12-12) the cut takes every machine on the robot
    with it, so once it's armed each other machine's manager is asked to
    shut its own Pi down first (/shutdown) - best effort: the cut comes
    regardless, and a machine that doesn't answer is named in the reply."""
    try:
        resp = requests.post(
            peer_url("drive") + "/power-off", json={"delay_s": POWER_OFF_DELAY_S}, timeout=2.0
        )
        resp.raise_for_status()
    except requests.exceptions.RequestException as e:
        logging.warning("[manager] Couldn't arm drive's power-off cutoff (%r) - not shutting down", e)
        return jsonify({
            "ok": False,
            "reason": "Couldn't reach drive to arm the power cut, so nothing was shut down. "
                      "Start drive and try again.",
        }), 503
    unreached = []
    port = services()[MANAGER_SERVICE_NAME]["port"]
    for m in other_machines():
        try:
            requests.post(f"http://{machines()[m]['peer']}:{port}/shutdown", timeout=2.0).raise_for_status()
        except requests.exceptions.RequestException as e:
            logging.warning("[manager] Couldn't ask %s to shut down (%r)", m, e)
            unreached.append(m)
    result = subprocess.run(["sudo", "shutdown", "-h", "now"], capture_output=True, text=True)
    if result.returncode != 0:
        logging.warning("[manager] shutdown command failed: %s", result.stderr.strip())
        return jsonify({
            "ok": False,
            "reason": "The power cut is armed (%ds), but the Pi's shutdown command failed: %s"
                      % (POWER_OFF_DELAY_S, result.stderr.strip() or "no error text"),
        }), 500
    note = " %s didn't answer - it loses power without a clean shutdown." % ", ".join(unreached) if unreached else ""
    return jsonify({"ok": True, "reason": "Shutting down; the power cuts in %ds.%s" % (POWER_OFF_DELAY_S, note)})


@app.route("/shutdown", methods=["POST"])
def shutdown():
    """This Pi only, no power cut - another machine's power-off calls it
    once the cut is armed (see power_off)."""
    result = subprocess.run(["sudo", "shutdown", "-h", "now"], capture_output=True, text=True)
    if result.returncode != 0:
        logging.warning("[manager] shutdown command failed: %s", result.stderr.strip())
        return jsonify({"ok": False, "reason": result.stderr.strip() or "no error text"}), 500
    return jsonify({"ok": True})


def read_journal(unit: str, lines: int) -> str:
    result = subprocess.run(
        ["journalctl", "-u", unit, "-n", str(lines), "--no-pager"],
        capture_output=True,
        text=True,
    )
    return result.stdout or result.stderr


@app.route("/services/<name>/journal")
def journal_page(name):
    cfg = local_services().get(name)
    if cfg is None:
        abort(404)
    text = read_journal(cfg["unit"], JOURNAL_LINES)
    return render_template(
        "journal.html", name=name, unit=cfg["unit"], text=text, current_slug="services"
    )


@app.route("/config", methods=["GET", "POST"])
def config_page():
    error = None
    config_text = CONFIG_PATH.read_text()
    if request.method == "POST":
        text = request.form["config_text"]
        try:
            yaml.safe_load(text)
        except yaml.YAMLError as e:
            error = f"Not saved — invalid YAML: {e}"
            config_text = text
        else:
            CONFIG_BACKUP_DIR.mkdir(exist_ok=True)
            timestamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
            backup_path = CONFIG_BACKUP_DIR / f"config_{timestamp}.yaml"
            backup_path.write_text(config_text)
            CONFIG_PATH.write_text(text)
            config_text = text
    return render_template(
        "config.html", config_text=config_text, error=error, current_slug="config"
    )


@sock.route("/ws/status")
def ws_status(ws):
    while True:
        statuses = {name: unit_status(cfg["unit"]) for name, cfg in local_services().items()}
        ws.send(json.dumps(statuses))
        time.sleep(STATUS_POLL_SECONDS)


_sysstats_lock = threading.Lock()
_latest_sysstats = None  # {"brownout":..., "wifi_percent":..., "cpu_percent":..., ...} - see _sysstats_sampler_loop


def _sysstats_sampler_loop():
    """The one and only caller of sysstats_snapshot() - see its own
    "one reader" comment. Before this, every open /ws/system connection
    (one per browser tab watching the shared header) called
    sysstats_snapshot() itself on its own timer; read_cpu_percent()
    diffs /proc/stat against the *previous* call in shared module-level
    globals, so with several tabs open, each tab's thread was
    overwriting that baseline out from under the others - every tab's
    cpu_percent ended up measuring "since whichever tab happened to
    poll last", not a clean window of its own, which is why Ben saw
    disagreeing/randomly-jumping CPU numbers across tabs (2026-09-10).
    Sampling here, once, on manager's own clock, and having every
    connection just hand back whatever's currently cached fixes that -
    same "single owner" shape ws_status already has for unit_status."""
    while True:
        _sample_sysstats_once()
        time.sleep(SYSSTATS_POLL_SECONDS)


def _sample_sysstats_once():
    """One sample, factored out of _sysstats_sampler_loop so it can be
    tested directly without threads/sleep - same reasoning as
    oxts-nav's gnss_mode.py's _watchdog_tick."""
    global _latest_sysstats
    snapshot = sysstats_snapshot(BSSID_NAMES)
    with _sysstats_lock:
        _latest_sysstats = snapshot


@sock.route("/ws/system")
def ws_system(ws):
    """Host-level status (brown-out, wifi, CPU) for every service's shared
    header — see shared/sysstats.py. One reader for the one physical Pi
    (_sysstats_sampler_loop), watched cross-port by every other service
    via connectWsUrl (same pattern aruco's Map page uses to read
    oxts-nav's /ws/nav directly) - this handler just relays whatever
    that one reader most recently sampled, one connection per browser
    tab."""
    while True:
        with _sysstats_lock:
            snapshot = _latest_sysstats
        if snapshot is not None:
            ws.send(json.dumps(snapshot))
        time.sleep(SYSSTATS_POLL_SECONDS)


if __name__ == "__main__":
    cfg = load_config()["services"]["manager"]
    events_writer.start()
    threading.Thread(target=_sysstats_sampler_loop, daemon=True).start()
    # threaded=True — see oxts-nav/app.py's app.run() comment. Every
    # service's shared header holds open its own /ws/system connection
    # to the manager, so more than one browser tab open at once already
    # needed this even before the GNSS/Aruco badges existed.
    app.run(host=cfg["host"], port=cfg["port"], threaded=True)
