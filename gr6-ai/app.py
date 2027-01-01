"""GR6-v2 GR6-AI: Claude, watching the robot's jobs. When a job aborts it
looks (camera, obstacle grid, map), decides, and drives - turn, drive to
a point, back up, resume the job - or gives up with a report for Ben.
Pages: Live (what it's doing and has done), Account (key expiry, spend,
credits), Instructions (ROBOT.md and the site notes, editable).
See gr6-ai-prd.md.
"""
import datetime
import json
import logging
import re
import sys
import threading
import time
from pathlib import Path

from flask import Flask, abort, jsonify, request, send_file
from flask_sock import Sock

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))
import agent as agent_module  # noqa: E402
import finder  # noqa: E402
import ledger as ledger_module  # noqa: E402
import robot_io  # noqa: E402
from shared.config import load_config  # noqa: E402
from shared.feed_client import FeedClient  # noqa: E402
from shared.layers import Layer  # noqa: E402
from shared.machines import peer_url  # noqa: E402
from shared.web import manager_url, register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

PAGES_DIR = HERE / "templates" / "pages"
ROBOT_MD = HERE / "ROBOT.md"
FIND_MD = HERE / "FIND.md"              # the brief for /api/find (finder.py)
KEY_CHECK_S = 6 * 3600
WS_HZ = 2
IID = re.compile(r"^\d{6}_\d{6}$")
IMG = re.compile(r"^t\d{2}_(camera\.jpg|map\.png)$")
BEFORE_IMG = re.compile(r"^\d+\.\d+\.jpg$")      # recorder frame names (GPS seconds)

logging.getLogger("werkzeug").setLevel(logging.WARNING)

cfg_all = load_config()
cfg = cfg_all["services"]["gr6-ai"]
DATA_DIR = ROOT / cfg.get("data_dir", "gr6-ai/data")
SITE_MD = DATA_DIR / "site-notes.md"
HISTORY_DIR = DATA_DIR / "history"

app = Flask(__name__)
sock = Sock(app)
use_shared_templates(app)
use_shared_static(app)
register_pages(app, PAGES_DIR, index_slug="live")

nav_client = FeedClient(cfg_all["services"]["oxts-nav"]["nav_feed_socket"], default={"nav": {}, "status": {}})
drive_client = FeedClient(cfg_all["services"]["drive"]["drive_feed_socket"], default={})
urls = {name: peer_url(name) for name in ("jobs", "navigate", "camera", "obstacle-geometry", "missions", "manager")
        if name in cfg_all["services"]}
robot = robot_io.Robot(urls, nav_client, drive_client, robot_io.Boundary.load(ROOT / cfg["boundary_file"]))


def _write_boundary_layer():
    """The boundary as a map layer (viewer's Map page): keep-in and keep-out polygons."""
    raw = json.loads((ROOT / cfg["boundary_file"]).read_text())
    t = (ROOT / cfg["boundary_file"]).stat().st_mtime
    feats = [{"t": t, "polygon": raw["keep_in"], "label": "keep in"}]
    feats += [{"t": t, "polygon": p, "label": "keep out"} for p in raw.get("keep_out", [])]
    Layer(DATA_DIR, "boundary", title="GR6-AI boundary", kind="features", color="#0d6efd",
          timeless=True, order=60).write_current(feats)


_write_boundary_layer()
ledger = ledger_module.Ledger(DATA_DIR, cfg["prices_usd_per_mtok"])
REC_CFG = cfg_all["services"].get("recorder", {})
RECORDINGS_DIR = ROOT / REC_CFG.get("data_dir", "recorder/data") / "recordings"   # frames before a stop
brain = agent_module.Agent(cfg, robot, ledger, DATA_DIR, ROBOT_MD, SITE_MD, recordings_dir=RECORDINGS_DIR)


@app.context_processor
def inject_urls():
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": manager_url(browser_host),
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",
    }


def _status():
    return {**brain.status(), "expiry": ledger_module.expiry_status(cfg.get("key_expires")),
            "daily_limit_usd": cfg.get("daily_spend_limit_usd", 1.0), "spend": ledger.summary()}


@app.get("/api/status")
def api_status():
    return jsonify(_status())


@app.post("/api/enabled")
def api_enabled():
    brain.set_enabled(bool((request.get_json(silent=True) or {}).get("enabled")))
    return jsonify(_status())


@app.post("/api/test")
def api_test():
    """A look-only incident: Claude sees the camera and map and describes them; no moves."""
    note = (request.get_json(silent=True) or {}).get("note") or "Describe what you can see and where the robot is."
    if not brain.start_incident(test_note=str(note)[:500]):
        return jsonify({"ok": False, "reason": "an incident is already running"})
    return jsonify({"ok": True})


@app.post("/api/check-key")
def api_check_key():
    return jsonify(brain.check_key())


@app.post("/api/credits")
def api_credits():
    body = request.get_json(silent=True) or {}
    try:
        usd = float(body.get("usd"))
    except (TypeError, ValueError):
        abort(400)
    if not 0 < usd <= 1000:
        abort(400)
    ledger.add_credit(usd, str(body.get("note") or "")[:100])
    return jsonify(ledger.summary())


@app.get("/api/incidents")
def api_incidents():
    return jsonify(brain.incidents())


@app.get("/api/incidents/<iid>")
def api_incident(iid):
    if not IID.match(iid):
        abort(404)
    f = brain.dir / iid / "summary.json"
    summary = json.loads(f.read_text()) if f.exists() else (brain.status().get("incident") or {})
    return jsonify({"summary": summary, "events": brain.incident_events(iid)})


@app.get("/api/incidents/<iid>/img/<name>")
def api_incident_img(iid, name):
    if not IID.match(iid) or not IMG.match(name):
        abort(404)
    p = brain.dir / iid / name
    if not p.exists():
        abort(404)
    return send_file(p, max_age=3600)


@app.get("/api/incidents/<iid>/img/before/<name>")
def api_incident_before_img(iid, name):
    """A frame from just before the stop (before_frames.py)."""
    if not IID.match(iid) or not BEFORE_IMG.match(name):
        abort(404)
    p = brain.dir / iid / "before" / name
    if not p.exists():
        abort(404)
    return send_file(p, max_age=3600)


@app.post("/api/find")
def api_find():
    """Find the thing in a reference photo in a camera frame (finder.py, brief
    FIND.md). Multipart: reference (JPEG, required), frame (JPEG; the live
    camera if left out), name and notes (optional). Each call is kept in data/finds/."""
    ref = request.files.get("reference")
    if ref is None:
        return jsonify({"ok": False, "reason": "no reference photo"}), 400
    ref_jpeg = ref.read()
    frame_file = request.files.get("frame")
    frame_jpeg = frame_file.read() if frame_file else robot.camera_jpeg()
    if not frame_jpeg:
        return jsonify({"ok": False, "reason": "no camera frame"}), 503
    name = str(request.form.get("name") or "")[:100]
    notes = str(request.form.get("notes") or "")[:500]
    result = finder.find(brain.client(), cfg, ledger, FIND_MD.read_text(), ref_jpeg, frame_jpeg, name, notes)
    stamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S_%f")[:-3]
    d = DATA_DIR / "finds" / stamp
    d.mkdir(parents=True, exist_ok=True)
    (d / "reference.jpg").write_bytes(ref_jpeg)
    (d / "frame.jpg").write_bytes(frame_jpeg)
    (d / "answer.json").write_text(json.dumps({"name": name, "notes": notes, **result}, indent=1))
    return jsonify({**result, "id": stamp})


FIND_ID = re.compile(r"^\d{6}_\d{6}_\d{3}$")


@app.get("/api/finds")
def api_finds():
    """The kept /api/find calls, newest first (answer.json of each)."""
    out = []
    for d in sorted((DATA_DIR / "finds").glob("*"), reverse=True)[:int(request.args.get("limit", 100))]:
        if FIND_ID.match(d.name) and (d / "answer.json").exists():
            try:
                out.append({"id": d.name, **json.loads((d / "answer.json").read_text())})
            except ValueError:
                pass
    return jsonify(out)


@app.get("/api/finds/<fid>/<which>.jpg")
def api_find_img(fid, which):
    if not FIND_ID.match(fid) or which not in ("reference", "frame"):
        abort(404)
    p = DATA_DIR / "finds" / fid / f"{which}.jpg"
    if not p.exists():
        abort(404)
    return send_file(p, max_age=3600)


def _instructions_file(which):
    if which == "robot":
        return ROBOT_MD
    if which == "site":
        return SITE_MD
    abort(404)


@app.get("/api/instructions/<which>")
def api_instructions(which):
    p = _instructions_file(which)
    hist = sorted((x.name for x in HISTORY_DIR.glob(f"{which}-*.md")), reverse=True) if HISTORY_DIR.exists() else []
    return jsonify({"text": p.read_text() if p.exists() else "", "path": str(p.relative_to(ROOT)), "history": hist[:20],
                    "modified": datetime.datetime.fromtimestamp(p.stat().st_mtime).isoformat(timespec="seconds")
                    if p.exists() else None})


@app.post("/api/instructions/<which>")
def api_instructions_save(which):
    p = _instructions_file(which)
    text = (request.get_json(silent=True) or {}).get("text")
    if not isinstance(text, str) or len(text) > 200_000:
        abort(400)
    HISTORY_DIR.mkdir(parents=True, exist_ok=True)
    if p.exists():
        stamp = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
        (HISTORY_DIR / f"{which}-{stamp}.md").write_text(p.read_text())
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text.replace("\r\n", "\n"))
    return api_instructions(which)


@sock.route("/ws/live")
def ws_live(ws):
    """Status at WS_HZ, plus the current incident's new events."""
    seen_id, n = None, 0
    while True:
        iid, events = brain.events_since(n)
        if iid != seen_id:
            seen_id, n = iid, 0
            iid, events = brain.events_since(0)
        n += len(events)
        ws.send(json.dumps({"status": _status(), "incident_id": iid, "events": events}, default=str))
        time.sleep(1.0 / WS_HZ)


def _key_check_loop():
    while True:
        brain.check_key()
        time.sleep(KEY_CHECK_S)


if __name__ == "__main__":
    from shared import events
    events.start("gr6-ai")
    nav_client.start()
    drive_client.start()
    threading.Thread(target=_key_check_loop, daemon=True).start()
    threading.Thread(target=brain.watch_forever, daemon=True).start()
    app.run(host=cfg["host"], port=cfg["port"], threaded=True)
