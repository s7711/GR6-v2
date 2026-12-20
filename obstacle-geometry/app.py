"""obstacle-geometry service: obstacles from camera geometry alone - pairs
of frames with their INS poses give heights above the ground, which
vote into a rolling world-frame grid around the robot (live.py).
navigate can stop a path run on it (its obstacle_stop setting, off by
default). Its Live page shows the grid and the latest frame.
See obstacle-geometry-prd.md.
"""
import json
import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import sys  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

from flask import Flask, Response, abort, jsonify, request  # noqa: E402
from flask_sock import Sock  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import live  # noqa: E402
from shared.config import load_config  # noqa: E402
from shared.web import manager_url, register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

PAGES_DIR = HERE / "templates" / "pages"
WS_HZ = 2

app = Flask(__name__)
sock = Sock(app)
use_shared_templates(app)
use_shared_static(app)
_live = live.LiveObstacles(load_config())

register_pages(app, PAGES_DIR, index_slug="live")


@app.context_processor
def inject_urls():
    """The shared header's manager link and status badges - see
    shared/web/static/sysstatus.js (same as every other app)."""
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": manager_url(browser_host),
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",
    }


@app.get("/api/live")
def api_live():
    return jsonify(_live.status())


@app.post("/api/live")
def api_live_set():
    """{"run": bool, "clear": bool} - start/stop the frame pairs; clear empties the grid."""
    body = request.get_json(silent=True) or {}
    if body.get("clear"):
        _live.clear()
    if "run" in body:
        _live.start() if body["run"] else _live.stop()
    return jsonify(_live.status())


@app.get("/api/live/grid")
def api_live_grid():
    return jsonify(_live.snapshot())


@app.get("/api/live/ahead")
def api_live_ahead():
    """Nearest obstacle ahead - polled by navigate's obstacle stop."""
    return jsonify(_live.ahead())


@app.get("/api/live/frame.jpg")
def api_live_frame():
    """The latest pair's newer frame with its points: green ground, yellow
    unsure, red above the ground."""
    jpg = _live.view_jpeg()
    if jpg is None:
        abort(404)
    return Response(jpg, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


@sock.route("/ws/live")
def ws_live(ws):
    """Status and grid at WS_HZ, for the Live page."""
    while True:
        ws.send(json.dumps({"status": _live.status(), "grid": _live.snapshot()}))
        time.sleep(1.0 / WS_HZ)


if __name__ == "__main__":
    cfg = load_config()["services"]["obstacle-geometry"]
    if cfg.get("run_at_start", True):
        _live.start()
    app.run(host=cfg["host"], port=cfg["port"], threaded=True)
