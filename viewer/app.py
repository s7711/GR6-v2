"""GR6-v2 viewer: a generic cross-app log browser/plotter. Auto-discovers
any service directory with a `data/logs/` folder (navigate, waterbutt,
jobs, missions, drive, ...) — no per-app registration needed, so a new
service gains a viewer entry just by writing its logs in the same
`yymmdd_hhmmss*.jsonl` convention everyone else already uses. Read-only:
this service never writes to another app's data. See viewer-prd.md.
"""

import json
import sys
from pathlib import Path

import requests
from flask import Flask, abort, jsonify, request, send_from_directory

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared.machines import peer_url  # noqa: E402 - see shared/machines.py
from shared.logs import log_summaries, use_persistent_cache  # noqa: E402
from shared.web import register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402
import layers  # noqa: E402 - map layers, see viewer-prd.md's "Map layers"

PAGES_DIR = Path(__file__).resolve().parent / "templates" / "pages"
REPO_ROOT = Path(__file__).resolve().parent.parent
# Directories that are never a service's own log source, even though they
# sit alongside the real service directories at the repo root.
_EXCLUDED_DIRS = {"shared", "venv", "viewer"}

# wheelspeed's scale-factor map (added 2026-09-14) isn't a per-run
# yymmdd_hhmmss*.jsonl file the way everything else discover_sources()
# finds is - it's one perpetual, always-growing map. Rather than build a
# whole separate "layers" concept for a single instance of it, it's
# presented as a pseudo-file named MAP_PSEUDO_FILENAME inside wheelspeed's
# own folder (Ben, 2026-09-14) - loads/tabs/plots exactly like any other
# file, just proxied from wheelspeed's own API instead of read off disk.
# Generalise this (a real per-source "extra pseudo-files" hook) if a
# second service ever needs the same treatment - one instance doesn't
# justify it yet.
MAP_SOURCE = "wheelspeed"
MAP_PSEUDO_FILENAME = "map"

# Log summaries survive restarts - a cold listing of every service's logs
# took longer than the page's fetch timeout (2026-12-10)
use_persistent_cache(Path(__file__).resolve().parent / "data" / "log_summary_cache.json")

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)

cfg = load_config()
service_cfg = cfg["services"]["viewer"]
WHEELSPEED_BASE_URL = peer_url("wheelspeed")  # server-to-server, same convention as jobs/app.py's WATERBUTT_BASE_URL


def discover_sources() -> dict:
    """{source_name: logs_dir}, recomputed on every call rather than
    cached - a source's logs/ folder can appear after this service has
    already started (e.g. drive's first log, or a future computer-vision
    app's first run), and the discovery itself is cheap (a handful of
    `is_dir()` checks)."""
    sources = {}
    for entry in sorted(REPO_ROOT.iterdir()):
        if not entry.is_dir() or entry.name.startswith(".") or entry.name in _EXCLUDED_DIRS:
            continue
        logs_dir = entry / "data" / "logs"
        if logs_dir.is_dir():
            sources[entry.name] = logs_dir
    return sources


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


def _fetch_scale_factor_cells():
    resp = requests.get(f"{WHEELSPEED_BASE_URL}/api/scale-factor-map", timeout=2.0)
    resp.raise_for_status()
    return resp.json()


@app.route("/api/logs")
def api_logs():
    summaries = {source: log_summaries(logs_dir) for source, logs_dir in discover_sources().items()}
    if MAP_SOURCE in summaries:
        try:
            count = len(_fetch_scale_factor_cells())
        except requests.exceptions.RequestException:
            count = 0  # wheelspeed not reachable right now - still list it, just as empty for now
        summaries[MAP_SOURCE].insert(0, {
            "filename": MAP_PSEUDO_FILENAME, "start_t": None, "end_t": None,
            "line_count": count, "path_name": None, "is_map": True,
        })
    return jsonify(summaries)


@app.route("/api/logs/<source>/<filename>")
def api_log_file(source, filename):
    if source == MAP_SOURCE and filename == MAP_PSEUDO_FILENAME:
        try:
            cells = _fetch_scale_factor_cells()
        except requests.exceptions.RequestException:
            abort(502)
        return "\n".join(json.dumps(c) for c in cells) + "\n"  # same one-json-object-per-line shape as a real .jsonl file, so the frontend's fetchFile() needs no special case
    logs_dir = discover_sources().get(source)
    if logs_dir is None or filename not in {p.name for p in logs_dir.glob("*.jsonl")}:
        abort(404)
    return send_from_directory(logs_dir, filename)


@app.route("/api/layers")
def api_layers():
    """Every service's map layers (summaries only - see layers.py)."""
    return jsonify([layers.summary(lid, d, meta) for lid, (d, meta) in layers.discover(REPO_ROOT).items()])


def _layer_or_404(service, name):
    found = layers.discover(REPO_ROOT).get(f"{service}/{name}")
    if found is None:
        abort(404)
    return found


@app.route("/api/layers/<service>/<name>")
def api_layer(service, name):
    """A layer's prepared features; ?since=<unix s> leaves out older ones."""
    d, meta = _layer_or_404(service, name)
    since = request.args.get("since", type=float)
    return jsonify(layers.prepare(d, meta, since))


@app.route("/api/layers/<service>/<name>/image")
def api_layer_image(service, name):
    d, meta = _layer_or_404(service, name)
    path = layers.image_path(d, meta)
    if path is None:
        abort(404)
    return send_from_directory(d, path.name, max_age=0)


register_pages(app, PAGES_DIR, index_slug="home")


if __name__ == "__main__":
    app.run(host=service_cfg["host"], port=service_cfg["port"], threaded=True)
