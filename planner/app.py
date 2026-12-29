"""GR6-v2 planner: "water this plant" -> robot trips. See planner-prd.md.

So far: the plant store and its pages (Plants, Add a plant, Certificate
help), served over HTTPS so the phone gives the add-plant page its location
and compass. Safe routes, trips and the Start button come next.

Two ports, one app:
- `https_port` (8020): every page, HTTPS with the mkcert certificate in
  planner/data/tls/ (planner-prd.md "HTTPS").
- `port` (8019): plain HTTP. Serves only the Certificate page and the CA
  download, so a phone can fetch the CA before it trusts it; everything
  else redirects to HTTPS. The manager's tile (an http:// link to `port`)
  lands here and is redirected.
"""

import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import yaml

from flask import Flask, abort, jsonify, redirect, request, send_file
from werkzeug.serving import make_server

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.config import load_config  # noqa: E402
from shared.feed_client import FeedClient  # noqa: E402
from shared.web import manager_url, register_pages, use_shared_static, use_shared_templates  # noqa: E402

from shared.layers import Layer  # noqa: E402

import routes  # noqa: E402
import plants  # noqa: E402
from plants import AMOUNTS_L, PlantStore  # noqa: E402

HERE = Path(__file__).resolve().parent
PAGES_DIR = HERE / "templates" / "pages"
DATA_DIR = HERE / "data"
TLS_DIR = DATA_DIR / "tls"
CERT, KEY, CA = TLS_DIR / "planner.pem", TLS_DIR / "planner-key.pem", TLS_DIR / "gr6-ca.pem"
MAX_PHOTO_BYTES = 8 * 1024 * 1024
HTTP_ALLOWED = ("/pages/certificate", "/ca.pem", "/static/", "/icon.svg",
                "/api/publish")   # robot_client on hassel asks for the layers to be rewritten (harmless)

cfg = load_config()
service_cfg = cfg["services"]["planner"]
drive_cfg = cfg["services"]["drive"]
HTTPS_PORT = service_cfg["https_port"]
DEFAULTS = {"amount_l": float(service_cfg.get("default_amount_l", 1.0))}
STAND_OFF_M = float(service_cfg.get("stand_off_m", 2.0))

REPO = HERE.parent
ROUTES_DIR = DATA_DIR / "routes"
CORRIDOR_FILE = ROUTES_DIR / "corridor.npz"
ROUTES_SINCE = str(service_cfg.get("routes_since", "2026-12-01"))
LEAVE_PATH = service_cfg.get("leave_path", "Safe waterbutt leave")
LAYER_CELL_M = 0.2

store = PlantStore(DATA_DIR)
_routes_lock = threading.Lock()
_corridor = None          # routes.Corridor, loaded or built on demand
_route_info = {}          # stats of the last build
drive_client = FeedClient(drive_cfg["drive_feed_socket"], default={})

app = Flask(__name__, template_folder=str(HERE / "templates"))
app.config["MAX_CONTENT_LENGTH"] = 2 * MAX_PHOTO_BYTES + 64 * 1024
use_shared_templates(app)
use_shared_static(app)


def _host():
    return request.host.split(":")[0]


@app.before_request
def _https_only():
    """Plain HTTP serves only the certificate help and the CA itself."""
    if request.scheme == "https" or request.path.startswith(HTTP_ALLOWED):
        return None
    return redirect(f"https://{_host()}:{HTTPS_PORT}{request.full_path.rstrip('?')}", code=302)


@app.context_processor
def _context():
    return {
        "manager_url": manager_url(_host()),
        "https_url": f"https://{_host()}:{HTTPS_PORT}/",
        "http_cert_url": f"http://{_host()}:{service_cfg['port']}/pages/certificate",
        "is_https": request.scheme == "https",
    }


def _cert_expiry():
    try:
        out = subprocess.run(["openssl", "x509", "-in", str(CERT), "-noout", "-enddate"],
                             capture_output=True, text=True, timeout=5).stdout
        return out.strip().split("=", 1)[1] if "=" in out else None
    except (OSError, subprocess.SubprocessError):
        return None


register_pages(app, PAGES_DIR, index_slug="plants", context_providers={
    "plants": lambda: {"amounts": AMOUNTS_L},
    "add-plant": lambda: {"defaults": DEFAULTS, "stand_off_m": STAND_OFF_M},
    "certificate": lambda: {"cert_expiry": _cert_expiry()},
})


@app.route("/icon.svg")
def icon():
    return send_file(HERE / "icon.svg", mimetype="image/svg+xml")


@app.route("/ca.pem")
def ca_pem():
    """The planner's certificate authority (public part only) - installed
    once on each phone, see the Certificate page."""
    if not CA.is_file():
        abort(404)
    return send_file(CA, mimetype="application/x-x509-ca-cert", as_attachment=True,
                     download_name="gr6-ca.crt")


@app.route("/api/status")
def api_status():
    d = drive_client.latest() or {}
    return jsonify({
        "battery_v": d.get("battery_voltage_v"),
        "battery_low_v": drive_cfg.get("battery_low_voltage_v"),
        "drive_seen": bool(d),
    })


@app.route("/api/plants")
def api_plants():
    return jsonify(store.list())


@app.route("/api/plants", methods=["POST"])
def api_add_plant():
    photo = request.files.get("photo")
    if photo is None:
        abort(400, "no photo")
    data = photo.read(MAX_PHOTO_BYTES + 1)
    if not data or len(data) > MAX_PHOTO_BYTES or not data.startswith(b"\xff\xd8"):
        abort(400, "photo must be a JPEG under 8 MB")
    thumb = request.files.get("thumb")
    tdata = thumb.read(MAX_PHOTO_BYTES + 1) if thumb else b""
    if tdata and (len(tdata) > MAX_PHOTO_BYTES or not tdata.startswith(b"\xff\xd8")):
        tdata = b""
    p = store.create(data, tdata, request.form.to_dict(), DEFAULTS, STAND_OFF_M)
    threading.Thread(target=publish_plans, daemon=True).start()
    return jsonify(p), 201


@app.route("/api/plants/<pid>", methods=["POST"])
def api_update_plant(pid):
    try:
        p = store.update(pid, request.get_json(force=True) or {})
        threading.Thread(target=publish_plans, daemon=True).start()
        return jsonify(p)
    except KeyError:
        abort(404)
    except ValueError as e:
        abort(400, str(e))


@app.route("/api/plants/<pid>", methods=["DELETE"])
def api_delete_plant(pid):
    try:
        store.delete(pid)
    except KeyError:
        abort(404)
    threading.Thread(target=publish_plans, daemon=True).start()
    return jsonify({"deleted": pid})


@app.route("/plants/<pid>/<kind>.jpg")
def plant_photo(pid, kind):
    if kind not in ("photo", "thumb"):
        abort(404)
    try:
        return send_file(store.photo_path(pid, kind), mimetype="image/jpeg", max_age=60)
    except KeyError:
        abort(404)


@app.route("/plants/<pid>/visits/<name>")
def visit_photo(pid, name):
    try:
        return send_file(store.visit_photo_path(pid, name), mimetype="image/jpeg", max_age=3600)
    except KeyError:
        abort(404)


@app.route("/looks/<stamp>.jpg")
def look_frame(stamp):
    """A camera frame from one of the robot's looks for a plant."""
    if not plants._LOOK_STAMP.match(stamp):
        abort(404)
    f = DATA_DIR / "looks" / f"{stamp}.jpg"
    if not f.is_file() or not f.stat().st_size:
        abort(404)
    return send_file(f, mimetype="image/jpeg", max_age=3600)


@app.route("/api/plants/<pid>/history")
def api_plant_history(pid):
    try:
        return jsonify(plants.history(store.get(pid), DATA_DIR / "looks"))
    except KeyError:
        abort(404)


@app.route("/api/plants/<pid>/visits/<int:index>", methods=["POST"])
def api_mark_visit(pid, index):
    """{"wrong": true} - that visit went to the wrong plant: its fix no
    longer counts as the plant's position (the map is rewritten)."""
    try:
        store.mark_visit(pid, index, bool((request.get_json(force=True) or {}).get("wrong")))
    except KeyError:
        abort(404)
    threading.Thread(target=publish_plans, daemon=True).start()
    return jsonify(plants.history(store.get(pid), DATA_DIR / "looks"))


@app.route("/api/looks/<stamp>", methods=["POST"])
def api_mark_look(stamp):
    """{"wrong": true} - Haiku boxed the wrong thing in this look."""
    try:
        d = plants.mark_look(DATA_DIR / "looks", stamp, bool((request.get_json(force=True) or {}).get("wrong")))
    except KeyError:
        abort(404)
    pid = d.get("plant_id")
    return jsonify(plants.history(store.get(pid), DATA_DIR / "looks") if pid else {"ok": True})


# ---- safe routes (planner-prd.md "Safe routes")

def _frame():
    return routes.Frame(cfg["map_origin_lat"], cfg["map_origin_lon"])


def _leave_end():
    """Where trips set off from: the end of the waterbutt's "safe leave" path."""
    pts = yaml.safe_load((REPO / "navigate" / "data" / f"{LEAVE_PATH}.yaml").read_text())
    return pts[-1]["lat"], pts[-1]["lon"]


def rebuild_routes():
    global _corridor, _route_info
    with _routes_lock:
        t0 = time.time()
        since = time.mktime(time.strptime(ROUTES_SINCE, "%Y-%m-%d"))
        tracks = routes.read_tracks(REPO, since)
        cor = routes.Corridor.build(tracks, _frame())
        ROUTES_DIR.mkdir(parents=True, exist_ok=True)
        cor.save(CORRIDOR_FILE)
        _corridor = cor
        _route_info = {**cor.stats(), "tracks": len(tracks), "since": ROUTES_SINCE,
                       "built": time.strftime("%Y-%m-%d %H:%M"), "seconds": round(time.time() - t0, 1)}
        _write_corridor_layer(cor)
    publish_plans()
    return _route_info


def corridor():
    global _corridor
    with _routes_lock:
        if _corridor is None and CORRIDOR_FILE.is_file():
            _corridor = routes.Corridor.load(CORRIDOR_FILE)
        return _corridor


def _write_corridor_layer(cor):
    """Driven ground as cells (coarser than the planning grid, to keep the
    layer small), valued by how many tracks crossed each."""
    k = max(1, int(round(LAYER_CELL_M / cor.cell_m)))
    rows, cols = (cor.count.shape[0] // k) * k, (cor.count.shape[1] // k) * k
    c = cor.count[:rows, :cols].reshape(rows // k, k, cols // k, k).max(axis=(1, 3))
    rr, cc = np.nonzero(c)
    n = cor.n0 + (rr + 0.5) * k * cor.cell_m
    e = cor.e0 + (cc + 0.5) * k * cor.cell_m
    lat, lon = cor.frame.latlon(n, e)
    pts = [[round(float(a), 8), round(float(b), 8), int(v)] for a, b, v in zip(lat, lon, c[rr, cc])]
    Layer(DATA_DIR, "safe-routes", title="Safe routes (driven)", kind="cells", cell_m=LAYER_CELL_M,
          timeless=True, order=12, default_on=True,
          value={"field": "tracks", "min": 1, "max": 20, "unit": "tracks", "ramp": "sequential"}
          ).write_current([{"t": time.time(), "points": pts}])


def plan_for(plant):
    cor = corridor()
    t = plant.get("found") or plant.get("target") or {}     # where the robot last found it, else the phone's estimate
    if cor is None:
        return {"ok": False, "why": "safe routes not built yet"}
    if t.get("lat") is None:
        return {"ok": False, "why": "no position for this plant"}
    try:
        start = _leave_end()
    except (OSError, KeyError, IndexError, TypeError) as e:
        return {"ok": False, "why": f"can't read the '{LEAVE_PATH}' path ({e})"}
    r = routes.route_to(cor, start, (t["lat"], t["lon"]))
    return {k: (float(v) if isinstance(v, np.floating) else v) for k, v in r.items()}


def publish_plans():
    """Plants (points) and each plant's planned route (lines) as map layers."""
    plants = store.list()
    now = time.time()
    feats, lines = [], []
    for p in plants:
        # best guess: where the robot last found it, else the phone photo's estimate
        t = p.get("found") or p.get("target") or {}
        if t.get("lat") is not None:
            feats.append({"t": now, "lat": t["lat"], "lon": t["lon"], "name": p["name"],
                          "uncertainty_m": t.get("sigma_m"), "on": p.get("on"),
                          "source": "robot" if p.get("found") else "phone"})
        r = plan_for(p)
        if r.get("ok"):
            lines.append({"t": now, "line": r["points"], "plant": p["name"], "length_m": r["length_m"],
                          "last_leg_m": r["target_off_route_m"]})
    Layer(DATA_DIR, "plants", title="Plants", kind="features", color="#20c997", timeless=True,
          order=30, default_on=True).write_current(feats)
    Layer(DATA_DIR, "planned-routes", title="Planned routes", kind="features", color="#0d6efd",
          timeless=True, order=25, default_on=True).write_current(lines)


@app.route("/api/publish", methods=["POST"])
def api_publish():
    """Rewrites the map layers - robot_client calls it after a visit
    records where the robot found a plant (it writes plant.yaml itself)."""
    threading.Thread(target=publish_plans, daemon=True).start()
    return jsonify({"ok": True})


@app.route("/api/routes")
def api_routes():
    cor = corridor()
    return jsonify({"built": bool(cor), "info": _route_info or (cor.stats() if cor else {}),
                    "plans": [{"id": p["id"], "name": p["name"], **plan_for(p)} for p in store.list()],
                    "viewer_map": f"http://{_host()}:{cfg['services']['viewer']['port']}/pages/map"
                    if "viewer" in cfg["services"] else None})


@app.route("/api/routes/rebuild", methods=["POST"])
def api_routes_rebuild():
    try:
        return jsonify(rebuild_routes())
    except ValueError as e:
        abort(400, str(e))


@app.route("/api/start", methods=["POST"])
def api_start():
    return jsonify({"error": "Not built yet: trips come after the safe routes."}), 501


def _serve_http():
    make_server(service_cfg["host"], service_cfg["port"], app, threaded=True).serve_forever()


if __name__ == "__main__":
    drive_client.start()
    threading.Thread(target=lambda: CORRIDOR_FILE.is_file() and publish_plans(), daemon=True).start()
    if not (CERT.is_file() and KEY.is_file()):
        sys.exit(f"no certificate in {TLS_DIR} - see planner-prd.md 'HTTPS' (mkcert)")
    threading.Thread(target=_serve_http, daemon=True, name="http").start()
    app.run(host=service_cfg["host"], port=HTTPS_PORT, threaded=True,
            ssl_context=(str(CERT), str(KEY)))
