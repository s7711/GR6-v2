"""GR6-v2 files: a read-only file browser over the repo folder on this
machine (~/share/GR6-v2), for looking at things the services write -
pictures, notes, logs, maps - from a browser. Click a folder to open it,
click a file to view it in the browser (pictures, text, JSON, PDFs), or
use its download link. The one write: Upload puts files (e.g. a phone
video) into the folder being looked at - never overwriting, never into a
hidden folder. Never deletes or renames anything. See files-prd.md.
"""
import mimetypes
import re
import shutil
import sys
from pathlib import Path

from flask import Flask, abort, jsonify, request, send_file

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from shared.config import load_config  # noqa: E402
from shared.web import manager_url, register_pages, service_url, use_shared_static, use_shared_templates  # noqa: E402

PAGES_DIR = HERE / "templates" / "pages"
MAX_ENTRIES = 5000          # a recording's frames/ folder holds ~10 000 pictures: list the first ones, say so
# Shown as text in the browser rather than downloaded (the browser would
# otherwise offer to save .jsonl, .yaml, .py, ...)
TEXT_SUFFIXES = {".txt", ".md", ".py", ".js", ".css", ".html", ".sh", ".yaml", ".yml", ".json", ".jsonl",
                 ".log", ".csv", ".cfg", ".ini", ".toml", ".service", ".example", ".conf"}
KEEP_FREE = 5 * 1024 ** 3   # an upload that would leave less than this free on the disk is refused
CHUNK = 1 << 20

app = Flask(__name__)
use_shared_templates(app)
use_shared_static(app)
register_pages(app, PAGES_DIR, index_slug="browse")


@app.context_processor
def inject_urls():
    """The shared header's manager link and status badges (as every other app)."""
    browser_host = request.host.split(":")[0]
    return {
        "manager_url": manager_url(browser_host),
        "oxtsnav_ws_url": service_url(browser_host, "oxts-nav", scheme="ws") + "/ws/nav",
        "aruco_ws_url": service_url(browser_host, "aruco", scheme="ws") + "/ws/aruco",
        "drive_ws_url": service_url(browser_host, "drive", scheme="ws") + "/ws/drive",
        "wheelspeed_ws_url": service_url(browser_host, "wheelspeed", scheme="ws") + "/ws/wheelspeed",
    }


def resolve(rel: str, root: Path = None) -> Path:
    """rel (relative to root) as a real path, refusing anything that ends up
    outside root - '..', absolute paths, or a symlink pointing elsewhere."""
    root = (root or ROOT).resolve()
    p = (root / (rel or "").strip("/")).resolve()
    if p != root and root not in p.parents:
        abort(404)
    if not p.exists():
        abort(404)
    return p


def listing(d: Path, root: Path = None) -> dict:
    root = (root or ROOT).resolve()
    entries = []
    try:
        it = sorted(d.iterdir(), key=lambda e: e.name.lower())
    except PermissionError:
        abort(403)
    for e in it:
        if e.name.startswith("."):
            continue
        try:
            st = e.stat()
            real = e.resolve()
        except OSError:           # dangling symlink
            continue
        if real != root and root not in real.parents:
            continue              # a symlink out of the root: raw() would refuse it anyway
        entries.append({"name": e.name, "dir": e.is_dir(), "size": None if e.is_dir() else st.st_size,
                        "mtime": st.st_mtime})
    entries.sort(key=lambda e: (not e["dir"], e["name"].lower()))
    rel = "" if d == root else str(d.relative_to(root))
    return {"path": rel, "root": str(root), "total": len(entries), "entries": entries[:MAX_ENTRIES]}


@app.get("/api/list")
def api_list():
    d = resolve(request.args.get("path", ""))
    if not d.is_dir():
        abort(400)
    return jsonify(listing(d))


@app.get("/raw/<path:rel>")
def raw(rel):
    p = resolve(rel)
    if p.is_dir():
        abort(400)
    download = request.args.get("download") == "1"
    mime = mimetypes.guess_type(p.name)[0]
    if p.suffix.lower() in TEXT_SUFFIXES and mime not in ("image/svg+xml", "text/html"):
        mime = "text/plain"
    elif mime == "text/html":
        mime = "text/plain"     # show the source, don't run another app's page here
    return send_file(p, mimetype=mime or "application/octet-stream", as_attachment=download,
                     download_name=p.name, conditional=True)


def free_name(d: Path, name: str) -> Path:
    """d/name, or d/name_1.ext, name_2.ext ... if that's taken - an upload never overwrites."""
    p = d / name
    stem, suffix = p.stem, p.suffix
    i = 1
    while p.exists() or (d / f".{p.name}.part").exists():
        p = d / f"{stem}_{i}{suffix}"
        i += 1
    return p


@app.post("/api/upload")
def api_upload():
    """Raw body = one file's bytes, ?path=<folder>&name=<file name>. Written
    as a hidden .part file (not listed) and renamed when complete."""
    rel = (request.args.get("path", "") or "").strip("/")
    if any(part.startswith(".") for part in rel.split("/") if part):
        abort(403)                                   # not into .git or other hidden folders
    d = resolve(rel)
    if not d.is_dir():
        abort(400)
    name = Path(request.args.get("name", "")).name
    name = re.sub(r"[^A-Za-z0-9._ ()+-]", "_", name).strip()
    if not name or name.startswith("."):
        return jsonify(error="bad file name"), 400
    length = request.content_length
    if length is None:
        return jsonify(error="no Content-Length"), 411
    if shutil.disk_usage(d).free - length < KEEP_FREE:
        return jsonify(error=f"not enough disk space (keeps {KEEP_FREE // 1024 ** 3} GB free)"), 507
    dest = free_name(d, name)
    part = d / f".{dest.name}.part"
    left = length
    try:
        with open(part, "wb") as f:
            while left > 0:
                chunk = request.stream.read(min(left, CHUNK))
                if not chunk:
                    break
                f.write(chunk)
                left -= len(chunk)
    except OSError as e:
        part.unlink(missing_ok=True)
        return jsonify(error=str(e)), 500
    if left:
        part.unlink(missing_ok=True)
        return jsonify(error="upload incomplete"), 400
    part.rename(dest)
    return jsonify(name=dest.name, size=length)


if __name__ == "__main__":
    cfg = load_config()["services"]["files"]
    app.run(host=cfg["host"], port=cfg["port"], threaded=True)
