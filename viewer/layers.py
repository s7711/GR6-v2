"""Map layers - the viewer's side (see viewer-prd.md, "Map layers").
Discovers every service's data/layers/<layer>/, prepares their features
for the Map page (lines thinned, cells merged onto their grid) and caches
each file's result on its size + modified time, so a file that hasn't
changed - any past day - is never prepared twice. Read-only."""

import json
import math
import threading
from pathlib import Path

EXCLUDED_DIRS = {"shared", "venv", "viewer"}
LINE_MIN_STEP_M = 0.05        # drop line points closer than this to the last kept one
M_PER_DEG = 111320.0

_cache = {}                   # path -> (size, mtime_ns, prepared)
_cache_lock = threading.Lock()


def discover(repo_root: Path) -> dict:
    """{"service/layer": (dir, meta)} for every layer with a readable layer.json."""
    found = {}
    for svc in sorted(repo_root.iterdir()):
        if not svc.is_dir() or svc.name.startswith(".") or svc.name in EXCLUDED_DIRS:
            continue
        root = svc / "data" / "layers"
        if not root.is_dir():
            continue
        for d in sorted(root.iterdir()):
            meta_path = d / "layer.json"
            if not meta_path.is_file():
                continue
            try:
                meta = json.loads(meta_path.read_text())
            except (OSError, ValueError):
                continue
            found[f"{svc.name}/{d.name}"] = (d, meta)
    return found


def summary(layer_id, d: Path, meta: dict) -> dict:
    files = sorted(d.glob("*.jsonl"))
    out = {"id": layer_id, "title": meta.get("title", layer_id), "kind": meta.get("kind", "features")}
    for k in ("color", "default_on", "order", "timeless", "cell_m", "value", "bounds"):
        if k in meta:
            out[k] = meta[k]
    out["files"] = len(files)
    out["modified"] = max((f.stat().st_mtime for f in files), default=None)
    if out["kind"] == "image":
        img = image_path(d, meta)
        out["modified"] = img.stat().st_mtime if img else None
    return out


def image_path(d: Path, meta: dict):
    name = meta.get("image")
    if not name or "/" in name or name.startswith("."):
        return None
    p = d / name
    return p if p.is_file() else None


def _thin(line):
    if len(line) <= 2:
        return line
    out = [line[0]]
    k = math.cos(math.radians(line[0][0]))
    for p in line[1:-1]:
        q = out[-1]
        if math.hypot((p[0] - q[0]) * M_PER_DEG, (p[1] - q[1]) * M_PER_DEG * k) >= LINE_MIN_STEP_M:
            out.append(p)
    out.append(line[-1])
    return out


def _prepare_file(path: Path, kind: str, cell_m: float):
    """features: list of dicts; cells: {key: [lat, lon, t, value]}."""
    feats, cells = [], {}
    with open(path) as f:
        for raw in f:
            try:
                o = json.loads(raw)
            except ValueError:
                continue              # a half-written last line, or junk
            if not isinstance(o, dict):
                continue
            if kind == "cells":
                t = o.get("t")
                pts = o.get("points")
                if pts is None and "lat" in o:
                    pts = [[o["lat"], o["lon"], o.get("value", o.get("mean"))]]
                for p in pts or []:
                    if len(p) < 2:
                        continue
                    dlat = cell_m / M_PER_DEG
                    dlon = dlat / max(0.1, math.cos(math.radians(p[0])))
                    key = (round(p[0] / dlat), round(p[1] / dlon))
                    old = cells.get(key)
                    tt = p[3] if len(p) > 3 else t
                    if old is None or (tt or 0) >= (old[2] or 0):
                        cells[key] = [p[0], p[1], tt, p[2] if len(p) > 2 else None]
            else:
                if "line" in o:
                    o["line"] = _thin(o["line"])
                feats.append(o)
    return cells if kind == "cells" else feats


def _cached(path: Path, kind: str, cell_m: float):
    st = path.stat()
    with _cache_lock:
        hit = _cache.get(path)
        if hit and hit[0] == st.st_size and hit[1] == st.st_mtime_ns and hit[2] == (kind, cell_m):
            return hit[3]
    prepared = _prepare_file(path, kind, cell_m)
    with _cache_lock:
        _cache[path] = (st.st_size, st.st_mtime_ns, (kind, cell_m), prepared)
    return prepared


def prepare(d: Path, meta: dict, since=None) -> list:
    """The layer's features for the page, newest last. since (unix s):
    leave out anything older (ignored for timeless layers); a file not
    modified since then is skipped unread."""
    kind = meta.get("kind", "features")
    cell_m = float(meta.get("cell_m", 0.1))
    if meta.get("timeless"):
        since = None
    if kind == "cells":
        merged = {}
        for path in sorted(d.glob("*.jsonl")):
            if since is not None and path.stat().st_mtime < since:
                continue
            for key, c in _cached(path, kind, cell_m).items():
                old = merged.get(key)
                if old is None or (c[2] or 0) >= (old[2] or 0):
                    merged[key] = c
        out = [{"lat": c[0], "lon": c[1], "t": c[2], "v": c[3]} for c in merged.values()
               if since is None or (c[2] or 0) >= since]
    else:
        out = []
        for path in sorted(d.glob("*.jsonl")):
            if since is not None and path.stat().st_mtime < since:
                continue
            out.extend(f for f in _cached(path, kind, cell_m) if since is None or (f.get("t") or 0) >= since)
    out.sort(key=lambda f: f.get("t") or 0)
    return out
