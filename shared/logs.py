"""Generic per-run jsonl log summarizing, shared by any service that
writes `data/logs/yymmdd_hhmmss*.jsonl` files (navigate, waterbutt,
jobs, missions, drive, ...) and by viewer, which reads all of them.
Ported from navigate/app.py's original `_log_file_summary`/
`_log_summaries` (which only knew about navigate's own and waterbutt's
logs) - see viewer-prd.md.
"""

import json
import logging
import os
import threading
from pathlib import Path

# Per-file summaries, cached by mtime+size and (since 2026-12-10) built
# without decoding every line. Added 2026-09-14: viewer's refreshSources()
# polls GET /api/logs every 5s, which used to re-read-and-JSON-parse every
# line of every log file on every poll, pegging a core once enough history
# had built up. 2026-12-10 (Ben: the viewer took ~46 s to list logs after a
# reboot): the cost was then reading the bytes - drive alone keeps ~2 GB of
# hourly files on the SD card - and two more things fix that:
#   - a growing file (logs only ever get appended to) has only its new bytes
#     counted, not the whole file again on every poll;
#   - the cache can live on disk (use_persistent_cache), so a reboot or a
#     restart doesn't start from nothing.
# The first line is read and decoded (start_t, path_name), the last good
# line from a seek near the end (end_t), and lines counted as newline bytes.
_TAIL_BYTES = 64 * 1024
_CHUNK = 1 << 20
_lock = threading.Lock()
_cache = {}               # str(path) -> {"mtime_ns", "size", "nl", "first", "summary"}
_persist_path = None
_dirty = False


def use_persistent_cache(path: Path):
    """Keep the summary cache in this JSON file across restarts (the viewer
    does; missing or unreadable just means starting empty)."""
    global _persist_path
    _persist_path = Path(path)
    try:
        loaded = json.loads(_persist_path.read_text())
    except (FileNotFoundError, json.JSONDecodeError, OSError):
        loaded = {}
    with _lock:
        _cache.update(loaded)


def _save_cache():
    global _dirty
    if _persist_path is None:
        return
    with _lock:
        if not _dirty:
            return
        for key in [k for k in _cache if not os.path.exists(k)]:   # swept for retention
            del _cache[key]
        data = json.dumps(_cache)
        _dirty = False
    try:
        _persist_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = _persist_path.with_suffix(".tmp")
        tmp.write_text(data)
        tmp.replace(_persist_path)
    except OSError as e:
        logging.warning("Couldn't save the log summary cache %s: %s", _persist_path, e)


def _count_newlines(f, start, end):
    f.seek(start)
    n, pos = 0, start
    while pos < end:
        b = f.read(min(_CHUNK, end - pos))
        if not b:
            break
        n += b.count(b"\n")
        pos += len(b)
    return n


def _last_good_record(f, size):
    """The last line that decodes - the file for a run that's still going
    gets read mid-write sometimes, its last line torn (see navigate-prd.md's
    log viewer notes), so fall back through trailing lines."""
    window = _TAIL_BYTES
    while True:
        start = max(0, size - window)
        f.seek(start)
        lines = f.read(size - start).splitlines()
        if start > 0:
            lines = lines[1:]                        # probably cut part-way
        for line in reversed(lines):
            try:
                return json.loads(line)
            except (json.JSONDecodeError, UnicodeDecodeError):
                continue
        if start == 0:
            return None
        window *= 8


def log_file_summary(path: Path) -> dict:
    global _dirty
    path = Path(path)
    st = path.stat()
    key = str(path)
    with _lock:
        cached = _cache.get(key)
    if cached is not None and cached["mtime_ns"] == st.st_mtime_ns and cached["size"] == st.st_size:
        return cached["summary"]
    size = st.st_size
    with open(path, "rb") as f:
        if size == 0:
            entry = {"nl": 0, "first": None,
                     "summary": {"filename": path.name, "start_t": None, "end_t": None, "line_count": 0, "path_name": None}}
        else:
            first_line = f.readline()
            first = json.loads(first_line)            # a corrupt first line raises - log_summaries skips the file
            appended = (cached is not None and cached.get("first") == first_line.decode("utf-8", "replace")
                        and size > cached["size"])
            nl = cached["nl"] + _count_newlines(f, cached["size"], size) if appended else _count_newlines(f, 0, size)
            f.seek(size - 1)
            line_count = nl + (0 if f.read(1) == b"\n" else 1)
            last = _last_good_record(f, size)
            entry = {"nl": nl, "first": first_line.decode("utf-8", "replace"), "summary": {
                "filename": path.name,
                "start_t": first.get("t"),
                "end_t": last.get("t") if last else None,
                "line_count": line_count,
                "path_name": first.get("path_name"),  # None for sources that don't have one (e.g. waterbutt, drive)
            }}
    entry.update(mtime_ns=st.st_mtime_ns, size=size)
    with _lock:
        _cache[key] = entry
        _dirty = True
    return entry["summary"]


def log_summaries(logs_dir: Path) -> list:
    if not logs_dir.exists():
        return []
    summaries = []
    for p in logs_dir.glob("*.jsonl"):
        try:
            summaries.append(log_file_summary(p))
        except json.JSONDecodeError:
            # First line itself unparseable - genuinely corrupt, not just
            # a live-write race. Skip it rather than take the whole
            # listing down for every other file.
            logging.warning("Skipping unreadable log file %s", p)
        except FileNotFoundError:
            # Swept for retention (or, for a run's own log, simply never
            # written) between glob() and stat()/read - another poll a
            # few seconds later will just see it gone from the listing.
            continue
    _save_cache()
    return sorted(summaries, key=lambda s: s["start_t"] or 0, reverse=True)
