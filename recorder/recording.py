"""One recording's folder, and the list of them - see recorder-prd.md's
"What a recording holds".

    recordings/<YYMMDD_HHMMSS>/
        frames/<gps_s>.jpg   camera frames
        frames.jsonl         one row per frame, nav interpolated to it
        drive.jsonl          drive's feed, at its own rate
        events.jsonl         what was running: navigate/jobs/missions changes
        ncom/                raw NCOM for the span, copied after the end
        meta.json            start, end, counts, flags

Lines go through a QueuedWriter and frames through their own writer
thread, so a slow SD card (measured stalling a file create for 4.2s,
2026-10-01) never holds up the loops that produce them.
"""

import json
import logging
import os
import queue
import threading
import time
from pathlib import Path

FLAGS = ("pinned", "backed_up")  # set from the page; "curated" belongs to the curator


def new_recording_dir(root: Path, now: float) -> Path:
    """YYMMDD_HHMMSS (local time, like every other log in the repo), with
    a suffix if two recordings start in the same second."""
    stem = time.strftime("%y%m%d_%H%M%S", time.localtime(now))
    candidate = Path(root) / stem
    suffix = 1
    while candidate.exists():
        candidate = Path(root) / f"{stem}_{suffix}"
        suffix += 1
    return candidate


def write_meta(folder: Path, meta: dict):
    """Atomic, so a crash never leaves a half-written meta.json."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    tmp = folder / "meta.json.tmp"
    with open(tmp, "w") as f:
        json.dump(meta, f, indent=1)
    tmp.replace(folder / "meta.json")


def read_meta(folder: Path) -> dict:
    try:
        with open(Path(folder) / "meta.json") as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def folder_size(folder: Path) -> int:
    total = 0
    for dirpath, _dirnames, filenames in os.walk(folder):
        for name in filenames:
            try:
                total += os.path.getsize(os.path.join(dirpath, name))
            except OSError:
                pass
    return total


def list_recordings(root: Path) -> list:
    """meta.json of every recording, newest first, each with its folder
    name as "name"."""
    root = Path(root)
    if not root.is_dir():
        return []
    out = []
    for d in sorted(root.iterdir(), reverse=True):
        if d.is_dir():
            out.append({**read_meta(d), "name": d.name})
    return out


def set_flag(root: Path, name: str, flag: str, value: bool) -> dict:
    if flag not in FLAGS:
        raise ValueError(f"unknown flag {flag}")
    folder = Path(root) / name
    if Path(name).name != name or not folder.is_dir():
        raise FileNotFoundError(name)
    meta = read_meta(folder)
    meta[flag] = bool(value)
    write_meta(folder, meta)
    return meta


def close_interrupted(root: Path):
    """A recording that was still open when the service stopped (crash,
    restart, power cut) has no end. Close it from what's on disk, so it
    lists, curates and expires like any other."""
    for meta in list_recordings(root):
        if meta.get("end_wall") is not None or "start_wall" not in meta:
            continue
        folder = Path(root) / meta["name"]
        newest = max((p.stat().st_mtime for p in folder.rglob("*") if p.is_file()), default=meta["start_wall"])
        meta = {**meta, "end_wall": newest, "stopped_by": "interrupted", "bytes": folder_size(folder)}
        meta.pop("name")
        write_meta(folder, meta)
        logging.warning("[recorder] Closed interrupted recording %s", folder.name)


class FrameWriter:
    """Writes JPEG bytes from one background thread. Bounded: if the
    card falls so far behind that `max_queued` frames are waiting, new
    frames are dropped (and counted) rather than growing memory without
    limit."""

    def __init__(self, max_queued: int = 50):
        self._queue = queue.Queue(maxsize=max_queued)
        self.dropped = 0
        self._started = False

    def start(self):
        self._started = True
        threading.Thread(target=self._loop, daemon=True, name="recorder-frame-writer").start()

    def put(self, path: Path, data: bytes) -> bool:
        if not self._started:
            self._write(Path(path), data)
            return True
        try:
            self._queue.put_nowait((Path(path), data))
            return True
        except queue.Full:
            self.dropped += 1
            return False

    def pending(self) -> int:
        return self._queue.qsize()

    def _loop(self):
        while True:
            self._write(*self._queue.get())

    @staticmethod
    def _write(path: Path, data: bytes):
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, "wb") as f:
                f.write(data)
        except OSError as e:
            logging.warning("[recorder] Couldn't write frame %s: %s", path, e)


# --- what a recording was, for the page ---

_NAME_KEYS = (("mission", "mission_name", "missions"), ("job", "job_name", "jobs"), ("navigate", "path_name", "paths"))
UNUSUAL_ENDS = ("disk_guard", "interrupted")


def summarise_events(events, stopped_by=None) -> dict:
    """What ran during a recording, and what went wrong, from its events.

    Names come only from events where that service was busy: jobs and
    missions keep reporting their last name while idle. A GNSS hold is
    counted once per spell (navigate re-reports it each second while it
    counts down)."""
    names = {key: [] for _, _, key in _NAME_KEYS}
    problems = []
    holds = 0
    in_hold = False
    for e in events:
        for kind, name_key, key in _NAME_KEYS:
            if e.get("event") == kind and e.get("state") not in (None, "idle"):
                name = e.get(name_key)
                if name and name not in names[key]:
                    names[key].append(name)
        if e.get("event") in ("navigate", "job", "mission") and e.get("state") == "aborted":
            reason = f"aborted: {e.get('abort_reason') or 'no reason given'}"
            if reason not in problems:
                problems.append(reason)
        if e.get("event") == "navigate":
            hold = bool(e.get("gnss_hold"))
            if hold and not in_hold:
                holds += 1
            in_hold = hold
    if holds:
        problems.append(f"GNSS hold x{holds}")
    if stopped_by in UNUSUAL_ENDS:
        problems.append(f"ended by {stopped_by.replace('_', ' ')}")
    return {**names, "problems": problems}


def summarise_recording(folder: Path) -> dict:
    """summarise_events over a recording's events.jsonl; a torn last line
    (a crash mid-write) is skipped."""
    folder = Path(folder)
    events = []
    path = folder / "events.jsonl"
    if path.exists():
        for line in path.read_text().splitlines():
            try:
                events.append(json.loads(line))
            except ValueError:
                continue
    return summarise_events(events, read_meta(folder).get("stopped_by"))
