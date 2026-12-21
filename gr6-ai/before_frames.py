"""The camera frames from just before a job stopped, kept with the incident.

The recorder saves frames (5 Hz) whenever navigate runs; the obstacle
detector's decision comes from roughly the last 2 s of them. When an
incident starts, the frames from the last few seconds are copied into the
incident's folder (before/, with frames.json saying which recording they
came from), so they're archived with the incident for future detector
work, and GR6-AI can ask to see some of them (the before_stop tool).
Reads the recorder's data folder directly (same machine, same repo).
"""
import json
import logging
import shutil
from pathlib import Path

WINDOW_S = 4.0     # seconds before the abort was noticed


def _recording_for(recordings_dir: Path, t: float):
    """The newest recording that started before t, or None."""
    for d in sorted(Path(recordings_dir).iterdir(), reverse=True):
        meta = d / "meta.json"
        if not meta.exists():
            continue
        try:
            start = json.loads(meta.read_text()).get("start_wall")
        except (OSError, ValueError):
            continue
        if start is not None and start <= t:
            return d
    return None


def save(recordings_dir, t_abort: float, incident_dir, window_s=WINDOW_S):
    """Copies the frames in [t_abort - window_s, t_abort] into
    incident_dir/before/ and writes frames.json. Returns the list of
    {"file", "dt"} (dt = seconds before t_abort, oldest first); [] if
    there's no recording or no frames. Never raises."""
    try:
        rec = _recording_for(recordings_dir, t_abort) if recordings_dir else None
        if rec is None or not (rec / "frames.jsonl").exists():
            return []
        rows = []
        with open(rec / "frames.jsonl") as f:
            for line in f:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue       # a line still being written
                t = r.get("t")
                if t is not None and t_abort - window_s <= t <= t_abort and r.get("file"):
                    rows.append(r)
        if not rows:
            return []
        out = Path(incident_dir) / "before"
        out.mkdir(parents=True, exist_ok=True)
        frames = []
        for r in rows:
            src = rec / r["file"]
            if src.exists():
                shutil.copy2(src, out / src.name)
                frames.append({"file": src.name, "dt": round(t_abort - r["t"], 2)})
        (out / "frames.json").write_text(json.dumps({"recording": rec.name, "t_abort": t_abort,
                                                     "window_s": window_s, "frames": frames}, indent=1))
        return frames
    except Exception:
        logging.exception("[gr6-ai] couldn't save the frames before the stop")
        return []


def pick(frames, n=3):
    """Up to n frames spread over the window, oldest first, the last one
    the newest."""
    if len(frames) <= n:
        return list(frames)
    step = (len(frames) - 1) / (n - 1)
    return [frames[round(i * step)] for i in range(n)]
