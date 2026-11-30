"""The saved calibration sessions under camera/data/ - the Calibrations
page. See camera-prd.md ("Calibrations page").

Each session is the folder the Calibrate page made (cal_YYMMDD_HHMMSS):
its images, capture_log.csv, and calibration.yaml if it finished. This
adds one file, note.txt, for the operator's note. There's no index and
no record of which one is active: the active calibration is
shared/camera-cal.yaml, a byte-for-byte copy of one session's
calibration.yaml, so "active" is whichever session's file matches it.
A file put there by hand that matches none of them shows as "none".
"""

import os
import re
import shutil
from pathlib import Path

import cv2

NOTE_NAME = "note.txt"
RESULT_NAME = "calibration.yaml"

# Only folders the Calibrate page itself makes - which also rules out
# anything with a slash or a leading dot in a name from the browser.
_SESSION_NAME = re.compile(r"^cal_\d{6}_\d{6}$")


class InvalidName(ValueError):
    pass


class ActiveCalibration(Exception):
    """Refused: deleting the calibration that's in use."""


class NotFinished(Exception):
    """Refused: the session has no calibration.yaml (aborted, or still running)."""


def _session_dir(data_dir, name):
    if not _SESSION_NAME.match(name or ""):
        raise InvalidName(f"Not a calibration session: {name!r}")
    d = Path(data_dir) / name
    if not d.is_dir():
        raise FileNotFoundError(name)
    return d


def _rms(result_path):
    fs = cv2.FileStorage(str(result_path), cv2.FILE_STORAGE_READ)
    try:
        node = fs.getNode("rms_reprojection_error")
        return None if node.empty() else node.real()
    finally:
        fs.release()


def _same_file(a, b):
    try:
        return Path(a).read_bytes() == Path(b).read_bytes()
    except OSError:
        return False


def active_name(data_dir, active_path):
    """The session whose calibration.yaml is the active one, or None."""
    for s in list_sessions(data_dir, active_path):
        if s["active"]:
            return s["name"]
    return None


def list_sessions(data_dir, active_path):
    """[{name, finished, active, rms, image_count, note}], newest first."""
    data_dir = Path(data_dir)
    if not data_dir.is_dir():
        return []
    result = []
    for d in sorted(data_dir.iterdir(), key=lambda p: p.name, reverse=True):
        if not d.is_dir() or not _SESSION_NAME.match(d.name):
            continue
        result_path = d / RESULT_NAME
        finished = result_path.is_file()
        note_path = d / NOTE_NAME
        result.append(
            {
                "name": d.name,
                "finished": finished,
                "active": finished and _same_file(result_path, active_path),
                "rms": _rms(result_path) if finished else None,
                "image_count": len(list(d.glob("image*.jpg"))),
                "note": note_path.read_text().strip() if note_path.is_file() else "",
            }
        )
    return result


def write_note(data_dir, name, note):
    (_session_dir(data_dir, name) / NOTE_NAME).write_text(note.strip() + "\n" if note.strip() else "")


def activate(data_dir, name, active_path):
    """Make this session's calibration the active one. Written to a
    temporary file and renamed into place, so a reader (aruco) never
    sees half a file."""
    src = _session_dir(data_dir, name) / RESULT_NAME
    if not src.is_file():
        raise NotFinished(f"{name} didn't finish, so it has no calibration to use")
    active_path = Path(active_path)
    tmp = active_path.with_name(f".{active_path.name}.tmp")
    shutil.copyfile(src, tmp)
    os.replace(tmp, active_path)


def delete(data_dir, name, active_path, busy_name=None):
    """Delete a session folder and everything in it (images too).
    Refuses the active calibration and the session being captured."""
    d = _session_dir(data_dir, name)
    if (d / RESULT_NAME).is_file() and _same_file(d / RESULT_NAME, active_path):
        raise ActiveCalibration(f"{name} is the active calibration; make another one active first")
    if name == busy_name:
        raise ActiveCalibration(f"{name} is still being captured; abort it first")
    shutil.rmtree(d)
