"""Bore-sight capture: record marker detections paired with an accurately
time-matched nav solution, and write them to a session file the solver
can read back.

The whole accuracy of the exercise rests on the time matching, so that's
what most of this module is. Pairing a frame with whatever nav sample
happens to be latest gives a 0-52ms sawtooth (the nav feed's update
interval), averaging ~25ms — and a capture-timestamp lag is *systematic*,
so it biases hpr_cb rather than averaging out. Measured in the simulator:
about 5.6 deg of hpr_cb error per second of lag, so 25ms is 0.14 deg,
which on its own blows the 0.1 deg target.

Both sides are ALREADY on Python's clock, and nothing here re-derives
that (Ben, 2026-09-16 — an earlier version did, via a GPS-epoch datetime
conversion, and did it badly):

  * camera/bg_camera.py stamps each frame with `SensorTimestamp` — the
    sensor's own exposure clock, CLOCK_MONOTONIC, exactly what
    time.monotonic() reads. No pipeline lag, no conversion needed.
  * ncomrx sets `connection['timeOffset']` as
    `GpsSeconds + GpsMinutes*60 - machineTime` (ncomrx.py:317), so
    inverting it gives each nav sample the machine time it was measured
    at — see nav_machine_time().

So frames and nav are compared directly in machine time, and nav is
interpolated to the frame's own exposure instant rather than taken
as-is. NavBuffer below is that interpolation.
"""

import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from shared.nav_buffer import (  # noqa: E402,F401 - re-exported, see shared/nav_buffer.py
    BUFFER_SECONDS, MAX_INTERP_GAP_S, REQUIRED_NAV_FIELDS, STATUS_QUALITY_FIELDS,
    NavBuffer, _wrap180, horizontal_speed, nav_machine_time,
)


class Gate:
    """Should this frame's detections be recorded?

    Deliberately permissive about motion — the whole point of
    interpolating nav is that moving capture is fine, and moving capture
    yields several times the data per minute that stopping does. What's
    rejected is data that can't be trusted: no RTK fix, a heading the INS
    itself doesn't believe, or a nav solution that couldn't be
    interpolated to the frame's time.
    """

    def __init__(self, max_heading_acc_deg=0.5, max_pos_acc_m=0.05,
                 require_rtk=True, max_speed_mps=0.6):
        self.max_heading_acc_deg = max_heading_acc_deg
        self.max_pos_acc_m = max_pos_acc_m
        self.require_rtk = require_rtk
        self.max_speed_mps = max_speed_mps

    def check(self, nav):
        """Returns None if acceptable, else a short reason string."""
        if nav is None:
            return "no time-matched nav"
        if self.require_rtk and nav.get("GnssPosMode") != 6:
            return f"not RTK fixed (GnssPosMode {nav.get('GnssPosMode')})"
        acc = max(nav.get("NorthAcc", 99.0), nav.get("EastAcc", 99.0))
        if acc > self.max_pos_acc_m:
            return f"position accuracy {acc:.3f} m"
        if nav.get("HeadingAcc", 99.0) > self.max_heading_acc_deg:
            return f"heading accuracy {nav.get('HeadingAcc'):.2f} deg"
        if nav.get("HorizontalSpeed", 0.0) > self.max_speed_mps:
            return f"speed {nav.get('HorizontalSpeed'):.2f} m/s"
        return None


class Session:
    """One capture run, appended to a .jsonl file as it goes.

    Written incrementally rather than held in memory and saved at the
    end: a 20-minute run is thousands of detections, and losing the lot
    to a crash or a stopped service at minute 19 would mean re-driving
    the whole pattern.
    """

    def __init__(self, path, marker_ids, marker_size, hpr_cb, dxc_b):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.marker_ids = list(marker_ids)
        self.started_at = time.time()
        self.counts = {int(i): 0 for i in self.marker_ids}
        self.rejected = {}
        self.frames = 0
        self._lock = threading.Lock()
        # A resumed run appends to its existing file: carry its counts on.
        if self.path.exists():
            _header, rows = load_session(self.path)
            for r in rows:
                if int(r["id"]) in self.counts:
                    self.counts[int(r["id"])] += 1
        self._file = self.path.open("a")
        self._write({
            "type": "header", "started_at": self.started_at,
            "marker_ids": self.marker_ids, "marker_size": marker_size,
            "hpr_cb_at_capture": list(hpr_cb), "dxc_b": list(dxc_b),
        })

    def _write(self, record):
        self._file.write(json.dumps(record) + "\n")
        self._file.flush()

    def reject(self, reason):
        with self._lock:
            self.rejected[reason] = self.rejected.get(reason, 0) + 1

    def add(self, gps_seconds, nav, detections):
        """detections: [{id, corners (4x2), size}, ...] already filtered
        to the bore-sight marker ids."""
        with self._lock:
            self.frames += 1
            for d in detections:
                self.counts[int(d["id"])] = self.counts.get(int(d["id"]), 0) + 1
                self._write({
                    "type": "obs",
                    "t": gps_seconds,
                    "id": int(d["id"]),
                    "size": float(d["size"]),
                    "corners": np.asarray(d["corners"], dtype=float).reshape(4, 2).tolist(),
                    # DEGREES on disk. NCOM's nav dict carries Lat/Lon in
                    # radians (see oxts-nav/ncomrx.py) while the marker
                    # map, geodesy and everything else use degrees, so the
                    # conversion happens once, here, at the boundary.
                    #
                    # Do NOT be tempted to infer the unit downstream from
                    # the magnitude: this site's longitude is -1.46, which
                    # is an entirely plausible number of degrees AND of
                    # radians. An earlier version guessed, and silently
                    # turned -1.46 deg into -83.7 deg.
                    "lat": math.degrees(nav["Lat"]), "lon": math.degrees(nav["Lon"]),
                    "alt": nav["Alt"],
                    "heading": nav["Heading"], "pitch": nav["Pitch"], "roll": nav["Roll"],
                    "heading_acc": nav.get("HeadingAcc"),
                    "north_acc": nav.get("NorthAcc"),
                    "speed": nav.get("HorizontalSpeed"),
                    # Body rates, deg/s (x forward, y right, z down); None
                    # if the feed didn't carry them.
                    "wx": nav.get("Wx"), "wy": nav.get("Wy"), "wz": nav.get("Wz"),
                    # Dual-antenna heading vs the IMU, deg (see
                    # STATUS_QUALITY_FIELDS); None if not yet decoded.
                    "ath": nav.get("AtH"), "ath_acc": nav.get("AtHAcc"),
                })

    def status(self):
        with self._lock:
            return {
                "path": str(self.path),
                "started_at": self.started_at,
                "elapsed_s": time.time() - self.started_at,
                "frames": self.frames,
                "counts": dict(self.counts),
                "total": sum(self.counts.values()),
                "rejected": dict(self.rejected),
            }

    def close(self):
        with self._lock:
            if not self._file.closed:
                self._file.close()


def load_session(path):
    """Read a session file back as (header, Observations-ready columns).

    Returns (header, rows) where rows is a list of dicts. Converting to
    the solver's local-NED frame needs a reference origin, which is the
    caller's choice, so that's done in solve_session() rather than here.
    """
    header, rows = None, []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        if rec.get("type") == "header":
            # A resumed run appends a second header; the first is when
            # the run actually started.
            header = header or rec
        elif rec.get("type") == "obs":
            rows.append(rec)
    return header, rows


def session_to_observations(rows, ref_lat, ref_lon, ref_alt, marker_ids=None):
    """Session rows -> a solve.Observations, in local NED about
    (ref_lat, ref_lon, ref_alt).

    Row lat/lon are DEGREES — Session.add converts once when writing, and
    nothing here tries to work the unit out for itself. See the note
    there for why that matters at this particular longitude.
    """
    import solve as solve_mod  # local import: capture.py is usable without scipy
    from shared.geodesy import lla_to_ned

    ids = sorted({r["id"] for r in rows}) if marker_ids is None else list(marker_ids)
    index = {mid: i for i, mid in enumerate(ids)}
    rows = [r for r in rows if r["id"] in index]
    if not rows:
        return None

    t = np.array([r["t"] for r in rows])
    pos = np.array([lla_to_ned(r["lat"], r["lon"], r["alt"], ref_lat, ref_lon, ref_alt)
                    for r in rows])
    hpr = np.array([[r["heading"], r["pitch"], r["roll"]] for r in rows])
    idx = np.array([index[r["id"]] for r in rows])
    corners = np.array([r["corners"] for r in rows])
    sizes = np.array([r["size"] for r in rows])
    return solve_mod.Observations(t, pos, hpr, idx, corners, sizes, ids)
