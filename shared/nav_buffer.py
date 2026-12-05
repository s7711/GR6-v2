"""Nav samples from oxts-nav's feed, buffered and interpolated to an
arbitrary machine time (a camera frame's exposure instant, say).

Promoted 2026-12-05 from aruco/boresight/capture.py, where it was built
for the bore-sight capture (see that module's docstring for why the time
matching matters and how the two clocks relate), once the recorder
needed the same thing for every frame it saves. capture.py re-exports
these names, so boresight code and tests are unchanged.

`NavBuffer(status_fields=...)` picks which `status` fields ride along
with each interpolated sample; the default is the bore-sight's set.
Velocities (Vn/Ve/Vd), accelerations (Ax/Ay/Az) and body rates
(Wx/Wy/Wz) are interpolated when both samples carry them.
"""

import math
import threading

import numpy as np

# Nav samples arrive ~20Hz; a couple of seconds of history is far more
# than interpolation needs and keeps the buffer trivially small.
BUFFER_SECONDS = 4.0
# Refuse to interpolate across a gap longer than this — better to drop
# the frame than to invent a pose across a feed dropout.
MAX_INTERP_GAP_S = 0.5

REQUIRED_NAV_FIELDS = ("Lat", "Lon", "Alt", "Heading", "Pitch", "Roll", "GpsSeconds")
# Quality fields live in the feed's `status` dict, NOT in `nav` — reading
# them from nav silently yields None and the gate then rejects every
# frame ("not RTK fixed (GnssPosMode None)"), which is how this was
# found. The decoded LOG merges nav and status into one flat record, so
# the field layout there is no guide to the live feed's.
STATUS_QUALITY_FIELDS = ("NorthAcc", "EastAcc", "AltAcc", "HeadingAcc",
                         "GnssPosMode", "GnssAttMode", "InsNavMode",
                         # The xNAV's estimate of the dual-antenna heading
                         # relative to the IMU, and its accuracy (deg).
                         # It drifted 177 -> 178.3 -> 179.5 over one day
                         # (Ben, 2026-12-03), and INS heading - and so the
                         # camera's solved heading - moves with it.
                         "AtH", "AtHAcc")


# Interpolated linearly when both bracketing samples carry them; left
# out otherwise rather than rejecting the sample.
OPTIONAL_LINEAR_FIELDS = ("Wx", "Wy", "Wz", "Vn", "Ve", "Vd", "Ax", "Ay", "Az")


def horizontal_speed(nav):
    """NCOM has no speed field of its own; oxts-nav derives it as
    hypot(Vn, Ve) when writing the decoded log (data_log.py's
    _add_derived_fields) and the live feed doesn't carry it at all."""
    vn, ve = nav.get("Vn"), nav.get("Ve")
    return None if vn is None or ve is None else math.hypot(vn, ve)


def nav_machine_time(nav, status, time_offset):
    """The machine time (time.monotonic scale) a nav sample was measured
    at — directly comparable with a camera frame's SensorTimestamp.

    Straight inversion of how ncomrx builds the offset in the first place
    (ncomrx.py:317):

        timeOffset = GpsSeconds + GpsMinutes*60 - machineTime

    Note `GpsSeconds` alone is seconds within the current MINUTE (13.29,
    not 311840), which is why `GpsMinutes` from `status` is needed with
    it. Keying a buffer on GpsSeconds by itself matches nothing and wraps
    every 60s — a 20-second live dry run rejected all 100 frames as "no
    time-matched nav" before this was understood.

    Working in machine time rather than converting both sides to GPS time
    also keeps the arithmetic at ~3e5 rather than ~1.5e9, where float64
    resolves nanoseconds instead of a quarter of a microsecond.
    """
    if time_offset is None or nav.get("GpsSeconds") is None or status.get("GpsMinutes") is None:
        return None
    return nav["GpsSeconds"] + status["GpsMinutes"] * 60.0 - time_offset


def _wrap180(degrees):
    return (degrees + 180.0) % 360.0 - 180.0


class NavBuffer:
    """Ring buffer of recent nav samples, with interpolation to an
    arbitrary GPS time.

    Heading is interpolated through the short way round the circle, not
    linearly: a vehicle crossing north goes 359 -> 1, and averaging those
    gives 180 — pointing exactly backwards. Pitch and roll never wrap in
    practice but are treated the same way for consistency rather than
    relying on that.
    """

    def __init__(self, max_seconds=BUFFER_SECONDS, status_fields=STATUS_QUALITY_FIELDS):
        self.max_seconds = max_seconds
        self.status_fields = tuple(status_fields)
        self._samples = []  # [(gps_seconds, nav_dict), ...] ascending
        self._lock = threading.Lock()

    def add(self, nav, status, time_offset):
        if not all(nav.get(f) is not None for f in REQUIRED_NAV_FIELDS):
            return False
        gps_s = nav_machine_time(nav, status, time_offset)
        if gps_s is None:
            return False
        with self._lock:
            if self._samples and gps_s <= self._samples[-1][0]:
                return False  # same sample again, or time went backwards
            self._samples.append((gps_s, dict(nav), dict(status)))
            cutoff = gps_s - self.max_seconds
            while len(self._samples) > 2 and self._samples[0][0] < cutoff:
                self._samples.pop(0)
        return True

    def __len__(self):
        with self._lock:
            return len(self._samples)

    def newest(self):
        """Time of the most recent sample, or -inf if empty — lets a
        caller tell "this frame is too new to bracket yet" (wait) from
        "this frame is older than anything held" (give up)."""
        with self._lock:
            return self._samples[-1][0] if self._samples else float("-inf")

    def span_s(self):
        with self._lock:
            if len(self._samples) < 2:
                return 0.0
            return self._samples[-1][0] - self._samples[0][0]

    def at(self, gps_seconds):
        """Nav interpolated to `gps_seconds`, or None if that time isn't
        bracketed by two samples close enough together to trust."""
        with self._lock:
            samples = list(self._samples)
        if len(samples) < 2:
            return None
        if gps_seconds < samples[0][0] or gps_seconds > samples[-1][0]:
            return None  # outside the buffer — never extrapolate

        times = [s[0] for s in samples]
        i = int(np.searchsorted(times, gps_seconds)) - 1
        i = max(0, min(i, len(samples) - 2))
        t0, a, status_a = samples[i]
        t1, b, status_b = samples[i + 1]
        if t1 - t0 > MAX_INTERP_GAP_S:
            return None
        f = 0.0 if t1 == t0 else (gps_seconds - t0) / (t1 - t0)

        out = {"machine_time": gps_seconds}
        for key in ("Lat", "Lon", "Alt"):
            out[key] = a[key] + f * (b[key] - a[key])
        for key in ("Heading", "Pitch", "Roll"):
            out[key] = _wrap180(a[key] + f * _wrap180(b[key] - a[key]))
        # Body angular rates (deg/s, for checking motion blur against
        # reprojection error), velocities and accelerations. Optional - a
        # missing field is
        # just left out rather than rejecting the sample.
        for key in OPTIONAL_LINEAR_FIELDS:
            if a.get(key) is not None and b.get(key) is not None:
                out[key] = a[key] + f * (b[key] - a[key])
        # Carry the quality fields from the nearer sample rather than
        # blending them — an accuracy figure or a mode number isn't
        # meaningful halfway between two values.
        nearer_status = status_a if f < 0.5 else status_b
        for key in self.status_fields:
            if key in nearer_status:
                out[key] = nearer_status[key]
        speed = horizontal_speed(a if f < 0.5 else b)
        if speed is not None:
            out["HorizontalSpeed"] = speed
        return out
