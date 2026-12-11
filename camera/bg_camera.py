"""Captures frames from the Pi camera in a background thread.

Ported from GR6-v1's bgCamera2.py (see camera-prd.md "Prior art"), with
two changes: gain is captured alongside exposure (not just exposure),
and the capture loop schedules against a running target time instead of
a fixed sleep, so a single slow frame doesn't compound into permanent
drift over a long session.

Resolution is fixed, not a constructor parameter — see camera-prd.md
("Resolution: fixed, not configurable"): camera calibration is tied to
this exact resolution.
"""

import threading
import time

import picamera2

RESOLUTION = (1280, 960)  # (width, height) — fixed, see camera-prd.md


# Auto-exposure defaults: what GR6-v1's bgCamera2.py set (EV +0.7, no
# reason recorded) and libcamera's own default mode. config.yaml's camera
# settings override them - see camera-prd.md "Exposure settings".
DEFAULT_EXPOSURE_VALUE = 0.7
DEFAULT_AE_EXPOSURE_MODE = "Normal"
AE_EXPOSURE_MODES = ("Normal", "Short", "Long")      # libcamera's controls.AeExposureModeEnum names (Custom left out)

# Gain stepping (with a fixed analogue_gain and a max_analogue_gain): once
# a second, raise the gain while the exposure is long, lower it back
# towards analogue_gain while it is short. One step changes the exposure
# by about GAIN_STEP, which can't carry it across both thresholds, so it
# doesn't hunt. See camera-prd.md "Exposure settings".
GAIN_STEP = 1.5
GAIN_ADJUST_PERIOD_S = 1.0
DEFAULT_GAIN_RAISE_ABOVE_MS = 5.0
DEFAULT_GAIN_LOWER_BELOW_MS = 2.0


def next_gain(gain, exposure_ms, min_gain, max_gain, raise_above_ms, lower_below_ms):
    """The gain to set next, or None to leave it."""
    if exposure_ms > raise_above_ms and gain < max_gain:
        return min(max_gain, gain * GAIN_STEP)
    if exposure_ms < lower_below_ms and gain > min_gain:
        return max(min_gain, gain / GAIN_STEP)
    return None


class BgCamera:
    def __init__(self, fps=5, exposure_value=DEFAULT_EXPOSURE_VALUE, ae_exposure_mode=DEFAULT_AE_EXPOSURE_MODE,
                 analogue_gain=None, max_analogue_gain=None, gain_raise_above_ms=DEFAULT_GAIN_RAISE_ABOVE_MS,
                 gain_lower_below_ms=DEFAULT_GAIN_LOWER_BELOW_MS):
        if ae_exposure_mode not in AE_EXPOSURE_MODES:
            raise ValueError(f"ae_exposure_mode {ae_exposure_mode!r} is not one of {AE_EXPOSURE_MODES}")
        self.period = 1.0 / fps
        self.picam = picamera2.Picamera2()
        config = self.picam.create_still_configuration(main={"format": "RGB888", "size": RESOLUTION})
        self.picam.configure(config)
        self.picam.start()
        from libcamera import controls
        ctl = {"ExposureValue": float(exposure_value),
               "AeExposureMode": getattr(controls.AeExposureModeEnum, ae_exposure_mode)}
        if analogue_gain:
            # Fixed gain: auto-exposure then sets only the exposure time.
            # 2026-12-11 (OV5647, outdoors): AE held 10 ms at gain 1 in every
            # AeExposureMode - it keeps exposures on 10 ms multiples
            # (mains flicker) - so the mode alone never shortened it;
            # gain 4 gave 2.6 ms in the same light.
            ctl["AnalogueGain"] = float(analogue_gain)
        self.picam.set_controls(ctl)

        # The sensor's own AnalogueGain range, as libcamera reports it.
        self.gain_limits = tuple(float(x) for x in self.picam.camera_controls["AnalogueGain"][:2])
        self._gain_set = float(analogue_gain) if analogue_gain else None
        self._gain_min = self._gain_set
        self._gain_max = None
        if analogue_gain and max_analogue_gain:
            self._gain_max = min(float(max_analogue_gain), self.gain_limits[1])
            if gain_lower_below_ms * GAIN_STEP >= gain_raise_above_ms:
                raise ValueError("gain_lower_below_ms x 1.5 must be below gain_raise_above_ms, or the gain hunts")
        self._gain_raise_above_ms = gain_raise_above_ms
        self._gain_lower_below_ms = gain_lower_below_ms
        self._next_gain_check = time.monotonic()

        self._cond = threading.Condition()
        self._frame = None
        self._timestamp = None  # time.monotonic() seconds
        self._exposure_us = None
        self._gain = None
        self._sequence = 0
        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self):
        next_tick = time.monotonic()
        while self._running:
            request = self.picam.capture_request()
            frame = request.make_array("main")
            metadata = request.get_metadata()
            request.release()

            # SensorTimestamp is nanoseconds since boot (CLOCK_MONOTONIC),
            # same clock time.monotonic() uses — directly comparable to
            # oxts-nav's nav feed timestamps with no extra conversion.
            sensor_ns = metadata.get("SensorTimestamp")
            with self._cond:
                self._frame = frame
                self._timestamp = sensor_ns / 1e9 if sensor_ns is not None else time.monotonic()
                self._exposure_us = metadata.get("ExposureTime")
                self._gain = metadata.get("AnalogueGain")
                self._sequence += 1
                self._cond.notify_all()

            if self._gain_max is not None and time.monotonic() >= self._next_gain_check:
                self._adjust_gain(metadata.get("ExposureTime"))

            next_tick += self.period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()  # Fell behind — resync rather than spin to catch up

    def _adjust_gain(self, exposure_us):
        if not exposure_us:
            return
        gain = next_gain(self._gain_set, exposure_us / 1000, self._gain_min, self._gain_max,
                         self._gain_raise_above_ms, self._gain_lower_below_ms)
        if gain is None:
            self._next_gain_check = time.monotonic() + GAIN_ADJUST_PERIOD_S / 5   # check again soon
            return
        self.picam.set_controls({"AnalogueGain": gain})
        self._gain_set = gain
        # Give auto-exposure time to respond before judging the result.
        self._next_gain_check = time.monotonic() + GAIN_ADJUST_PERIOD_S

    def latest(self):
        """Waits for the next frame. Returns (frame, timestamp,
        exposure_us, gain, sequence)."""
        with self._cond:
            last_sequence = self._sequence
            while self._sequence == last_sequence:
                self._cond.wait()
            return self._frame, self._timestamp, self._exposure_us, self._gain, self._sequence

    def snapshot(self):
        """Non-blocking: the most recent frame's metadata, no pixels —
        for status display at a lower rate than the capture loop."""
        with self._cond:
            return {
                "timestamp": self._timestamp,
                "exposure_us": self._exposure_us,
                "gain": self._gain,
                "sequence": self._sequence,
            }

    def stop(self):
        self._running = False
        self._thread.join()
        self.picam.stop()
