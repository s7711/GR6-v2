"""Stop when lost (added 2026-12-15, Ben's design): hold a path run or a
turn while the xNAV's horizontal accuracy is poor, and send it zero-
velocity updates while the robot stands still.

Why: with no wheelspeed and weak GNSS (or vision GAD only), the xNAV's
position drifts while the robot drives. Standing still and telling the
xNAV so (zero velocity) pins the velocity error, and through the filter's
velocity-position correlation it corrects position too - often
retrospectively, without any position update (Ben). Cheaper than
wheelspeed and needs nothing calibrated.

The rule (all numbers in config.yaml, navigate section):
- horizontal accuracy above `lost_hold_accuracy_m` starts a hold.
- A hold lasts a fixed `lost_hold_s`. Ben: don't judge recovery by the
  accuracy the filter reports about itself - just wait a fixed time.
- At the end of a hold: accuracy back under the limit -> carry on; still
  over -> another hold, up to `lost_hold_max_cycles` in a row, then the
  run is aborted (the robot would otherwise wait for ever).
- While held, zero-velocity GAD (stream ZUPT_STREAM_ID, needs -gad_on142
  in the xNAV's mobile.cfg) goes out at `lost_hold_zupt_hz` with sd
  `lost_hold_zupt_sd_mps` - but only once both wheels have read
  stationary for WHEELS_STILL_S: a zero-velocity update while the robot
  is still rolling (or a wheel spinning) would do real harm.

LostHold only tracks state and says when a zero-velocity update is due;
app.py holds the run (the same PathRunner/TurnRunner.hold() as the GNSS-
rejection hold, see gnss_hold.py) and ZeroVelocityGad sends.
"""

import logging

CLEAR = "clear"
HOLDING = "holding"

ZUPT_STREAM_ID = 142
WHEELS_STILL_MPS = 0.01   # drive's filtered wheel speed below this counts as stopped
WHEELS_STILL_S = 1.0      # ...for this long before the first zero-velocity update
LEVER_ARM_VAR = [1e-6, 1e-6, 1e-6]   # at rest every point of the robot has zero velocity, so where doesn't matter


class LostHold:
    def __init__(self, accuracy_m: float, hold_s: float, max_cycles: int, zupt_hz: float):
        self.accuracy_m = accuracy_m
        self.hold_s = hold_s
        self.max_cycles = max_cycles
        self.zupt_period_s = 1.0 / zupt_hz
        self.state = CLEAR
        self.cycle = 0               # holds in a row in the current event (1 = the first)
        self.started_at = None       # monotonic time the current event began
        self._hold_started_at = None
        self._still_since = None
        self._last_zupt_at = None
        self.zupts_sent = 0

    @property
    def active(self) -> bool:
        return self.state != CLEAR

    def remaining_s(self, now: float):
        return None if self.state != HOLDING else max(0.0, self.hold_s - (now - self._hold_started_at))

    def reset(self):
        """Back to clear (no run is running any more)."""
        self.state = CLEAR
        self.cycle = 0
        self.started_at = self._hold_started_at = self._still_since = self._last_zupt_at = None

    def update(self, accuracy_m, now: float):
        """Call every tick while a path run or turn is running, with the
        xNAV's horizontal accuracy (None = no news, state left as it is).
        Returns "started", "again" (another hold in the same event),
        "ended" (accuracy recovered), "gave_up" (max_cycles holds and still
        lost - abort the run) or None."""
        if self.state == CLEAR:
            if accuracy_m is not None and accuracy_m > self.accuracy_m:
                self.state, self.cycle = HOLDING, 1
                self.started_at = self._hold_started_at = now
                self._still_since = self._last_zupt_at = None
                return "started"
            return None
        if now - self._hold_started_at < self.hold_s:
            return None
        if accuracy_m is not None and accuracy_m <= self.accuracy_m:
            self.reset()
            return "ended"
        if self.cycle >= self.max_cycles:
            self.reset()
            return "gave_up"
        self.cycle += 1
        self._hold_started_at = now
        return "again"

    def zupt_due(self, left_mps, right_mps, now: float) -> bool:
        """While holding: True when a zero-velocity update should go out
        now - both wheels stationary for WHEELS_STILL_S, and at most one
        per zupt period. Call every tick while holding."""
        if self.state != HOLDING:
            return False
        still = (left_mps is not None and right_mps is not None
                 and abs(left_mps) < WHEELS_STILL_MPS and abs(right_mps) < WHEELS_STILL_MPS)
        if not still:
            self._still_since = None
            return False
        if self._still_since is None:
            self._still_since = now
        if now - self._still_since < WHEELS_STILL_S:
            return False
        if self._last_zupt_at is not None and now - self._last_zupt_at < self.zupt_period_s:
            return False
        self._last_zupt_at = now
        self.zupts_sent += 1
        return True


class ZeroVelocityGad:
    """Sends one zero-velocity GAD update (GadVelocity, odometry frame -
    zero in any frame, and the variance is isotropic so the frame's
    alignment doesn't matter either)."""

    def __init__(self, xnav_ip: str, sd_mps: float):
        self._xnav_ip = xnav_ip
        self._var = sd_mps ** 2
        self._handler = None

    def send(self, gps_week, gps_seconds):
        try:
            import oxts_sdk
            if self._handler is None:
                self._handler = oxts_sdk.GadHandler()
                self._handler.set_encoder_to_bin()
                self._handler.set_output_mode_to_udp(self._xnav_ip)
            g = oxts_sdk.GadVelocity(ZUPT_STREAM_ID)
            g.vel_odom = [0.0, 0.0, 0.0]
            g.vel_odom_var = [self._var, self._var, self._var, 0.0, 0.0, 0.0]
            g.time_gps = [int(gps_week), float(gps_seconds)]
            g.aiding_lever_arm_fixed = [0.0, 0.0, 0.0]
            g.aiding_lever_arm_var = LEVER_ARM_VAR
            self._handler.send_packet(g)
            return True
        except Exception:
            logging.exception("[navigate] zero-velocity GAD failed")
            return False
