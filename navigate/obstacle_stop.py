"""Obstacle stop (added 2026-12-20): abort a path run when
obstacle-geometry sees an obstacle in the robot's corridor closer than
`obstacle_stop_m`.

Off by default (config `obstacle_stop`, navigate section) and switchable
while running (POST /control/obstacle-stop) - Ben: "we don't want this
robot stopping all the time". The detector still makes false cells
(gravel edges, shadows), so it's on only where it's wanted.

Why abort, not hold like gnss_hold/lost_hold: obstacle-geometry only
votes from pairs of frames with a baseline, so while the robot stands
still the grid doesn't change - an obstacle that has moved away would
never clear. The abort's reason names the obstacle, so whoever runs the
job (Ben, or later Claude) can back up and choose another way.

What counts:
- path runs only - not turn_to_heading steps or a path's own stop-and-
  turn corners (turning in place doesn't drive into anything, and
  "ahead" sweeps across everything around the robot as it turns);
- the nearest obstacle cell ahead of the IMU, straight along the robot's
  heading, within half the robot's width + `obstacle_side_margin_m` of its
  centre line - from obstacle-geometry's "near" cells (within 1.2 m), and
  its own 0.25 m corridor (live.nearest_ahead) beyond that. First live
  test with GR6-AI (2026-12-20): the robot drove into a box whose cells
  were 0.31-0.36 m off the centre line - the old 0.25 m corridor was
  only 2 cm wider than the robot, and the detector's sideways error plus
  path wander is ~10 cm, so the margin is 0.15 m (Ben: "a bigger
  clearance is needed");
- only a report younger than `obstacle_stop_max_age_s`. Older (or none:
  obstacle-geometry stopped) is ignored, not a stop - this is an extra,
  not something a run depends on. The page shows it as stale.

Turn check (same day, same switch): turning on the spot sweeps the
whole robot round its axle centre - the back corners swing out to
0.39 m, and turns wander. Before and during every turn on the spot (a
turn_to_heading step or a path's corner turn), the robot's outline
(`robot_*` settings, Ben's measurements) is swept from the current
heading to the target the short way round, the way the turn goes; an
obstacle cell (obstacle-geometry's "near" cells, within 1.2 m) closer to
it than `obstacle_turn_margin_m` at any point aborts the turn. So after
an obstacle stop the robot can turn a little but has to back away
before turning round.

ObstacleStop only decides; app.py polls obstacle-geometry (off the
control thread) and does the abort.
"""

import math
import time

import numpy as np

SWEEP_STEP_DEG = 5.0


def sweep_clearance(cells_ne, imu_heading_deg, turn_deg, footprint):
    """Least distance (m) from any cell to the robot's outline while it
    turns on the spot by turn_deg (signed, + clockwise) from
    imu_heading_deg, or None with no cells. cells_ne: [[north, east]]
    relative to the IMU. footprint: {"front", "rear", "half_width"} from
    the axle centre, "axle_back": axle centre behind the IMU."""
    if not cells_ne:
        return None
    h0 = math.radians(imu_heading_deg)
    rel = np.asarray(cells_ne, float) + footprint["axle_back"] * np.array([math.cos(h0), math.sin(h0)])
    n = max(2, int(abs(turn_deg) / SWEEP_STEP_DEG) + 2)
    psi = np.radians(imu_heading_deg + np.linspace(0.0, turn_deg, n))[:, None]
    x = rel[:, 0] * np.cos(psi) + rel[:, 1] * np.sin(psi)       # forward, per heading x cell
    y = -rel[:, 0] * np.sin(psi) + rel[:, 1] * np.cos(psi)      # right
    dx = np.maximum(np.maximum(-footprint["rear"] - x, x - footprint["front"]), 0.0)
    dy = np.maximum(np.abs(y) - footprint["half_width"], 0.0)
    return float(np.hypot(dx, dy).min())


class ObstacleStop:
    def __init__(self, enabled: bool, stop_m: float, max_age_s: float, footprint: dict = None, turn_margin_m: float = 0.2,
                 side_margin_m: float = 0.15):
        self.enabled = bool(enabled)
        self.stop_m = stop_m
        self.max_age_s = max_age_s
        self.footprint = footprint
        self.turn_margin_m = turn_margin_m
        self.side_margin_m = side_margin_m
        self.last_ahead_m = None  # what the last reason() went on, for the log
        self._ahead_m = None
        self._near = []
        self._age_s = None        # obstacle-geometry's own age for the report
        self._received_at = None  # monotonic time we got it

    def report(self, ahead_m, age_s, now: float, near=None):
        """A reply from obstacle-geometry's /api/live/ahead (None, None if
        it didn't answer)."""
        self._ahead_m, self._age_s, self._near = ahead_m, age_s, near or []
        self._received_at = None if age_s is None else now

    def fresh_ahead_m(self, now: float):
        """(fresh, ahead_m): whether the latest report is young enough to
        act on, and its distance (None = nothing ahead)."""
        if self._received_at is None:
            return False, None
        age = self._age_s + (now - self._received_at)
        return age <= self.max_age_s, self._ahead_m

    def corridor_ahead_m(self, heading_deg: float):
        """Nearest near cell ahead of the IMU within half the robot's width
        + side_margin_m of its centre line (m), or None."""
        if self.footprint is None or not self._near:
            return None
        h = math.radians(heading_deg)
        c = np.asarray(self._near, float)
        fwd = c[:, 0] * math.cos(h) + c[:, 1] * math.sin(h)
        right = -c[:, 0] * math.sin(h) + c[:, 1] * math.cos(h)
        ok = (fwd > 0) & (np.abs(right) <= self.footprint["half_width"] + self.side_margin_m)
        return float(fwd[ok].min()) if ok.any() else None

    def reason(self, now: float, heading_deg: float = None):
        """The abort reason if a path run should stop now, else None."""
        if not self.enabled:
            return None
        fresh, ahead = self.fresh_ahead_m(now)
        if fresh and heading_deg is not None:
            wide = self.corridor_ahead_m(heading_deg)
            if wide is not None and (ahead is None or wide < ahead):
                ahead = wide
        self.last_ahead_m = ahead
        if fresh and ahead is not None and ahead <= self.stop_m:
            return f"obstacle {ahead:.2f} m ahead (obstacle_stop_m {self.stop_m:.2f})"
        return None

    def turn_reason(self, heading_deg: float, turn_deg: float, now: float):
        """The abort reason if turning on the spot by turn_deg (signed)
        from heading_deg would bring the robot within turn_margin_m of an
        obstacle cell, else None."""
        if not self.enabled or self.footprint is None:
            return None
        fresh, _ = self.fresh_ahead_m(now)
        if not fresh:
            return None
        clear = sweep_clearance(self._near, heading_deg, turn_deg, self.footprint)
        if clear is not None and clear < self.turn_margin_m:
            return (f"turning {turn_deg:+.0f}deg would pass {clear:.2f} m from an obstacle "
                    f"(obstacle_turn_margin_m {self.turn_margin_m:.2f})")
        return None

    def status(self, now: float = None):
        now = time.monotonic() if now is None else now
        fresh, ahead = self.fresh_ahead_m(now)
        return {"enabled": self.enabled, "stop_m": self.stop_m, "turn_margin_m": self.turn_margin_m,
                "side_margin_m": self.side_margin_m,
                "fresh": fresh, "ahead_m": ahead, "near_cells": len(self._near)}
