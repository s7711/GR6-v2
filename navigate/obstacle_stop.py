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
- obstacle-geometry's nearest obstacle cell within 0.25 m of the robot's
  centre line, straight ahead along its heading (live.nearest_ahead), from
  the IMU;
- only a report younger than `obstacle_stop_max_age_s`. Older (or none:
  obstacle-geometry stopped) is ignored, not a stop - this is an extra,
  not something a run depends on. The page shows it as stale.

ObstacleStop only decides; app.py polls obstacle-geometry (off the
control thread) and does the abort.
"""

import time


class ObstacleStop:
    def __init__(self, enabled: bool, stop_m: float, max_age_s: float):
        self.enabled = bool(enabled)
        self.stop_m = stop_m
        self.max_age_s = max_age_s
        self._ahead_m = None
        self._age_s = None        # obstacle-geometry's own age for the report
        self._received_at = None  # monotonic time we got it

    def report(self, ahead_m, age_s, now: float):
        """A reply from obstacle-geometry's /api/live/ahead (None, None if
        it didn't answer)."""
        self._ahead_m, self._age_s = ahead_m, age_s
        self._received_at = None if age_s is None else now

    def fresh_ahead_m(self, now: float):
        """(fresh, ahead_m): whether the latest report is young enough to
        act on, and its distance (None = nothing ahead)."""
        if self._received_at is None:
            return False, None
        age = self._age_s + (now - self._received_at)
        return age <= self.max_age_s, self._ahead_m

    def reason(self, now: float):
        """The abort reason if a path run should stop now, else None."""
        if not self.enabled:
            return None
        fresh, ahead = self.fresh_ahead_m(now)
        if fresh and ahead is not None and ahead <= self.stop_m:
            return f"obstacle {ahead:.2f} m ahead (obstacle_stop_m {self.stop_m:.2f})"
        return None

    def status(self, now: float = None):
        now = time.monotonic() if now is None else now
        fresh, ahead = self.fresh_ahead_m(now)
        return {"enabled": self.enabled, "stop_m": self.stop_m, "fresh": fresh, "ahead_m": ahead}
