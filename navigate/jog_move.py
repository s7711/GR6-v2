"""Jog moves: the jog pad's buttons (see shared/web/static/jog.js).

Each button is a small definite move, not a speed: "go to the point
50 cm ahead, a bit to the left", or "turn 45 deg right on the spot".
The move runs only while the button is held: the browser re-sends the
same move every ~150 ms, and if that stops for HOLD_TIMEOUT_S (button
released, or wifi lost) the robot stops where it is. Holding after the
move has finished does nothing more. See navigate-prd.md ("Jog pad").

- "go": a two-point path from where the robot is to the target, padded
  by lookahead_distance_m beyond it so pure pursuit has something to
  steer at, followed by the normal PathRunner. It stops at a finish line
  through the target (square to the line of travel), not at the padded
  end - which is what made /record/forward overshoot short moves by the
  whole lookahead.
- "turn": TurnRunner to (heading now + angle), with a tighter tolerance
  than jobs' turn_to_heading default.
- "back": straight backwards by distance_m (2026-12-02 - needed to get
  out of a corner when driving from the phone). PathRunner only drives
  forwards, so this is its own small loop: both wheels reversing at a
  slow speed, a proportional heading hold on the heading at the start,
  and the same finish-line stop as "go".

Commands go to drive's manual endpoint (send_velocity is injected), so
a jog takes over from a running job exactly as the old joystick did.
"""

import math
import threading
import time

import geometry
from control import PathRunner
from turn_control import TurnRunner

HOLD_TIMEOUT_S = 0.5  # stop if the button's repeats stop for this long
STOP_LEAD_S = 0.15  # stop this far (in time, at the move's speed) before the finish line - the robot coasts a little
GO_CLEARANCE_M = 0.5  # same generous clearance as /record/forward's synthetic path
TURN_TOLERANCE_DEG = 5.0
MAX_GO_DISTANCE_M = 2.0
MAX_GO_BEARING_DEG = 60.0  # PathRunner's entry check allows entry_max_heading_deg (60)
MAX_TURN_DEG = 180.0
MAX_BACK_DISTANCE_M = 1.0
BACK_MAX_SPEED_MPS = 0.2  # reversing blind - no faster than this
BACK_HOLD_GAIN = 0.005  # m/s of wheel difference per degree of heading error
BACK_HOLD_MAX_MPS = 0.08
BACK_MAX_HEADING_ERROR_DEG = 30.0  # further off than this and something's wrong - stop


def go_speed_mps(distance_m):
    """Slower for the short moves, so the stop lands closer."""
    if distance_m <= 0.15:
        return 0.15
    if distance_m <= 0.3:
        return 0.2
    if distance_m <= 0.6:
        return 0.25
    return 0.3


class BackRunner:
    """Straight backwards along the line behind the start, holding the
    start heading. Same start/step/stop/status shape as the other
    runners, as far as JogMover needs it."""

    def __init__(self, send_velocity, heading_deg, speed_mps):
        self.send_velocity = send_velocity
        self.heading_deg = heading_deg
        self.speed = speed_mps
        self.state = "running"
        self.abort_reason = None

    def step(self, heading_deg):
        error = geometry.angle_diff(self.heading_deg, heading_deg)  # + means turn clockwise
        if abs(error) > BACK_MAX_HEADING_ERROR_DEG:
            self.stop()
            self.state = "aborted"
            self.abort_reason = f"heading drifted {error:+.0f} deg while reversing"
            return
        # Yaw is clockwise when left > right, whichever way the wheels turn.
        diff = max(-BACK_HOLD_MAX_MPS, min(BACK_HOLD_MAX_MPS, BACK_HOLD_GAIN * error))
        self.send_velocity(-self.speed + diff, -self.speed - diff)

    def stop(self):
        self.send_velocity(0.0, 0.0)

    def status(self):
        return {"state": self.state, "abort_reason": self.abort_reason}


class JogMover:
    def __init__(self, path_config, turn_config, send_velocity, now=time.monotonic):
        self.path_config = path_config
        self.turn_config = turn_config
        self.send_velocity = send_velocity
        self.now = now
        self.lock = threading.RLock()
        self.move_id = None
        self.move = None
        self.state = "idle"  # idle | running | done | stopped | aborted
        self.reason = None
        self._runner = None
        self._last_hold = 0.0
        self._finish = None  # go: (ref, target (n, e), unit dir (n, e), lead_m)

    def status(self):
        with self.lock:
            return {"move_id": self.move_id, "move": self.move, "state": self.state, "reason": self.reason}

    def hold(self, move_id, move, position):
        """Called on every repeat while a button is held. The first call
        with a new move_id starts that move; later ones keep it alive."""
        with self.lock:
            if move_id == self.move_id:
                self._last_hold = self.now()
                return self.status()
            if self.state == "running":
                self._stop_runner()
            self.move_id = move_id
            self.move = move
            self.reason = None
            self._last_hold = self.now()
            try:
                self._start(move, position)
            except ValueError as e:
                self.state = "aborted"
                self.reason = str(e)
            return self.status()

    def release(self):
        """The button was let go: stop now if still moving."""
        with self.lock:
            if self.state == "running":
                self._stop_runner()
                self.state = "stopped"
                self.reason = "released"
            return self.status()

    def abort_if_running(self, reason):
        """For app.py's checks outside step() (drive's stall cutoff)."""
        with self.lock:
            if self.state == "running":
                self._stop_runner()
                self.state = "aborted"
                self.reason = reason

    def _start(self, move, position):
        if position is None:
            raise ValueError("no position fix yet")
        kind = move.get("kind")
        if kind == "go":
            distance = float(move["distance_m"])
            bearing = float(move.get("bearing_deg", 0.0))
            if not 0 < distance <= MAX_GO_DISTANCE_M or abs(bearing) > MAX_GO_BEARING_DEG:
                raise ValueError("move out of range")
            self._start_go(distance, bearing, position)
        elif kind == "back":
            distance = float(move["distance_m"])
            if not 0 < distance <= MAX_BACK_DISTANCE_M:
                raise ValueError("move out of range")
            speed = min(go_speed_mps(distance), BACK_MAX_SPEED_MPS)
            course = (position["heading_deg"] + 180.0) % 360.0
            self._runner = BackRunner(self.send_velocity, position["heading_deg"], speed)
            self._set_finish(position, course, distance, speed)
            self._runner.step(position["heading_deg"])
            self.state = "running"
        elif kind == "turn":
            angle = float(move["angle_deg"])
            if not 0 < abs(angle) <= MAX_TURN_DEG:
                raise ValueError("turn out of range")
            self._runner = TurnRunner(self.turn_config, self.send_velocity, now=self.now)
            target = (position["heading_deg"] + angle) % 360.0
            result = self._runner.start(target, TURN_TOLERANCE_DEG, position["heading_deg"])
            if not result["ok"]:
                raise ValueError(result["reason"])
            self.state = "running"
        else:
            raise ValueError(f"unknown move {kind!r}")

    def _start_go(self, distance, bearing, position):
        lat, lon, heading = position["lat"], position["lon"], position["heading_deg"]
        course = (heading + bearing) % 360.0
        lookahead = self.path_config["lookahead_distance_m"]
        speed = go_speed_mps(distance)
        end_lat, end_lon = geometry.project_forward(lat, lon, course, distance + lookahead)
        points = [
            {"lat": lat, "lon": lon, "speed_mps": speed, "pump": False, "clearance_m": GO_CLEARANCE_M},
            {"lat": end_lat, "lon": end_lon, "speed_mps": speed, "pump": False, "clearance_m": GO_CLEARANCE_M},
        ]
        runner = PathRunner(self.path_config, self.send_velocity, lambda _on: None, now=self.now)
        runner.load_path(points)
        result = runner.start(lat, lon, heading)
        if not result["ok"]:
            raise ValueError(result.get("reason") or "couldn't start")
        self._runner = runner
        self._set_finish(position, course, distance, speed)
        self.state = "running"

    def _set_finish(self, position, course, distance, speed):
        """A finish line square to `course`, `distance` along it."""
        ref = (position["lat"], position["lon"])
        target_lat, target_lon = geometry.project_forward(*ref, course, distance)
        target = geometry.to_local(target_lat, target_lon, *ref)
        unit = (math.cos(math.radians(course)), math.sin(math.radians(course)))
        self._finish = (ref, target, unit, speed * STOP_LEAD_S)

    def step(self, position):
        """Call every control tick. No-op unless a move is running."""
        with self.lock:
            if self.state != "running":
                return
            if self.now() - self._last_hold > HOLD_TIMEOUT_S:
                self._stop_runner()
                self.state = "stopped"
                self.reason = "released"
                return
            if position is None:
                self._stop_runner()
                self.state = "aborted"
                self.reason = "no position - oxts-nav feed is stale/lost"
                return
            if isinstance(self._runner, TurnRunner):
                self._runner.step(position["heading_deg"])
            else:
                ref, target, unit, lead = self._finish
                north, east = geometry.to_local(position["lat"], position["lon"], *ref)
                past = (north - target[0]) * unit[0] + (east - target[1]) * unit[1]
                if past >= -lead:
                    self._stop_runner()
                    self.state = "done"
                    return
                if isinstance(self._runner, BackRunner):
                    self._runner.step(position["heading_deg"])
                else:
                    self._runner.step(position["lat"], position["lon"], position["heading_deg"],
                                      position.get("horizontal_accuracy_m"))
            runner_status = self._runner.status()
            if runner_status["state"] == "stopped_ok":
                self.state = "done"
            elif runner_status["state"] == "aborted":
                self.state = "aborted"
                self.reason = runner_status.get("abort_reason")

    def _stop_runner(self):
        if self._runner is not None:
            self._runner.stop()
