import math
import unittest

import geometry
from jog_move import HOLD_TIMEOUT_S, JogMover
from test_control import CONFIG as PATH_CONFIG
from test_turn_control import CONFIG as TURN_CONFIG, FakeClock

PATH_CONFIG = {**PATH_CONFIG, "entry_max_heading_deg": 60}
START = {"lat": 52.2, "lon": -1.5, "heading_deg": 0.0, "horizontal_accuracy_m": 0.02}


class Robot:
    """Moves along its heading by whatever distance the test says - just
    enough of a plant to cross the finish line."""

    def __init__(self, heading_deg=0.0):
        self.pos = {**START, "heading_deg": heading_deg}

    def forward(self, metres):
        lat, lon = geometry.project_forward(self.pos["lat"], self.pos["lon"], self.pos["heading_deg"], metres)
        self.pos = {**self.pos, "lat": lat, "lon": lon}

    def distance_from_start(self):
        north, east = geometry.to_local(self.pos["lat"], self.pos["lon"], START["lat"], START["lon"])
        return math.hypot(north, east)


class JogMoverTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.sent = []
        self.mover = JogMover(PATH_CONFIG, TURN_CONFIG, lambda l, r: self.sent.append((l, r)), now=self.clock)

    def tick(self, robot, metres=0.02, move_id="a", move=None):
        self.clock.advance(0.1)
        self.mover.hold(move_id, move, robot.pos)
        robot.forward(metres)
        self.mover.step(robot.pos)

    def test_go_straight_stops_at_the_target_not_the_padded_end(self):
        robot = Robot()
        move = {"kind": "go", "distance_m": 0.5, "bearing_deg": 0}
        self.assertEqual(self.mover.hold("a", move, robot.pos)["state"], "running")
        for _ in range(100):
            self.tick(robot, move=move)
            if self.mover.status()["state"] != "running":
                break
        self.assertEqual(self.mover.status()["state"], "done")
        # Stopped within a tick or so of 0.5 m, not at 0.5 + 0.4 lookahead.
        self.assertAlmostEqual(robot.distance_from_start(), 0.5, delta=0.06)
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_holding_after_done_does_not_restart(self):
        robot = Robot()
        move = {"kind": "go", "distance_m": 0.1, "bearing_deg": 0}
        self.mover.hold("a", move, robot.pos)
        for _ in range(20):
            self.tick(robot, move=move)
        self.assertEqual(self.mover.status()["state"], "done")
        sent_before = len(self.sent)
        self.tick(robot, metres=0.0, move=move)
        self.assertEqual(self.mover.status()["state"], "done")
        self.assertEqual(len(self.sent), sent_before)

    def test_stops_when_the_hold_repeats_stop(self):
        robot = Robot()
        self.mover.hold("a", {"kind": "go", "distance_m": 1.0, "bearing_deg": 0}, robot.pos)
        self.clock.advance(HOLD_TIMEOUT_S + 0.05)
        self.mover.step(robot.pos)
        self.assertEqual(self.mover.status()["state"], "stopped")
        self.assertEqual(self.mover.status()["reason"], "released")
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_release_stops_at_once(self):
        robot = Robot()
        self.mover.hold("a", {"kind": "go", "distance_m": 1.0, "bearing_deg": 0}, robot.pos)
        self.mover.step(robot.pos)
        self.assertEqual(self.mover.release()["state"], "stopped")
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_a_new_button_replaces_the_old_move(self):
        robot = Robot()
        self.mover.hold("a", {"kind": "go", "distance_m": 1.0, "bearing_deg": 0}, robot.pos)
        status = self.mover.hold("b", {"kind": "turn", "angle_deg": 45}, robot.pos)
        self.assertEqual(status["move_id"], "b")
        self.assertEqual(status["state"], "running")

    def test_go_to_the_side_aims_at_the_offset_point(self):
        robot = Robot()
        move = {"kind": "go", "distance_m": 0.5, "bearing_deg": 30}
        self.mover.hold("a", move, robot.pos)
        self.mover.step(robot.pos)
        left, right = self.sent[-1]
        self.assertGreater(left, right)  # steering right, towards +30 deg
        # Driving straight along +30 deg reaches the finish line at 0.5 m.
        robot.pos["heading_deg"] = 30.0
        for _ in range(100):
            self.tick(robot, move=move)
            if self.mover.status()["state"] != "running":
                break
        self.assertEqual(self.mover.status()["state"], "done")
        self.assertAlmostEqual(robot.distance_from_start(), 0.5, delta=0.06)

    def test_turn_finishes_within_tolerance(self):
        robot = Robot(heading_deg=350.0)
        move = {"kind": "turn", "angle_deg": 45}
        self.mover.hold("a", move, robot.pos)
        self.mover.step(robot.pos)
        left, right = self.sent[-1]
        self.assertGreater(left, right)  # clockwise
        for _ in range(100):
            self.clock.advance(0.1)
            self.mover.hold("a", move, robot.pos)
            robot.pos["heading_deg"] = (robot.pos["heading_deg"] + 3.0) % 360
            self.mover.step(robot.pos)
            if self.mover.status()["state"] != "running":
                break
        self.assertEqual(self.mover.status()["state"], "done")
        self.assertLessEqual(abs(geometry.angle_diff(35.0, robot.pos["heading_deg"])), 5.0)

    def test_back_reverses_and_stops_at_the_distance(self):
        robot = Robot(heading_deg=90.0)
        move = {"kind": "back", "distance_m": 0.5}
        self.assertEqual(self.mover.hold("a", move, robot.pos)["state"], "running")
        left, right = self.sent[-1]
        self.assertLess(left, 0)
        self.assertLess(right, 0)
        for _ in range(100):
            self.tick(robot, metres=-0.02, move=move)
            if self.mover.status()["state"] != "running":
                break
        self.assertEqual(self.mover.status()["state"], "done")
        self.assertAlmostEqual(robot.distance_from_start(), 0.5, delta=0.06)
        north, east = geometry.to_local(robot.pos["lat"], robot.pos["lon"], START["lat"], START["lon"])
        self.assertLess(east, -0.4)  # behind a robot facing east
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_back_steers_to_hold_the_start_heading(self):
        robot = Robot(heading_deg=0.0)
        self.mover.hold("a", {"kind": "back", "distance_m": 1.0}, robot.pos)
        robot.pos["heading_deg"] = 350.0  # drifted anticlockwise: needs a clockwise correction
        self.mover.step(robot.pos)
        left, right = self.sent[-1]
        self.assertGreater(left, right)  # clockwise yaw, even going backwards

    def test_back_stops_if_the_heading_runs_away(self):
        robot = Robot(heading_deg=0.0)
        self.mover.hold("a", {"kind": "back", "distance_m": 1.0}, robot.pos)
        robot.pos["heading_deg"] = 40.0
        self.mover.step(robot.pos)
        self.assertEqual(self.mover.status()["state"], "aborted")
        self.assertIn("heading", self.mover.status()["reason"])
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_back_is_slow(self):
        self.mover.hold("a", {"kind": "back", "distance_m": 1.0}, Robot().pos)
        self.assertGreaterEqual(min(self.sent[-1]), -0.2 - 1e-9)

    def test_back_release_stops(self):
        robot = Robot()
        self.mover.hold("a", {"kind": "back", "distance_m": 1.0}, robot.pos)
        self.assertEqual(self.mover.release()["state"], "stopped")
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_refuses_without_a_position(self):
        status = self.mover.hold("a", {"kind": "go", "distance_m": 0.5, "bearing_deg": 0}, None)
        self.assertEqual(status["state"], "aborted")
        self.assertIn("no position", status["reason"])
        self.assertEqual(self.sent, [])

    def test_refuses_moves_out_of_range(self):
        for move in ({"kind": "go", "distance_m": 5, "bearing_deg": 0},
                     {"kind": "go", "distance_m": 0.5, "bearing_deg": 90},
                     {"kind": "turn", "angle_deg": 270},
                     {"kind": "back", "distance_m": 1.5},
                     {"kind": "fly"}):
            self.assertEqual(self.mover.hold(repr(move), move, Robot().pos)["state"], "aborted")
        self.assertEqual(self.sent, [])

    def test_abort_if_running_stops_a_move(self):
        robot = Robot()
        self.mover.hold("a", {"kind": "go", "distance_m": 1.0, "bearing_deg": 0}, robot.pos)
        self.mover.abort_if_running("stall cutoff: left wheel jammed, drive cut the motors")
        self.assertEqual(self.mover.status()["state"], "aborted")
        self.assertIn("stall cutoff", self.mover.status()["reason"])
        self.assertEqual(self.sent[-1], (0.0, 0.0))

    def test_lost_position_mid_move_stops(self):
        robot = Robot()
        self.mover.hold("a", {"kind": "go", "distance_m": 1.0, "bearing_deg": 0}, robot.pos)
        self.mover.step(None)
        self.assertEqual(self.mover.status()["state"], "aborted")
        self.assertEqual(self.sent[-1], (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
