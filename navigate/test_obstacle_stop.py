"""obstacle_stop.py's turn sweep, on its own - see test_app.py's
ObstacleStopTestCase for the stop/turn checks end to end."""
import unittest

from obstacle_stop import ObstacleStop, sweep_clearance

GR6 = {"front": 0.18, "rear": 0.31, "half_width": 0.2335, "axle_back": 0.083}


class SweepTest(unittest.TestCase):
    def test_no_cells(self):
        self.assertIsNone(sweep_clearance([], 0, 90, GR6))

    def test_straight_ahead_without_turning(self):
        # heading north, a cell 0.5 m ahead of the IMU: 0.583 from the axle, front edge at 0.18
        self.assertAlmostEqual(sweep_clearance([[0.5, 0.0]], 0, 0, GR6), 0.403, places=3)

    def test_heading_doesnt_matter_only_relative_position(self):
        a = sweep_clearance([[0.5, 0.0]], 0, 0, GR6)
        b = sweep_clearance([[0.0, 0.5]], 90, 0, GR6)   # facing east, cell 0.5 m east
        self.assertAlmostEqual(a, b, places=6)

    def test_a_full_turn_brings_the_back_corner_round(self):
        # cell 0.44 m ahead of the IMU (after an obstacle stop): 0.523 from the axle
        small = sweep_clearance([[0.44, 0.0]], 0, 30, GR6)
        big = sweep_clearance([[0.44, 0.0]], 0, 180, GR6)
        self.assertGreater(small, 0.2)                    # a small turn passes the front corner by > 0.2 m
        self.assertAlmostEqual(big, 0.523 - 0.3881, places=2)  # back corner radius sqrt(0.31^2 + 0.2335^2)

    def test_direction_matters(self):
        # a cell off the right-hand side, just behind the axle: turning right (+) swings the
        # back left corner away from it, turning left (-) swings the back right corner into it...
        cell = [[-0.083 - 0.35, 0.40]]   # 0.35 m behind the axle, 0.40 m right
        self.assertLess(sweep_clearance(cell, 0, -60, GR6), sweep_clearance(cell, 0, 60, GR6))


class TurnReasonTest(unittest.TestCase):
    def test_blocks_only_inside_the_margin_and_when_on(self):
        o = ObstacleStop(True, 0.5, 1.0, GR6, 0.2)
        o.report(0.44, 0.1, 100.0, [[0.44, 0.0]])
        self.assertIsNone(o.turn_reason(0, 30, 100.1))
        self.assertIn("would pass 0.1", o.turn_reason(0, 180, 100.1))
        o.enabled = False
        self.assertIsNone(o.turn_reason(0, 180, 100.1))

    def test_a_stale_report_never_blocks(self):
        o = ObstacleStop(True, 0.5, 1.0, GR6, 0.2)
        o.report(0.44, 0.1, 100.0, [[0.44, 0.0]])
        self.assertIsNone(o.turn_reason(0, 180, 102.0))


class CorridorTest(unittest.TestCase):
    """The 2026-12-20 box: heading west, cells 0.31-0.36 m to the left,
    level with the front - outside obstacle-geometry's 0.25 m corridor."""
    BOX = [[-0.33, -0.40], [-0.36, -0.30]]   # north, east from the IMU

    def test_box_beside_the_line_stops_with_the_side_margin(self):
        o = ObstacleStop(True, 0.5, 1.0, GR6, 0.2, side_margin_m=0.15)
        o.report(None, 0.1, 100.0, self.BOX)
        self.assertIn("obstacle 0.30 m ahead", o.reason(100.1, 270))

    def test_no_margin_is_the_robot_width_only(self):
        o = ObstacleStop(True, 0.5, 1.0, GR6, 0.2, side_margin_m=0.0)
        o.report(None, 0.1, 100.0, self.BOX)
        self.assertIsNone(o.reason(100.1, 270))

    def test_cells_behind_or_wide_dont_count(self):
        o = ObstacleStop(True, 0.5, 1.0, GR6, 0.2, side_margin_m=0.15)
        o.report(None, 0.1, 100.0, [[0.0, 0.3], [-0.5, -0.3]])   # behind (east); 0.5 m left
        self.assertIsNone(o.reason(100.1, 270))

    def test_geometrys_own_reading_still_counts(self):
        o = ObstacleStop(True, 0.5, 1.0, GR6, 0.2)
        o.report(0.45, 0.1, 100.0, [])
        self.assertIn("0.45", o.reason(100.1, 270))
        self.assertIn("0.45", o.reason(100.1))                 # no heading: as before


if __name__ == "__main__":
    unittest.main()
