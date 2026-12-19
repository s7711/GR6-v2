import math
import unittest

import geometry
from geometry import PathPoint


class TestLocalFrameConversion(unittest.TestCase):
    def test_reference_point_maps_to_origin(self):
        north, east = geometry.to_local(52.2, -1.5, 52.2, -1.5)
        self.assertAlmostEqual(north, 0.0, places=6)
        self.assertAlmostEqual(east, 0.0, places=6)

    def test_one_arcsecond_north_is_about_thirty_metres(self):
        # ~1 arcsecond of latitude is ~30.9m at this latitude — a coarse
        # sanity check that lla_to_ned is being driven correctly, not a
        # precise geodesy test (that's shared/geodesy.py's own concern).
        north, east = geometry.to_local(52.2 + 1 / 3600, -1.5, 52.2, -1.5)
        self.assertAlmostEqual(east, 0.0, places=3)
        self.assertGreater(north, 25)
        self.assertLess(north, 35)


class TestProjectForward(unittest.TestCase):
    def test_due_north_matches_to_local_round_trip(self):
        lat, lon = geometry.project_forward(52.2, -1.5, heading_deg=0, distance_m=2.0)
        north, east = geometry.to_local(lat, lon, 52.2, -1.5)
        self.assertAlmostEqual(north, 2.0, places=3)
        self.assertAlmostEqual(east, 0.0, places=3)

    def test_due_east(self):
        lat, lon = geometry.project_forward(52.2, -1.5, heading_deg=90, distance_m=2.0)
        north, east = geometry.to_local(lat, lon, 52.2, -1.5)
        self.assertAlmostEqual(north, 0.0, places=3)
        self.assertAlmostEqual(east, 2.0, places=3)

    def test_zero_distance_is_the_same_point(self):
        lat, lon = geometry.project_forward(52.2, -1.5, heading_deg=45, distance_m=0.0)
        self.assertAlmostEqual(lat, 52.2, places=9)
        self.assertAlmostEqual(lon, -1.5, places=9)

    def test_path_reference_is_first_point(self):
        points = [{"lat": 1.0, "lon": 2.0}, {"lat": 3.0, "lon": 4.0}]
        self.assertEqual(geometry.path_reference(points), (1.0, 2.0))

    def test_path_to_local_first_point_is_origin(self):
        points = [
            {"lat": 52.2, "lon": -1.5, "speed_mps": 0.5, "pump": False, "clearance_m": 0.5},
            {"lat": 52.2001, "lon": -1.5, "speed_mps": 0.5, "pump": True, "clearance_m": 0.5},
        ]
        ref_lat, ref_lon = geometry.path_reference(points)
        local = geometry.path_to_local(points, ref_lat, ref_lon)
        self.assertAlmostEqual(local[0].north, 0.0, places=6)
        self.assertAlmostEqual(local[0].east, 0.0, places=6)
        self.assertGreater(local[1].north, 0)  # second point is further north
        self.assertEqual(local[1].pump, True)


class TestBearingAndAngleDiff(unittest.TestCase):
    def test_bearing_cardinal_directions(self):
        self.assertAlmostEqual(geometry.bearing(0, 0, 1, 0), 0)  # due north
        self.assertAlmostEqual(geometry.bearing(0, 0, 0, 1), 90)  # due east
        self.assertAlmostEqual(geometry.bearing(0, 0, -1, 0), 180)  # due south
        self.assertAlmostEqual(geometry.bearing(0, 0, 0, -1), 270)  # due west

    def test_angle_diff_shortest_path_across_zero(self):
        self.assertAlmostEqual(geometry.angle_diff(10, 350), 20)
        self.assertAlmostEqual(geometry.angle_diff(350, 10), -20)

    def test_angle_diff_no_wraparound_needed(self):
        self.assertAlmostEqual(geometry.angle_diff(100, 80), 20)


class TestHeadingErrorDeg(unittest.TestCase):
    def test_facing_directly_at_target_is_zero_error(self):
        err = geometry.heading_error_deg(robot_heading_deg=0, from_north=0, from_east=0, to_north=10, to_east=0)
        self.assertAlmostEqual(err, 0)

    def test_facing_away_from_target(self):
        err = geometry.heading_error_deg(robot_heading_deg=180, from_north=0, from_east=0, to_north=10, to_east=0)
        self.assertAlmostEqual(abs(err), 180)


class TestProjectOntoSegment(unittest.TestCase):
    def test_point_on_segment_midpoint(self):
        px, py, t, dist = geometry.project_onto_segment(5, 0, 0, 0, 10, 0)
        self.assertAlmostEqual(t, 0.5)
        self.assertAlmostEqual(dist, 0.0)
        self.assertAlmostEqual(px, 5)
        self.assertAlmostEqual(py, 0)

    def test_point_off_to_the_side(self):
        px, py, t, dist = geometry.project_onto_segment(5, 3, 0, 0, 10, 0)
        self.assertAlmostEqual(t, 0.5)
        self.assertAlmostEqual(dist, 3.0)

    def test_projection_clamped_before_segment_start(self):
        px, py, t, dist = geometry.project_onto_segment(-5, 0, 0, 0, 10, 0)
        self.assertEqual(t, 0.0)
        self.assertAlmostEqual(dist, 5.0)

    def test_projection_clamped_after_segment_end(self):
        px, py, t, dist = geometry.project_onto_segment(15, 0, 0, 0, 10, 0)
        self.assertEqual(t, 1.0)
        self.assertAlmostEqual(dist, 5.0)


def _straight_north_path(length=20, step=10):
    """A path running due north from the origin, points every `step`m."""
    return [
        PathPoint(north=n, east=0, speed_mps=0.5, pump=False, clearance_m=0.5)
        for n in range(0, length + 1, step)
    ]


class TestFindEntrySegment(unittest.TestCase):
    def test_close_and_aligned_at_start_returns_first_segment(self):
        path = _straight_north_path()
        index = geometry.find_entry_segment(
            path, robot_north=0.1, robot_east=0.1, robot_heading_deg=1,
            max_distance_m=1.0, max_heading_deg=45, lookahead_distance_m=0.4,
        )
        self.assertEqual(index, 0)

    def test_too_far_from_every_segment_returns_none(self):
        path = _straight_north_path()
        index = geometry.find_entry_segment(
            path, robot_north=5, robot_east=100, robot_heading_deg=0,
            max_distance_m=1.0, max_heading_deg=45, lookahead_distance_m=0.4,
        )
        self.assertIsNone(index)

    def test_wrong_heading_at_every_segment_returns_none(self):
        path = _straight_north_path()
        index = geometry.find_entry_segment(
            path, robot_north=5, robot_east=0, robot_heading_deg=180,  # facing backwards
            max_distance_m=1.0, max_heading_deg=45, lookahead_distance_m=0.4,
        )
        self.assertIsNone(index)

    def test_close_to_first_but_only_aligned_at_second_segment(self):
        # Two path segments with different headings: first heads east,
        # second heads north. Robot sits right at the junction, facing
        # north. The first segment's own bearing (east) doesn't match,
        # but the robot is exactly at its far end, so the lookahead
        # point 0.4m ahead lands in the (correctly-aligned) second
        # segment regardless of which one is entered — both are
        # equally valid entries here, so the first (index 0) is
        # returned, same as any other case where multiple candidates
        # qualify.
        path = [
            PathPoint(north=0, east=0, speed_mps=0.5, pump=False, clearance_m=0.5),
            PathPoint(north=0, east=10, speed_mps=0.5, pump=False, clearance_m=0.5),
            PathPoint(north=10, east=10, speed_mps=0.5, pump=False, clearance_m=0.5),
        ]
        index = geometry.find_entry_segment(
            path, robot_north=0, robot_east=10, robot_heading_deg=0,
            max_distance_m=1.0, max_heading_deg=45, lookahead_distance_m=0.4,
        )
        self.assertEqual(index, 0)

    def test_rejects_a_self_crossing_paths_wrong_loop_even_though_its_own_segment_bearing_matches(self):
        # Reproduces (with the real local-frame coordinates, trimmed to
        # the relevant points) the live 2026-08-10 Waterbutt8 abort: a
        # figure-8 path whose return loop passes close by its own
        # start. The robot sits right at the path's actual start
        # (segment 0), but segment 0's own bearing doesn't closely
        # match the robot's heading (it's mid-curve there), while a
        # segment on the distant return loop - within max_distance_m,
        # since the two loops pass close together - happens to have a
        # segment bearing that *does* match, by coincidence.
        #
        # The old check (segment's own bearing vs robot heading) picked
        # that distant, coincidentally-aligned return-loop segment
        # instead of the correct nearby one, since it only compared
        # each segment's own direction of travel, not what tracking
        # would actually do next. Once locked onto it, the very next
        # tracking step demanded a real ~86 degree heading correction
        # (the return loop bends sharply right there) and aborted
        # almost immediately. Checking the lookahead point - what
        # step() will actually try to track towards - instead correctly
        # favours the close, low-correction entry.
        path = [
            PathPoint(north=0.0, east=0.0, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=0.225, east=0.0029, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=0.6499, east=0.1057, speed_mps=0.2, pump=False, clearance_m=0.5),
            # The figure-8's return loop, passing close by the start again.
            PathPoint(north=0.1072, east=1.652, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=-0.1896, east=1.4269, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=-0.3555, east=1.1517, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=-0.3788, east=0.8545, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=-0.1538, east=0.5577, speed_mps=0.2, pump=False, clearance_m=0.5),
            PathPoint(north=0.2067, east=0.4781, speed_mps=0.2, pump=False, clearance_m=0.5),
        ]
        robot_north, robot_east, robot_heading_deg = -0.1068, 0.1674, 309.98
        max_distance_m, max_heading_deg, lookahead_distance_m = 1.0, 45, 0.4

        old_index = None
        for i in range(len(path) - 1):
            a, b = path[i], path[i + 1]
            _px, _py, _t, dist = geometry.project_onto_segment(
                robot_north, robot_east, a.north, a.east, b.north, b.east
            )
            if dist > max_distance_m:
                continue
            segment_heading = geometry.bearing(a.north, a.east, b.north, b.east)
            if abs(geometry.angle_diff(robot_heading_deg, segment_heading)) > max_heading_deg:
                continue
            old_index = i
            break
        self.assertNotEqual(old_index, 0, "the old segment-bearing check should skip the correct entry")

        index = geometry.find_entry_segment(
            path, robot_north, robot_east, robot_heading_deg,
            max_distance_m, max_heading_deg, lookahead_distance_m,
        )
        self.assertEqual(index, 0)

    def test_skips_a_neighbouring_parallel_line_outside_its_clearance(self):
        # The 2026-12-19 "Pool sweep" resume: two eastbound lines 0.95 m
        # apart, joined by a loop. The robot sits on the second line,
        # part way through a turn (heading 120). The first line is
        # within max_distance_m and its lookahead heading passes too,
        # so it used to be chosen - and step() then aborted at once on
        # a 0.95 m cross-track against the 0.5 m clearance.
        def p(n, e):
            return PathPoint(north=n, east=e, speed_mps=0.3, pump=False, clearance_m=0.5)
        path = [p(0, 0), p(0, 10), p(5, 10), p(5, -1), p(0.95, -1), p(0.95, 10)]
        args = dict(robot_north=0.95, robot_east=5, robot_heading_deg=120,
                    max_distance_m=1.0, max_heading_deg=60, lookahead_distance_m=0.4)
        # Without clearance limits the first line still qualifies (the old choice) ...
        wide = [PathPoint(q.north, q.east, q.speed_mps, q.pump, 2.0) for q in path]
        self.assertEqual(geometry.find_entry_segment(wide, **args), 0)
        # ... with the real 0.5 m clearance the scan goes on to the robot's own line.
        self.assertEqual(geometry.find_entry_segment(path, **args), 4)

    def test_no_entry_when_outside_the_clearance_of_every_candidate(self):
        # 0.7 m beside a straight path with 0.5 m clearance: within
        # max_distance_m, but step() would abort, so there is no entry.
        path = _straight_north_path()
        index = geometry.find_entry_segment(
            path, robot_north=5, robot_east=0.7, robot_heading_deg=0,
            max_distance_m=1.0, max_heading_deg=60, lookahead_distance_m=0.4,
        )
        self.assertIsNone(index)


class TestNearestSegmentOffset(unittest.TestCase):
    def test_off_path_to_the_east_has_positive_cross_track_error(self):
        path = _straight_north_path()
        result = geometry.nearest_segment_offset(path, robot_north=5, robot_east=2, robot_heading_deg=0)
        self.assertAlmostEqual(result["cross_track_error_m"], 2.0)

    def test_off_path_to_the_west_has_negative_cross_track_error(self):
        path = _straight_north_path()
        result = geometry.nearest_segment_offset(path, robot_north=5, robot_east=-2, robot_heading_deg=0)
        self.assertAlmostEqual(result["cross_track_error_m"], -2.0)

    def test_aligned_heading_has_zero_heading_error(self):
        path = _straight_north_path()
        result = geometry.nearest_segment_offset(path, robot_north=5, robot_east=0, robot_heading_deg=0)
        self.assertAlmostEqual(result["heading_error_deg"], 0.0)

    def test_heading_error_matches_entry_checks_own_convention(self):
        # Same sign convention as find_entry_segment's own fallback in
        # control.py (segment_heading - robot_heading), not the
        # opposite — this is a "how misaligned with the path am I"
        # question, distinct from step()'s "bearing to a lookahead
        # point ahead" heading error.
        path = _straight_north_path()
        result = geometry.nearest_segment_offset(path, robot_north=5, robot_east=0, robot_heading_deg=90)
        self.assertAlmostEqual(result["heading_error_deg"], -90.0)

    def test_finds_the_closest_segment_not_just_the_first(self):
        path = _straight_north_path()  # segments [0,10] and [10,20]
        result = geometry.nearest_segment_offset(path, robot_north=15, robot_east=0, robot_heading_deg=0)
        self.assertEqual(result["index"], 1)

    def test_does_not_require_being_near_the_start(self):
        # Unlike find_lookahead_point (forward-only from a tracked
        # index), this must find the right segment regardless of where
        # along the path the robot currently is — no run in progress
        # to have already advanced a tracked index.
        path = _straight_north_path()
        result = geometry.nearest_segment_offset(path, robot_north=18, robot_east=1, robot_heading_deg=0)
        self.assertEqual(result["index"], 1)
        self.assertAlmostEqual(result["cross_track_error_m"], 1.0)


class TestFindLookaheadPoint(unittest.TestCase):
    def test_on_path_lookahead_is_ahead_by_lookahead_distance(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=5, robot_east=0, lookahead_distance_m=2,
        )
        self.assertAlmostEqual(result.north, 7)
        self.assertAlmostEqual(result.east, 0)
        self.assertAlmostEqual(result.cross_track_error_m, 0.0)
        self.assertEqual(result.tracked_index, 0)

    def test_off_path_to_the_east_has_positive_cross_track_error(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=5, robot_east=2, lookahead_distance_m=2,
        )
        self.assertGreater(result.cross_track_error_m, 0)

    def test_off_path_to_the_west_has_negative_cross_track_error(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=5, robot_east=-2, lookahead_distance_m=2,
        )
        self.assertLess(result.cross_track_error_m, 0)

    def test_speed_and_pump_come_from_tracked_point_not_lookahead(self):
        path = [
            PathPoint(north=0, east=0, speed_mps=0.3, pump=True, clearance_m=0.5),
            PathPoint(north=10, east=0, speed_mps=0.7, pump=False, clearance_m=0.5),
        ]
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=1, robot_east=0, lookahead_distance_m=2,
        )
        self.assertEqual(result.speed_mps, 0.3)
        self.assertEqual(result.pump, True)

    def test_lookahead_crossing_into_next_segment(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=9, robot_east=0, lookahead_distance_m=5,
        )
        self.assertAlmostEqual(result.north, 14)

    def test_path_complete_at_last_point_returns_none(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=len(path) - 1, robot_north=20, robot_east=0, lookahead_distance_m=2,
        )
        self.assertIsNone(result)

    def test_path_complete_flag_set_when_robot_reaches_final_point(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=20, robot_east=0, lookahead_distance_m=2,
        )
        self.assertTrue(result.path_complete)

    def test_lookahead_target_extends_past_final_point_not_coincident_with_robot(self):
        # Found live 2026-08-08: with the robot sitting right on the
        # path's last point, a target that just returns that same point
        # makes the "bearing from robot to target" a near-zero vector -
        # numerically unstable, noise-dominated heading error (see
        # find_lookahead_point's own comment). The target must instead
        # sit lookahead_distance_m further north (continuing the path's
        # own direction), a well-defined point clearly ahead of - not
        # on top of - the robot, however close to the endpoint it is.
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=20, robot_east=0, lookahead_distance_m=2,
        )
        self.assertAlmostEqual(result.north, 22)
        self.assertAlmostEqual(result.east, 0)

    def test_path_complete_flag_false_mid_path(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=0, robot_north=5, robot_east=0, lookahead_distance_m=2,
        )
        self.assertFalse(result.path_complete)

    def test_tracking_index_never_moves_backward(self):
        path = _straight_north_path(length=20, step=10)
        result = geometry.find_lookahead_point(
            path, start_index=1, robot_north=5, robot_east=0, lookahead_distance_m=2,
        )
        # Even though north=5 is geometrically closer to segment 0, the
        # scan starts at index 1 and must not move backward.
        self.assertEqual(result.tracked_index, 1)


class TestDifferentialDrive(unittest.TestCase):
    def test_straight_forward_no_turn(self):
        left, right = geometry.differential_drive(0.5, 0, wheel_base_m=0.42)
        self.assertAlmostEqual(left, 0.5)
        self.assertAlmostEqual(right, 0.5)

    def test_positive_turn_speeds_up_left_wheel_slows_right(self):
        # Positive turn = "need to turn right" (matches heading_error_deg's
        # sign convention) — turning right means the right/inside wheel
        # slows down, the left/outside wheel speeds up.
        left, right = geometry.differential_drive(0.5, 1.0, wheel_base_m=0.42)
        self.assertAlmostEqual(left, 0.5 + 0.21)
        self.assertAlmostEqual(right, 0.5 - 0.21)

    def test_clamped_symmetrically_preserving_ratio(self):
        left, right = geometry.differential_drive(0.5, 10.0, wheel_base_m=0.42, max_mps=0.8)
        self.assertAlmostEqual(max(abs(left), abs(right)), 0.8)
        # ratio between wheels preserved after scaling
        left_unclamped, right_unclamped = geometry.differential_drive(0.5, 10.0, wheel_base_m=0.42)
        self.assertAlmostEqual(left / right, left_unclamped / right_unclamped)

    def test_under_limit_is_unchanged(self):
        left, right = geometry.differential_drive(0.3, 0.1, wheel_base_m=0.42, max_mps=0.8)
        left2, right2 = geometry.differential_drive(0.3, 0.1, wheel_base_m=0.42)
        self.assertAlmostEqual(left, left2)
        self.assertAlmostEqual(right, right2)


class TestTurnCommand(unittest.TestCase):
    def test_heading_error_contribution_matches_pure_pursuit_curvature(self):
        # Standard pure-pursuit curvature 2*sin(alpha)/L_d, times heading_gain,
        # times forward speed to get an actual angular velocity.
        result = geometry.turn_command(heading_error_deg=10, cross_track_error_m=0.0,
                                        forward_mps=1.0, heading_gain=1.0, cte_gain=0.6,
                                        lookahead_distance_m=0.4)
        expected = 1.0 * 2.0 * math.sin(math.radians(10)) / 0.4 * 1.0
        self.assertAlmostEqual(result, expected)

    def test_being_east_of_the_path_turns_left_not_right(self):
        # Positive cross-track error = robot is east of a path heading
        # north (see find_lookahead_point's own tests) — correcting back
        # onto the path means turning left, i.e. a NEGATIVE turn command
        # (positive = turn right, per differential_drive's convention).
        # GR6-v1's own equivalent formula added this term instead of
        # subtracting it, and its own code comment admitted the sign was
        # never verified — this test locks in the corrected, verified
        # direction.
        result = geometry.turn_command(heading_error_deg=0, cross_track_error_m=0.5,
                                        forward_mps=1.0, heading_gain=1.0, cte_gain=0.6,
                                        lookahead_distance_m=0.4)
        self.assertLess(result, 0)
        self.assertAlmostEqual(result, -0.6 * 0.5 * 1.0)

    def test_zero_error_is_zero_turn(self):
        self.assertAlmostEqual(
            geometry.turn_command(0, 0, forward_mps=1.0, heading_gain=2.0, cte_gain=0.6,
                                   lookahead_distance_m=0.4), 0.0)

    def test_zero_speed_is_zero_turn_not_a_division_error(self):
        # Speed multiplies the curvature (never divides anything), so
        # forward_mps=0 is safe — not a ZeroDivisionError risk.
        result = geometry.turn_command(heading_error_deg=30, cross_track_error_m=0.2,
                                        forward_mps=0.0, heading_gain=2.0, cte_gain=0.6,
                                        lookahead_distance_m=0.4)
        self.assertAlmostEqual(result, 0.0)

    def test_slower_speed_gives_a_gentler_turn_for_the_same_heading_error(self):
        # The whole point of the speed-scaled rewrite: a fixed heading
        # error should produce a SMALLER turn (less path curvature-per-
        # metre overshoot risk) at lower speed, not the same fixed
        # angular-rate response regardless of speed — see turn_command's
        # docstring for the oscillation-at-low-speed story this fixes.
        fast = geometry.turn_command(heading_error_deg=30, cross_track_error_m=0.0,
                                      forward_mps=0.8, heading_gain=1.0, cte_gain=0.6,
                                      lookahead_distance_m=0.4)
        slow = geometry.turn_command(heading_error_deg=30, cross_track_error_m=0.0,
                                      forward_mps=0.2, heading_gain=1.0, cte_gain=0.6,
                                      lookahead_distance_m=0.4)
        self.assertLess(abs(slow), abs(fast))
        self.assertAlmostEqual(slow / fast, 0.2 / 0.8)


if __name__ == "__main__":
    unittest.main()
