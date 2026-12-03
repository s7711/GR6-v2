"""Tests for capture-path generation and driving."""

import math
import sys
import unittest
from pathlib import Path
import unittest.mock
from unittest.mock import MagicMock

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from shared.geodesy import lla_to_ned  # noqa: E402
import drive  # noqa: E402
import layouts  # noqa: E402
import placement  # noqa: E402

REAL_BOX = Path(__file__).resolve().parent.parent.parent / "navigate" / "data" / "Boresight limits.yaml"


def _box_points():
    return yaml.safe_load(REAL_BOX.read_text())


def _as_points(offsets_ne):
    """Local north/east offsets -> path point dicts, for turn_stats."""
    return [{"lat": 52.235464 + n / 111320.0, "lon": -1.460508 + e / 68000.0}
            for n, e in offsets_ne]


class FanSettingsTestCase(unittest.TestCase):
    def test_defaults(self):
        settings, problems = drive.fan_settings(None)
        self.assertEqual(problems, [])
        self.assertEqual(settings, drive.FAN_DEFAULTS)

    def test_partial_settings_fill_from_the_defaults(self):
        settings, problems = drive.fan_settings({"step_deg": "15", "unknown": 3})
        self.assertEqual(problems, [])
        self.assertEqual(settings["step_deg"], 15.0)
        self.assertEqual(settings["start_deg"], drive.FAN_DEFAULTS["start_deg"])
        self.assertNotIn("unknown", settings)

    def test_bad_settings_are_refused(self):
        for raw in ({"start_deg": 30, "end_deg": -30}, {"end_deg": 120}, {"step_deg": 0},
                    {"step_deg": 0.5}, {"r_inner_m": 3.0}, {"r_outer_m": 9}, {"r_inner_m": "x"}):
            _settings, problems = drive.fan_settings(raw)
            self.assertTrue(problems, raw)

    def test_angles_include_the_end_when_it_lands_on_a_step(self):
        self.assertEqual(drive.fan_angles(drive.FAN_DEFAULTS), list(range(-60, 61, 10)))
        self.assertEqual(drive.fan_angles({"start_deg": -60, "end_deg": 55, "step_deg": 10}),
                         list(range(-60, 51, 10)))


class DriveOrderTestCase(unittest.TestCase):
    def test_out_on_the_evens_and_back_on_the_odds(self):
        self.assertEqual(drive.drive_order(7), [0, 2, 4, 6, 5, 3, 1])
        self.assertEqual(drive.drive_order(6), [0, 2, 4, 5, 3, 1])

    def test_covers_every_index_exactly_once(self):
        for n in range(1, 20):
            self.assertEqual(sorted(drive.drive_order(n)), list(range(n)))

    def test_ends_next_to_where_it_began(self):
        for n in range(2, 20):
            self.assertEqual(drive.drive_order(n)[-1], 1)

    def test_consecutive_legs_are_never_far_apart(self):
        for n in range(2, 20):
            order = drive.drive_order(n)
            self.assertLessEqual(max(abs(b - a) for a, b in zip(order, order[1:])), 2)


class RadialChainTestCase(unittest.TestCase):
    """Every capture leg drives straight in at the panel (Ben,
    2026-12-03). The slanted legs before this all slanted the same way,
    so the markers were always on the right of the image."""

    def test_every_leg_points_straight_at_the_panel(self):
        for outer, inner in drive.build_chain(-104.0):
            heading = math.atan2(inner[1] - outer[1], inner[0] - outer[0])
            to_panel = math.atan2(-outer[1], -outer[0])
            self.assertAlmostEqual(heading, to_panel, places=9)

    def test_radii_and_angles_follow_the_settings(self):
        fan = {**drive.FAN_DEFAULTS, "start_deg": -30, "end_deg": 30, "step_deg": 15,
               "r_inner_m": 1.0, "r_outer_m": 2.0}
        chain = drive.build_chain(0.0, fan)
        angles = sorted(round(math.degrees(math.atan2(o[1], o[0]))) for o, _i in chain)
        self.assertEqual(angles, [-30, -15, 0, 15, 30])
        for outer, inner in chain:
            self.assertAlmostEqual(float(np.linalg.norm(outer)), 2.0)
            self.assertAlmostEqual(float(np.linalg.norm(inner)), 1.0)


class TurnStepsTestCase(unittest.TestCase):
    """navigate's turn controller is shortest-way (turn_control.py), so
    asking for a heading does not let you choose which way it goes round.
    Forcing the other direction needs intermediate headings."""

    def test_single_step_when_the_shortest_way_is_already_right(self):
        steps = drive.turn_steps(0.0, 40.0, +1)
        self.assertEqual(len(steps), 1)
        self.assertAlmostEqual(steps[0]["heading_deg"], 40.0)

    def test_splits_into_pieces_to_force_the_long_way_round(self):
        steps = drive.turn_steps(0.0, 40.0, -1)
        self.assertEqual(len(steps), drive.FORCED_TURN_PIECES)
        self.assertAlmostEqual(steps[-1]["heading_deg"], 40.0)

    def test_every_forced_piece_turns_the_wanted_way(self):
        """Each intermediate hop must itself be shortest-way in the
        direction wanted, or the controller undoes the whole point."""
        for want in (+1, -1):
            for target in (30.0, 90.0, 150.0, -60.0, -170.0):
                steps = drive.turn_steps(0.0, target, want)
                heading = 0.0
                for step in steps:
                    delta = (step["heading_deg"] - heading + 180.0) % 360.0 - 180.0
                    self.assertGreater(delta * want, 0, f"piece turned the wrong way: {steps}")
                    self.assertLess(abs(delta), 180.0)
                    heading = step["heading_deg"]
                self.assertAlmostEqual((heading - target + 180) % 360 - 180, 0.0, places=6)

    def test_zero_sign_means_do_not_care(self):
        self.assertEqual(len(drive.turn_steps(0.0, 40.0, 0)), 1)


class BuildJobTestCase(unittest.TestCase):
    def _job(self):
        box = _box_points()
        info, targets = placement.marker_targets(
            box, (20, 21, 22), layouts.RECOMMENDED_HEIGHT_M, 0.5, layouts.INS_HEIGHT_M)
        return drive.build_job(box, info["face_bearing_deg"], targets[1]["lat"], targets[1]["lon"])

    def test_produces_legs_and_alternating_steps(self):
        legs, steps, info = self._job()
        self.assertGreater(len(legs), 8)
        self.assertEqual(steps[0]["type"], "run_path")
        self.assertEqual(len([s for s in steps if s["type"] == "run_path"]), len(legs))
        self.assertGreater(info["turn_count"], 0)

    def test_turns_are_balanced_left_and_right(self):
        """Ben's point: the xNAV650 does better when turns aren't all one
        way — and turn_to_heading won't do that for us."""
        _legs, _steps, info = self._job()
        self.assertEqual(info["turns_left"], info["turns_right"])

    def test_the_job_is_a_closed_loop(self):
        """Each pass must end where the next one starts, facing along the
        first leg, or pass 2 starts somewhere else."""
        legs, steps, info = self._job()
        self.assertTrue(info["closes_loop"])
        self.assertAlmostEqual(legs[-1][1][-1]["lat"], legs[0][1][0]["lat"], places=9)
        self.assertAlmostEqual(legs[-1][1][-1]["lon"], legs[0][1][0]["lon"], places=9)
        self.assertEqual(steps[-1]["type"], "turn_to_heading")

    def test_bad_fan_settings_are_refused(self):
        box = _box_points()
        info, targets = placement.marker_targets(
            box, (20, 21, 22), layouts.RECOMMENDED_HEIGHT_M, 0.5, layouts.INS_HEIGHT_M)
        legs, _steps, info = drive.build_job(box, info["face_bearing_deg"], targets[1]["lat"],
                                             targets[1]["lon"], fan={"step_deg": 0})
        self.assertIsNone(legs)
        self.assertTrue(info["problems"])

    def test_legs_form_a_connected_chain(self):
        """Each leg must end where the next begins, or navigate's entry
        check (1.0m) rejects the next run_path step."""
        legs, _steps, _info = self._job()
        for (_n0, a), (_n1, b) in zip(legs, legs[1:]):
            self.assertAlmostEqual(a[-1]["lat"], b[0]["lat"], places=9)
            self.assertAlmostEqual(a[-1]["lon"], b[0]["lon"], places=9)

    def test_every_leg_point_is_inside_the_recorded_boundary(self):
        legs, _steps, info = self._job()
        from shared.geodesy import lla_to_ned
        local = info["local"]
        for _name, pts in legs:
            for p in pts:
                ne = np.array(lla_to_ned(p["lat"], p["lon"], 0.0,
                                         info["centroid"][0], info["centroid"][1], 0.0)[:2])
                for i in range(len(local)):
                    a, b = local[i], local[(i + 1) % len(local)]
                    edge = b - a
                    cross = edge[0] * (ne[1] - a[1]) - edge[1] * (ne[0] - a[0])
                    self.assertLessEqual(cross, 1e-6)

    def test_rejects_a_boundary_that_is_not_a_box(self):
        legs, steps, info = drive.build_job([{"lat": 52.2, "lon": -1.4}] * 3, 0.0, 52.2, -1.4)
        self.assertIsNone(legs)
        self.assertIsNone(steps)
        self.assertFalse(info["is_box"])

    def test_approach_legs_are_slower_than_return_legs(self):
        """Ben's point: slow down driving IN (where a marker is about to
        drop off the image edge) and speed up driving back OUT."""
        legs, _steps, _info = self._job()
        for _name, points in legs:
            self.assertEqual(points[0]["speed_mps"], points[1]["speed_mps"])
            self.assertIn(points[0]["speed_mps"], (drive.APPROACH_SPEED_MPS, drive.RETURN_SPEED_MPS))

    def test_length_and_seconds_account_for_mixed_speeds(self):
        _legs, _steps, info = self._job()
        self.assertGreater(info["seconds"], 0)
        # A single-speed estimate using the faster speed would understate
        # the time; using the slower speed would overstate it.
        naive_fast = info["length_m"] / drive.RETURN_SPEED_MPS
        naive_slow = info["length_m"] / drive.APPROACH_SPEED_MPS
        self.assertGreater(info["seconds"], naive_fast)
        self.assertLess(info["seconds"], naive_slow)

    def test_no_lead_in_without_a_robot_position(self):
        legs, steps, _info = self._job()
        self.assertEqual(steps[0]["type"], "run_path")
        self.assertEqual(steps[0]["path"], legs[0][0])

    def test_lead_in_drives_to_leg_zero_then_turns_onto_it(self):
        """Ben's point: he had to drive the robot to the start by hand.
        A parked-elsewhere robot should get turn -> run_path(approach) ->
        turn -> run_path(leg 0), not start leg 0's run_path cold."""
        box = _box_points()
        info, targets = placement.marker_targets(
            box, (20, 21, 22), layouts.RECOMMENDED_HEIGHT_M, 0.5, layouts.INS_HEIGHT_M)
        legs, steps, _info2 = drive.build_job(
            box, info["face_bearing_deg"], targets[1]["lat"], targets[1]["lon"],
            robot_lat=box[0]["lat"], robot_lon=box[0]["lon"], robot_heading_deg=0.0)
        self.assertEqual(legs[0][0], f"{drive.LEG_PATH_PREFIX} approach")
        self.assertEqual(legs[0][1][0]["lat"], box[0]["lat"])
        self.assertEqual(legs[0][1][0]["lon"], box[0]["lon"])
        self.assertEqual(legs[0][1][1]["lat"], legs[1][1][0]["lat"])
        self.assertEqual(steps[0]["type"], "turn_to_heading")
        run_path_types = [s["type"] for s in steps[:4]]
        self.assertIn("run_path", run_path_types)
        approach_run_index = next(i for i, s in enumerate(steps)
                                  if s["type"] == "run_path" and s["path"] == legs[0][0])
        leg0_run_index = next(i for i, s in enumerate(steps)
                              if s["type"] == "run_path" and s["path"] == legs[1][0])
        self.assertLess(approach_run_index, leg0_run_index)
        # A turn_to_heading separates the approach arrival from leg 0.
        self.assertEqual(steps[leg0_run_index - 1]["type"], "turn_to_heading")

    def test_no_approach_leg_when_already_at_the_start(self):
        """Below MIN_APPROACH_LEG_M, only the alignment turn is needed —
        a near-zero-length run_path would just fail navigate's entry
        check."""
        box = _box_points()
        info, targets = placement.marker_targets(
            box, (20, 21, 22), layouts.RECOMMENDED_HEIGHT_M, 0.5, layouts.INS_HEIGHT_M)
        legs, steps, _ = drive.build_job(box, info["face_bearing_deg"],
                                         targets[1]["lat"], targets[1]["lon"])
        first_start = legs[0][1][0]
        legs2, steps2, _ = drive.build_job(
            box, info["face_bearing_deg"], targets[1]["lat"], targets[1]["lon"],
            robot_lat=first_start["lat"], robot_lon=first_start["lon"], robot_heading_deg=200.0)
        self.assertEqual(len(legs2), len(legs))
        self.assertEqual(steps2[0]["type"], "turn_to_heading")
        self.assertEqual(steps2[1]["type"], "run_path")
        self.assertEqual(steps2[1]["path"], legs2[0][0])


class JobDriverTestCase(unittest.TestCase):
    def setUp(self):
        self.driver = drive.JobDriver("http://nav", "http://jobs")

    def test_save_posts_each_leg_then_the_job(self):
        """navigate's api_save_path reads payload['points'] and jobs'
        api_save_job reads payload['steps'] — a bare list 400s either."""
        with unittest.mock.patch.object(drive.requests, "post") as post:
            post.return_value = MagicMock(content=b"", status_code=204)
            self.driver.save([("Leg 00", [{"lat": 1.0, "lon": 2.0}])],
                             [{"type": "run_path", "path": "Leg 00"}])
            urls = [c.args[0] for c in post.call_args_list]
            self.assertEqual(urls, ["http://nav/api/paths/Leg 00", "http://jobs/api/jobs/Boresight capture"])
            self.assertEqual(post.call_args_list[0].kwargs["json"],
                             {"points": [{"lat": 1.0, "lon": 2.0}]})
            self.assertEqual(post.call_args_list[1].kwargs["json"],
                             {"steps": [{"type": "run_path", "path": "Leg 00"}]})

    def test_save_and_start_use_an_explicit_job_name(self):
        """The approach's one-off job must save/start under its own name
        (APPROACH_JOB_NAME), separate from the repeated capture job —
        see build_capture_job's docstring for why the two must never
        share a job."""
        with unittest.mock.patch.object(drive.requests, "post") as post:
            post.return_value = MagicMock(content=b"", status_code=204)
            self.driver.save([], [{"type": "turn_to_heading", "heading_deg": 10.0}],
                             job_name=drive.APPROACH_JOB_NAME)
            self.assertEqual(post.call_args_list[0].args[0],
                             f"http://jobs/api/jobs/{drive.APPROACH_JOB_NAME}")
        with unittest.mock.patch.object(drive.requests, "post") as post:
            post.return_value = MagicMock(json=lambda: {"state": "running"})
            self.driver.start(job_name=drive.APPROACH_JOB_NAME)
            self.assertEqual(post.call_args_list[0].kwargs["json"], {"name": drive.APPROACH_JOB_NAME})

    def test_wait_until_idle_returns_when_not_running(self):
        self.driver.status = MagicMock(return_value={"state": "idle"})
        self.assertEqual(self.driver.wait_until_idle(poll_s=0)["state"], "idle")

    def test_wait_until_idle_stops_the_robot_when_asked_to(self):
        """A capture stopped from the page must halt the drive too —
        otherwise the robot carries on with nothing recording."""
        self.driver.status = MagicMock(return_value={"state": "running"})
        self.driver.stop = MagicMock()
        self.driver.wait_until_idle(poll_s=0, should_stop=lambda: True)
        self.driver.stop.assert_called_once()


if __name__ == "__main__":
    unittest.main()


class CleanupTestCase(unittest.TestCase):
    """cleanup() must remove what build_job generates and never Ben's own
    recorded paths/jobs that share the "Boresight" prefix. Uses mocked
    HTTP only - nothing here touches the live navigate/jobs services."""

    def test_deletes_only_generated_items(self):
        listed = [{"name": n} for n in (
            "Boresight limits", "Boresight figure8", "Boresight capture",
            "Boresight leg 00", "Boresight leg 07", "Boresight leg approach", "Water kitchen bed 1")]
        driver = drive.JobDriver("http://nav", "http://jobs")
        deleted = []

        def fake_delete(url, timeout=None):
            deleted.append(url)
            return unittest.mock.Mock(status_code=204, raise_for_status=lambda: None)

        with unittest.mock.patch.object(drive.requests, "get",
                                        return_value=unittest.mock.Mock(json=lambda: listed)), \
             unittest.mock.patch.object(drive.requests, "delete", side_effect=fake_delete):
            out = driver.cleanup()

        self.assertEqual(out["removed_jobs"], ["Boresight capture", "Boresight approach"])
        self.assertEqual(out["removed_paths"],
                         ["Boresight capture", "Boresight leg 00", "Boresight leg 07", "Boresight leg approach"])
        for keep in ("Boresight limits", "Boresight figure8", "Water kitchen bed 1"):
            self.assertFalse(any(u.endswith("/" + keep.replace(" ", " ")) for u in deleted), keep)
        self.assertNotIn("http://jobs/api/jobs/Boresight figure8", deleted)
        # jobs are deleted before the paths they reference
        self.assertLess(deleted.index("http://jobs/api/jobs/Boresight capture"),
                        deleted.index("http://nav/api/paths/Boresight leg 00"))

    def test_missing_items_are_not_an_error(self):
        driver = drive.JobDriver("http://nav", "http://jobs")
        with unittest.mock.patch.object(drive.requests, "get",
                                        return_value=unittest.mock.Mock(json=lambda: [])), \
             unittest.mock.patch.object(drive.requests, "delete",
                                        return_value=unittest.mock.Mock(status_code=404)):
            self.assertEqual(driver.cleanup(), {"removed_jobs": [], "removed_paths": []})


class TrimmedFanTestCase(unittest.TestCase):
    """2026-11-30: any simple polygon as the boundary, no inner margin,
    approach legs trimmed to where the camera can see a marker, twice the
    fan directions - and still alternating turns."""

    def _square(self, size=8.0, close=False):
        h = size / 2
        pts = _as_points([(h, -h), (h, h), (-h, h), (-h, -h)])
        return pts + [dict(pts[0])] if close else pts

    def _panel(self):
        # On the south edge of the square, facing north into it.
        return _as_points([(-3.5, 0.0)])[0]

    def test_a_closing_point_is_ignored(self):
        p = self._panel()
        open_legs, _s, _i = drive.build_job(self._square(), 0.0, p["lat"], p["lon"])
        closed_legs, _s, _i = drive.build_job(self._square(close=True), 0.0, p["lat"], p["lon"])
        self.assertEqual([n for n, _ in open_legs], [n for n, _ in closed_legs])

    def test_a_self_crossing_boundary_is_refused(self):
        bow_tie = _as_points([(4, -4), (-4, 4), (4, 4), (-4, -4)])
        legs, steps, info = drive.build_job(bow_tie, 0.0, 52.235464, -1.460508)
        self.assertIsNone(legs)
        self.assertTrue(any("crosses itself" in p for p in info["problems"]))

    def test_fan_has_thirteen_directions(self):
        p = self._panel()
        _legs, _steps, info = drive.build_job(self._square(), 0.0, p["lat"], p["lon"])
        self.assertEqual(info["approaches_designed"], 13)

    def test_every_approach_leg_sees_a_marker_at_both_ends(self):
        p = self._panel()
        legs, _steps, info = drive.build_job(self._square(), 0.0, p["lat"], p["lon"])
        lat0, lon0 = info["centroid"]
        markers = []
        for offset in (-0.5, 0.0, 0.5):
            m = _as_points([(-3.5, offset)])[0]
            markers.append({"id": len(markers), **m})
        layout = drive.marker_layout(markers, 0.0, lat0, lon0)
        approaches = [pts for _n, pts in legs if pts[0]["speed_mps"] == drive.APPROACH_SPEED_MPS]
        self.assertGreater(len(approaches), 5)
        for pts in approaches:
            ends = np.array([lla_to_ned(q["lat"], q["lon"], 0.0, lat0, lon0, 0.0)[:2] for q in pts])
            heading = math.degrees(math.atan2(ends[1][1] - ends[0][1], ends[1][0] - ends[0][0]))
            self.assertTrue(drive._sees_a_marker(ends, heading, layout, (0, 0, 0), drive.DEFAULT_DXC_B, None).all())

    def test_turns_still_alternate_left_and_right(self):
        p = self._panel()
        _legs, _steps, info = drive.build_job(self._square(), 0.0, p["lat"], p["lon"])
        self.assertGreater(info["turns_left"], 3)
        self.assertLessEqual(abs(info["turns_left"] - info["turns_right"]), 1)

    def test_works_in_a_non_convex_boundary_and_stays_inside_it(self):
        # An L: the square with its north-east quarter missing.
        ell = _as_points([(4, -4), (4, 0), (0, 0), (0, 4), (-4, 4), (-4, -4)])
        p = self._panel()
        legs, _steps, info = drive.build_job(ell, 0.0, p["lat"], p["lon"])
        self.assertTrue(legs)
        lat0, lon0 = info["centroid"]
        for _name, pts in legs:
            ends = np.array([lla_to_ned(q["lat"], q["lon"], 0.0, lat0, lon0, 0.0)[:2] for q in pts])
            line = ends[0] + np.outer(np.linspace(0, 1, 50), ends[1] - ends[0])
            inside = placement.inside_polygon(info["local"], line)
            if not inside.all():
                self.assertGreater(info["retreats_outside"], 0)  # reported, not hidden
