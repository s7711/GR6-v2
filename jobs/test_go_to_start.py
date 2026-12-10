"""Go to start: the plan itself, and the /control/go-to-start endpoint
(temp jobs/paths dirs and stubbed navigate, as test_app.py; made-up
coordinates)."""
import math
import unittest
from unittest.mock import MagicMock, patch

import app
import go_to_start as g
import paths as navigate_paths  # noqa: E402 - navigate/ on sys.path via app
from shared.geodesy import ned_to_lla
import test_app

LAT0, LON0 = 52.2, -1.5


def at(n, e):
    lat, lon, _ = ned_to_lla(n, e, 0.0, LAT0, LON0, 0.0)
    return lat, lon


def path_from(n, e, heading_deg, length=3.0):
    """A straight path starting at (n, e) heading `heading_deg`."""
    pts = []
    for k in range(4):
        d = length * k / 3
        lat, lon = at(n + d * math.cos(math.radians(heading_deg)), e + d * math.sin(math.radians(heading_deg)))
        pts.append({"lat": lat, "lon": lon, "speed_mps": 0.3, "pump": False, "clearance_m": 0.5})
    return pts


def robot(n=0.0, e=0.0, heading=0.0):
    lat, lon = at(n, e)
    return {"lat": lat, "lon": lon, "heading_deg": heading}


class TestPlan(unittest.TestCase):
    def test_near_start_turn_drive_turn(self):
        r = g.plan(robot(), path_from(0.0, 0.8, 90.0))       # 0.8 m east, path heading east... then north below
        self.assertTrue(r["ok"])
        self.assertAlmostEqual(r["distance_m"], 0.8, places=2)
        self.assertAlmostEqual(r["bearing_deg"], 90.0, places=0)
        self.assertEqual([s["type"] for s in r["steps"]], ["turn_to_heading", "run_path", "turn_to_heading"])
        self.assertEqual(r["steps"][1]["path"], g.PATH_NAME)
        self.assertEqual(len(r["path_points"]), 2)

    def test_final_heading_is_the_paths(self):
        r = g.plan(robot(), path_from(0.5, 0.0, -45.0))
        self.assertAlmostEqual(r["steps"][-1]["heading_deg"], -45.0, places=0)

    def test_already_there_only_turns(self):
        r = g.plan(robot(heading=0.0), path_from(0.05, 0.0, 90.0))
        self.assertTrue(r["ok"])
        self.assertIsNone(r["path_points"])
        self.assertEqual([s["type"] for s in r["steps"]], ["turn_to_heading"])

    def test_over_1m_needs_confirm(self):
        r = g.plan(robot(), path_from(2.0, 0.0, 0.0))
        self.assertFalse(r["ok"])
        self.assertTrue(r["needs_confirm"])
        self.assertTrue(g.plan(robot(), path_from(2.0, 0.0, 0.0), confirmed=True)["ok"])

    def test_far_start_needs_confirm_then_goes(self):
        # no hard distance limit any more (Ben, 2026-12-10) - only the confirmation
        r = g.plan(robot(), path_from(12.0, 0.0, 0.0))
        self.assertFalse(r["ok"])
        self.assertTrue(r["needs_confirm"])
        self.assertTrue(g.plan(robot(), path_from(12.0, 0.0, 0.0), confirmed=True)["ok"])

    def test_dense_path_start_doesnt_set_heading(self):
        pts = path_from(0.5, 0.0, 90.0)
        lat, lon = at(0.52, 0.001)                            # a jittery second point 2 cm north
        pts.insert(1, {**pts[0], "lat": lat, "lon": lon})
        self.assertAlmostEqual(g.plan(robot(), pts)["steps"][-1]["heading_deg"], 90.0, delta=1.0)

    def test_first_path_of_job(self):
        steps = [{"type": "pause", "duration_s": 5}, {"type": "turn_to_heading", "heading_deg": 10},
                 {"path": "a"}, {"type": "run_path", "path": "b"}]
        self.assertEqual(g.first_path_of_job(steps), "a")
        self.assertIsNone(g.first_path_of_job([{"type": "pause", "duration_s": 5}]))


class TestEndpoint(unittest.TestCase):
    def setUp(self):
        test_app.JobsAppTestCase.setUp(self)      # its temp dirs and stubbed runner, not its tests
        navigate_paths.save_path(app.NAVIGATE_PATHS_DIR, "bed", path_from(0.0, 0.8, 90.0))
        self.nav = patch.object(app.nav_feed, "latest",
                                return_value={"nav": {"Lat": math.radians(LAT0), "Lon": math.radians(LON0), "Heading": 0.0}})
        self.nav.start()
        self.post = patch.object(app.requests, "post", return_value=MagicMock(status_code=200))
        self.posted = self.post.start()

    def tearDown(self):
        self.nav.stop()
        self.post.stop()

    def test_runs_for_a_path(self):
        r = self.client.post("/control/go-to-start", json={"path": "bed"}).get_json()
        self.assertTrue(r["ran"], r)
        self.assertEqual(app.runner.status()["job_name"], g.JOB_NAME)
        url = self.posted.call_args[0][0]
        self.assertTrue(url.endswith(f"/api/paths/{g.PATH_NAME}"))

    def test_runs_for_a_jobs_first_path(self):
        self.client.post("/api/jobs/water", json={"steps": [{"type": "pause", "duration_s": 1}, {"type": "run_path", "path": "bed"}]})
        r = self.client.post("/control/go-to-start", json={"job": "water"}).get_json()
        self.assertTrue(r["ran"], r)
        self.assertEqual(r["target_path"], "bed")

    def test_no_fix_refused(self):
        with patch.object(app.nav_feed, "latest", return_value={"nav": {}}):
            r = self.client.post("/control/go-to-start", json={"path": "bed"}).get_json()
        self.assertFalse(r["ok"])
        self.assertIn("position", r["reason"])

    def test_refused_while_navigate_runs(self):
        with patch.object(app.navigate_feed, "latest", return_value={"state": "running"}):
            r = self.client.post("/control/go-to-start", json={"path": "bed"}).get_json()
        self.assertFalse(r["ok"])

    def test_far_start_asks_first_and_saves_nothing(self):
        navigate_paths.save_path(app.NAVIGATE_PATHS_DIR, "far", path_from(2.0, 0.0, 0.0))
        r = self.client.post("/control/go-to-start", json={"path": "far"}).get_json()
        self.assertTrue(r["needs_confirm"])
        self.posted.assert_not_called()
        self.assertNotEqual(app.runner.status()["job_name"], g.JOB_NAME)

    def test_pending_resume_asks_first(self):
        app.runner.resume_point = {"step_index": 1, "step": {"path": "x"}}
        with patch.object(app.runner, "status", return_value={"state": "aborted", "job_name": "water",
                                                              "resume_point": {"step_index": 1}}):
            r = self.client.post("/control/go-to-start", json={"path": "bed"}).get_json()
        self.assertTrue(r["needs_confirm"])
        self.assertIn("resume", r["reason"])

    def test_unknown_path(self):
        r = self.client.post("/control/go-to-start", json={"path": "nope"}).get_json()
        self.assertFalse(r["ok"])


if __name__ == "__main__":
    unittest.main()
