import unittest

import trips as T

CFG = {"leave_path": "Safe waterbutt leave", "leave_heading_deg": 210, "return_path": "Safe waterbutt return",
       "pump_s_per_litre": 60, "drain_s": 20}
A, B, C = (52.0, -1.0), (52.00002, -1.0), (52.00002, -0.99997)


class Trips(unittest.TestCase):
    def test_bearing_and_distance(self):
        self.assertAlmostEqual(T.bearing_deg(A, B), 0.0, places=3)
        self.assertAlmostEqual(T.bearing_deg(B, C), 90.0, places=2)
        self.assertAlmostEqual(T.distance_m(A, B), 2.226, places=2)

    def test_path_points_drop_duplicates(self):
        pts = T.path_points([A, (52.0000001, -1.0), B])
        self.assertEqual(len(pts), 2)
        self.assertEqual(set(pts[0]), {"lat", "lon", "speed_mps", "pump", "clearance_m"})

    def test_out_steps(self):
        steps = T.out_steps(CFG, "planner route", T.path_points([A, B]), C)
        self.assertEqual([s["type"] for s in steps],
                         ["turn_to_heading", "run_path", "pause", "turn_to_heading", "run_path", "turn_to_heading"])
        self.assertEqual(steps[0]["heading_deg"], 210)
        self.assertEqual(steps[3]["heading_deg"], 0.0)       # along the route's first leg
        self.assertEqual(steps[5]["heading_deg"], 90.0)      # facing the target at the end

    def test_water_seconds(self):
        self.assertEqual(T.water_seconds(CFG, 1.0, False), 60)
        self.assertEqual(T.water_seconds(CFG, 0.5, True), 50)

    def test_water_steps(self):
        steps = T.water_steps(CFG, 270.0, 0.0, 1.0, True, "Green bucket")
        self.assertEqual([s["type"] for s in steps], ["turn_to_heading", "water", "turn_to_heading", "photo"])
        self.assertEqual(steps[1]["duration_s"], 80)

    def test_home_steps(self):
        steps = T.home_steps(CFG, "planner home", T.path_points([C, B, A]))
        self.assertEqual([s["type"] for s in steps], ["turn_to_heading", "run_path", "run_path"])
        self.assertFalse(any(s.get("aruco_priority") for s in steps))   # GNSS left on
        self.assertEqual(steps[2]["path"], "Safe waterbutt return")

    def test_trim_start(self):
        short = (52.000002, -1.0)                       # 0.22 m from A
        pts = T.trim_start(T.path_points([A, short, B, C]))
        self.assertEqual((pts[0]["lat"], pts[0]["lon"]), short)
        self.assertEqual(len(T.trim_start(T.path_points([A, B]))), 2)


if __name__ == "__main__":
    unittest.main()
