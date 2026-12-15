"""Tests for the capture-grid planner, on made-up boundaries (metres
around an arbitrary origin, not a real site)."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import capture_grid as g  # noqa: E402
from shared.geodesy import lla_to_ned, ned_to_lla  # noqa: E402

LAT0, LON0 = 50.0, -1.0


def path(ne):
    out = []
    for n, e in ne:
        lat, lon, _ = ned_to_lla(n, e, 0.0, LAT0, LON0, 0.0)
        out.append({"lat": lat, "lon": lon})
    return out


SQUARE = [(0, 0), (0, 5), (5, 5), (5, 0)]
HEXAGON = [(3 * math.cos(math.radians(a)), 3 * math.sin(math.radians(a))) for a in range(0, 360, 60)]
L_SHAPE = [(0, 0), (0, 6), (3, 6), (3, 3), (6, 3), (6, 0)]


class TestPlan(unittest.TestCase):
    def plan(self, ne, **kw):
        return g.plan("Test boundary", path(ne), **kw)

    def test_square_plans(self):
        r = self.plan(SQUARE)
        self.assertTrue(r["ok"], r["problems"])
        self.assertEqual(len(r["sets"]), 4)
        self.assertEqual(r["legs"], len(r["leg_paths"]))
        self.assertEqual(sum(1 for s in r["steps"] if s["type"] == "run_path"), r["legs"])

    def test_names(self):
        r = self.plan(SQUARE)
        self.assertEqual(r["job"], "Vision grid Test boundary")
        self.assertEqual(r["leg_paths"][0][0], "Vision grid Test boundary leg 00")

    def test_step_sets_count(self):
        for step, sets in ((30, 6), (45, 4), (60, 3), (90, 2)):
            self.assertEqual(len(self.plan(HEXAGON, step_deg=step)["sets"]), sets)

    def test_bad_step_refused(self):
        r = self.plan(SQUARE, step_deg=120)
        self.assertFalse(r["ok"])
        self.assertIn("angle step", r["problems"][0])

    def test_general_polygon_not_just_four_corners(self):
        r = self.plan(HEXAGON)
        self.assertTrue(r["ok"], r["problems"])
        self.assertEqual(len(r["edges"]), 6)

    def test_concave_refused_with_corner(self):
        r = self.plan(L_SHAPE)
        self.assertFalse(r["ok"])
        self.assertTrue(any("concave at corner 3" in p for p in r["problems"]), r["problems"])

    def test_concave_either_winding(self):
        r = self.plan(L_SHAPE[::-1])
        self.assertFalse(r["ok"])
        self.assertTrue(any("concave" in p for p in r["problems"]))

    def test_nearly_straight_corner_is_fine(self):
        ne = [(0, 0), (0, 2.5), (0.05, 5), (5, 5), (5, 0)]       # a 1-degree kink in one edge
        self.assertTrue(self.plan(ne)["ok"])

    def test_closing_point_dropped(self):
        r = self.plan(SQUARE + [(0.1, 0.1)])
        self.assertTrue(r["ok"], r["problems"])
        self.assertEqual(len(r["edges"]), 4)

    def test_every_leg_end_inside_boundary(self):
        for ne in (SQUARE, HEXAGON):
            r = self.plan(ne, step_deg=30)
            for _, pts in r["leg_paths"]:
                for p in pts:
                    n, e, _ = lla_to_ned(p["lat"], p["lon"], 0.0, LAT0, LON0, 0.0)
                    self.assertTrue(min(x[0] for x in ne) - 0.01 <= n <= max(x[0] for x in ne) + 0.01)
                    self.assertTrue(min(x[1] for x in ne) - 0.01 <= e <= max(x[1] for x in ne) + 0.01)

    def test_lines_are_spacing_apart(self):
        r = self.plan(SQUARE, spacing=0.5, first_edge=0)        # edge 0 runs east: first set's chords run east
        chords = r["sets"][0][0::2]
        norths = sorted(round(p[0], 3) for p in chords)
        gaps = {round(b - a, 3) for a, b in zip(norths, norths[1:])}
        self.assertEqual(gaps, {0.5})

    def test_turns_alternate(self):
        r = self.plan(SQUARE)
        self.assertLessEqual(abs(r["turns_left"] - r["turns_right"]), 1)

    def test_speed_written_to_legs(self):
        r = self.plan(SQUARE, speed=0.25)
        self.assertTrue(all(p["speed_mps"] == 0.25 for _, pts in r["leg_paths"] for p in pts))

    def test_first_edge_default_longest(self):
        r = self.plan([(0, 0), (0, 8), (4, 8), (4, 0)])
        self.assertIn(r["first_edge"], (0, 2))

    def test_too_few_points(self):
        r = self.plan([(0, 0), (0, 5)])
        self.assertFalse(r["ok"])


if __name__ == "__main__":
    unittest.main()
