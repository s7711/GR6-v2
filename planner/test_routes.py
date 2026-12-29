import math
import unittest

import numpy as np

import routes

FR = routes.Frame(52.0, -1.0)


def track(points_ne, step=0.05):
    """A track through local (north, east) corners, sampled every `step` m."""
    n, e = [], []
    for (n0, e0), (n1, e1) in zip(points_ne, points_ne[1:]):
        k = max(1, int(math.hypot(n1 - n0, e1 - e0) / step))
        f = np.arange(k) / k
        n.extend(n0 + (n1 - n0) * f)
        e.extend(e0 + (e1 - e0) * f)
    n.append(points_ne[-1][0])
    e.append(points_ne[-1][1])
    lat, lon = FR.latlon(np.array(n), np.array(e))
    return (0.0, lat, lon)


def ll(n, e):
    a, b = FR.latlon(n, e)
    return float(a), float(b)


class RoutesTest(unittest.TestCase):
    def test_frame_round_trip(self):
        lat, lon = FR.latlon(3.0, -4.0)
        n, e = FR.ne(lat, lon)
        self.assertAlmostEqual(float(n), 3.0, places=6)
        self.assertAlmostEqual(float(e), -4.0, places=6)

    def test_l_shaped_track(self):
        # drive east 5 m then north 5 m; plan from the start to near the far end
        cor = routes.Corridor.build([track([(0, 0), (0, 5), (5, 5)])], FR)
        r = routes.route_to(cor, ll(0, 0), ll(5.5, 5))       # target 0.5 m past the end
        self.assertTrue(r["ok"], r)
        self.assertAlmostEqual(r["length_m"], 10.0, delta=0.6)
        self.assertLess(r["target_off_route_m"], 0.7)
        self.assertLessEqual(len(r["points"]), 4)              # start, corner (maybe 2), end
        # never cuts the corner: every point is near the driven L
        for lat, lon in r["points"]:
            n, e = (float(v) for v in FR.ne(lat, lon))
            self.assertTrue(abs(n) < 0.3 or abs(e - 5) < 0.3, (n, e))

    def test_disjoint_tracks_snap_to_starts_network(self):
        # main track, plus a stray scrap right by the target that doesn't join it
        cor = routes.Corridor.build([track([(0, 0), (0, 6)]), track([(3, 6), (3, 6.2)])], FR)
        r = routes.route_to(cor, ll(0, 0), ll(3, 6.1))
        self.assertTrue(r["ok"], r)
        self.assertAlmostEqual(r["target_off_route_m"], 3.0, delta=0.3)   # to the main track's end, not the scrap

    def test_jumps_not_joined(self):
        # one track with a 3 m jump in it: two pieces, not a phantom bridge
        t = track([(0, 0), (0, 2)])
        t2 = track([(0, 5), (0, 7)])
        joined = (0.0, np.concatenate([t[1], t2[1]]), np.concatenate([t[2], t2[2]]))
        cor = routes.Corridor.build([joined], FR)
        r = routes.route_to(cor, ll(0, 0), ll(0, 7))
        self.assertTrue(r["ok"])
        self.assertGreater(r["target_off_route_m"], 4.5)     # stops at the end of the first piece


if __name__ == "__main__":
    unittest.main()
