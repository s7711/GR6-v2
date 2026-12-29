import math
import unittest

import numpy as np

import target as T

K = np.array([[500.0, 0, 319.5], [0, 500.0, 239.5], [0, 0, 1]])
D = np.zeros(5)


def project(cam, p_b):
    """Body-frame point -> pixel (no distortion), the inverse of ground_b."""
    r_C = cam.C_bc.T @ (np.asarray(p_b) - cam.d_xc_b)
    return K[0, 0] * r_C[0] / r_C[2] + K[0, 2], K[1, 1] * r_C[1] / r_C[2] + K[1, 2]


class GroundPoint(unittest.TestCase):
    def setUp(self):
        self.cam = T.Camera(K, D, [1.12, 2.86, 0.04], [0.0775, 0.002, -0.07])

    def test_round_trip(self):
        for p in ([2.0, 0.0, T.GROUND_Z_B], [3.0, -0.8, T.GROUND_Z_B], [1.2, 0.5, T.GROUND_Z_B]):
            u, v = project(self.cam, p)
            np.testing.assert_allclose(self.cam.ground_b(u, v), p, atol=1e-6)

    def test_above_horizon_is_none(self):
        self.assertIsNone(self.cam.ground_b(320, 10))

    def test_sigma_grows_with_range(self):
        near = self.cam.range_sigma(*project(self.cam, [1.5, 0, T.GROUND_Z_B]))
        far = self.cam.range_sigma(*project(self.cam, [3.0, 0, T.GROUND_Z_B]))
        self.assertAlmostEqual(far / near, (3.0 - 0.0775) ** 2 / (1.5 - 0.0775) ** 2, places=2)

    def test_ground_point_heading(self):
        cam = T.Camera(K, D, [0, 0, 0], [0.0, 0.0, -0.07])
        u, v = project(cam, [2.0, 0.0, T.GROUND_Z_B])
        nav = {"Lat": math.radians(52.0), "Lon": math.radians(-1.0), "Heading": 90.0, "Pitch": 0.0, "Roll": 0.0}
        g = cam and T.ground_point(cam, u, v, nav)
        self.assertAlmostEqual(g["range_m"], 2.0, places=3)
        self.assertAlmostEqual(g["bearing_deg"], 90.0, places=1)
        self.assertAlmostEqual(g["lat"], 52.0, places=7)
        self.assertGreater(g["lon"], -1.0)


class Park(unittest.TestCase):
    def test_landing_on_target(self):
        landing = (-0.308, 1.205)
        for bearing in (0, 63.9, 200):
            (n, e), h = T.park_pose((10.0, 5.0), bearing, landing)
            hr = math.radians(h)
            fwd, right = np.array([math.cos(hr), math.sin(hr)]), np.array([-math.sin(hr), math.cos(hr)])
            spot = np.array([n, e]) + landing[0] * fwd + landing[1] * right
            np.testing.assert_allclose(spot, [10.0, 5.0], atol=1e-9)
            self.assertAlmostEqual((bearing - h) % 360, 90.0, places=6)

    def test_drive_point_turns_onto_park(self):
        park, h, b, a = (3.0, 4.0), 0.0, 90.0, 0.083
        p = T.drive_point(park, h, b, a)
        # axle stays put during the turn: axle = p - a*fwd(b) must equal park - a*fwd(h)
        np.testing.assert_allclose(np.array(p) - a * np.array([0, 1]), np.array(park) - a * np.array([1, 0]), atol=1e-12)
        self.assertAlmostEqual(math.dist(p, park), a * math.sqrt(2), places=9)


class Triangulate(unittest.TestCase):
    def test_three_sides_beat_a_bad_range(self):
        import math
        tgt = (52.0, -1.0)
        k = math.cos(math.radians(52.0))

        def at(n, e):
            return (52.0 + n / T.R_EARTH * 180 / math.pi, -1.0 + e / (T.R_EARTH * k) * 180 / math.pi)
        rays = []
        for n, e in ((-2.0, 0.0), (-1.4, 1.4), (-1.4, -1.4)):     # 2 m out, 45 deg either side
            lat, lon = at(n, e)
            rays.append({"lat": lat, "lon": lon, "az_deg": math.degrees(math.atan2(-e, -n)) % 360})
        bad = {**rays[0], "range_m": 6.0, "sigma_m": 1.5}         # the far ground point, way long
        prior = {"lat": at(0.5, 0.5)[0], "lon": at(0.5, 0.5)[1], "sigma_m": 1.0}
        f = T.triangulate(rays, [bad], prior)
        lat0, lon0 = tgt
        err = math.hypot((f["lat"] - lat0) * math.pi / 180 * T.R_EARTH, (f["lon"] - lon0) * math.pi / 180 * T.R_EARTH * k)
        self.assertLess(err, 0.05)
        self.assertLess(f["sigma_m"], 0.1)
        self.assertGreater(f["spread_deg"], 80)

    def test_one_ray_leans_on_the_prior_along_it(self):
        import math
        f = T.triangulate([{"lat": 52.0, "lon": -1.0, "az_deg": 0.0}], [], {"lat": 52.0 + 2 / T.R_EARTH * 180 / math.pi, "lon": -1.0, "sigma_m": 0.5})
        self.assertAlmostEqual(f["sigma_m"], 0.5, delta=0.01)    # along the ray only the prior knows


if __name__ == "__main__":
    unittest.main()
