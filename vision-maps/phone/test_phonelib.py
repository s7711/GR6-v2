import math
import unittest

import cv2
import numpy as np

import phonelib as pl


def rot(deg, axis=2):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    R = np.eye(3)
    i, j = [k for k in range(3) if k != axis]
    R[i, i], R[i, j], R[j, i], R[j, j] = c, -s, s, c
    return R


class Names(unittest.TestCase):
    def test_video_frame(self):
        self.assertEqual(pl.video_frame("v25405/25405_0123.jpg"), ("25405", 123))
        self.assertIsNone(pl.video_frame("stills/25331.jpg"))


class Blur(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(1)
        self.img = cv2.GaussianBlur((rng.random((360, 640)) * 255).astype(np.float32), (0, 0), 1.0)

    def test_sharp_is_isotropic(self):
        lo, hi = pl.sharpness(self.img)
        self.assertLess(hi / lo, 1.2)

    def test_motion_smear_found_in_one_direction(self):
        k = np.zeros((1, 15), np.float32)
        k[0, :] = 1 / 15                                    # horizontal smear, as when turning
        smear = cv2.filter2D(self.img, -1, k)
        lo, hi = pl.sharpness(smear)
        s_lo, _ = pl.sharpness(self.img)
        self.assertLess(lo, 0.5 * s_lo)
        self.assertGreater(hi / lo, 2.0)

    def test_pick_windows(self):
        t = [0.0, 0.1, 0.2, 0.5, 0.6, 1.7]
        s = [1, 3, 2, 5, 4, 1]
        self.assertEqual(pl.pick_windows(t, s, 0.5), [(0, 1), (1, 3), (3, 5)])


class Pairs(unittest.TestCase):
    def test_make_pairs(self):
        names = [f"va/a_{i:04d}.jpg" for i in range(20)] + ["stills/x.jpg"]
        P = pl.make_pairs(names)
        self.assertIn(("va/a_0000.jpg", "va/a_0008.jpg"), P)
        self.assertNotIn(("va/a_0000.jpg", "va/a_0010.jpg"), P)
        self.assertIn(("va/a_0000.jpg", "va/a_0018.jpg"), P)          # coarse: every 3rd
        self.assertEqual(sum("stills/x.jpg" in p for p in P), 20)
        self.assertEqual(len(P), len(set(P)))

    def test_keep_pair(self):
        self.assertTrue(pl.keep_pair("va/a_0001.jpg", "va/a_0009.jpg", 30))
        self.assertFalse(pl.keep_pair("va/a_0001.jpg", "va/a_0010.jpg", 249))
        self.assertTrue(pl.keep_pair("va/a_0001.jpg", "vb/b_0500.jpg", 250))
        self.assertTrue(pl.keep_pair("stills/x.jpg", "va/a_0001.jpg", 50))
        self.assertFalse(pl.keep_pair("stills/x.jpg", "va/a_0001.jpg", 49))
        self.assertFalse(pl.keep_pair("va/a_0001.jpg", "va/a_0002.jpg", 0))


class Fits(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(2)
        self.A = rng.normal(size=(60, 3)) * 5
        self.sim = (2.5, rot(30) @ rot(10, 0), np.array([1.0, -2.0, 3.0]))
        self.B = pl.apply(self.sim, self.A)

    def test_umeyama(self):
        s, R, t = pl.umeyama(self.A, self.B)
        self.assertAlmostEqual(s, 2.5, places=9)
        np.testing.assert_allclose(R, self.sim[1], atol=1e-9)
        np.testing.assert_allclose(t, self.sim[2], atol=1e-9)

    def test_ransac_and_trimmed_ignore_outliers(self):
        B = self.B.copy()
        B[:10] += 50.0
        sim, inl, _ = pl.ransac_fit(self.A, B, 0.1)
        self.assertEqual(inl.sum(), 50)
        self.assertAlmostEqual(sim[0], 2.5, places=6)
        sim, e = pl.trimmed_fit(self.A, B, keep_pct=80)
        self.assertLess(np.median(e[10:]), 1e-6)

    def test_fit_2d_fixed_scale_drops_gps_lag(self):
        rng = np.random.default_rng(3)
        H = rng.normal(size=(20, 2)) * 10
        R2 = rot(167.4)[:2, :2]
        G = H @ R2.T + [5.0, -40.0] + rng.normal(size=(20, 2)) * 0.5
        G[:3] += [8.0, 0.0]                                          # three lagging corner photos
        (s, R, t), keep, r = pl.fit_2d_robust(H, G)
        self.assertEqual(s, 1.0)
        self.assertFalse(keep[:3].any())
        self.assertTrue(keep[3:].all())
        np.testing.assert_allclose(R, R2, atol=0.02)

    def test_walk_up_and_level(self):
        rng = np.random.default_rng(4)
        C = np.c_[rng.uniform(-10, 10, (100, 2)), rng.normal(0, 0.02, 100)]
        Rm = rot(25, 0)                                              # model frame tilted
        Cm = C @ Rm.T
        up_true = Rm @ [0, 0, 1.0]
        up, tilt = pl.walk_up(Cm, np.tile(up_true + [0.02, 0, 0], (100, 1)))
        self.assertGreater(up @ up_true, 0.999)
        self.assertLess(tilt, 2.0)
        L = pl.level_rotation(up)
        self.assertAlmostEqual(np.linalg.det(L), 1.0)
        np.testing.assert_allclose(L @ up, [0, 0, -1], atol=1e-9)

    def test_ground_peak(self):
        rng = np.random.default_rng(5)
        d = np.r_[rng.normal(1.25, 0.02, 3000), rng.uniform(0.3, 2.5, 3000)]
        self.assertAlmostEqual(pl.ground_peak(d), 1.25, delta=0.03)
        self.assertIsNone(pl.ground_peak(rng.uniform(0.3, 2.5, 3000)))

    def test_ned_from_latlon(self):
        lat0, lon0 = math.radians(45.0), math.radians(10.0)
        n, e = pl.ned_from_latlon(45.001, 10.001, lat0, lon0)
        self.assertAlmostEqual(n, math.radians(0.001) * 6378137.0, places=6)
        self.assertAlmostEqual(e, math.radians(0.001) * 6378137.0 * math.cos(lat0), places=6)


def walk(n=300, collapse=None):
    """A loop walked at even speed; `collapse`=(a, b) squeezes those frames' steps 50x."""
    th = np.linspace(0, 2 * math.pi, n, endpoint=False)
    steps = np.ones(n)
    if collapse:
        steps[collapse[0]:collapse[1]] = 0.02
    s = np.cumsum(steps) / steps.sum() * 2 * math.pi
    P = np.c_[20 * np.cos(s), 8 * np.sin(s), np.zeros(n)]
    return {f"vw/w_{i:04d}.jpg": P[i] for i in range(n)}


class Checks(unittest.TestCase):
    def test_agreement_same_walk_any_similarity(self):
        C = walk()
        C2 = {k: 3 * rot(40) @ v + 7 for k, v in C.items()}
        self.assertLess(pl.agreement(C, C2)["median_pct"], 1e-6)

    def test_evenness_catches_collapse(self):
        self.assertTrue(pl.judge(300, walk())[0])
        ok, rep = pl.judge(300, walk(collapse=(150, 220)))
        self.assertFalse(ok)
        self.assertLess(rep["evenness"]["w"]["lo"], pl.EVEN_LO)

    def test_disagreeing_runs_fail(self):
        A, B = walk(), walk(collapse=(150, 220))
        ok, rep = pl.judge(300, A, B)
        self.assertFalse(rep["agreement_ok"])
        self.assertFalse(ok)

    def test_misplaced_frame_and_still(self):
        C = walk()
        C["vw/w_0100.jpg"] = np.array([2000.0, 0, 0])
        C["stills/ok.jpg"] = np.array([20.5, 0, 0])
        C["stills/far.jpg"] = np.array([0.0, 0, 30.0])
        self.assertEqual(pl.misplaced(C), ["stills/far.jpg", "vw/w_0100.jpg"])
        self.assertEqual(pl.misplaced(walk()), [])

    def test_too_few_registered_fails(self):
        C = dict(list(walk().items())[:250])
        self.assertFalse(pl.judge(300, C)[0])


if __name__ == "__main__":
    unittest.main()
