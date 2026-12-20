"""Tests for height.py and grid.py on synthetic scenes (no recordings, no camera)."""
import math
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "aruco"))
import coords  # noqa: E402
import grid as G  # noqa: E402
import height as Hm  # noqa: E402
import multiframe as MF  # noqa: E402

K = np.array([[633.0, 0, 319.5], [0, 634.0, 239.5], [0, 0, 1]])
D = np.zeros((1, 5))
CAM_HEIGHT = 0.135
GROUND_Z_B = 0.065                  # IMU 7 cm below the camera
D_XC_B = np.array([0.0775, 0.0, -0.07])
C_BC = coords.C_Cc.T                # camera looking straight ahead (hpr_cb zero)


def imu_pose(north, east, heading_deg):
    """IMU on flat ground at GROUND_Z_B above it; NED with ground at D = 0."""
    return np.array([north, east, -GROUND_Z_B]), coords.hpr_to_dcm(heading_deg, 0.0, 0.0)


def cam_pose(p_imu, C_nb):
    return p_imu + C_nb @ D_XC_B, C_nb @ C_BC


def project(X, pose):
    p, R = pose
    Xc = (X - p) @ R
    uv = Xc[:, :2] / Xc[:, 2:3] * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
    return uv, Xc[:, 2]


def render_ground(pose, texture, metres_per_px=0.004):
    """Image of a flat textured ground (D = 0) seen from pose: each pixel's
    ray hits the ground; sky (rays going up) is grey."""
    p, R = pose
    v, u = np.mgrid[0:480, 0:640].astype(np.float64)
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1) @ R.T
    s = -p[2] / np.where(rays[..., 2] > 1e-6, rays[..., 2], np.nan)
    N = p[0] + s * rays[..., 0]
    E = p[1] + s * rays[..., 1]
    mx = ((N / metres_per_px) % texture.shape[0]).astype(np.float32)
    my = ((E / metres_per_px) % texture.shape[1]).astype(np.float32)
    img = cv2.remap(texture, np.nan_to_num(my, nan=0).astype(np.float32), np.nan_to_num(mx, nan=0).astype(np.float32),
                    cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
    img[~(rays[..., 2] > 1e-6) | (s > 30)] = 128
    return img


class MidpointTest(unittest.TestCase):
    def test_rays_meet_at_point(self):
        X = np.array([[2.0, 0.3, -0.1]])
        pa, pb = np.array([0.0, 0, 0]), np.array([0.1, 0.02, 0])
        da = (X - pa) / np.linalg.norm(X - pa)
        db = (X - pb) / np.linalg.norm(X - pb)
        Y, s, t = Hm._midpoint(pa, da, pb, db)
        np.testing.assert_allclose(Y, X, atol=1e-9)
        self.assertTrue(s[0] > 0 and t[0] > 0)


class RaysTest(unittest.TestCase):
    def test_no_points_no_rays(self):          # live 2026-12-18: an empty flow crashed cv2.undistortPoints
        K = np.array([[633.0, 0, 320], [0, 634, 240], [0, 0, 1]])
        self.assertEqual(Hm._rays(np.zeros((0, 2)), K, np.zeros(5), np.eye(3)).shape, (0, 3))


class RefinePoseTest(unittest.TestCase):
    def setUp(self):
        rs = np.random.default_rng(1)
        n = 800
        self.X = np.c_[rs.uniform(0.5, 4, n), rs.uniform(-1.5, 1.5, n), rs.uniform(-0.5, 0.0, n)]
        self.pose_a = cam_pose(*imu_pose(0, 0, 0))
        self.pose_b = cam_pose(*imu_pose(0.1, 0.004, 1.0))
        ua, za = project(self.X, self.pose_a)
        ub, zb = project(self.X, self.pose_b)
        keep = (za > 0) & (zb > 0) & (ua[:, 0] > 0) & (ua[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480)
        self.ua, self.ub = ua[keep], ub[keep]

    def test_recovers_rotation_error(self):
        pb, Rb = self.pose_b
        Rbad = Rb @ cv2.Rodrigues(np.radians([0.3, -0.2, 0.1]).reshape(3, 1))[0]
        pb2, Rb2, q = Hm.refine_pose(self.ua, self.ub, *self.pose_a, pb, Rbad, K, D)
        err = np.degrees(np.linalg.norm(cv2.Rodrigues(Rb2.T @ Rb)[0]))
        self.assertLess(err, 0.01)
        self.assertLess(np.linalg.norm(pb2 - pb), 1e-3)

    def test_recovers_direction_error(self):
        pb, Rb = self.pose_b
        pa = self.pose_a[0]
        L = np.linalg.norm(pb - pa)
        pbad = pa + (pb - pa) + np.array([0, 0.012, 0.004])      # ~7 deg off, nearly the same length
        pbad = pa + (pbad - pa) / np.linalg.norm(pbad - pa) * L
        pb2, Rb2, q = Hm.refine_pose(self.ua, self.ub, *self.pose_a, pbad, Rb, K, D)
        self.assertLess(np.linalg.norm(pb2 - pb), 2e-3)

    def test_too_few_points_left_alone(self):
        pb, Rb = self.pose_b
        pb2, Rb2, q = Hm.refine_pose(self.ua[:10], self.ub[:10], *self.pose_a, pb, Rb, K, D)
        self.assertIs(Rb2, Rb)
        self.assertFalse(q.any())


class GroundSceneTest(unittest.TestCase):
    def test_flat_ground_reads_flat(self):
        rs = np.random.default_rng(2)
        tex = cv2.GaussianBlur(rs.integers(0, 255, (512, 512)).astype(np.uint8), (0, 0), 1.2)
        tex = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX)
        a_imu = imu_pose(0, 0, 0)
        b_imu = imu_pose(0.06, 0.0, 0.5)
        pa, pb = cam_pose(*a_imu), cam_pose(*b_imu)
        ga, gb = render_ground(pa, tex), render_ground(pb, tex)
        P = Hm.points(ga, gb, pa, pb, K, D)
        self.assertTrue(P["good"])
        h, _, plane, how = Hm.heights(P, b_imu[0], b_imu[1], GROUND_Z_B)
        m = (P["sigma_z"] < 0.02) & (P["range_m"] > 0.4) & (P["range_m"] < 2.0)
        self.assertGreater(m.sum(), 200)
        self.assertLess(np.median(np.abs(h[m])), 0.01)
        self.assertLess(np.mean(h[m] > G.OBS_H_M), 0.02)


class TriangulateTest(unittest.TestCase):
    X = np.array([[3.0, 0.2, -0.1]])

    def rays_from(self, centres):
        d = self.X[0] - centres
        return (d / np.linalg.norm(d, axis=1, keepdims=True))[None], centres

    def test_recovers_point_and_more_rays_shrink_sigma(self):
        cs = np.array([[0.12 * k, 0.0, -0.13] for k in range(5)])
        rays, ctr = self.rays_from(cs)
        sig = []
        for n in (2, 3, 5):
            reach = (np.arange(5) < n)[None]
            X, s, sz, nr = MF._triangulate(rays, ctr, reach, K[0, 0])
            np.testing.assert_allclose(X[0], self.X[0], atol=1e-6)
            self.assertEqual(nr[0], n)
            sig.append(s[0])
        self.assertGreater(sig[0], 2 * sig[2])      # nearly along the travel: baseline is everything

    def test_inconsistent_ray_drops_the_point(self):
        cs = np.array([[0.12 * k, 0.0, -0.13] for k in range(3)])
        rays, ctr = self.rays_from(cs)
        rays = rays.copy()
        rays[0, 2] += [0, 0.01, 0]                  # ~6 px off
        rays[0, 2] /= np.linalg.norm(rays[0, 2])
        X, s, sz, nr = MF._triangulate(rays, ctr, np.ones((1, 3), bool), K[0, 0])
        self.assertFalse(np.isfinite(s[0]))
        self.assertEqual(nr[0], 0)


class ChainTest(unittest.TestCase):
    def setUp(self):
        rs = np.random.default_rng(3)
        tex = cv2.GaussianBlur(rs.integers(0, 255, (512, 512)).astype(np.uint8), (0, 0), 1.2)
        self.tex = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX)

    def frames(self, n, step=0.06):
        out = []
        for k in range(n):
            imu = imu_pose(step * k, 0.0, 0.2 * k)
            pose = cam_pose(*imu)
            out.append((float(k) * 0.4, imu, pose, render_ground(pose, self.tex)))
        return out

    def test_flat_ground_over_three_links(self):
        F = self.frames(4)
        C = MF.Chain(max_links=3)
        for (ta, _, pa, ga), (tb, imu_b, pb, gb) in zip(F, F[1:]):
            P = Hm.points(ga, gb, pa, pb, K, D)
            self.assertTrue(P["good"])
            C.add(ta, tb, P, pa)
        self.assertEqual(len(C.links), 3)
        M = C.points(P["px"], pb, K, D)
        self.assertGreater(np.median(M["n_rays"][M["n_rays"] > 0]), 3)    # most points seen in all four frames
        Pm = dict(P, X=M["X"], sigma=M["sigma"], sigma_z=M["sigma_z"], range_m=M["range_m"])
        h, _, plane, how = Hm.heights(Pm, imu_b[0], imu_b[1], GROUND_Z_B)
        m = (M["sigma_z"] < 0.02) & (M["range_m"] > 0.4) & (M["range_m"] < 2.0)
        self.assertGreater(m.sum(), 200)
        self.assertLess(np.median(np.abs(h[m])), 0.01)
        # three times the baseline: points at 1.5-2 m seen in all four frames have
        # about a third of the single pair's sigma_z (0.28 when written)
        far = ((P["range_m"] > 1.5) & (P["range_m"] < 2.0) & np.isfinite(P["sigma_z"]) & (M["n_rays"] == 4))
        self.assertGreater(far.sum(), 20)
        self.assertLess(np.median(M["sigma_z"][far] / P["sigma_z"][far]), 0.45)

    def test_gap_or_refused_pair_restarts_the_chain(self):
        F = self.frames(3)
        C = MF.Chain(max_links=4)
        P = Hm.points(F[0][3], F[1][3], F[0][2], F[1][2], K, D)
        C.add(F[0][0], F[1][0], P, F[0][2])
        C.add(F[0][0] + 5, F[1][0] + 5, P, F[0][2])     # frame A is not the last link's frame B
        self.assertEqual(len(C.links), 1)
        C.add(F[1][0] + 5, F[2][0] + 5, dict(P, good=False), F[1][2])
        self.assertEqual(len(C.links), 0)


class GridTest(unittest.TestCase):
    def pts(self, n, e, h, k=20):
        X = np.tile([n, e, 0.0], (k, 1))
        return X, np.full(k, h), np.full(k, 0.01), np.full(k, 1.0)

    def test_one_pair_is_not_enough(self):
        g = G.ObstacleGrid()
        g.update(*self.pts(1.0, 0.0, 0.2), t=0)
        self.assertEqual([c for c in g.snapshot() if c[2] == 1], [])
        g.update(*self.pts(1.0, 0.0, 0.2), t=1)
        obs = [c for c in g.snapshot() if c[2] == 1]
        self.assertEqual(len(obs), 1)
        self.assertAlmostEqual(obs[0][3], 0.2)

    def test_ground_clears_an_obstacle(self):
        g = G.ObstacleGrid()
        for t in range(3):
            g.update(*self.pts(1.0, 0.0, 0.2), t=t)
        for t in range(3, 12):
            g.update(*self.pts(1.0, 0.0, 0.0), t=t)
        self.assertEqual([c for c in g.snapshot() if c[2] == 1], [])

    def test_tall_points_outweigh_ground_at_an_obstacles_base(self):
        # a pot's cell: a few tall points among more confident ground points
        g = G.ObstacleGrid()
        for t in range(2):
            Xo, ho, so, ro = self.pts(1.0, 0.0, 0.15, k=5)
            Xg, hg, sg, rg = self.pts(1.0, 0.0, 0.0, k=12)
            g.update(np.vstack([Xo, Xg]), np.r_[ho, hg], np.r_[so, sg], np.r_[ro, rg], t=t)
        self.assertEqual(len([c for c in g.snapshot() if c[2] == 1]), 1)

    def test_a_stray_tall_point_doesnt_beat_much_ground(self):
        g = G.ObstacleGrid()
        for t in range(3):
            Xo, ho, so, ro = self.pts(1.0, 0.0, 0.15, k=1)
            Xg, hg, sg, rg = self.pts(1.0, 0.0, 0.0, k=20)
            g.update(np.vstack([Xo, Xg]), np.r_[ho, hg], np.r_[so, sg], np.r_[ro, rg], t=t)
        self.assertEqual([c for c in g.snapshot() if c[2] == 1], [])

    def test_vague_points_dont_vote(self):
        g = G.ObstacleGrid()
        X, h, s, r = self.pts(1.0, 0.0, 0.3)
        for t in range(3):
            g.update(X, h, np.full(len(h), 0.2), r, t)
        self.assertEqual(g.snapshot(), [])

    def test_ground_only_pairs_make_no_obstacles(self):
        g = G.ObstacleGrid()
        for t in range(3):
            g.update(*self.pts(1.0, 0.0, 0.2), t=t, ground_only=True)
            g.update(*self.pts(1.5, 0.0, 0.0), t=t, ground_only=True)
        cells = g.snapshot()
        self.assertEqual([c[2] for c in cells], [0])  # the ground still counts...
        self.assertAlmostEqual(cells[0][0], 1.5, delta=G.CELL_M)   # ...the obstacle doesn't

    def test_far_points_dont_vote(self):
        g = G.ObstacleGrid()
        X, h, s, r = self.pts(3.0, 0.0, 0.2)
        for t in range(3):
            g.update(X, h, s, np.full(len(h), 3.0), t)
        self.assertEqual(g.snapshot(), [])

    def test_prune_keeps_a_metre_behind(self):
        g = G.ObstacleGrid()
        for n in (-2.0, -1.0, 1.0, 3.9, 5.0):
            g.update(*self.pts(n, 0.0, 0.2), t=0)
        g.prune(np.zeros(3), 0.0)                    # facing north
        kept = sorted(round(c[0], 1) for c in [((i + 0.5) * G.CELL_M, 0) for (i, j) in g.cells])
        self.assertEqual(kept, [-1.0, 1.0, 3.9])


if __name__ == "__main__":
    unittest.main()
