"""Synthetic check of localise.pose_covariance: known landmarks seen from a
known pose with noisy pixels (and noisy landmarks); re-solve the pose many
times. The covariance must be honest: mean NEES ~6 for the 6-D pose."""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from localise import pose_covariance  # noqa: E402

F = 633.0
R_NC = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)   # camera looking north: x east, y down, z north


def rot_err(R_Cn_est, R_Cn):
    """Small rotation of the camera in the map frame: R_nC_est = (I + [e]x) R_nC."""
    dR = R_Cn_est.T @ R_Cn
    return cv2.Rodrigues(dR)[0].ravel()


def nees(trials=300, px=1.0, lm_sd=0.0, seed=2, use_lm_cov=False, n=150):
    rng = np.random.default_rng(seed)
    X = np.c_[rng.uniform(3, 15, n), rng.uniform(-5, 5, n), rng.uniform(-2.5, 0.4, n)]
    p = np.array([0.2, -0.1, -0.3])
    R_Cn = R_NC.T
    out = []
    for _ in range(trials):
        Xm = X + rng.normal(0, lm_sd, X.shape)          # the map's (wrong) landmark positions
        xc = (X - p) @ R_Cn.T
        xn = xc[:, :2] / xc[:, 2:] + rng.normal(0, px / F, (n, 2))
        rvec0 = cv2.Rodrigues(R_Cn)[0]
        tvec0 = -R_Cn @ p
        ok, rvec, tvec = cv2.solvePnP(Xm, xn, np.eye(3), None, rvec0, tvec0, True, cv2.SOLVEPNP_ITERATIVE)
        R_est = cv2.Rodrigues(rvec)[0]
        p_est = -R_est.T @ tvec.ravel()
        X_cov = np.broadcast_to(lm_sd ** 2 * np.eye(3), (n, 3, 3)) if use_lm_cov else None
        cov, _ = pose_covariance(Xm, xn, R_est, p_est, F, X_cov, px_sigma=px if use_lm_cov else None)
        e = np.r_[p_est - p, rot_err(R_est, R_Cn)]
        out.append(e @ np.linalg.solve(cov, e))
    return float(np.mean(out))


class PoseCovarianceTestCase(unittest.TestCase):
    def test_pixel_noise_alone_is_honest(self):
        self.assertTrue(4.8 < nees() < 7.2)

    def test_landmark_noise_with_map_covariance_is_honest(self):
        self.assertTrue(4.8 < nees(lm_sd=0.03, use_lm_cov=True) < 7.2)

    def test_heading_is_the_down_rotation(self):
        # a pure heading error of the camera (rotation about map down) must show up in dtheta[2]
        R_Cn = R_NC.T
        a = np.radians(0.5)
        Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
        e = rot_err((Rz @ R_Cn.T).T, R_Cn)
        self.assertAlmostEqual(e[2], a, places=6)
        self.assertLess(abs(e[0]) + abs(e[1]), 1e-9)


if __name__ == "__main__":
    unittest.main()
