"""Synthetic check of triangulate.py: known points seen by known cameras,
noisy pixels scaled by ORB octave, plus gross outliers. The landmarks
must come back close to the truth, and their covariance must be honest
(NEES mean ~3 for a 3-D position)."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
F = 633.0
R_NC = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)   # camera looking north: x east, y down, z north


def make_tracks(path, outlier_frac, seed=1, T=400, K=12):
    rng = np.random.default_rng(seed)
    pts = np.c_[rng.uniform(4, 12, T), rng.uniform(-4, 4, T), rng.uniform(-2, 0.3, T)]
    cams = np.c_[np.zeros(K), np.linspace(-1, 1, K), np.zeros(K)]
    ot, okf, oxn, ooct = [], [], [], []
    for t in range(T):
        for k in rng.choice(K, 5, replace=False):
            Xc = R_NC.T @ (pts[t] - cams[k])
            o = int(rng.integers(0, 4))
            ot.append(t); okf.append(k); ooct.append(o)
            oxn.append(Xc[:2] / Xc[2] + rng.normal(0, 1.2 ** o / F, 2))
    oxn = np.array(oxn)
    bad = rng.random(len(ot)) < outlier_frac
    oxn[bad] += rng.normal(0, 30 / F, (bad.sum(), 2))
    np.savez(path, obs_track=np.array(ot), obs_kf=np.array(okf), obs_xn=oxn, obs_px=oxn * F,
             obs_octave=np.array(ooct), obs_des=rng.integers(0, 255, (len(ot), 32), dtype=np.uint8),
             kf_R_nC=np.repeat(R_NC[None], K, 0), kf_p_cam=cams, kf_rec=np.array(["a"] * K),
             kf_gps_s=np.zeros(K), F=F)
    return pts


def run(tmp, outlier_frac):
    tracks, out = Path(tmp) / "tracks.npz", Path(tmp) / "map.npz"
    pts = make_tracks(tracks, outlier_frac)
    # triangulate.py takes a map folder (reads its tracks.npz, writes its map.npz)
    subprocess.run([sys.executable, str(HERE / "triangulate.py"), str(Path(tmp).resolve()), "--gate", "3"],
                   check=True, capture_output=True)
    return pts, np.load(out)


class TestTriangulate(unittest.TestCase):
    def test_clean_points_and_honest_covariance(self):
        with tempfile.TemporaryDirectory() as tmp:
            pts, m = run(tmp, 0.0)
            self.assertEqual(len(m["points"]), len(pts))
            err = m["points"] - pts
            self.assertLess(np.median(np.linalg.norm(err, axis=1)), 0.1)
            nees = np.einsum("ni,nij,nj->n", err, np.linalg.inv(m["cov"]), err)
            self.assertAlmostEqual(nees.mean(), 3.0, delta=0.6)

    def test_outliers_removed(self):
        with tempfile.TemporaryDirectory() as tmp:
            pts, m = run(tmp, 0.05)
            self.assertGreater(len(m["points"]), 0.95 * len(pts))
            self.assertLess(np.median(m["obs_err_px"]), 2.0)
            # every kept observation points at a real landmark, and each landmark has >= 3
            self.assertTrue(np.all(np.bincount(m["obs_landmark"]) >= 3))


if __name__ == "__main__":
    unittest.main()
