"""How often a map re-finds one physical spot: of the keyframes whose view
contains it, how many observe it. The spot is given as a landmark of a
reference map (e.g. the wall light, grid1_orb-f20_tgmgm landmark 4903), so it can be
compared across maps whose landmark numbers differ.

Counts a keyframe as "in view" when the spot projects inside the image
(INS pose), in front of the camera and within MAX_RANGE_M. It can't see
occlusion, so the in-view count is an upper bound - but it's the same
upper bound for every map of the same keyframes.

Usage: coverage.py <ref_map> <landmark> <map> [<map> ...] [--radius M]   (map folders)
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

MAX_RANGE_M = 40.0
W, H = 640, 480


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ref")
    ap.add_argument("landmark", type=int)
    ap.add_argument("maps", nargs="+")
    ap.add_argument("--radius", type=float, default=0.15, help="landmarks this close to the spot count as it (m)")
    a = ap.parse_args()
    K, D = common.load_cal(0.5)
    X = np.load(common.map_dir(a.ref) / "map.npz")["points"][a.landmark]
    for path in a.maps:
        m = np.load(common.map_dir(path) / "map.npz")
        R_nC, C = m["kf_R_nC"], m["kf_p_cam"]
        Xc = np.einsum("kji,kj->ki", R_nC, X - C)          # spot in each camera's axes
        rng = np.linalg.norm(Xc, axis=1)
        front = common.in_view_cone(Xc, common.view_limits(K, D, W, H)) & (rng < MAX_RANGE_M)
        uv = np.full((len(C), 2), -1.0)
        uv[front] = cv2.projectPoints(Xc[front], np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
        in_view = front & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
        near = np.where(np.linalg.norm(m["points"] - X, axis=1) < a.radius)[0]
        seen_by = np.isin(m["obs_landmark"], near)
        kf_seen = np.unique(m["obs_kf"][seen_by])
        hit = np.isin(np.where(in_view)[0], kf_seen).sum()
        n_obs = np.bincount(m["obs_landmark"][seen_by], minlength=len(m["points"]))[near]
        print(f"{common.map_dir(path).name}: {len(near)} landmarks within {100 * a.radius:.0f} cm "
              f"(obs {sorted(n_obs.tolist(), reverse=True)}); seen in {hit} of {in_view.sum()} in-view keyframes "
              f"({100 * hit / max(1, in_view.sum()):.0f}%)")


if __name__ == "__main__":
    main()
