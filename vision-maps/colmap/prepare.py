"""Prepare a COLMAP workspace from an orb_map tracks folder's keyframes:
images (red/blue fixed for old recordings), the camera's calibration in
COLMAP's terms, and the list of image pairs to match.

The INS chooses which pairs are worth matching (close in time, or near
each other from another pass, facing similar ways) - COLMAP only ever
tries those. It doesn't influence the poses COLMAP solves.

Usage: prepare.py <tracks_map> <workspace>
  <tracks_map>: map folder made by tracks.py (its keyframes are used)
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

NEXT_SAME = 15            # pair each keyframe with this many following ones
NEAR_OTHER = 15           # ... and this many nearest from other passes
OTHER_PASS_S = 20.0
NEAR_MAX_M = 4.0
NEAR_MAX_HDG = 60.0


def camera_params(scale=1.0):
    """FULL_OPENCV: fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6. COLMAP
    puts the centre of the top-left pixel at (0.5, 0.5), OpenCV at (0, 0).
    scale: of the 640x480 recorded frames (0.5: 320x240)."""
    K, D = common.load_cal(0.5 * scale)
    d = list(D.ravel()) + [0.0] * (8 - D.size)
    return [K[0, 0], K[1, 1], K[0, 2] + 0.5, K[1, 2] + 0.5] + d[:8]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tracks_map")
    ap.add_argument("workspace")
    ap.add_argument("--scale", type=float, default=1.0,
                    help="shrink the keyframes by this (0.5: 320x240, to test a lower resolution; 2026-12-26)")
    a = ap.parse_args()
    z = np.load(common.map_dir(a.tracks_map) / "tracks.npz")
    ws = Path(a.workspace)
    (ws / "images").mkdir(parents=True, exist_ok=True)
    n = len(z["kf_rec"])
    names = [f"kf{k:04d}.jpg" for k in range(n)]
    for k in range(n):
        dst = ws / "images" / names[k]
        if dst.exists():
            continue
        src = common.RECORDINGS / str(z["kf_rec"][k]) / str(z["kf_file"][k])
        if a.scale != 1.0:
            img = cv2.imread(str(src))
            if common.rb_swapped(str(z["kf_rec"][k])):
                img = img[:, :, ::-1]
            img = cv2.resize(img, None, fx=a.scale, fy=a.scale, interpolation=cv2.INTER_AREA)
            cv2.imwrite(str(dst), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        elif common.rb_swapped(str(z["kf_rec"][k])):
            cv2.imwrite(str(dst), cv2.imread(str(src))[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
        else:
            dst.write_bytes(src.read_bytes())

    C, R, t, rec = z["kf_p_cam"], z["kf_R_nC"], z["kf_gps_s"], z["kf_rec"]
    fwd = R[:, :, 2]                                       # camera z axis in NED
    hdg = np.degrees(np.arctan2(fwd[:, 1], fwd[:, 0]))
    pairs = set()
    for i in range(n):
        same = [j for j in range(i + 1, n) if rec[j] == rec[i] and t[j] - t[i] < OTHER_PASS_S][:NEXT_SAME]
        pairs.update((i, j) for j in same)
        other = (rec != rec[i]) | (np.abs(t - t[i]) >= OTHER_PASS_S)
        dh = np.abs((hdg - hdg[i] + 180) % 360 - 180)
        dist = np.linalg.norm(C - C[i], axis=1)
        cand = np.where(other & (dist < NEAR_MAX_M) & (dh < NEAR_MAX_HDG))[0]
        for j in cand[np.argsort(dist[cand])][:NEAR_OTHER]:
            pairs.add((min(i, j), max(i, j)))
    (ws / "pairs.txt").write_text("".join(f"{names[i]} {names[j]}\n" for i, j in sorted(pairs)))
    (ws / "camera.txt").write_text(",".join(f"{v:.9g}" for v in camera_params(a.scale)))
    (ws / "keyframes.json").write_text(json.dumps({"source": common.map_dir(a.tracks_map).name, "names": names}))
    print(f"{n} images, {len(pairs)} pairs -> {ws}")


if __name__ == "__main__":
    main()
