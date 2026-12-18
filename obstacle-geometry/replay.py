"""Run the obstacle grid over a recording, frame pair by frame pair, and
write picture(s): the newer frame with its points coloured by height,
beside the grid around the robot (heading up).

  python replay.py REC_DIR OUT_DIR [--cal calibration.yaml] [--every N] [--start I] [--stop I] [--gap G]

REC_DIR is a recorder folder (frames.jsonl + frames/). Pictures go to
OUT_DIR/<index>.jpg every N pairs; a summary line per picture is printed.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "vision-maps"))
import common  # noqa: E402
import grid as G  # noqa: E402
import height as Hm  # noqa: E402

GROUND_Z_B = Hm.GROUND_Z_B
MAP_PX_PER_M = 80
MAP_HALF_M = 3.0


def load_cal(path, scale=0.5):
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    K = fs.getNode("camera_matrix").mat().copy()
    D = fs.getNode("distortion_coefficients").mat().copy()
    K[0, 0] *= scale
    K[1, 1] *= scale
    K[0, 2] = (K[0, 2] + 0.5) * scale - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * scale - 0.5
    return K, D


def imu_pose(nav, lat0, lon0):
    p = np.array([(nav["Lat"] - lat0) * common.R_EARTH,
                  (nav["Lon"] - lon0) * common.R_EARTH * math.cos(lat0), -nav["Alt"]])
    return p, common.coords.hpr_to_dcm(nav["Heading"], nav["Pitch"], nav["Roll"])


def colour(h):
    return (0, 190, 0) if h < G.FREE_H_M else (0, 220, 220) if h < G.OBS_H_M else (0, 0, 255)


def draw_map(grid, p, heading):
    S = int(2 * MAP_HALF_M * MAP_PX_PER_M)
    img = np.full((S, S, 3), 40, np.uint8)
    h = math.radians(heading)
    ch, sh = math.cos(h), math.sin(h)
    cs = max(1, int(G.CELL_M * MAP_PX_PER_M))
    # robot at (S/2, S*0.7), heading up
    ox, oy = S // 2, int(S * 0.7)
    for n, e, st, hm in grid.snapshot():
        dn, de = n - p[0], e - p[1]
        fwd, right = dn * ch + de * sh, -dn * sh + de * ch
        x, y = int(ox + right * MAP_PX_PER_M), int(oy - fwd * MAP_PX_PER_M)
        if 0 <= x < S and 0 <= y < S:
            img[max(0, y - cs // 2):y + cs - cs // 2, max(0, x - cs // 2):x + cs - cs // 2] = (0, 0, 230) if st else (0, 110, 0)
    for r in (1, 2, 3):
        cv2.circle(img, (ox, oy), r * MAP_PX_PER_M, (90, 90, 90), 1)
    cv2.rectangle(img, (ox - 17, oy - 12), (ox + 17, oy + 20), (255, 255, 255), 1)   # ~0.42 x 0.4 m
    cv2.line(img, (ox, oy), (ox, oy - 25), (255, 255, 255), 2)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("out")
    ap.add_argument("--cal", default=str(HERE.parent / "camera/data/calibration.yaml"))
    ap.add_argument("--every", type=int, default=20)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--stop", type=int, default=None)
    ap.add_argument("--gap", type=int, default=1)
    a = ap.parse_args()
    rec, out = Path(a.rec), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = [json.loads(line) for line in (rec / "frames.jsonl").read_text().splitlines() if line.strip()]
    rows = [r for r in rows if r.get("nav")]
    K, D = load_cal(a.cal)
    lat0, lon0 = rows[0]["nav"]["Lat"], rows[0]["nav"]["Lon"]
    grid = G.ObstacleGrid()
    stop = min(a.stop or len(rows), len(rows)) - a.gap
    times = []
    for i in range(a.start, stop):
        ra, rb = rows[i], rows[i + a.gap]
        pa = common.camera_pose(ra["nav"], lat0, lon0)
        pb = common.camera_pose(rb["nav"], lat0, lon0)
        p_imu, C_nb = imu_pose(rb["nav"], lat0, lon0)
        if rb["gps_s"] - ra["gps_s"] > 1.5:
            grid.clear()
            continue
        if np.linalg.norm(pb[0] - pa[0]) < 0.04:
            continue
        ga = cv2.imread(str(rec / ra["file"]), cv2.IMREAD_GRAYSCALE)
        gb = cv2.imread(str(rec / rb["file"]), cv2.IMREAD_GRAYSCALE)
        t0 = time.perf_counter()
        P = Hm.points(ga, gb, pa, pb, K, D)
        h, _, plane, how = Hm.heights(P, p_imu, C_nb, GROUND_Z_B)
        if P["good"]:
            n_obs, n_free = grid.update(P["X"], h, P["sigma_z"], P["range_m"], rb["gps_s"], ground_only=(how == "robot"))
        else:
            n_obs = n_free = 0
            how = "pair refused (fit %.2f)" % P["fit"][1]
        grid.prune(p_imu, rb["nav"]["Heading"])
        times.append(time.perf_counter() - t0)
        if (i - a.start) % a.every == 0:
            img = cv2.cvtColor(gb, cv2.COLOR_GRAY2BGR)
            for (u, v), hh, s, r in zip(P["px"], h, P["sigma_z"], P["range_m"]):
                if s < G.MAX_SIGMA_M and G.MIN_RANGE_M < r < G.MAX_RANGE_M:
                    cv2.circle(img, (int(u), int(v)), 2, colour(hh), -1)
            m = draw_map(grid, p_imu, rb["nav"]["Heading"])
            m = cv2.resize(m, (480, 480))
            cv2.putText(img, f"{i} {how} obs {n_obs} free {n_free}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.imwrite(str(out / f"{i:05d}.jpg"), np.hstack([img, m]))
            print(i, how, "omega", np.round(P["omega_deg"], 2), "obs", n_obs, "free", n_free, "cells", len(grid.cells), f"{1000 * np.mean(times[-a.every:]):.0f} ms")
    print(f"pairs {len(times)}, median {1000 * np.median(times):.0f} ms")


if __name__ == "__main__":
    main()
