"""COLMAP model -> our map format, and COLMAP's cameras vs the INS.

1. Reads the largest model in <workspace>/sparse/ (TXT form).
2. Aligns COLMAP's camera centres to the INS camera positions with a
   similarity (scale, rotation, offset; least squares, then again without
   outliers). COLMAP solved the poses from the images alone, so what's
   left after the alignment is the disagreement between vision and INS:
   saved as ins_vs_colmap.json/.png and summarised in info.json.
3. Writes <map>/tracks.npz with COLMAP's aligned poses and its
   observations, then (run triangulate.py on it) a map the viewer shows.
   The INS poses are kept beside them (kf_p_ins, kf_R_ins).

Usage: to_map.py <tracks_map> <workspace> <map> [--detector sift|xfeat]
"""
import argparse
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

OUTLIER_M = 0.5


def quat_to_R(qw, qx, qy, qz):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def read_model(d):
    images = {}
    lines = [l for l in (d / "images.txt").read_text().splitlines() if not l.startswith("#")]
    for head, pts in zip(lines[0::2], lines[1::2]):
        f = head.split()
        iid, q, t, name = int(f[0]), list(map(float, f[1:5])), np.array(list(map(float, f[5:8]))), f[9]
        p = np.array(pts.split(), float).reshape(-1, 3) if pts.strip() else np.zeros((0, 3))
        images[iid] = {"name": name, "R_cw": quat_to_R(*q), "t": t, "xy": p[:, :2], "p3d": p[:, 2].astype(np.int64)}
    points = {}
    for l in (d / "points3D.txt").read_text().splitlines():
        if l.startswith("#") or not l.strip():
            continue
        f = l.split()
        tr = np.array(f[8:], np.int64).reshape(-1, 2)
        points[int(f[0])] = {"X": np.array(list(map(float, f[1:4]))), "err": float(f[7]), "track": tr}
    return images, points


def umeyama(src, dst):
    """s, R, t minimising |dst - (s R src + t)|."""
    ms, md = src.mean(0), dst.mean(0)
    a, b = src - ms, dst - md
    U, S, Vt = np.linalg.svd(b.T @ a / len(src))
    E = np.eye(3); E[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ E @ Vt
    s = np.trace(np.diag(S) @ E) / (a ** 2).sum(1).mean()
    return s, R, md - s * R @ ms


def keypoint_scales(db, image_ids):
    """SIFT scale (pixels) of every keypoint, from COLMAP's database."""
    con = sqlite3.connect(str(db))
    out = {}
    for iid, rows, cols, data in con.execute("SELECT image_id, rows, cols, data FROM keypoints"):
        if iid in image_ids and data is not None:
            k = np.frombuffer(data, np.float32).reshape(rows, cols)
            out[iid] = np.sqrt(np.abs(k[:, 2] * k[:, 5] - k[:, 3] * k[:, 4])) if cols >= 6 else np.full(rows, 2.0)
    con.close()
    return out


def plot(t, ins, vis, err, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 7))
    ax[0].plot(ins[:, 1], ins[:, 0], "-", lw=0.8, color="0.6", label="INS")
    ax[0].plot(vis[:, 1], vis[:, 0], ".", ms=2, color="tab:blue", label="COLMAP (aligned)")
    ax[0].set_aspect("equal"); ax[0].set_xlabel("east (m)"); ax[0].set_ylabel("north (m)"); ax[0].legend()
    ax[0].set_title("camera positions")
    for i, lab in enumerate(("north", "east", "down")):
        ax[1].plot(t, 100 * err[:, i], ".", ms=2, label=lab)
    ax[1].set_ylim(-30, 30); ax[1].grid(True); ax[1].legend()
    ax[1].set_xlabel("seconds from start"); ax[1].set_ylabel("COLMAP - INS (cm)")
    ax[1].set_title("COLMAP camera minus INS camera, after a best-fit similarity")
    fig.tight_layout(); fig.savefig(path, dpi=80)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tracks_map")
    ap.add_argument("workspace")
    ap.add_argument("map")
    ap.add_argument("--detector", default="sift")
    ap.add_argument("--colmap", default="3.8", help="COLMAP version that built the model (for the map's comment)")
    a = ap.parse_args()
    ws = Path(a.workspace)
    z = np.load(common.map_dir(a.tracks_map) / "tracks.npz")
    models = sorted((p for p in (ws / "sparse").iterdir() if (p / "images.txt").exists()),
                    key=lambda p: sum(1 for l in (p / "images.txt").read_text().splitlines() if not l.startswith("#")))
    images, points = read_model(models[-1])
    print(f"{len(models)} model(s); using {models[-1].name}: {len(images)} images, {len(points)} points")
    # the model's lens: the calibration, or refined by the bundle adjustment (c4_build.py --refine-focal);
    # saved with the map, and triangulate.py / localise.py / the viewer use it
    cam = [l.split() for l in (models[-1] / "cameras.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
    if len(cam) != 1 or cam[0][1] != "FULL_OPENCV":
        raise SystemExit(f"expected one FULL_OPENCV camera, got {[c[1] for c in cam]}")
    K, D = common.colmap_lens(list(map(float, cam[0][4:])))
    K0, _ = common.load_cal(0.5)
    print(f"lens: fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} (calibration {K0[0, 0]:.2f} {K0[1, 1]:.2f}), "
          f"cx {K[0, 2]:.2f} cy {K[1, 2]:.2f}")

    # registered keyframes, in keyframe order
    reg = sorted(images, key=lambda i: images[i]["name"])
    kf_of = {i: int(images[i]["name"][2:6]) for i in reg}
    kfs = np.array([kf_of[i] for i in reg])
    Cw = np.array([-images[i]["R_cw"].T @ images[i]["t"] for i in reg])
    C_ins, R_ins = z["kf_p_cam"][kfs], z["kf_R_nC"][kfs]

    s, R, t = umeyama(Cw, C_ins)
    for _ in range(3):
        res = np.linalg.norm(C_ins - (s * Cw @ R.T + t), axis=1)
        inl = res < max(OUTLIER_M, 5 * np.median(res))
        s, R, t = umeyama(Cw[inl], C_ins[inl])
    C_v = s * Cw @ R.T + t
    R_v = np.array([R @ images[i]["R_cw"].T for i in reg])          # camera -> NED
    err = C_v - C_ins
    hz = np.hypot(err[:, 0], err[:, 1])
    # attitude difference in NED axes (small angles), heading = about down
    dang = np.array([np.degrees([(r[2, 1] - r[1, 2]) / 2, (r[0, 2] - r[2, 0]) / 2, (r[1, 0] - r[0, 1]) / 2])
                     for r in (R_v[k] @ R_ins[k].T for k in range(len(reg)))])
    summ = {
        "images": int(len(z["kf_rec"])), "registered": len(reg), "models": len(models), "points": len(points),
        "reproj_px_mean": float(np.mean([p["err"] for p in points.values()])),
        "lens_fx_fy": [round(float(K[0, 0]), 3), round(float(K[1, 1]), 3)],
        "scale_m_per_unit": float(s), "alignment_outliers": int((~inl).sum()),
        "horizontal_diff_cm": {"median": 100 * float(np.median(hz[inl])), "p90": 100 * float(np.percentile(hz[inl], 90)),
                               "max": 100 * float(hz[inl].max())},
        "vertical_diff_cm": {"median": 100 * float(np.median(np.abs(err[inl, 2]))), "p90": 100 * float(np.percentile(np.abs(err[inl, 2]), 90))},
        "heading_diff_deg": {"median": float(np.median(dang[inl, 2])), "iqr": float(np.subtract(*np.percentile(dang[inl, 2], [75, 25]))),
                             "p95_abs": float(np.percentile(np.abs(dang[inl, 2] - np.median(dang[inl, 2])), 95))},
        "roll_pitch_diff_deg_iqr": [float(np.subtract(*np.percentile(dang[inl, i], [75, 25]))) for i in (0, 1)],
    }
    print(json.dumps(summ, indent=1))

    out = common.map_dir(a.map)
    out.mkdir(parents=True, exist_ok=True)
    gps = z["kf_gps_s"][kfs]
    plot(gps - gps[0], C_ins, C_v, err, out / "ins_vs_colmap.png")
    (out / "ins_vs_colmap.json").write_text(json.dumps({
        "kf": kfs.tolist(), "gps_s": gps.tolist(), "colmap_ned": C_v.tolist(), "ins_ned": C_ins.tolist(),
        "att_diff_deg_ned": dang.tolist(), "inlier": inl.tolist()}))

    # observations -> tracks.npz (same format as tracks.py; poses are COLMAP's, aligned)
    scales = keypoint_scales(ws / "database.db", set(reg))
    row_of = {iid: r for r, iid in enumerate(reg)}
    pid_index = {pid: n for n, pid in enumerate(sorted(points))}
    o_t, o_k, o_px, o_sc = [], [], [], []
    for pid, p in points.items():
        for iid, p2 in p["track"]:
            if iid not in row_of:
                continue
            o_t.append(pid_index[pid]); o_k.append(row_of[iid])
            o_px.append(images[iid]["xy"][p2] - 0.5)                  # COLMAP pixel centres -> OpenCV
            o_sc.append(scales.get(iid, np.full(p2 + 1, 2.0))[p2])
    o_px = np.array(o_px, np.float32)
    octave = np.clip(np.round(np.log(np.maximum(np.array(o_sc), 1e-3) / 2.0) / np.log(1.2)), 0, 7).astype(np.int8)
    np.savez_compressed(
        out / "tracks.npz", obs_track=np.array(o_t), obs_kf=np.array(o_k), obs_px=o_px,
        obs_xn=common.normalised(o_px, K, D), obs_octave=octave, obs_des=np.zeros((len(o_t), 32), np.uint8),
        kf_R_nC=R_v, kf_p_cam=C_v, kf_R_ins=R_ins, kf_p_ins=C_ins,
        kf_rec=z["kf_rec"][kfs], kf_gps_s=gps, kf_file=z["kf_file"][kfs],
        kf_orb_scale=np.ones(len(reg)), kf_orb_fast=np.full(len(reg), common.ORB_FAST), F=float(K[0, 0]), K=K, D=D)
    common.record_step(out, "colmap (build.sh + to_map.py)", a, summ, inputs=(a.tracks_map, str(ws)), start=True)
    info = common.read_info(out)
    if not info.get("comment"):
        feat = ("SIFT" if a.detector == "sift" else
                "XFeat features, mutual-nearest matches (cos >= 0.82) verified by COLMAP")
        info["comment"] = (f"COLMAP {a.colmap} pipeline ({feat}, matching of INS-chosen pairs, incremental mapper + bundle "
                           "adjustment), our calibration held fixed. Poses from the images alone, then aligned to the INS "
                           "by a best-fit similarity: the yardstick for the INS. Cameras shown are COLMAP's.")
        common.write_info(out, info)
    print(f"saved {out / 'tracks.npz'}: {len(o_t)} observations of {len(points)} points in {len(reg)} keyframes")


if __name__ == "__main__":
    main()
