"""COLMAP 4 (pycolmap) mapping of an XFeat workspace, optionally with the
INS camera positions as priors in the bundle adjustment.

Reuses an XFeat workspace made by xfeat_import.py with COLMAP 3.x
(its xfeat/ feature cache, matches_raw.txt, pairs.txt, camera.txt and
images), builds a fresh COLMAP 4 database from them, verifies the
matches, and runs the incremental mapper with our calibration held
fixed - as build.sh, but with COLMAP 4. With --prior-sigma S each
keyframe gets its INS camera position (NED, metres: from the tracks
map's tracks.npz, --ins-tracks, whose keyframe k is image kfNNNN.jpg
with NNNN = k as prepare.py names them; or an .npy with one row per
image in name order, --ins-positions) as a prior with
standard deviation S on each axis (robust loss with --prior-robust), so
the map comes out in the INS frame. Ben (2026-12-08): weight it loosely,
or the map would hand the INS its own errors back as vision updates; but
tests 13/14 (2026-12-09) found tight priors (S = 0.02) with --refine-focal
are what remove the forward bias, as the images alone can't tell focal
length from forward position on the grid drives.

Runs where pycolmap has wheels (x86-64 Linux, not the Pi):
  ~/venv-colmap4/bin/python c4_build.py <xfeat_ws> <out_ws> [--prior-sigma S --ins-tracks F] [--prior-robust] [--threads N] [--seed N] [--refine-focal] [--global-mapper]
Normally run by build.sh (MAPPER=colmap4, PRIOR_SIGMA=S), which then
makes the map with to_map.py / triangulate.py.
"""
import argparse
import os
import shutil
import time
from pathlib import Path

import numpy as np
import pycolmap


def read_raw(path):
    """matches_raw.txt (xfeat_import.py) -> {(name1, name2): (n, 2) array}"""
    out, key, rows = {}, None, []
    for l in Path(path).read_text().splitlines():
        f = l.split()
        if not f:
            if key:
                out[key] = np.array(rows, np.uint32).reshape(-1, 2)
            key, rows = None, []
        elif key is None:
            key = (f[0], f[1])
        else:
            rows.append((int(f[0]), int(f[1])))
    if key:
        out[key] = np.array(rows, np.uint32).reshape(-1, 2)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("xfeat_ws")
    ap.add_argument("out_ws")
    ap.add_argument("--prior-sigma", type=float, default=0.0, help="INS position prior, m per axis (0: none)")
    ap.add_argument("--ins-tracks", help="the tracks map's tracks.npz (INS camera positions by keyframe)")
    ap.add_argument("--ins-positions", help="or an .npy, INS camera positions (NED, m), one row per image in name order")
    ap.add_argument("--threads", type=int, default=8)
    ap.add_argument("--prior-robust", action="store_true",
                    help="robust loss on the priors, as in tests 12/14; off by default - with tight priors "
                         "it lets go of them where the map wanders")
    ap.add_argument("--seed", type=int, default=-1, help="mapper random seed (-1: COLMAP's default)")
    ap.add_argument("--refine-focal", action="store_true", help="let bundle adjustment refine the focal length (distortion stays fixed)")
    ap.add_argument("--global-mapper", action="store_true", help="global SfM (GLOMAP) instead of incremental; no priors")
    a = ap.parse_args()
    src, ws = Path(a.xfeat_ws).resolve(), Path(a.out_ws).resolve()
    ws.mkdir(parents=True, exist_ok=True)
    if not (ws / "images").exists():
        os.symlink((src / "images").resolve(), ws / "images")
    for f in ("pairs.txt", "camera.txt", "keyframes.json"):
        shutil.copy(src / f, ws / f)
    db_path = ws / "database.db"
    if db_path.exists():
        db_path.unlink()
    t0 = time.time()

    pycolmap.Database.open(db_path).close()          # import_images wants it to exist
    opts = pycolmap.ImageReaderOptions()
    opts.camera_model = "FULL_OPENCV"
    opts.camera_params = (ws / "camera.txt").read_text().strip()
    pycolmap.import_images(db_path, ws / "images", pycolmap.CameraMode.SINGLE, options=opts)
    db = pycolmap.Database.open(db_path)
    images = {im.name: im for im in db.read_all_images()}
    names = sorted(images)
    for name in names:
        kp = np.load(src / "xfeat" / (name + ".npz"))["kp"].astype(np.float32) + 0.5   # COLMAP pixel centres
        db.write_keypoints(images[name].image_id, kp)
    raw = read_raw(src / "matches_raw.txt")
    for (n1, n2), m in raw.items():
        db.write_matches(images[n1].image_id, images[n2].image_id, m)
    print(f"database: {len(names)} images, {len(raw)} matched pairs ({time.time() - t0:.0f}s)", flush=True)

    if a.prior_sigma > 0:
        if a.ins_tracks:
            kf_p = np.load(a.ins_tracks)["kf_p_cam"]
            P = np.array([kf_p[int(n[2:6])] for n in names])
        else:
            P = np.load(a.ins_positions)
        if len(P) != len(names):
            raise SystemExit(f"{len(P)} INS positions for {len(names)} images")
        cov = np.eye(3) * a.prior_sigma ** 2
        for name, p in zip(names, P):
            pr = pycolmap.PosePrior()
            pr.corr_data_id = images[name].data_id
            pr.position = p.astype(np.float64)
            pr.position_covariance = cov
            pr.coordinate_system = pycolmap.PosePriorCoordinateSystem.CARTESIAN
            db.write_pose_prior(pr)
        print(f"pose priors: {db.num_pose_priors()} (sigma {a.prior_sigma} m per axis)", flush=True)
    db.close()

    t1 = time.time()
    pycolmap.verify_matches(db_path, ws / "pairs.txt")
    print(f"verified ({time.time() - t1:.0f}s)", flush=True)

    t2 = time.time()
    sparse = ws / "sparse"
    shutil.rmtree(sparse, ignore_errors=True)
    sparse.mkdir()
    if a.global_mapper:
        if a.prior_sigma > 0:
            raise SystemExit("--global-mapper takes no priors")
        go = pycolmap.GlobalPipelineOptions()
        go.num_threads = a.threads
        go.random_seed = a.seed
        ba = go.mapper.bundle_adjustment
        for k in ("refine_focal_length", "refine_principal_point", "refine_extra_params"):
            if hasattr(ba, k):
                setattr(ba, k, a.refine_focal and k == "refine_focal_length")
        print("global BA options:", {k: getattr(ba, k) for k in dir(ba) if k.startswith("refine_")}, flush=True)
        recs = pycolmap.global_mapping(db_path, ws / "images", sparse, go)
    else:
        recs = None
    mo = pycolmap.IncrementalPipelineOptions()
    mo.num_threads = a.threads
    mo.random_seed = a.seed
    mo.ba_refine_focal_length = a.refine_focal
    mo.ba_refine_principal_point = False
    mo.ba_refine_extra_params = False
    mo.use_prior_position = a.prior_sigma > 0
    mo.use_robust_loss_on_prior_position = a.prior_robust
    if recs is None:
        recs = pycolmap.incremental_mapping(db_path, ws / "images", sparse, mo)
    for i, rec in recs.items():
        d = sparse / str(i)
        d.mkdir(exist_ok=True)
        rec.write_text(d)
        print(f"model {i}: {rec.num_reg_images()} images, {rec.num_points3D()} points", flush=True)
        for c in rec.cameras.values():
            print(f"model {i} camera: {list(c.params)}", flush=True)
    print(f"mapper {time.time() - t2:.0f}s; total {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
