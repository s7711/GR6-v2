"""Stage 3: structure from motion, as agreed 2027-01-01 - GLOMAP first,
COLMAP's incremental mapper only if GLOMAP can't be trusted.

1. A COLMAP 4 database from the workspace (one camera per image folder,
   SIMPLE_RADIAL; a lens from walk.json "lens" if given, else focal =
   0.8 x width), XFeat keypoints and matches (features.py), geometric
   verification. A trimmed copy keeps only same-video pairs within 8
   frames, long-range pairs with >= 250 inliers and still pairs with >= 50
   (phonelib.keep_pair).
2. GLOMAP run A: all pairs, min_num_matches 50 (the setting that made
   GLOMAP work on the pool walk). GLOMAP run B: the trimmed pairs. A is
   trusted if it places >= 95 % of the images, its step lengths along each
   video are even (no stretch collapsed onto a line), and A and B agree
   (phonelib.judge) - two differently-built global solves landing on the
   same cameras is the evidence.
3. Otherwise the incremental mapper on the trimmed pairs (slow: ~2.5 h
   for ~1200 frames on 8 cores; the full pair list took ~5 h).

Writes <ws>/sfm/{A,B,C}/ models, <ws>/sfm.json (timings, checks, which
model was chosen) and <ws>/model.npz (the chosen model's largest
reconstruction as plain arrays, for anchor.py and to_map.py, which run
without pycolmap).

    ~/venv-colmap4/bin/python sfm.py <ws> [--walk-json F] [--threads 7] [--force-fallback]
x86-64 only (pycolmap 4 has no ARM wheels).
"""
import argparse
import json
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import pycolmap

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "colmap"))
import phonelib  # noqa: E402
from c4_build import read_raw  # noqa: E402

FOCAL_FACTOR = 0.8


def build_db(ws, lens, threads):
    db_path = ws / "sfm" / "database.db"
    if db_path.exists():
        return db_path
    db_path.parent.mkdir(parents=True, exist_ok=True)
    tmp = db_path.with_suffix(".part")
    tmp.unlink(missing_ok=True)
    t0 = time.time()
    pycolmap.Database.open(tmp).close()
    opts = pycolmap.ImageReaderOptions()
    opts.camera_model = "SIMPLE_RADIAL"
    opts.default_focal_length_factor = FOCAL_FACTOR
    pycolmap.import_images(tmp, ws / "images", pycolmap.CameraMode.PER_FOLDER, options=opts)
    db = pycolmap.Database.open(tmp)
    images = {im.name: im for im in db.read_all_images()}
    if lens:
        cam_of_folder = {n.split("/")[0]: im.camera_id for n, im in images.items()}
        for folder, params in lens.items():
            if folder in cam_of_folder:
                cam = db.read_camera(cam_of_folder[folder])
                cam.params = np.asarray(params, np.float64)
                cam.has_prior_focal_length = True
                db.update_camera(cam)
                print(f"lens for {folder}: {list(params)}", flush=True)
    for name, im in images.items():
        kp = np.load(ws / "xfeat" / (name + ".npz"))["kp"].astype(np.float32) + 0.5   # COLMAP pixel centres
        db.write_keypoints(im.image_id, kp)
    raw = read_raw(ws / "matches_raw.txt")
    for (n1, n2), m in raw.items():
        db.write_matches(images[n1].image_id, images[n2].image_id, m)
    db.close()
    print(f"database: {len(images)} images, {len(raw)} matched pairs ({time.time() - t0:.0f}s)", flush=True)
    t1 = time.time()
    pycolmap.verify_matches(tmp, ws / "pairs.txt")
    db = pycolmap.Database.open(tmp)
    print(f"verified: {db.num_verified_image_pairs()} pairs ({time.time() - t1:.0f}s)", flush=True)
    db.close()
    tmp.replace(db_path)
    return db_path


def trimmed_db(db_path):
    out = db_path.with_name("database_trimmed.db")
    if out.exists():
        return out
    tmp = out.with_suffix(".part")
    shutil.copy(db_path, tmp)
    db = pycolmap.Database.open(tmp)
    name = {im.image_id: im.name for im in db.read_all_images()}
    pids, ninl = db.read_two_view_geometry_num_inliers()
    kept = dropped = 0
    for pid, n in zip(pids, ninl):
        a, b = pycolmap.pair_id_to_image_pair(pid)
        if phonelib.keep_pair(name[a], name[b], n):
            kept += n > 0
        else:
            db.delete_two_view_geometry(a, b)
            dropped += 1
    db.close()
    tmp.replace(out)
    print(f"trimmed: {kept} pairs kept, {dropped} dropped", flush=True)
    return out


def largest(recs):
    return max(recs.values(), key=lambda r: r.num_reg_images()) if recs else None


def run_global(db_path, ws, tag, threads, **opts):
    out = ws / "sfm" / tag
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    db = out / "database.db"                    # each run on its own copy
    shutil.copy(db_path, db)
    o = pycolmap.GlobalPipelineOptions()
    o.num_threads = threads
    o.random_seed = 1
    o.mapper.random_seed = 1
    for k, v in opts.items():
        setattr(o, k, v)
    t = time.time()
    rec = largest(pycolmap.global_mapping(db, ws / "images", out, o))
    db.unlink()
    return rec, time.time() - t


def run_incremental(db_path, ws, tag, threads):
    out = ws / "sfm" / tag
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    db = out / "database.db"
    shutil.copy(db_path, db)
    o = pycolmap.IncrementalPipelineOptions()
    o.num_threads = threads
    t = time.time()
    rec = largest(pycolmap.incremental_mapping(db, ws / "images", out, o))
    db.unlink()
    return rec, time.time() - t


def centres(rec):
    return {im.name: im.projection_center() for im in rec.images.values()} if rec else {}


def summary(rec, secs):
    if rec is None:
        return {"registered": 0, "secs": round(secs)}
    return {"registered": rec.num_reg_images(), "points": rec.num_points3D(),
            "reproj_px": round(rec.compute_mean_reprojection_error(), 3), "secs": round(secs)}


def export(rec, path):
    """The model as arrays: images (name, R_cw, t_cw, camera params, size),
    points (xyz, rgb, error) and every observation (point, image, keypoint
    index in the image's XFeat cache, pixel). Misplaced images
    (phonelib.misplaced) are left out, and points then seen fewer than
    twice. Returns the names left out."""
    bad = set(phonelib.misplaced(centres(rec)))
    ims = sorted((im for im in rec.images.values() if im.name not in bad), key=lambda im: im.name)
    idx = {im.image_id: k for k, im in enumerate(ims)}
    R, t, K, wh = [], [], [], []
    for im in ims:
        T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
        R.append(T.rotation.matrix())
        t.append(T.translation)
        cam = rec.cameras[im.camera_id]
        K.append(list(cam.params[:4]))
        wh.append((cam.width, cam.height))
    pids = sorted(p for p in rec.points3D
                  if sum(el.image_id in idx for el in rec.points3D[p].track.elements) >= 2)
    X = np.array([rec.points3D[p].xyz for p in pids])
    rgb = np.array([rec.points3D[p].color for p in pids], np.uint8)
    err = np.array([rec.points3D[p].error for p in pids], np.float32)
    ol, oi, ok, oxy = [], [], [], []
    for li, pid in enumerate(pids):
        for el in rec.points3D[pid].track.elements:
            if el.image_id not in idx:
                continue
            im = rec.images[el.image_id]
            ol.append(li)
            oi.append(idx[el.image_id])
            ok.append(el.point2D_idx)
            oxy.append(im.points2D[el.point2D_idx].xy)
    np.savez(path, names=np.array([im.name for im in ims]), R_cw=np.array(R), t_cw=np.array(t),
             cam=np.array(K, np.float64), wh=np.array(wh), points=X, rgb=rgb, err=err,
             obs_point=np.array(ol, np.int64), obs_image=np.array(oi, np.int64),
             obs_kp=np.array(ok, np.int64), obs_xy=np.array(oxy, np.float32))
    return sorted(bad)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ws")
    ap.add_argument("--walk-json")
    ap.add_argument("--threads", type=int, default=7)
    ap.add_argument("--force-fallback", action="store_true", help="skip GLOMAP, go straight to the incremental mapper")
    ap.add_argument("--only", nargs="*", help="incremental fallback on these images only (testing)")
    ap.add_argument("--export-only", action="store_true", help="re-export the chosen model (sfm.json) to model.npz")
    a = ap.parse_args()
    ws = Path(a.ws)
    if a.export_only:
        rep = json.loads((ws / "sfm.json").read_text())
        rec = largest({int(d.name): pycolmap.Reconstruction(d) for d in (ws / "sfm" / rep["chosen"]).iterdir()
                       if d.is_dir() and d.name.isdigit()})
        rep["left_out"] = export(rec, ws / "model.npz")
        (ws / "sfm.json").write_text(json.dumps(rep, indent=1))
        print("left out:", rep["left_out"], flush=True)
        return
    cfg = json.loads(Path(a.walk_json).read_text()) if a.walk_json else {}
    db_path = build_db(ws, cfg.get("lens"), a.threads)
    tdb = trimmed_db(db_path)
    n_images = len(list((ws / "images").rglob("*.jpg")))
    rep = {"images": n_images, "runs": {}}
    chosen = None
    if not a.force_fallback:
        A, sa = run_global(db_path, ws, "A", a.threads, min_num_matches=50)
        rep["runs"]["A"] = {"what": "GLOMAP, all pairs, min_num_matches 50", **summary(A, sa)}
        print("A:", rep["runs"]["A"], flush=True)
        B, sb = run_global(tdb, ws, "B", a.threads)
        rep["runs"]["B"] = {"what": "GLOMAP, trimmed pairs", **summary(B, sb)}
        print("B:", rep["runs"]["B"], flush=True)
        ok, checks = phonelib.judge(n_images, centres(A), centres(B))
        rep["checks_A"] = checks
        print("checks on A:", json.dumps(checks), flush=True)
        if ok:
            chosen, rec = "A", A
    if chosen is None:
        if a.only:
            sub = tdb.with_name("database_subset.db")
            shutil.copy(tdb, sub)
            db = pycolmap.Database.open(sub)
            keep = set(a.only)
            for pid in db.read_two_view_geometry_num_inliers()[0]:
                i, j = pycolmap.pair_id_to_image_pair(pid)
                if db.read_image(i).name not in keep or db.read_image(j).name not in keep:
                    db.delete_two_view_geometry(i, j)
            db.close()
            tdb, n_images = sub, len(keep)
        print("falling back to the incremental mapper on the trimmed pairs", flush=True)
        C, sc = run_incremental(tdb, ws, "C", a.threads)
        rep["runs"]["C"] = {"what": "incremental mapper, trimmed pairs" + (" (subset)" if a.only else ""), **summary(C, sc)}
        ok, checks = phonelib.judge(n_images, centres(C))
        rep["checks_C"] = checks
        print("C:", rep["runs"]["C"], "checks:", json.dumps(checks), flush=True)
        chosen, rec = "C", C
    rep["chosen"] = chosen
    if rec is not None:
        rep["left_out"] = export(rec, ws / "model.npz")
        print("left out (misplaced):", rep["left_out"], flush=True)
    (ws / "sfm.json").write_text(json.dumps(rep, indent=1))
    print(f"chosen: {chosen}", flush=True)


if __name__ == "__main__":
    main()
