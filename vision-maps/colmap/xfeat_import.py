"""XFeat features and matches for COLMAP, in place of its own SIFT.

Makes a workspace beside a SIFT one (build.sh ... sift must have run):
the same images, camera and pairs list; the database copied with SIFT's
keypoints and matches removed and XFeat's keypoints put in. Matches of
each listed pair (mutual nearest neighbours, cosine >= MIN_COS, as XFeat's
own matcher) go into the database (and matches_raw.txt, reused if
complete); `colmap matches_importer --match_type pairs` then finds them
there and only does the geometric verification, as for SIFT.

Runs in the torch venv: ~/venv-torch/bin/python -I xfeat_import.py ...
Per-image features are cached in <workspace>/xfeat/ (resumable).

Usage: xfeat_import.py <sift_workspace> <workspace> [--top-k N]
"""
import argparse
import os
import shutil
import sqlite3
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

XFEAT = Path.home() / "xfeat"
MIN_COS = 0.82
CHUNK = 128          # rows of the similarity matrix at a time (memory-bound on the Pi)


def mutual_nn(A, B):
    """Mutual nearest neighbours with cosine >= MIN_COS, in row chunks."""
    v12 = torch.empty(len(A)); m12 = torch.empty(len(A), dtype=torch.long)
    cv = torch.full((len(B),), -2.0); cm = torch.zeros(len(B), dtype=torch.long)
    for k in range(0, len(A), CHUNK):
        s = A[k:k + CHUNK] @ B.T
        v, m = s.max(1); v12[k:k + CHUNK] = v; m12[k:k + CHUNK] = m
        vc, mc = s.max(0); better = vc > cv; cv[better] = vc[better]; cm[better] = mc[better] + k
    q = torch.arange(len(A)); ok = (cm[m12] == q) & (v12 >= MIN_COS)
    return q[ok].numpy(), m12[ok].numpy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sift_ws")
    ap.add_argument("ws")
    ap.add_argument("--top-k", type=int, default=4096)
    ap.add_argument("--threads", type=int, default=4)
    a = ap.parse_args()
    src, ws = Path(a.sift_ws).resolve(), Path(a.ws).resolve()
    (ws / "xfeat").mkdir(parents=True, exist_ok=True)
    if not (ws / "images").exists():
        os.symlink(src / "images", ws / "images")
    for f in ("pairs.txt", "camera.txt", "keyframes.json"):
        shutil.copy(src / f, ws / f)
    torch.set_num_threads(a.threads)
    sys.path.insert(0, str(XFEAT))
    from modules.xfeat import XFeat
    xf = XFeat(top_k=a.top_k)

    db = ws / "database.db"
    con = sqlite3.connect(str(db)) if db.exists() else None
    done = con is not None and con.execute("SELECT count(*) FROM keypoints").fetchone()[0] == \
        con.execute("SELECT count(*) FROM images").fetchone()[0] and \
        con.execute("SELECT count(*) FROM descriptors").fetchone()[0] == 0
    if not done:                      # fresh copy: cameras and images kept, SIFT's features dropped
        if con is not None:
            con.close()
        shutil.copy(src / "database.db", db)
        con = sqlite3.connect(str(db))
        con.execute("PRAGMA journal_mode=OFF")   # a big SIFT database: no rollback copy (disk filled on grid37)
        for t in ("keypoints", "descriptors", "matches", "two_view_geometries"):
            con.execute(f"DELETE FROM {t}")
        con.commit()
        con.execute("VACUUM")                    # shrink to cameras + images
        con.execute("PRAGMA journal_mode=DELETE")
    con.execute("DELETE FROM matches"); con.execute("DELETE FROM two_view_geometries")
    ids = dict(con.execute("SELECT name, image_id FROM images").fetchall())

    feats, t0 = {}, time.time()
    with torch.inference_mode():
        for n, name in enumerate(sorted(ids)):
            cache = ws / "xfeat" / (name + ".npz")
            if cache.exists():
                z = np.load(cache); kp, des = z["kp"], z["des"]
            else:
                out = xf.detectAndCompute(cv2.imread(str(ws / "images" / name)), top_k=a.top_k)[0]
                kp = out["keypoints"].numpy().astype(np.float32)          # OpenCV pixel convention
                des = out["descriptors"].numpy().astype(np.float16)       # unit length, 64
                cache.parent.mkdir(parents=True, exist_ok=True)    # images in sub-folders (camera per folder)
                np.savez(cache, kp=kp, des=des)
            feats[name] = (kp, torch.from_numpy(des.astype(np.float32)))
            k = (kp + 0.5).astype(np.float32)                             # COLMAP: pixel centres at +0.5
            if not done:
                con.execute("INSERT INTO keypoints VALUES (?, ?, ?, ?)", (ids[name], len(k), 2, k.tobytes()))
            if n % 100 == 0:
                print(f"features {n}/{len(ids)}  {time.time() - t0:.0f}s", flush=True)
    con.commit()
    if not done:
        con.execute("VACUUM")
    con.close()
    nk = [len(v[0]) for v in feats.values()]
    print(f"features done: {len(feats)} images, keypoints median {int(np.median(nk))}, {time.time() - t0:.0f}s", flush=True)

    pairs = [l.split() for l in (ws / "pairs.txt").read_text().splitlines() if l.strip()]
    raw = ws / "matches_raw.txt"
    found = read_raw(raw) if raw.exists() else {}
    if all((i, j) in found for i, j in pairs):
        print(f"matches: reusing {raw.name}", flush=True)
    else:
        found, t0 = {}, time.time()
        with open(raw, "w") as f, torch.inference_mode():
            for n, (i, j) in enumerate(pairs):
                q, r = mutual_nn(feats[i][1], feats[j][1])
                found[i, j] = np.stack([q, r], 1)
                f.write(f"{i} {j}\n" + "".join(f"{x} {y}\n" for x, y in zip(q, r)) + "\n")
                if n % 2000 == 0:
                    print(f"matching {n}/{len(pairs)}  {time.time() - t0:.0f}s", flush=True)
        print(f"matching done: {len(pairs)} pairs, {time.time() - t0:.0f}s", flush=True)
    # straight into the database: COLMAP's pairs matcher then finds them there and only
    # verifies them (on all its threads) - the raw importer verifies one pair at a time
    con = sqlite3.connect(str(db))
    con.execute("DELETE FROM matches"); con.execute("DELETE FROM two_view_geometries")
    for i, j in pairs:
        m = found[i, j].astype(np.uint32).reshape(-1, 2)
        a, b = ids[i], ids[j]
        if a > b:
            a, b, m = b, a, m[:, ::-1]
        con.execute("INSERT INTO matches VALUES (?, ?, ?, ?)", (a * 2147483647 + b, len(m), 2, np.ascontiguousarray(m).tobytes()))
    con.commit(); con.close()
    nm = [len(found[p]) for p in map(tuple, pairs)]
    print(f"matches in database: {len(pairs)} pairs, median {int(np.median(nm))} per pair")


def read_raw(path):
    """matches_raw.txt -> {(name1, name2): (n, 2) int array}"""
    out, key, rows = {}, None, []
    for l in path.read_text().splitlines():
        f = l.split()
        if not f:
            if key:
                out[key] = np.array(rows, np.int64).reshape(-1, 2)
            key, rows = None, []
        elif key is None:
            key = (f[0], f[1])
        else:
            rows.append((int(f[0]), int(f[1])))
    if key:
        out[key] = np.array(rows, np.int64).reshape(-1, 2)
    return out

if __name__ == "__main__":
    main()
