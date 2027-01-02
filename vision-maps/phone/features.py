"""Stage 2: XFeat features and matches for the phone map.

Pairs from phonelib.make_pairs (neighbours within each video, a coarse
all-vs-all over every 3rd frame, stills with everything); features cached
per image in <ws>/xfeat/<name>.npz (kp, des float16), the same layout and
matcher (mutual nearest neighbours, cosine >= MIN_COS) as
colmap/xfeat_import.py. Matches go to <ws>/matches_raw.txt (that file's
format), which sfm.py loads into a COLMAP 4 database. Resumable: cached
features are reused, a complete matches_raw.txt is kept.

    ~/venv-torch/bin/python features.py <ws> [--top-k 2048] [--threads 6]
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "colmap"))
import phonelib  # noqa: E402
from xfeat_import import XFEAT, mutual_nn, read_raw  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ws")
    ap.add_argument("--top-k", type=int, default=2048)
    ap.add_argument("--threads", type=int, default=6)
    a = ap.parse_args()
    ws = Path(a.ws)
    names = sorted(str(p.relative_to(ws / "images")) for p in (ws / "images").rglob("*.jpg"))
    pairs = phonelib.make_pairs(names)
    (ws / "pairs.txt").write_text("".join(f"{i} {j}\n" for i, j in pairs))
    print(f"{len(names)} images, {len(pairs)} pairs", flush=True)

    torch.set_num_threads(a.threads)
    sys.path.insert(0, str(XFEAT))
    from modules.xfeat import XFeat
    xf = XFeat(top_k=a.top_k)
    feats, t0 = {}, time.time()
    with torch.inference_mode():
        for n, name in enumerate(names):
            cache = ws / "xfeat" / (name + ".npz")
            if cache.exists():
                z = np.load(cache)
                kp, des = z["kp"], z["des"]
            else:
                out = xf.detectAndCompute(cv2.imread(str(ws / "images" / name)), top_k=a.top_k)[0]
                kp = out["keypoints"].numpy().astype(np.float32)
                des = out["descriptors"].numpy().astype(np.float16)
                cache.parent.mkdir(parents=True, exist_ok=True)
                np.savez(cache, kp=kp, des=des)
            feats[name] = torch.from_numpy(des.astype(np.float32))
            if n % 200 == 0:
                print(f"features {n}/{len(names)}  {time.time() - t0:.0f}s", flush=True)
    print(f"features done, {time.time() - t0:.0f}s", flush=True)

    raw = ws / "matches_raw.txt"
    if raw.exists():
        found = read_raw(raw)
        if all(p in found for p in pairs):
            print("matches: reusing matches_raw.txt", flush=True)
            return
    t0 = time.time()
    tmp = raw.with_suffix(".part")
    with open(tmp, "w") as f, torch.inference_mode():
        for n, (i, j) in enumerate(pairs):
            q, r = mutual_nn(feats[i], feats[j])
            f.write(f"{i} {j}\n" + "".join(f"{x} {y}\n" for x, y in zip(q, r)) + "\n")
            if n % 5000 == 0:
                print(f"matching {n}/{len(pairs)}  {time.time() - t0:.0f}s", flush=True)
    tmp.replace(raw)
    print(f"matching done: {len(pairs)} pairs, {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
