"""Give an XFeat map's landmarks XFeat descriptors, so localise.py can
match live frames to it.

COLMAP maps (to_map.py + triangulate.py) keep each landmark's
observations (keyframe, pixel) but no descriptors. Each observation is
one of the XFeat keypoints cached by xfeat_import.py for that keyframe,
so its descriptor is looked up there (nearest cached keypoint, which is
the same point give or take COLMAP's text rounding), and the landmark's
descriptor is the mean of its observations' unit descriptors, made unit
length again. Saved into map.npz as xfeat_des (N x 64, float16), with
the top_k the cache was made with.

Usage: xfeat_landmarks.py <map> <xfeat cache dir> [--top-k N]
  e.g. xfeat_landmarks.py grid1_nilsen-xfeat1024_sfm ../data/colmap/grid1_nilsen-xfeat1024/xfeat --top-k 1024
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402

MAX_PX = 0.05          # an observation further than this from every cached keypoint isn't one of them


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("cache")
    ap.add_argument("--top-k", type=int, required=True, help="top_k the cache was extracted with")
    a = ap.parse_args()
    d = common.map_dir(a.map)
    z = dict(np.load(d / "map.npz"))
    cache = Path(a.cache)
    n_kf = len(z["kf_file"])
    # keyframe rows are COLMAP's images in name order, kf0000.jpg ... (to_map.py); all must be registered
    names = sorted(p.name[:-4] for p in cache.glob("kf*.jpg.npz"))
    if len(names) != n_kf:
        sys.exit(f"{len(names)} cached keyframes but the map has {n_kf}: map built from a subset? not handled")
    L, kf, px = z["obs_landmark"], z["obs_kf"], z["obs_px"]
    obs_des = np.zeros((len(L), 64), np.float32)
    found = np.zeros(len(L), bool)
    for k, name in enumerate(names):
        sel = np.where(kf == k)[0]
        if not len(sel):
            continue
        c = np.load(cache / (name + ".npz"))
        kp, des = c["kp"], c["des"].astype(np.float32)
        dist = np.linalg.norm(px[sel, None, :] - kp[None, :, :], axis=2)
        j = dist.argmin(1)
        ok = dist[np.arange(len(sel)), j] < MAX_PX
        obs_des[sel[ok]] = des[j[ok]]
        found[sel[ok]] = True
    print(f"{found.sum()} of {len(L)} observations matched to cached keypoints ({100 * found.mean():.1f}%)")
    des = np.zeros((len(z["points"]), 64), np.float32)
    np.add.at(des, L[found], obs_des[found])
    norm = np.linalg.norm(des, axis=1, keepdims=True)
    ok = norm[:, 0] > 0
    des[ok] /= norm[ok]
    # how alike a landmark's observations are: mean cosine to the landmark's descriptor
    cos = np.einsum("ij,ij->i", obs_des[found], des[L[found]])
    print(f"landmarks with a descriptor: {ok.sum()} of {len(ok)}; observation-to-landmark cosine median "
          f"{np.median(cos):.3f}, p10 {np.percentile(cos, 10):.3f}")
    z["xfeat_des"] = des.astype(np.float16)
    z["xfeat_top_k"] = np.array(a.top_k)
    np.savez_compressed(d / "map.npz", **z)
    common.record_step(d, "xfeat_landmarks.py", a, {"landmarks_with_descriptor": int(ok.sum()),
                                                    "obs_matched_pct": round(100 * float(found.mean()), 1),
                                                    "obs_cos_median": round(float(np.median(cos)), 3)})


if __name__ == "__main__":
    main()
