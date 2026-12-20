"""A vision map as a background image layer (viewer's Map page - see
viewer/viewer-prd.md "Map layers"), as the 2026-12-20 birdseye pictures:
each 10 cm cell coloured by the map's landmarks' height above the local
ground (the ground is from the keyframes: camera height CAM_H_M above it):

    red     >= 2 landmarks 8-60 cm up (things the robot would hit)
    orange  >= 2 landmarks 0.6-3 m up (walls, hedges, cars)
    grey    landmarks on flat ground (+-4 cm): mapped, nothing standing up

Only landmarks with sigma < 5 cm and within 6 m of a keyframe count.
Transparent elsewhere. Written to data/layers/map-<name>/ with its lat/lon
bounds (this machine's map origin, common.ned_origin()).

    python3 vision-maps/map_layer.py                # every map not yet drawn (except grid* experiments)
    python3 vision-maps/map_layer.py <map> [--force]
"""

import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import common  # noqa: E402
from shared.layers import Layer  # noqa: E402

CELL_M = 0.10
CAM_H_M = 0.135               # camera above the ground (obstacle-geometry data)
MAX_SIGMA_M = 0.05
NEAR_M = 6.0                  # landmarks further than this from every keyframe are left out
MIN_PER_CELL = 2
COLOURS_BGRA = {"flat": (209, 209, 209, 150), "tall": (38, 166, 255, 230), "low": (13, 13, 217, 255)}


def default_maps():
    return sorted(d.name for d in common.MAPS.iterdir()
                  if d.name.endswith("_sfm") and not d.name.startswith("grid") and (d / "map.npz").exists())


def layer_dir(name):
    return HERE / "data" / "layers" / f"map-{name}"


def render(name):
    from scipy.spatial import cKDTree
    z = np.load(common.map_dir(name) / "map.npz", allow_pickle=True)
    P, sig, kf = z["points"], z["sigma_max"], z["kf_p_cam"]
    ground_d = kf[:, 2] + CAM_H_M                  # NED down of the ground under each keyframe
    dist, idx = cKDTree(kf[:, :2]).query(P[:, :2], k=min(8, len(kf)))
    if dist.ndim == 1:
        dist, idx = dist[:, None], idx[:, None]
    h = np.median(ground_d[idx], axis=1) - P[:, 2]   # height above the local ground, up +
    use = (sig < MAX_SIGMA_M) & (dist[:, 0] < NEAR_M)
    lo = kf[:, :2].min(0) - NEAR_M
    hi = kf[:, :2].max(0) + NEAR_M
    nn, ne = np.ceil((hi - lo) / CELL_M).astype(int)
    img = np.zeros((nn, ne, 4), np.uint8)           # row 0 = south for now; flipped below
    for cls, m in (("flat", use & (np.abs(h) <= 0.04)), ("tall", use & (h >= 0.6) & (h < 3.0)),
                   ("low", use & (h > 0.08) & (h < 0.6))):
        ij = np.floor((P[m, :2] - lo) / CELL_M).astype(int)
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < nn) & (ij[:, 1] >= 0) & (ij[:, 1] < ne)
        count = np.zeros((nn, ne), int)
        np.add.at(count, (ij[ok, 0], ij[ok, 1]), 1)
        img[count >= (1 if cls == "flat" else MIN_PER_CELL)] = COLOURS_BGRA[cls]
    img = img[::-1]                                  # north up
    lat0, lon0 = common.ned_origin()
    s_lat, w_lon, _ = common.ned_to_geodetic(np.array([lo[0], lo[1], 0.0]), lat0, lon0)
    n_lat, e_lon, _ = common.ned_to_geodetic(np.array([lo[0] + nn * CELL_M, lo[1] + ne * CELL_M, 0.0]), lat0, lon0)
    bounds = {"north": math.degrees(n_lat), "south": math.degrees(s_lat),
              "east": math.degrees(e_lon), "west": math.degrees(w_lon)}
    d = layer_dir(name)
    d.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(d / "map.png.tmp.png"), img)
    (d / "map.png.tmp.png").replace(d / "map.png")
    Layer(HERE / "data", f"map-{name}", title=f"Map {name}", kind="image", image="map.png", bounds=bounds, timeless=True)
    return img.shape, bounds


def render_missing(names=None, force=False):
    for name in names or default_maps():
        if not force and (layer_dir(name) / "map.png").exists():
            continue
        shape, _ = render(name)
        print(f"{name}: {shape[1]} x {shape[0]} px", flush=True)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    render_missing(args or None, force="--force" in sys.argv)
