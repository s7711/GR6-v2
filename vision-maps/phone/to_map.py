"""Stage 5: the anchored phone model as a vision map folder + viewer layer.

Map folder <maps>/<name>/ (same layout as the 2026-12-30/31 phone maps):
map.npz (points, sigma_max, observations, keyframe poses, a lens per
keyframe: kf_K / kf_D, as the pictures are served 640 wide), colours.npy,
info.json (how it was made, with each stage's numbers), frames/ (the
pictures). kf_rec is "phone-walk-<walk>" (the vision-maps page shows
those pictures in their own colours).

Viewer layer: map_layer.render on a minimal copy whose keyframe heights
are moved to the robot camera's height above the ground (map_layer
assumes robot keyframes), written to <layers_root>/data/layers/map-<name>/.

    ~/venv-torch/bin/python to_map.py <ws> <walk_dir> <name> [--maps DIR] [--layers-root DIR] [--created ISO]
Not usable for live localisation (phone lens, no INS).
"""
import argparse
import datetime
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import common  # noqa: E402
import map_layer  # noqa: E402
from anchor import ROBOT_CAM_H_M  # noqa: E402

SERVE_W, PORTRAIT_H = 640, 480


def serve_scale(w, h):
    """Served picture: landscape -> 640 wide; portrait -> 480 high, centred in 640 x 480."""
    if w >= h:
        return SERVE_W / w, 0.0
    s = PORTRAIT_H / h
    return s, (SERVE_W - w * s) / 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ws")
    ap.add_argument("walk")
    ap.add_argument("name")
    ap.add_argument("--maps", default=str(common.MAPS))
    ap.add_argument("--layers-root", default=str(HERE.parent), help="layer goes to <this>/data/layers/map-<name>")
    ap.add_argument("--created", help="info.json 'created' (the vision-maps page's default map is the newest)")
    a = ap.parse_args()
    ws, walk = Path(a.ws), Path(a.walk)
    z = np.load(ws / "model.npz")
    an = json.loads((ws / "anchor.json").read_text())
    s, R, t = an["s"], np.array(an["R"]), np.array(an["t"])
    names = [str(n) for n in z["names"]]
    Rcw, tcw, cam, wh = z["R_cw"], z["t_cw"], z["cam"], z["wh"]
    kf_R = np.einsum("ij,nkj->nik", R, Rcw)                          # R_nC = R R_cw^T
    kf_p = np.einsum("nji,nj->ni", Rcw, -tcw) @ (s * R).T + t
    P = z["points"] @ (s * R).T + t
    err = z["err"].astype(np.float64)
    ol, oi, oxy = z["obs_point"], z["obs_image"], z["obs_xy"].astype(np.float32)
    sc = np.zeros(len(names))
    off = np.zeros(len(names))
    kf_K, kf_D = [], []
    for k in range(len(names)):
        f, cx, cy, k1 = cam[k]
        sc[k], off[k] = serve_scale(*wh[k])
        kf_K.append([[f * sc[k], 0, cx * sc[k] + off[k]], [0, f * sc[k], cy * sc[k]], [0, 0, 1]])
        d = np.zeros((1, 8))
        d[0, 0] = k1
        kf_D.append(d)
    kf_K, kf_D = np.array(kf_K), np.array(kf_D)
    obs_px = oxy * sc[oi][:, None]
    obs_px[:, 0] += off[oi]
    o = np.argsort(ol, kind="stable")
    ol, oi, obs_px = ol[o], oi[o], obs_px[o]
    n_obs = np.bincount(ol, minlength=len(P))
    starts = np.searchsorted(ol, np.arange(len(P) + 1))
    tri, dist = np.zeros(len(P)), np.zeros(len(P))
    for i in range(len(P)):
        ks = oi[starts[i]:starts[i + 1]][:12]
        if len(ks) == 0:
            continue
        v = P[i] - kf_p[ks]
        d = np.linalg.norm(v, axis=1)
        u = v / d[:, None]
        dist[i] = d.mean()
        if len(ks) > 1:
            tri[i] = np.degrees(np.arccos(np.clip((u @ u.T).min(), -1, 1)))
    f_full = np.median(cam[:, 0])
    sigma = dist * err / f_full / np.maximum(np.sin(np.radians(tri)), 0.05)
    sigma[n_obs < 2] = 9.0
    vid = next((k for k, n in enumerate(names) if "/" in n and not n.startswith("stills/")), 0)

    out = Path(a.maps) / a.name
    shutil.rmtree(out, ignore_errors=True)
    (out / "frames").mkdir(parents=True)
    rec = f"phone-walk-{walk.name}"
    np.savez(out / "map.npz", points=P, sigma_max=sigma, n_obs=n_obs, tri_angle=tri, reproj=err,
             obs_landmark=ol, obs_kf=oi, obs_px=obs_px, obs_octave=np.zeros(len(ol), np.int64),
             obs_err_px=err[ol].astype(np.float32), kf_R_nC=kf_R, kf_p_cam=kf_p,
             kf_rec=np.array([rec] * len(names)), kf_gps_s=np.arange(len(names), dtype=np.float64),
             kf_file=np.array(names), K=kf_K[vid], D=kf_D[vid], kf_K=kf_K, kf_D=kf_D)
    np.save(out / "colours.npy", z["rgb"])
    for k, n in enumerate(names):
        img = cv2.imread(str(ws / "images" / n))
        h, w = img.shape[:2]
        img = cv2.resize(img, (round(w * sc[k]), round(h * sc[k])), interpolation=cv2.INTER_AREA)
        if off[k] > 0:
            b = np.zeros((PORTRAIT_H, SERVE_W, 3), np.uint8)
            x0 = int(round(off[k]))
            b[:, x0:x0 + img.shape[1]] = img[:PORTRAIT_H, :SERVE_W - x0]
            img = b
        p = out / "frames" / n
        p.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(p), img, [cv2.IMWRITE_JPEG_QUALITY, 88])

    cfg = json.loads((walk / "walk.json").read_text())
    fr = json.loads((ws / "frames.json").read_text()) if (ws / "frames.json").exists() else {}
    sfm = json.loads((ws / "sfm.json").read_text())
    now = datetime.datetime.now().isoformat(timespec="seconds")
    info = {"name": a.name, "created": a.created or now,
            "comment": cfg.get("comment", f"Phone walk {walk.name}") +
            f" Built by vision-maps/phone (model {sfm['chosen']}: " + sfm["runs"][sfm["chosen"]]["what"] +
            f"; anchored by {an['mode']}). Not usable for live localisation (phone lens, no INS).",
            "steps": [{"map": a.name, "time": now, "script": "vision-maps/phone/build.sh",
                       "settings": {"detector": "xfeat", "mapper": "pycolmap " + sfm["runs"][sfm["chosen"]]["what"],
                                    "anchor": an["mode"], "frame_window_s": fr.get("window_s")},
                       "summary": {"images": len(names), "points": int(len(P)), "reproj_px_mean": float(err.mean()),
                                   "frames": fr.get("videos"), "sfm": sfm, "anchor": an["stats"],
                                   "sigma_lt_5cm": int((sigma < 0.05).sum())}}]}
    (out / "info.json").write_text(json.dumps(info, indent=1, default=float))

    # viewer layer: keyframes moved to where a robot camera would be (ground + 0.135 m)
    if an["ground"]["kind"] == "robot_map":
        rk = np.load(common.map_dir(an["ground"]["map"]) / "map.npz")["kf_p_cam"]
        from scipy.spatial import cKDTree
        j = cKDTree(rk[:, :2]).query(kf_p[:, :2])[1]
        layer_d = rk[j, 2]                                          # robot camera height there
    else:
        layer_d = kf_p[:, 2] + an["ground"]["cam_height_m"] - ROBOT_CAM_H_M
    tmp = ws / "layer_map"
    tmp.mkdir(exist_ok=True)
    np.savez(tmp / "map.npz", points=P, sigma_max=sigma, kf_p_cam=np.c_[kf_p[:, :2], layer_d])
    orig = common.map_dir
    common.map_dir = lambda n: tmp if n == a.name else orig(n)
    map_layer.HERE = Path(a.layers_root)
    shape, _ = map_layer.render(a.name)
    common.map_dir = orig
    print(f"map {out}: {len(names)} keyframes, {len(P)} points ({int((sigma < 0.05).sum())} with sigma < 5 cm); "
          f"layer {map_layer.layer_dir(a.name)} {shape[1]} x {shape[0]} px", flush=True)
    print("extent N %.1f..%.1f  E %.1f..%.1f" % (kf_p[:, 0].min(), kf_p[:, 0].max(), kf_p[:, 1].min(), kf_p[:, 1].max()))


if __name__ == "__main__":
    main()
