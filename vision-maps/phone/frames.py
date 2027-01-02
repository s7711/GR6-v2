"""Stage 1: pictures for the phone map, from a walk folder.

Every frame of each video is decoded and scored with phonelib.sharpness
(catches motion smear in one direction, e.g. mid-turn), and the sharpest
frame of each WINDOW_S window is kept, 1280 wide:
images/v<video>/<video>_<window>.jpg. Stills (<walk>/stills/*.jpg, placed
in the map) are shrunk to 1280 on the long side: images/stills/. GPS
stills (<walk>/gps-stills/) are NOT put in the map; anchor.py locates them.

Writes <ws>/frames.json: per kept frame its time, sharpness, sharpness
relative to the video's median and whether it counts as blurred
(phonelib.BLURRED_BELOW), plus per-video counts.

    ~/venv-torch/bin/python frames.py <walk_dir> <ws> [--window 0.5]
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import phonelib  # noqa: E402

WIDTH = 1280


def video_frames(path, window_s):
    cap = cv2.VideoCapture(str(path))              # OpenCV applies the video's rotation tag
    if not cap.isOpened():
        raise SystemExit(f"cannot open {path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    times, scores, i = [], [], 0
    while True:
        ok = cap.grab()
        if not ok:
            break
        ok, img = cap.retrieve()
        if not ok:
            break
        times.append(i / fps)
        scores.append(phonelib.sharpness(img)[0])
        i += 1
    cap.release()
    return fps, times, scores


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("walk")
    ap.add_argument("ws")
    ap.add_argument("--window", type=float, default=0.5, help="seconds per kept frame")
    a = ap.parse_args()
    walk, ws = Path(a.walk), Path(a.ws)
    (ws / "images").mkdir(parents=True, exist_ok=True)
    report = {"window_s": a.window, "videos": {}, "frames": []}
    for v in sorted(list(walk.glob("*.mp4")) + list(walk.glob("*.MP4"))):
        tag = v.stem
        out = ws / "images" / f"v{tag}"
        out.mkdir(exist_ok=True)
        fps, times, scores = video_frames(v, a.window)
        picks = phonelib.pick_windows(times, scores, a.window)
        want = {i: k for k, i in picks}
        med = float(np.median([scores[i] for _, i in picks]))
        cap = cv2.VideoCapture(str(v))
        i = 0
        while want:
            ok = cap.grab()
            if not ok:
                break
            if i in want:
                ok, img = cap.retrieve()
                k = want.pop(i)
                img = cv2.resize(img, (WIDTH, round(img.shape[0] * WIDTH / img.shape[1])), interpolation=cv2.INTER_AREA)
                name = f"v{tag}/{tag}_{k:04d}.jpg"
                cv2.imwrite(str(ws / "images" / name), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
                rel = scores[i] / med
                report["frames"].append({"name": name, "t": round(times[i], 3), "sharpness": round(scores[i], 3),
                                         "rel": round(rel, 3), "blurred": rel < phonelib.BLURRED_BELOW})
            i += 1
        cap.release()
        nb = sum(f["blurred"] for f in report["frames"] if f["name"].startswith(f"v{tag}/"))
        report["videos"][tag] = {"fps": fps, "decoded": len(times), "kept": len(picks), "blurred": nb,
                                 "median_sharpness": round(med, 3)}
        print(f"{tag}: {len(times)} frames decoded at {fps:.1f} fps, {len(picks)} kept, {nb} still blurred", flush=True)
    stills = sorted(p for p in (walk / "stills").glob("*") if p.suffix.lower() in (".jpg", ".jpeg")) \
        if (walk / "stills").exists() else []
    if stills:
        (ws / "images" / "stills").mkdir(exist_ok=True)
    for p in stills:
        img = cv2.imread(str(p))                    # EXIF orientation applied
        s = WIDTH / max(img.shape[:2])
        img = cv2.resize(img, (round(img.shape[1] * s), round(img.shape[0] * s)), interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(ws / "images" / "stills" / (p.stem + ".jpg")), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    report["stills"] = len(stills)
    (ws / "frames.json").write_text(json.dumps(report, indent=1))
    print(f"stills: {len(stills)}", flush=True)


if __name__ == "__main__":
    main()
