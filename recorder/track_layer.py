"""Driven tracks as a map layer (viewer's Map page - see
viewer/viewer-prd.md "Map layers"): one line per recording, from its
frames' nav (the IMU position), thinned to a point every 5 cm.

The recorder appends a recording's line when it writes its summary (just
after the recording ends). To build the layer from recordings made
before that, or rebuild it:

    python3 recorder/track_layer.py            # every recording
    python3 recorder/track_layer.py 261220     # one day
"""

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from shared.layers import Layer  # noqa: E402

STEP_M = 0.05
M_PER_RAD = 6378137.0


def layer(data_dir: Path) -> Layer:
    return Layer(data_dir, "tracks", title="Driven (recordings)", kind="features", color="#198754", order=10)


def track_feature(folder: Path, meta: dict):
    """{"t", "t_end", "line": [[lat, lon], ...], "rec", "jobs"} for one
    recording, or None if it has no positions."""
    frames = folder / "frames.jsonl"
    if not frames.exists():
        return None
    line, last = [], None
    with open(frames) as f:
        for raw in f:
            try:
                nav = json.loads(raw).get("nav") or {}
            except ValueError:
                continue
            lat, lon = nav.get("Lat"), nav.get("Lon")
            if lat is None or lon is None:
                continue
            if last is not None:
                dn = (lat - last[0]) * M_PER_RAD
                de = (lon - last[1]) * M_PER_RAD * math.cos(lat)
                if math.hypot(dn, de) < STEP_M:
                    continue
            last = (lat, lon)
            line.append([round(math.degrees(lat), 8), round(math.degrees(lon), 8)])
    if len(line) < 2:
        return None
    summary = meta.get("summary") or {}
    return {"t": meta.get("start_wall"), "t_end": meta.get("end_wall"), "line": line, "rec": folder.name,
            "jobs": summary.get("jobs") or []}


def backfill(data_dir: Path, day_prefix: str = ""):
    sys.path.insert(0, str(HERE))
    import recording
    lay = layer(data_dir)
    days = {}
    for meta in recording.list_recordings(data_dir / "recordings"):
        name = meta["name"]
        if not name.startswith(day_prefix) or meta.get("end_wall") is None:
            continue
        feat = track_feature(data_dir / "recordings" / name, meta)
        if feat:
            days.setdefault(name[:6], []).append(feat)
    for day, feats in sorted(days.items()):
        lay.write_day(day, feats)
        print(day, len(feats), "recordings")


if __name__ == "__main__":
    backfill(HERE / "data", sys.argv[1] if len(sys.argv) > 1 else "")
