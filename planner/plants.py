"""Plant (or bucket) store for the planner - one folder per plant under
planner/data/plants/<id>/ holding plant.yaml, photo.jpg and thumb.jpg. See
planner-prd.md's "Data". Deleted plants move to planner/data/deleted/
rather than vanishing, in case of a slip of the finger.
"""

import math
import re
import shutil
import time
from pathlib import Path

import yaml

AMOUNTS_L = (0.5, 1.0)          # see planner-prd.md "Water and the tank"
_ID = re.compile(r"^[0-9]{6}_[0-9]{6}(_[0-9]+)?$")
EARTH_R_M = 6378137.0


class PlantStore:
    def __init__(self, data_dir: Path):
        self.dir = Path(data_dir) / "plants"
        self.deleted_dir = Path(data_dir) / "deleted"
        self.dir.mkdir(parents=True, exist_ok=True)

    def _path(self, pid: str) -> Path:
        if not _ID.match(pid or ""):
            raise KeyError(pid)
        p = self.dir / pid
        if not (p / "plant.yaml").is_file():
            raise KeyError(pid)
        return p

    def list(self) -> list:
        out = []
        for p in sorted(self.dir.iterdir()):
            f = p / "plant.yaml"
            if p.is_dir() and _ID.match(p.name) and f.is_file():
                out.append(self._load(p))
        return out

    def get(self, pid: str) -> dict:
        return self._load(self._path(pid))

    def photo_path(self, pid: str, kind: str = "photo") -> Path:
        return self._path(pid) / ("thumb.jpg" if kind == "thumb" else "photo.jpg")

    def _load(self, p: Path) -> dict:
        d = yaml.safe_load((p / "plant.yaml").read_text()) or {}
        d["id"] = p.name
        return d

    def _save(self, p: Path, d: dict):
        d = {k: v for k, v in d.items() if k != "id"}
        tmp = p / "plant.yaml.tmp"
        tmp.write_text(yaml.safe_dump(d, sort_keys=False))
        tmp.replace(p / "plant.yaml")

    def create(self, photo: bytes, thumb: bytes, meta: dict, defaults: dict, stand_off_m: float) -> dict:
        pid = time.strftime("%y%m%d_%H%M%S")
        n = 1
        while (self.dir / pid).exists():
            pid = time.strftime("%y%m%d_%H%M%S") + f"_{n}"
            n += 1
        p = self.dir / pid
        p.mkdir()
        (p / "photo.jpg").write_bytes(photo)
        (p / "thumb.jpg").write_bytes(thumb or photo)
        phone = _phone_fix(meta)
        d = {
            "name": str(meta.get("name") or "").strip()[:60] or "Plant",
            "on": True,
            "amount_l": defaults["amount_l"],
            "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "phone": phone,
            "target": estimate_target(phone, stand_off_m),
            "visits": [],
        }
        self._save(p, d)
        return self._load(p)

    def update(self, pid: str, changes: dict) -> dict:
        p = self._path(pid)
        d = self._load(p)
        if "name" in changes:
            d["name"] = str(changes["name"]).strip()[:60] or d["name"]
        if "on" in changes:
            d["on"] = bool(changes["on"])
        if "amount_l" in changes:
            a = float(changes["amount_l"])
            if a not in AMOUNTS_L:
                raise ValueError(f"amount must be one of {AMOUNTS_L}")
            d["amount_l"] = a
        self._save(p, d)
        return self._load(p)

    def add_visit(self, pid: str, visit: dict, photo: bytes = None, found: dict = None) -> dict:
        """Append a visit (outcome, time, notes) and its after photo
        (visits/<stamp>.jpg); `found` - where the robot actually found the
        target - replaces the phone's estimate for the next trip's route."""
        p = self._path(pid)
        d = self._load(p)
        stamp = time.strftime("%y%m%d_%H%M%S")
        v = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), **visit}
        if photo:
            (p / "visits").mkdir(exist_ok=True)
            (p / "visits" / f"{stamp}.jpg").write_bytes(photo)
            v["photo"] = f"{stamp}.jpg"
        d.setdefault("visits", []).append(v)
        if found:
            d["found"] = {**found, "time": v["time"]}
        self._save(p, d)
        return self._load(p)

    def delete(self, pid: str):
        p = self._path(pid)
        self.deleted_dir.mkdir(parents=True, exist_ok=True)
        shutil.move(str(p), str(self.deleted_dir / f"{pid}-{time.strftime('%y%m%d_%H%M%S')}"))


def _num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _phone_fix(meta: dict) -> dict:
    """What the phone told the add-plant page when the photo was taken -
    any of it may be missing (no location permission, no compass)."""
    return {
        "lat": _num(meta.get("lat")),
        "lon": _num(meta.get("lon")),
        "accuracy_m": _num(meta.get("accuracy_m")),
        "heading_deg": _num(meta.get("heading_deg")),
        "time": meta.get("fix_time"),
    }


def estimate_target(phone: dict, stand_off_m: float) -> dict:
    """Target = phone position + stand_off_m along the camera heading, with
    an uncertainty of the phone's accuracy plus a metre (planner-prd.md
    "Add a plant"). No heading: the phone's own position, plus the
    stand-off as extra uncertainty. No position: nothing."""
    lat, lon, acc, hdg = phone["lat"], phone["lon"], phone["accuracy_m"], phone["heading_deg"]
    if lat is None or lon is None:
        return {"lat": None, "lon": None, "sigma_m": None}
    sigma = (acc if acc is not None else 10.0) + 1.0
    if hdg is None:
        return {"lat": lat, "lon": lon, "sigma_m": round(sigma + stand_off_m, 1)}
    n = stand_off_m * math.cos(math.radians(hdg))
    e = stand_off_m * math.sin(math.radians(hdg))
    tlat = lat + math.degrees(n / EARTH_R_M)
    tlon = lon + math.degrees(e / (EARTH_R_M * math.cos(math.radians(lat))))
    return {"lat": tlat, "lon": tlon, "sigma_m": round(sigma, 1)}
