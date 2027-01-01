"""Plant (or bucket) store for the planner - one folder per plant under
planner/data/plants/<id>/ holding plant.yaml, photo.jpg and thumb.jpg. See
planner-prd.md's "Data". Deleted plants move to planner/data/deleted/
rather than vanishing, in case of a slip of the finger.
"""

import json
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
        if "notes" in changes:        # how to tell it apart (neighbours) - Haiku sees them when finding it
            d["notes"] = str(changes["notes"] or "").strip()[:300]
        if "amount_l" in changes:
            a = float(changes["amount_l"])
            if a not in AMOUNTS_L:
                raise ValueError(f"amount must be one of {AMOUNTS_L}")
            d["amount_l"] = a
        self._save(p, d)
        return self._load(p)

    def add_visit(self, pid: str, visit: dict, photo: bytes = None, found: dict = None, use_found: bool = True) -> dict:
        """Append a visit (outcome, time, notes) and its after photo
        (visits/<stamp>.jpg); `found` - where the robot actually found the
        target - replaces the phone's estimate for the next trip's route,
        unless use_found is False (kept in the visit only: the after-photo
        check said it was the wrong plant)."""
        p = self._path(pid)
        d = self._load(p)
        stamp = time.strftime("%y%m%d_%H%M%S")
        v = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), **visit}
        if photo:
            (p / "visits").mkdir(exist_ok=True)
            (p / "visits" / f"{stamp}.jpg").write_bytes(photo)
            v["photo"] = f"{stamp}.jpg"
        if found:
            v["found"] = dict(found)          # every fix kept, for the plant's history
            if use_found:
                d["found"] = {**found, "time": v["time"]}
        d.setdefault("visits", []).append(v)
        self._save(p, d)
        return self._load(p)

    def visit_photo_path(self, pid: str, name: str) -> Path:
        if not _VISIT_PHOTO.match(name):
            raise KeyError(name)
        f = self._path(pid) / "visits" / name
        if not f.is_file():
            raise KeyError(name)
        return f

    def add_survey(self, pid: str, fix: dict, note: str = "") -> dict:
        """An all-round survey's fix (many looks from every side, no
        watering - the 2026-12-29 orbit runs): kept in "surveys" and, being
        the newest fix, made the best guess."""
        p = self._path(pid)
        d = self._load(p)
        s = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), **fix, "note": note}
        d.setdefault("surveys", []).append(s)
        d["found"] = {k: s[k] for k in ("lat", "lon", "sigma_m", "time")}
        self._save(p, d)
        return self._load(p)

    def mark_visit(self, pid: str, index: int, wrong: bool) -> dict:
        """Marks visit `index` as having gone to the wrong plant (or not).
        The best guess ("found") is then the newest fix from a visit that
        isn't wrong; with none, a "found" that came from the wrong visit is
        dropped (the phone's estimate is used again)."""
        p = self._path(pid)
        d = self._load(p)
        visits = d.get("visits") or []
        if not 0 <= index < len(visits):
            raise KeyError(index)
        visits[index]["wrong_plant"] = bool(wrong)
        good = [(v["time"], v["found"]) for v in visits if v.get("found") and not _is_wrong(v)]
        good += [(s["time"], {k: s[k] for k in ("lat", "lon", "sigma_m")}) for s in d.get("surveys") or []]
        good.sort(key=lambda x: x[0])
        if good:
            d["found"] = {**good[-1][1], "time": good[-1][0]}
        elif d.get("found") and any(_is_wrong(v) and v["time"] == d["found"].get("time") for v in visits):
            d.pop("found")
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


_VISIT_PHOTO = re.compile(r"^\d{6}_\d{6}\.jpg$")
_LOOK_STAMP = re.compile(r"^\d{6}_\d{6}$")


def _is_wrong(v):
    return v.get("outcome") == "wrong_plant" or bool(v.get("wrong_plant"))


def history(plant: dict, looks_dir: Path) -> dict:
    """Everything the plant's History page shows: its visits, the robot's
    looks for it (camera frame + Haiku's box), and every position estimate
    - the phone photo's, each look's ground point, each visit's fix and
    park spot - plus the best guess the map uses."""
    pid = plant["id"]
    visits, positions = [], []
    ph, t = plant.get("phone") or {}, plant.get("target") or {}
    if ph.get("lat") is not None:
        positions.append({"kind": "phone", "lat": ph["lat"], "lon": ph["lon"], "sigma_m": ph.get("accuracy_m"),
                          "time": ph.get("time"), "label": "where the phone was"})
    if t.get("lat") is not None:
        positions.append({"kind": "estimate", "lat": t["lat"], "lon": t["lon"], "sigma_m": t.get("sigma_m"),
                          "time": plant.get("created"), "label": f"from the phone photo ({t.get('source', 'phone')})"})
    for i, v in enumerate(plant.get("visits") or []):
        f = v.get("found") or {}
        visits.append({"index": i, "time": v.get("time"), "outcome": v.get("outcome"), "why": v.get("why"),
                       "litres": v.get("litres"), "pumped": v.get("pumped"), "photo": v.get("photo"),
                       "park_heading_deg": v.get("park_heading_deg"), "sigma_m": f.get("sigma_m"),
                       "wrong": _is_wrong(v), "wrong_by": v.get("wrong_by"), "after_check": v.get("after_check")})
        if f.get("lat") is not None:
            positions.append({"kind": "fix", "lat": f["lat"], "lon": f["lon"], "sigma_m": f.get("sigma_m"),
                              "time": v.get("time"), "visit": i, "wrong": _is_wrong(v),
                              "label": "robot's fix" + (" (wrong plant)" if _is_wrong(v) else "")})
        park = v.get("park")
        if park:
            positions.append({"kind": "park", "lat": park[0], "lon": park[1], "heading_deg": v.get("park_heading_deg"),
                              "time": v.get("time"), "visit": i, "label": "where it parked to water"})
    for s in plant.get("surveys") or []:
        positions.append({"kind": "survey", "lat": s["lat"], "lon": s["lon"], "sigma_m": s.get("sigma_m"),
                          "time": s.get("time"), "label": "all-round survey" + (f" ({s['note']})" if s.get("note") else "")})
    looks = []
    for f in sorted(Path(looks_dir).glob("*.json")) if Path(looks_dir).is_dir() else []:
        if not _LOOK_STAMP.match(f.stem):
            continue
        try:
            d = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        if d.get("plant_id") != pid:
            continue
        find, g, nav = d.get("find") or {}, d.get("ground") or {}, d.get("nav") or {}
        stamp = f.stem
        when = time.strftime("%Y-%m-%dT%H:%M:%S", time.strptime(stamp, "%y%m%d_%H%M%S"))
        looks.append({"stamp": stamp, "time": when, "in_view": find.get("in_view"), "box": find.get("box"),
                      "wrong": bool(d.get("wrong")),
                      "frame_size": find.get("frame_size"), "note": find.get("note"),
                      "confidence": find.get("confidence"), "usd": find.get("usd"),
                      "has_frame": (f.with_suffix(".jpg")).is_file() and f.with_suffix(".jpg").stat().st_size > 0})
        if g.get("lat") is not None:
            robot = ([math.degrees(nav["Lat"]), math.degrees(nav["Lon"])]
                     if nav.get("Lat") is not None and nav.get("Lon") is not None else None)
            positions.append({"kind": "look", "lat": g["lat"], "lon": g["lon"], "sigma_m": g.get("sigma_m"),
                              "range_m": g.get("range_m"), "time": when, "stamp": stamp, "robot": robot,
                              "wrong": bool(d.get("wrong")),
                              "label": "one look's estimate" + (" (wrong - not used)" if d.get("wrong") else "")})
    best = plant.get("found") or t
    return {"id": pid, "name": plant.get("name"), "amount_l": plant.get("amount_l"), "visits": visits,
            "looks": looks, "positions": positions,
            "best": ({"lat": best["lat"], "lon": best["lon"], "sigma_m": best.get("sigma_m"),
                      "source": "robot" if plant.get("found") else "phone"} if best.get("lat") is not None else None)}


def mark_look(looks_dir: Path, stamp: str, wrong: bool) -> dict:
    """Marks a saved look as wrong (Haiku boxed something else) or not."""
    if not _LOOK_STAMP.match(stamp):
        raise KeyError(stamp)
    f = Path(looks_dir) / f"{stamp}.json"
    if not f.is_file():
        raise KeyError(stamp)
    d = json.loads(f.read_text())
    d["wrong"] = bool(wrong)
    tmp = f.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(d, indent=1, default=str))
    tmp.replace(f)
    return d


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
