"""GR6-AI's view of the robot and its hands: reads (position, job,
camera frame, obstacle grid, a top-down map picture) and moves (turn,
drive to a point, back up, resume a job), all through the other services'
own APIs - nothing here drives the motors directly, so navigate's guards
(obstacle stop, turn check, stall cutoff, lost/GNSS holds) apply to every
move. Every move is checked against the hard boundary first.

Positions are metres north/east in a local frame centred on the
boundary (Boundary.ne), headings degrees true (0 north, 90 east).
"""
import json
import math
import time
import uuid
from pathlib import Path

import cv2
import numpy as np
import requests

EARTH_R = 6378137.0
MOVE_JOB = "GR6-AI move"         # the job (and path) GR6-AI runs its own moves as
MOVE_SPEED_MPS = 0.2
MOVE_CLEARANCE_M = 0.5
MOVE_TIMEOUT_S = 120
MAX_DRIVE_M = 4.0
MAX_BACK_M = 0.5
BODY_MARGIN_M = 0.30             # robot centre this far inside the boundary (half width 0.234 + a bit)
LEAVE_M = 0.30                   # a move may start this close to an edge (to get out of a tight spot)
HTTP_TIMEOUT_S = 3
FOOTPRINT = {"front": 0.18, "rear": 0.31, "half_width": 0.2335, "axle_back": 0.083}  # from the axle, as navigate


def _ptseg(p, a, b):
    ab = b - a
    t = float(np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1))
    return float(np.linalg.norm(a + t * ab - p))


def _inside(p, poly):
    x, y = p
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c = not c
    return c


def _edge_d(p, poly):
    return min(_ptseg(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


class Boundary:
    """The hard limit: the robot stays inside keep_in and outside every
    keep_out polygon (file: {"keep_in": [[lat, lon], ...], "keep_out":
    [[[lat, lon], ...], ...]}, private - it's this garden)."""

    def __init__(self, data: dict):
        ll = np.asarray(data["keep_in"], float)
        self.lat0, self.lon0 = float(ll[:, 0].mean()), float(ll[:, 1].mean())
        self.keep_in = np.array([self.ne(a, o) for a, o in ll])
        self.keep_out = [np.array([self.ne(a, o) for a, o in poly]) for poly in data.get("keep_out", [])]

    @classmethod
    def load(cls, path: Path):
        return cls(json.loads(Path(path).read_text()))

    def ne(self, lat, lon):
        return np.array([math.radians(lat - self.lat0) * EARTH_R,
                         math.radians(lon - self.lon0) * EARTH_R * math.cos(math.radians(self.lat0))])

    def ll(self, n, e):
        return (self.lat0 + math.degrees(n / EARTH_R),
                self.lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(self.lat0)))))

    def clear_m(self, p):
        """How far p is inside the allowed area (negative: outside)."""
        d = _edge_d(p, self.keep_in) * (1 if _inside(p, self.keep_in) else -1)
        for poly in self.keep_out:
            d = min(d, _edge_d(p, poly) * (-1 if _inside(p, poly) else 1))
        return d

    def check_move(self, a, b):
        """None if moving the robot's centre from a to b keeps it inside
        (BODY_MARGIN_M; the first LEAVE_M may be closer), else why not."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(np.linalg.norm(b - a) / 0.05) + 1)
        for t in np.linspace(0, 1, n):
            p = a + t * (b - a)
            need = BODY_MARGIN_M if np.linalg.norm(p - a) > LEAVE_M else -0.5
            c = self.clear_m(p)
            if c < need:
                where = "outside the boundary" if c < 0 else f"{c:.2f} m from the boundary"
                return (f"refused: that move would take the robot {where} at "
                        f"({p[0]:.2f} N, {p[1]:.2f} E); it must stay {BODY_MARGIN_M:.2f} m inside")
        return None


def bearing_deg(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 360


class Robot:
    def __init__(self, urls: dict, nav_client, drive_client, boundary: Boundary):
        self.urls = urls            # service name -> base URL (jobs, navigate, camera, obstacle-geometry, manager)
        self.nav = nav_client
        self.drive = drive_client
        self.boundary = boundary

    # --- reads ---

    def _get(self, svc, path, **kw):
        return requests.get(self.urls[svc] + path, timeout=kw.pop("timeout", HTTP_TIMEOUT_S), **kw)

    def _post(self, svc, path, body=None, **kw):
        if path.startswith("/control/"):
            body = {**(body or {}), "by": "GR6-AI"}     # who asked, for the event log (shared/events.py)
        return requests.post(self.urls[svc] + path, json=body or {}, timeout=kw.pop("timeout", HTTP_TIMEOUT_S), **kw)

    def pose(self):
        """{"n", "e", "heading_deg", "accuracy_m", "lat", "lon"} or None."""
        payload = self.nav.latest()
        nav, status = payload.get("nav", {}), payload.get("status", {})
        if not all(k in nav for k in ("Lat", "Lon", "Heading")):
            return None
        lat, lon = math.degrees(nav["Lat"]), math.degrees(nav["Lon"])
        n, e = self.boundary.ne(lat, lon)
        na, ea = status.get("NorthAcc"), status.get("EastAcc")
        return {"n": round(float(n), 2), "e": round(float(e), 2), "heading_deg": round(nav["Heading"], 1),
                "accuracy_m": None if na is None or ea is None else round(math.hypot(na, ea), 3),
                "lat": lat, "lon": lon}

    def events(self, day: str):
        """One day's entries from the manager's event log (YYMMDD)."""
        return self._get("manager", "/api/events", params={"day": day}).json().get("entries", [])

    def battery_v(self):
        return self.drive.latest().get("battery_voltage_v")

    def job_status(self):
        return self._get("jobs", "/control/status").json()

    def mission_status(self):
        if "missions" not in self.urls:
            return None
        try:
            return self._get("missions", "/control/status").json()
        except Exception:
            return None

    def job_steps(self, name):
        r = self._get("jobs", "/api/jobs/" + requests.utils.quote(name, safe=""))
        return r.json().get("steps", []) if r.ok else []

    def path_points(self, name):
        r = self._get("navigate", "/api/paths/" + requests.utils.quote(name, safe=""))
        if not r.ok:
            return []
        body = r.json()
        pts = body.get("points", body) if isinstance(body, dict) else body
        return [self.boundary.ne(p["lat"], p["lon"]).tolist() for p in pts]

    def obstacle_stop(self):
        try:
            return self._get("navigate", "/control/obstacle-stop").json()
        except Exception:
            return None

    def grid(self):
        try:
            return self._get("obstacle-geometry", "/api/live/grid").json()
        except Exception:
            return {"robot": None, "cells": []}

    def camera_jpeg(self, timeout_s=5.0):
        """One JPEG from the camera's MJPEG stream, or None."""
        try:
            with self._get("camera", "/camera.mjpg", stream=True, timeout=timeout_s) as r:
                buf, t0 = b"", time.time()
                for chunk in r.iter_content(16384):
                    buf += chunk
                    a = buf.find(b"\xff\xd8")
                    b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                    if b > 0:
                        return buf[a:b + 2]
                    if time.time() - t0 > timeout_s or len(buf) > 4_000_000:
                        return None
        except Exception:
            return None
        return None

    def map_png(self, path_ne=None, half_m=3.0, px=480):
        """Top-down picture, north up, centred on the robot: 1 m grid,
        boundary (white, keep-out shaded), obstacle cells (red) and
        ground (dark green) from obstacle-geometry, the path (cyan), the
        robot's outline (yellow) with its heading. PNG bytes or None."""
        pose = self.pose()
        if pose is None:
            return None
        c = np.array([pose["n"], pose["e"]])
        s = px / (2 * half_m)

        def xy(p):   # (n, e) -> pixel (x right = east, y down = south)
            return (int(round(px / 2 + (p[1] - c[1]) * s)), int(round(px / 2 - (p[0] - c[0]) * s)))
        img = np.full((px, px, 3), 30, np.uint8)
        for poly in self.boundary.keep_out:
            cv2.fillPoly(img, [np.array([xy(p) for p in poly], np.int32)], (40, 40, 90))
        for k in range(int(-half_m) - 1, int(half_m) + 2):
            x = xy(c + [0, k - (c[1] % 1)])[0]
            y = xy(c + [k - (c[0] % 1), 0])[1]
            cv2.line(img, (x, 0), (x, px), (60, 60, 60), 1)
            cv2.line(img, (0, y), (px, y), (60, 60, 60), 1)
        g = self.grid()
        cell = (g.get("cell_cm") or 5) / 100.0
        for dn, de, st, _ in g.get("cells", []):
            p = c + [dn / 100.0, de / 100.0]
            x0, y0 = xy(p + [cell / 2, -cell / 2])
            x1, y1 = xy(p + [-cell / 2, cell / 2])
            cv2.rectangle(img, (x0, y0), (x1, y1), (40, 40, 230) if st else (40, 90, 40), -1)
        cv2.polylines(img, [np.array([xy(p) for p in self.boundary.keep_in], np.int32)], True, (235, 235, 235), 2)
        for poly in self.boundary.keep_out:
            cv2.polylines(img, [np.array([xy(p) for p in poly], np.int32)], True, (150, 150, 235), 1)
        if path_ne and len(path_ne) > 1:
            cv2.polylines(img, [np.array([xy(p) for p in path_ne], np.int32)], False, (230, 220, 0), 2)
        h = math.radians(pose["heading_deg"])
        f, r = np.array([math.cos(h), math.sin(h)]), np.array([-math.sin(h), math.cos(h)])
        axle = c - FOOTPRINT["axle_back"] * f
        corners = [axle + f * a + r * b for a, b in ((FOOTPRINT["front"], -FOOTPRINT["half_width"]),
                                                     (FOOTPRINT["front"], FOOTPRINT["half_width"]),
                                                     (-FOOTPRINT["rear"], FOOTPRINT["half_width"]),
                                                     (-FOOTPRINT["rear"], -FOOTPRINT["half_width"]))]
        cv2.polylines(img, [np.array([xy(p) for p in corners], np.int32)], True, (0, 220, 255), 2)
        cv2.arrowedLine(img, xy(c), xy(c + 0.45 * f), (0, 220, 255), 2, tipLength=0.3)
        cv2.putText(img, "N", (px - 24, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (235, 235, 235), 2)
        cv2.arrowedLine(img, (px - 18, 52), (px - 18, 30), (235, 235, 235), 2, tipLength=0.4)
        cv2.putText(img, f"grid 1 m  robot ({pose['n']:.1f} N, {pose['e']:.1f} E) heading {pose['heading_deg']:.0f}",
                    (6, px - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1)
        ok, buf = cv2.imencode(".png", img)
        return buf.tobytes() if ok else None

    # --- moves ---

    def _run_move_job(self, steps, path_points=None, obstacle_stop=True):
        """Runs steps as the job MOVE_JOB (path MOVE_JOB if given) with the
        obstacle stop on, waits for the end. Returns (ok, text)."""
        was = self.obstacle_stop()
        try:
            if obstacle_stop and was is not None and not was.get("enabled"):
                self._post("navigate", "/control/obstacle-stop", {"enabled": True})
            if path_points is not None:
                r = self._post("navigate", "/api/paths/" + requests.utils.quote(MOVE_JOB, safe=""),
                               {"points": path_points})
                if not r.ok:
                    return False, f"couldn't save the move path (HTTP {r.status_code})"
            r = self._post("jobs", "/api/jobs/" + requests.utils.quote(MOVE_JOB, safe=""), {"steps": steps})
            if not r.ok:
                return False, f"couldn't save the move job (HTTP {r.status_code})"
            st = self._post("jobs", "/control/start", {"name": MOVE_JOB}).json()
            if st.get("ok") is False:
                return False, "jobs refused: " + str(st.get("reason"))
            t0 = time.time()
            while time.time() - t0 < MOVE_TIMEOUT_S:
                time.sleep(0.5)
                st = self.job_status()
                if st.get("state") != "running":
                    break
            else:
                self._post("jobs", "/control/stop")
                return False, f"move took longer than {MOVE_TIMEOUT_S} s - stopped"
            if st.get("state") == "stopped_ok":
                return True, "done"
            return False, f"{st.get('state')}: {st.get('abort_reason')}"
        finally:
            if obstacle_stop and was is not None and not was.get("enabled"):
                try:
                    self._post("navigate", "/control/obstacle-stop", {"enabled": False})
                except Exception:
                    pass

    def turn_to(self, heading_deg):
        heading_deg = float(heading_deg) % 360
        ok, text = self._run_move_job([{"type": "turn_to_heading", "heading_deg": round(heading_deg, 1),
                                        "tolerance_deg": 8.0}])
        return self._after("turn", ok, text)

    def drive_to(self, n, e):
        pose = self.pose()
        if pose is None:
            return "refused: no position from the xNAV"
        a, b = np.array([pose["n"], pose["e"]]), np.array([float(n), float(e)])
        d = float(np.linalg.norm(b - a))
        if d < 0.15:
            return "already there (less than 0.15 m away)"
        if d > MAX_DRIVE_M:
            return f"refused: {d:.1f} m is further than {MAX_DRIVE_M:.0f} m - go in shorter moves"
        why = self.boundary.check_move(a, b)
        if why:
            return why

        def pt(p):
            la, lo = self.boundary.ll(*p)
            return {"lat": la, "lon": lo, "speed_mps": MOVE_SPEED_MPS, "pump": False, "clearance_m": MOVE_CLEARANCE_M}
        ok, text = self._run_move_job(
            [{"type": "turn_to_heading", "heading_deg": round(bearing_deg(a, b), 1), "tolerance_deg": 8.0},
             {"type": "run_path", "path": MOVE_JOB}], [pt(a), pt(b)])
        return self._after("drive", ok, text)

    def back_up(self, distance_m):
        distance_m = float(distance_m)
        if not 0.05 <= distance_m <= MAX_BACK_M:
            return f"refused: back up between 0.05 and {MAX_BACK_M} m"
        pose = self.pose()
        if pose is None:
            return "refused: no position from the xNAV"
        h = math.radians(pose["heading_deg"])
        a = np.array([pose["n"], pose["e"]])
        why = self.boundary.check_move(a, a - distance_m * np.array([math.cos(h), math.sin(h)]))
        if why:
            return why
        mid, t0, st = uuid.uuid4().hex, time.time(), {}
        try:
            while time.time() - t0 < 15:
                st = self._post("navigate", "/jog/move", {"move_id": mid, "move": {"kind": "back", "distance_m": distance_m}}).json()
                if st.get("state") != "running" and time.time() - t0 > 0.5:
                    break
                time.sleep(0.15)
        finally:
            self._post("navigate", "/jog/release")
        ok = st.get("state") == "done"
        return self._after("back up", ok, f"{st.get('state')}: {st.get('reason')}")

    def _after(self, what, ok, text):
        time.sleep(1.0)
        pose = self.pose() or {}
        where = f" Now at ({pose.get('n')} N, {pose.get('e')} E), heading {pose.get('heading_deg')}."
        return (f"{what} done." if ok else f"{what} failed - {text}.") + where

    def resume_job(self, name, start_index, watch_s=20.0):
        st = self._post("jobs", "/control/start", {"name": name, "start_index": int(start_index)}).json()
        if st.get("ok") is False:
            return False, "jobs refused: " + str(st.get("reason"))
        t0 = time.time()
        while time.time() - t0 < watch_s:
            time.sleep(1.0)
            st = self.job_status()
            if st.get("state") != "running":
                break
        if st.get("state") == "running":
            return True, f"'{name}' is running again (now on step {st.get('current_step_index')})"
        if st.get("state") == "stopped_ok":
            return True, f"'{name}' ran to the end"
        return False, f"'{name}' {st.get('state')} again at step {(st.get('resume_point') or {}).get('step_index')}: {st.get('abort_reason')}"


EVENTS_MAX_LINES = 80


def events_text(entries_by_day, hours, contains=None, now=None):
    """The event log as indented lines (sections nest under their parent,
    as on the manager's Events page), oldest first: the last `hours` hours,
    and if `contains` is given only entries mentioning it (case ignored)
    plus the sections they sit in, so each line keeps its context. At most
    EVENTS_MAX_LINES, the newest kept. `entries_by_day`: [(day, entries)]."""
    import datetime
    now = now or datetime.datetime.now()
    since = now - datetime.timedelta(hours=hours)
    rows = []
    for _, entries in entries_by_day:
        for e in entries:
            try:
                t = datetime.datetime.fromisoformat(e["t"])
            except (KeyError, ValueError):
                continue
            if t >= since:
                rows.append((t, e))
    rows.sort(key=lambda r: (r[0], r[1].get("seq", 0)))
    by_id = {e["id"]: e for _, e in rows if e.get("id") and e.get("kind") == "begin"}
    ends = {e["id"]: e for _, e in rows if e.get("kind") == "end" and e.get("id")}

    def depth(e):
        d, p, seen = 0, e.get("parent"), set()
        while p and p in by_id and p not in seen:
            seen.add(p); d += 1; p = by_id[p].get("parent")
        return d

    keep = None
    if contains:
        c = contains.lower()
        hit = [e for _, e in rows if c in " ".join(str(e.get(k) or "") for k in ("text", "outcome", "who", "source")).lower()]
        keep = set()
        for e in hit:
            keep.add(id(e))
            for x in (by_id.get(e.get("id")), ends.get(e.get("id"))):
                if x is not None:
                    keep.add(id(x))
            p, seen = e.get("parent"), set()
            while p and p in by_id and p not in seen:
                seen.add(p); keep.add(id(by_id[p])); p = by_id[p].get("parent")
    lines = []
    for t, e in rows:
        if keep is not None and id(e) not in keep:
            continue
        kind = e.get("kind")
        if kind == "end":
            start = by_id.get(e.get("id"))
            what = (start or {}).get("text") or "section"
            ok = "" if e.get("ok") is None else (" (ok)" if e.get("ok") else " (FAILED)")
            body = f"end of '{what}': {e.get('outcome') or ''}{ok}"
            d = depth(start) if start else depth(e)
        else:
            ok = "" if e.get("ok") is None else (" (ok)" if e.get("ok") else " (FAILED)")
            body = f"{e.get('who') or '?'} [{e.get('source') or '?'}]: {e.get('text') or ''}{ok}"
            d = depth(e)
        lines.append(f"{t:%d %b %H:%M:%S} " + "  " * d + body)
    if not lines:
        return f"No events in the last {hours:g} h" + (f" mentioning '{contains}'." if contains else ".")
    cut = len(lines) - EVENTS_MAX_LINES
    if cut > 0:
        lines = [f"({cut} older lines left out)"] + lines[cut:]
    return "\n".join(lines)
