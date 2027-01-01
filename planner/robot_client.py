"""The planner's hands and eyes: navigate paths, jobs, the camera, the INS
and gr6-ai's find - all through the services' own HTTP APIs and feeds,
the same calls gr6-ai/robot_io.py makes. Never the motors directly.

Also a command line for running trip pieces one at a time:
  python3 robot_client.py pose
  python3 robot_client.py look <plant_id>            # frame + find + ground point
  python3 robot_client.py job <name> <steps.json> [<path.json>]
  python3 robot_client.py goto <lat> <lon> [<final_heading>]   # over the safe routes
  python3 robot_client.py goto-path-end "<navigate path>"       # its last point and last-leg heading
"""
import json
import re
import math
import sys
import time
from pathlib import Path

import requests
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))
from shared.feed_client import FeedClient  # noqa: E402
from shared import events  # noqa: E402 - the manager's event log, see shared/events.py
from shared.machines import peer_url  # noqa: E402
import routes  # noqa: E402
import target as target_mod  # noqa: E402
import trips  # noqa: E402

HTTP_TIMEOUT_S = 6.0
JOB_TIMEOUT_S = 600
q = lambda s: requests.utils.quote(s, safe="")  # noqa: E731


MARK_AIM = True      # draw the Add-plant page's aiming circle on the reference (FIND.md says why)
_aim_cache = {}


def aim_marked(jpeg):
    """The reference photo with the Add-plant page's dashed circle drawn where
    the person aimed it (centre, 65% down, radius 18% of the short side -
    add-plant.html fitView). With two similar pots in the photo Haiku matched
    the wrong one (12-29 13:56, Heather pot 1); with the circle it picks the
    aimed one."""
    key = hash(jpeg)
    if key not in _aim_cache:
        import cv2
        import numpy as np
        im = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if im is None:
            return jpeg
        h, w = im.shape[:2]
        r, c, t = int(0.18 * min(w, h)), (w // 2, int(0.65 * h)), max(3, int(0.012 * min(w, h)))
        for a in range(0, 360, 20):
            cv2.ellipse(im, c, (r, r), 0, a, a + 12, (255, 255, 255), t)
            cv2.ellipse(im, c, (r, r), 0, a + 12, a + 20, (0, 0, 0), t)
        ok, buf = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 90])
        _aim_cache.clear()
        _aim_cache[key] = buf.tobytes() if ok else jpeg
    return _aim_cache[key]


class Robot:
    def __init__(self, cfg):
        s = cfg["services"]
        self.urls = {n: peer_url(n) for n in ("navigate", "jobs", "camera", "gr6-ai", "planner") if n in s}
        self.notes = ""                 # the plant being looked for: its notes (neighbours etc.), sent with every find
        self.nav = FeedClient(s["oxts-nav"]["nav_feed_socket"], default={"nav": {}, "status": {}})
        self.nav.start()
        ext = s["aruco"]["camera_extrinsics"]
        K, D = target_mod.load_cal(ROOT / "shared" / "camera-cal.yaml")
        self.cam = target_mod.Camera(K, D, ext["hpr_cb"], ext["d_xc_b"])

    # --- reads ---

    def nav_record(self, wait_s=3.0):
        t0 = time.time()
        while time.time() - t0 < wait_s:
            p = self.nav.latest()
            if all(k in p.get("nav", {}) for k in ("Lat", "Lon", "Heading")):
                return p
            time.sleep(0.1)
        return None

    def pose(self):
        p = self.nav_record()
        if p is None:
            return None
        nav, st = p["nav"], p["status"]
        return {"lat": math.degrees(nav["Lat"]), "lon": math.degrees(nav["Lon"]), "heading_deg": nav["Heading"],
                "pos_acc_m": math.hypot(st.get("NorthAcc", 9), st.get("EastAcc", 9)),
                "heading_acc_deg": st.get("HeadingAcc"), "speed_mps": math.hypot(nav.get("Vn", 0), nav.get("Ve", 0))}

    def camera_jpeg(self, timeout_s=5.0):
        with requests.get(self.urls["camera"] + "/camera.mjpg", stream=True, timeout=timeout_s) as r:
            buf, t0 = b"", time.time()
            for chunk in r.iter_content(16384):
                buf += chunk
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if b > 0:
                    return buf[a:b + 2]
                if time.time() - t0 > timeout_s or len(buf) > 4_000_000:
                    return None
        return None

    def snapshot(self, settle_s=1.0):
        """(jpeg, nav record) with the robot standing still - the frame is
        taken between two nav reads, both kept, so a move shows up."""
        time.sleep(settle_s)
        n0 = self.nav_record()
        jpeg = self.camera_jpeg()
        n1 = self.nav_record()
        return jpeg, n0, n1

    def find(self, reference_jpeg, frame_jpeg, name="", mark_aim=None):
        if mark_aim if mark_aim is not None else MARK_AIM:
            reference_jpeg = aim_marked(reference_jpeg)
        r = requests.post(self.urls["gr6-ai"] + "/api/find", timeout=120,
                          files={"reference": ("ref.jpg", reference_jpeg, "image/jpeg"),
                                 "frame": ("frame.jpg", frame_jpeg, "image/jpeg")},
                          data={"name": name, "notes": self.notes})
        return r.json()

    def look(self, reference_jpeg, name=""):
        """Snapshot, find, ground point. Returns a dict with all of it."""
        jpeg, n0, n1 = self.snapshot()
        if jpeg is None or n0 is None:
            return {"ok": False, "why": "no camera frame or no INS"}
        moved = math.degrees(abs(((n1["nav"]["Heading"] - n0["nav"]["Heading"]) + 180) % 360 - 180))
        ans = self.find(reference_jpeg, jpeg, name)
        out = {"ok": ans.get("ok", False), "find": ans, "jpeg": jpeg, "nav": n0["nav"], "turned_during_deg": moved}
        if ans.get("ok") and ans.get("in_view"):
            out["ground"] = target_mod.ground_point(self.cam, ans["base_x"], ans["base_y"], n0["nav"])
        return out

    # --- moves (through jobs) ---

    def back_up(self, distance_m):
        """Reverse straight back (navigate's jog move, as gr6-ai does) - the
        way out when a turn would sweep into something beside the robot."""
        import uuid
        mid, t0, st = uuid.uuid4().hex, time.time(), {}
        try:
            while time.time() - t0 < 15:
                st = requests.post(self.urls["navigate"] + "/jog/move", timeout=HTTP_TIMEOUT_S,
                                   json={"move_id": mid, "move": {"kind": "back", "distance_m": float(distance_m)}}).json()
                if st.get("state") != "running" and time.time() - t0 > 0.5:
                    break
                time.sleep(0.15)
        finally:
            requests.post(self.urls["navigate"] + "/jog/release", timeout=HTTP_TIMEOUT_S)
        return st.get("state") == "done", st

    def obstacle_stop(self, enabled=None):
        if enabled is not None:
            requests.post(self.urls["navigate"] + "/control/obstacle-stop", json={"enabled": bool(enabled), "by": BY},
                          timeout=HTTP_TIMEOUT_S)
        return requests.get(self.urls["navigate"] + "/control/obstacle-stop", timeout=HTTP_TIMEOUT_S).json()

    def save_path(self, name, points):
        r = requests.post(self.urls["navigate"] + "/api/paths/" + q(name), json={"points": points},
                          timeout=HTTP_TIMEOUT_S)
        return r.ok, r.status_code

    def run_job(self, name, steps, timeout_s=JOB_TIMEOUT_S, on_tick=None):
        """Save and run a job, wait for the end. Returns the final job status."""
        r = requests.post(self.urls["jobs"] + "/api/jobs/" + q(name), json={"steps": steps}, timeout=HTTP_TIMEOUT_S)
        if not r.ok:
            return {"state": "failed_to_save", "abort_reason": f"HTTP {r.status_code}"}
        st = requests.post(self.urls["jobs"] + "/control/start", json={"name": name, "by": BY},
                           timeout=HTTP_TIMEOUT_S).json()
        if st.get("ok") is False:
            return {"state": "refused", "abort_reason": st.get("reason")}
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            time.sleep(0.5)
            st = requests.get(self.urls["jobs"] + "/control/status", timeout=HTTP_TIMEOUT_S).json()
            if on_tick:
                on_tick(st)
            if st.get("state") != "running":
                return st
        requests.post(self.urls["jobs"] + "/control/stop", json={"by": BY}, timeout=HTTP_TIMEOUT_S)
        return {"state": "timeout", "abort_reason": f"longer than {timeout_s} s - stopped"}

    def clear_navigate(self):
        """navigate's Stop (both runners; a no-op when idle) - only between jobs."""
        try:
            requests.post(self.urls["navigate"] + "/control/stop", timeout=HTTP_TIMEOUT_S)
        except requests.RequestException:
            pass


BY = "Planner"                # who the planner's jobs say asked for them, in the event log


def step_event(who, text, fn, *args, **kw):
    """Runs fn (returning (ok, text)) as one section of the event log."""
    sid = events.begin("planner-cli", who, text)
    try:
        res = fn(*args, **kw)
    except BaseException as e:
        events.end(sid, "planner-cli", f"failed: {type(e).__name__}: {e}", False)
        raise
    ok, msg = res if isinstance(res, tuple) and len(res) == 2 else (bool(res), str(res))
    events.end(sid, "planner-cli", str(msg)[:300], bool(ok))
    return res


ROUTE_OBSTACLE_STOP = False   # on the safe routes: navigate's own default (off) - see planner-prd.md "Obstacle stop"


def goto(robot, goal, final_heading=None, name="planner move", speed=trips.ROUTE_SPEED_MPS, attempt=0):
    """Drive from here to goal (lat, lon) over the safe routes (obstacle stop
    as ROUTE_OBSTACLE_STOP); then turn to final_heading if given."""
    p = robot.pose()
    if p is None:
        return False, "no INS"
    here = (p["lat"], p["lon"])
    if trips.distance_m(here, goal) < 0.1:
        pts = []
    else:
        cor = routes.Corridor.load(HERE / "data" / "routes" / "corridor.npz")
        r = routes.route_to(cor, here, goal)
        if not r.get("ok"):
            return False, "no route: " + r.get("why", "")
        pts = trips.trim_start(trips.path_points([here] + [tuple(x) for x in r["points"]] + [goal], speed))
    steps = []
    if len(pts) >= 2:
        ok, code = robot.save_path(name, pts)
        if not ok:
            return False, f"couldn't save path (HTTP {code})"
        steps += trips.drive_steps(name, pts)
    if final_heading is not None:
        steps.append({"type": "turn_to_heading", "heading_deg": round(final_heading % 360, 1), "tolerance_deg": 5.0})
    if not steps:
        return True, "already there"
    robot.obstacle_stop(ROUTE_OBSTACLE_STOP)
    st = robot.run_job(name, steps)
    if st.get("state") == "aborted" and "obstacle" in str(st.get("abort_reason")) and attempt == 0:
        # gravel gives the odd false obstacle; a real one will still be there in a few seconds
        print("goto: obstacle stop, retrying once:", st.get("abort_reason"), flush=True)
        time.sleep(4)
        return goto(robot, goal, final_heading, name, speed, attempt=1)
    p2 = robot.pose() or {}
    miss = trips.distance_m((p2.get("lat", 0), p2.get("lon", 0)), goal)
    return st.get("state") == "stopped_ok", f"{st.get('state')} {st.get('abort_reason') or ''} - now {miss:.2f} m from goal, heading {p2.get('heading_deg', 0):.1f}"


SEARCH_OFFSETS_DEG = (40, -40, 80, -80, 120, -120)


def search(robot, reference_jpeg, name="", save_dir=None):
    """Look; if the target isn't in view, turn in steps either side of the
    starting heading and look again. Returns the first look that sees it
    (with "looks": how many), or the last one."""
    p = robot.pose()
    base = p["heading_deg"]
    tries = 0
    for off in (0,) + SEARCH_OFFSETS_DEG:
        if off:
            st = robot.run_job("planner look", [{"type": "turn_to_heading", "heading_deg": round((base + off) % 360, 1),
                                                 "tolerance_deg": 5.0}])
            if st.get("state") != "stopped_ok":
                return {"ok": False, "why": f"turn failed: {st.get('abort_reason')}", "looks": tries}
        res = robot.look(reference_jpeg, name)
        tries += 1
        if save_dir is not None:
            _save_look(save_dir, res)
        if res.get("ground"):
            res["looks"] = tries
            return res
    res["looks"] = tries
    return res


def logger(out, pid=None):
    """log() for approach(): looks are saved (frame + json, with the plant's
    id for its history), the rest printed."""
    def log(d):
        if "jpeg" in d:
            _save_look(out, {**d, "plant_id": pid} if pid else d)
        else:
            print(json.dumps(d, default=str), flush=True)
    return log


def _save_look(out, res):
    stamp = time.strftime("%y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{stamp}.jpg").write_bytes(res.get("jpeg") or b"")
    (out / f"{stamp}.json").write_text(json.dumps({k: v for k, v in res.items() if k != "jpeg"}, default=str, indent=1))
    print(stamp, json.dumps({k: res.get(k) for k in ("find", "ground")}, default=str), flush=True)


def ll_to_ne(origin, ll):
    k = math.cos(math.radians(origin[0]))
    return ((ll[0] - origin[0]) * 111319.49, (ll[1] - origin[1]) * 111319.49 * k)


def ne_to_ll(origin, ne):
    k = math.cos(math.radians(origin[0]))
    return (origin[0] + ne[0] / 111319.49, origin[1] + ne[1] / (111319.49 * k))


def drive_direct(robot, goal, name="planner park", speed=trips.SLOW_SPEED_MPS, final_heading=None,
                 obstacle_stop=True):
    """Straight from here to goal (lat, lon), off the safe routes - only for
    the last metre or two beside a target the camera has just seen. The
    obstacle stop is set as asked (it used to be forced on here, which
    silently undid the park retries' "stop off" - found 2026-12-29)."""
    p = robot.pose()
    here = (p["lat"], p["lon"])
    steps = []
    if trips.distance_m(here, goal) >= 0.08:
        pts = trips.path_points([here, goal], speed)
        ok, code = robot.save_path(name, pts)
        if not ok:
            return False, f"couldn't save path (HTTP {code})"
        steps += trips.drive_steps(name, pts)
    if final_heading is not None:
        steps.append({"type": "turn_to_heading", "heading_deg": round(final_heading % 360, 1), "tolerance_deg": 5.0})
    if not steps:
        return True, "already there"
    robot.obstacle_stop(obstacle_stop)
    st = robot.run_job(name, steps)
    p2 = robot.pose()
    return st.get("state") == "stopped_ok", f"{st.get('state')} {st.get('abort_reason') or ''} - now {trips.distance_m((p2['lat'], p2['lon']), goal):.2f} m from goal, heading {p2['heading_deg']:.1f}"


def park_for(robot, ground, landing_m):
    """Park pose for a ground fix, approaching from where the robot is now."""
    p = robot.pose()
    here = (p["lat"], p["lon"])
    tgt = (ground["lat"], ground["lon"])
    b = trips.bearing_deg(here, tgt)
    (n, e), h = target_mod.park_pose(ll_to_ne(here, tgt), b, landing_m)
    return ne_to_ll(here, (n, e)), h, b


EDGE_PX = 12                  # a box this close to the frame edge: the target is cut off, the base is a guess
CENTRE_PX = 150               # base further than this from the middle: turn to face it before trusting a fix
FIX_SIGMA_OK_M = 0.15         # good enough to park on
FIX_AGREE_M = 0.25            # two fixes further apart than this: the newer one wins
REPARK_M = 0.12


def usable(res, width=640):
    """A sighting worth a fix: in view, not cut off by the frame edge."""
    f = res.get("find") or {}
    box = f.get("box")
    if not res.get("ground") or not box:
        return False
    return box[0] > EDGE_PX and box[2] < width - 1 - EDGE_PX


def centred(res, width=640):
    return abs((res.get("find") or {}).get("base_x", 0) - (width - 1) / 2) <= CENTRE_PX


def turn(robot, heading, tol=5.0, retries=1):
    """turn_to_heading as a one-step job; a stalled turn is tried again once
    (gravel can jam a wheel when turning in place)."""
    for _ in range(retries + 1):
        st = robot.run_job("planner turn", [{"type": "turn_to_heading", "heading_deg": round(heading % 360, 1),
                                             "tolerance_deg": tol}])
        if st.get("state") == "stopped_ok":
            return True, "ok"
    return False, str(st.get("abort_reason"))


def fix(robot, ref, name, log, start=None, tries=3):
    """A trusted ground fix: look (or use `start`), and while the sighting is
    off-centre or cut off, turn to face it and look again."""
    res = start or robot.look(ref, name)
    if start is None:
        log(res)
    for _ in range(tries):
        if not res.get("ground"):
            return None, res
        if usable(res) and centred(res):
            return res["ground"], res
        turn(robot, res["ground"]["bearing_deg"])
        res = robot.look(ref, name)
        log(res)
    return (res["ground"] if usable(res) else None), res


def _mean_fix(a, b):
    """Inverse-variance mean of two fixes (lat/lon), sigma of the mean."""
    wa, wb = 1 / a["sigma_m"] ** 2, 1 / b["sigma_m"] ** 2
    return {"lat": (a["lat"] * wa + b["lat"] * wb) / (wa + wb), "lon": (a["lon"] * wa + b["lon"] * wb) / (wa + wb),
            "sigma_m": round((wa + wb) ** -0.5, 3)}


SURVEY_SIDES_DEG = (35, -35)   # 12-29 (Ben): sight the target from more than one side, not just along one line
SURVEY_RANGE_M = (2.0, 4.0)    # viewpoints at the first look's distance, kept within this
TRI_GOOD_M = 0.06              # a triangulated fix this tight: no more looks needed


def survey(robot, g, origin, look, tri, log):
    """Sight the target from viewpoints either side of the first look (same
    distance, SURVEY_SIDES_DEG around it), then triangulate. Each viewpoint
    is skipped if the drive there fails (obstacle stop on). Returns the
    triangulated fix, or None."""
    tgt = (g["lat"], g["lon"])
    back = trips.bearing_deg(tgt, origin)
    R = min(max(trips.distance_m(tgt, origin), SURVEY_RANGE_M[0]), SURVEY_RANGE_M[1])
    for side in SURVEY_SIDES_DEG:
        a = math.radians(back + side)
        vp = ne_to_ll(tgt, (R * math.cos(a), R * math.sin(a)))
        ok, text = drive_direct(robot, vp, name="planner survey", final_heading=trips.bearing_deg(vp, tgt))
        log({"survey_to": text, "side_deg": side, "range_m": round(R, 2)})
        if ok:
            look()
    t = tri()
    log({"survey_fix": t})
    return t


LOOKALIKE_M = 1.5             # a fix further than this from the stored position is probably a look-alike plant


def lookalike(g, prior):
    """12-29: Pool daisy 1 was watered as Pool daisy 3 - a precise fix 3.4 m
    from where daisy 3 should be. The stored (phone/vision) positions are good
    to ~0.5 m, so a fix far from it is the wrong plant: stop, don't water."""
    if not prior or not g:
        return None
    d = trips.distance_m((g["lat"], g["lon"]), prior[:2])
    if d > LOOKALIKE_M:
        return f"look-alike? the plant found is {d:.1f} m from where this one should be (limit {LOOKALIKE_M} m)"
    return None


PARK_CREEP_M = 0.7            # stopped by an obstacle this close to the park point: creep on, stop off
PARK_CLOSE_ENOUGH_M = 0.3     # an obstacle stop this close to the park point: park there (the re-look and re-park follow)
PRIOR_SIGMA_FLOOR_M = 0.3     # a stored plant position is never trusted tighter than this
FIRST_FIX_TRUST_M = 0.3       # a first fix looser than this has its range pulled towards the stored position


def fuse_range(origin, g, prior):
    """Haiku's bearing is good but a far ground point's range is not (a low
    camera: a small pitch error, a big range error). Keep the fix's bearing and
    take the inverse-variance mean of its range and the stored position's range
    along that bearing. prior = (lat, lon, sigma_m)."""
    b = trips.bearing_deg(origin, (g["lat"], g["lon"]))
    r_g, s_g = trips.distance_m(origin, (g["lat"], g["lon"])), g["sigma_m"]
    bp = trips.bearing_deg(origin, prior[:2])
    r_p = trips.distance_m(origin, prior[:2]) * math.cos(math.radians(bp - b))
    s_p = max(prior[2], PRIOR_SIGMA_FLOOR_M)
    w_g, w_p = s_g ** -2, s_p ** -2
    r = (r_g * w_g + r_p * w_p) / (w_g + w_p)
    lat, lon = ne_to_ll(origin, (r * math.cos(math.radians(b)), r * math.sin(math.radians(b))))
    return {**g, "lat": lat, "lon": lon, "sigma_m": round((w_g + w_p) ** -0.5, 3), "fused_from_range_m": round(r_g, 2)}


def approach(robot, ref, name, landing_m, log=print, prior=None):
    """From somewhere with the target roughly ahead: find it, park alongside,
    and leave the robot at the park point. Each clean look (target centred,
    not cut off by the frame edge) gives a fix of the target's centre
    (target.centre_fix); fixes are size-checked and averaged
    (target.combine). Returns (ok, info) with the fixes, the park point and
    heading, and the heading that faces the target for the after photo."""
    looks, rays, rngs = [], [], []
    pr = {"lat": prior[0], "lon": prior[1], "sigma_m": max(prior[2], PRIOR_SIGMA_FLOOR_M)} if prior else None

    def clean_fix(start=None):
        g, res = fix(robot, ref, name, log, start=start)
        if g is None:
            # say why: 12-29 14:14 Pool daisy 2 - all three close looks dropped
            # silently and the fix stayed on two far looks aimed at the next plant
            f = (res or {}).get("find") or {}
            log({"look_not_used": "no ground point" if not (res or {}).get("ground") else "cut off by the frame edge",
                 "box": f.get("box"), "base_y": f.get("base_y")})
            return None
        c = target_mod.centre_fix(robot.cam, res["find"], g, res["nav"])
        looks.append(c)
        ray = target_mod.sight_ray(robot.cam, res["find"], res["nav"])
        if ray:
            rays.append(ray)
            rngs.append({**ray, "range_m": trips.distance_m((ray["lat"], ray["lon"]), (c["lat"], c["lon"])),
                         "sigma_m": c["sigma_m"]})
        return c

    def tri():
        t = target_mod.triangulate(rays, rngs, pr)
        if t:
            t["height_m"] = sorted(f["height_m"] for f in looks if f.get("height_m"))[len(looks) // 2] if looks else None
        return t

    first = search(robot, ref, name, None)
    log(first)
    if not first.get("ground"):
        return False, {"why": first.get("why") or "target not found", "looks": first.get("looks")}
    if clean_fix(start=first) is None:
        # 12-29 Pool daisy 2: a big bush, the robot already in its leaves and the base
        # cut off by the frame bottom - back off and look again
        log({"back_up_for_view": robot.back_up(0.5)})
        first = search(robot, ref, name, None)
        if not first.get("ground") or clean_fix(start=first) is None:
            return False, {"why": "couldn't get a clean view of the target"}
    g, kept, dropped = target_mod.combine(looks)
    p = robot.pose()
    origin = (p["lat"], p["lon"])
    if prior and g["sigma_m"] > FIRST_FIX_TRUST_M:
        g = fuse_range(origin, g, prior)
        log({"first_fix_fused": g})
    if SURVEY_SIDES_DEG and g["sigma_m"] > TRI_GOOD_M:
        g = survey(robot, g, origin, lambda: clean_fix(), tri, log) or g
        p = robot.pose()
        origin = (p["lat"], p["lon"])
        far = lookalike(g, prior)
        if far:
            return False, {"why": far, "looks": looks}
    b = trips.bearing_deg(origin, (g["lat"], g["lon"]))
    P, h, _ = park_on_line(origin, b, g, landing_m)
    ok, text = drive_direct(robot, P)
    log({"drive_to_park": text})
    if not ok and "obstacle" in text and "turning" in text:   # too close to turn: room first, then once more
        log({"back_up": robot.back_up(0.4)})
        ok, text = drive_direct(robot, P)
        log({"drive_to_park_retry": text})
    m = re.search(r"turning ([+-]?\d+)deg would pass ([\d.]+) m", text or "")
    if not ok and m and abs(int(m.group(1))) <= 15:
        # a small turn refused for a cell at/inside the footprint: a false cell (low-sun
        # shadow, stones) - 12-29, Ben: obstacle stop may be switched off for now
        log({"obstacle_stop_off_for_park": text, "obstacles": robot.obstacle_stop()})
        try:
            ok, text = drive_direct(robot, P, obstacle_stop=False)
        finally:
            robot.obstacle_stop(True)
        log({"drive_to_park_no_stop": text})
    if not ok and "obstacle" in (text or ""):
        p_now = robot.pose()
        short = trips.distance_m((p_now["lat"], p_now["lon"]), P)
        if short <= PARK_CLOSE_ENOUGH_M:
            log({"park_close_enough": text})    # 12-29 Pool daisy 3: stopped 0.13 m short by the border plants
            ok = True
        elif short <= PARK_CREEP_M and trips.distance_m(P, (g["lat"], g["lon"])) >= 1.0:
            # a big plant's own leaves are inside the stop distance of its park point
            # (12-29 Pool daisy 3, three times ~0.5 m short) - the park point is still
            # 1.2 m from its centre, so creep the rest with the stop off
            try:
                ok, text = drive_direct(robot, P, obstacle_stop=False)
            finally:
                robot.obstacle_stop(True)
            log({"park_creep_no_stop": text})
    if not ok:
        return False, {"why": "drive to park point: " + text, "looks": looks}
    last = None
    for extra in range(3):                                # look again from beside it, until two or more agree
        p = robot.pose()
        turn(robot, trips.bearing_deg((p["lat"], p["lon"]), (g["lat"], g["lon"])) + (0, -12, 12)[extra], tol=3.0)
        p = robot.pose()
        if last and trips.distance_m(last[:2], (p["lat"], p["lon"])) < 0.03 and \
                abs(((p["heading_deg"] - last[2]) + 180) % 360 - 180) < 2.0:
            log({"skip_look": "same pose as the last look"})    # the same picture again isn't a second opinion
            continue
        last = (p["lat"], p["lon"], p["heading_deg"])
        clean_fix()
        g = tri() or g
        log({"triangulated": g})
        if g["sigma_m"] <= TRI_GOOD_M and g.get("n", 0) >= 3:
            break
    P2, h, _ = park_on_line(origin, b, g, landing_m)
    p = robot.pose()
    if trips.distance_m((p["lat"], p["lon"]), P2) > REPARK_M:
        ok, text = drive_direct(robot, P2, final_heading=b)
        log({"repark": text})
    else:
        turn(robot, b, tol=3.0)          # the stop point assumes the turn to the park heading starts from here
    far = lookalike(g, prior)
    if far:
        return False, {"why": far, "looks": looks}
    p = robot.pose()
    face = trips.bearing_deg((p["lat"], p["lon"]), (g["lat"], g["lon"]))
    return True, {"looks": looks, "target": g, "park": P2, "park_heading": h, "face_heading": face}


AXLE_BEHIND_M = 0.083          # config wheelspeed.axle_behind_imu_m - turns in place pivot here


def park_on_line(origin, bearing, ground, landing_m):
    """Where to stop (xNAV, still facing `bearing`) so that after the turn to
    the park heading the water lands on the target. Keeps the first approach
    bearing, so a second fix taken from beside the target doesn't swing the
    line round."""
    tgt = (ground["lat"], ground["lon"])
    (n, e), h = target_mod.park_pose(ll_to_ne(origin, tgt), bearing, landing_m)
    stop = target_mod.drive_point((n, e), h, bearing, AXLE_BEHIND_M)
    return ne_to_ll(origin, stop), h, bearing


def path_end(name):
    d = yaml.safe_load((ROOT / "navigate" / "data" / f"{name}.yaml").read_text())
    pts = d["points"] if isinstance(d, dict) else d
    a, b = (pts[-2]["lat"], pts[-2]["lon"]), (pts[-1]["lat"], pts[-1]["lon"])
    return b, trips.bearing_deg(a, b)


def dock_and_fill(robot, pcfg, log=print):
    """From anywhere on the safe routes: to the start of the return path,
    onto it, the return path with GNSS left on (obstacle stop OFF -
    it ends right at the waterbutt stand, which the stop would refuse),
    then the existing fill job."""
    ret = pcfg.get("return_path", "Safe waterbutt return")
    d = yaml.safe_load((ROOT / "navigate" / "data" / f"{ret}.yaml").read_text())
    p = d["points"] if isinstance(d, dict) else d
    a, b = (p[0]["lat"], p[0]["lon"]), (p[1]["lat"], p[1]["lon"])
    n, e = ll_to_ne(a, b)
    L = math.hypot(n, e)
    onto = ne_to_ll(a, (0.2 * n / L, 0.2 * e / L))       # just past the start: navigate won't enter from behind it
    ok, text = goto(robot, onto, trips.bearing_deg(a, b), name="planner home")
    log({"to_return_start": text})
    for attempt in range(2):            # a jam on gravel mid-way: go again from wherever it stopped
        if ok:
            break
        p_now = robot.pose()
        if trips.distance_m((p_now["lat"], p_now["lon"]), onto) < 0.5:
            ok, text = turn(robot, trips.bearing_deg(a, b), retries=2)   # there, but the final turn jammed
        else:
            ok, text = goto(robot, onto, trips.bearing_deg(a, b), name="planner home")
        log({"to_return_start_retry": text})
    if not ok:
        return False, "to return start: " + text
    robot.obstacle_stop(False)          # off until it leaves again: the stand is right beside it while docked
    # GNSS stays on (no aruco_priority pause): turning it off and on puts the
    # xNAV in gx mode, which locked out good GNSS for the rest of the day (12-28)
    st = robot.run_job("planner return", [{"type": "run_path", "path": ret}])
    log({"return": st.get("state"), "why": st.get("abort_reason")})
    if st.get("state") != "stopped_ok":
        robot.obstacle_stop(True)
        return False, "return path: " + str(st.get("abort_reason"))
    fill = pcfg.get("fill_job", "Fill with water")
    steps = requests.get(robot.urls["jobs"] + "/api/jobs/" + q(fill), timeout=HTTP_TIMEOUT_S).json()["steps"]
    st = robot.run_job(fill, steps)
    log({"fill": st.get("state"), "why": st.get("abort_reason"), "log": st.get("step_log")})
    if st.get("state") != "stopped_ok" and "jammed" in str(st.get("abort_reason")):   # the turn at the stand, on gravel
        robot.clear_navigate()
        st = robot.run_job(fill, steps)
        log({"fill_retry": st.get("state"), "why": st.get("abort_reason"), "log": st.get("step_log")})
    if st.get("state") != "stopped_ok":
        return False, str(st.get("abort_reason"))
    skipped = next((e for e in st.get("step_log", []) if e.get("outcome") == "skipped_no_water"), None)
    return True, ("docked; fill skipped by waterbutt: " + str(skipped.get("reason"))) if skipped else "docked and filled"


def leave_and_route(robot, pcfg, tgt, log=print, approach=None):
    """From the waterbutt: the leave turn and path, then the planned route
    to the driven ground nearest tgt, ending facing it."""
    leave = pcfg.get("leave_path", "Safe waterbutt leave")
    d = yaml.safe_load((ROOT / "navigate" / "data" / f"{leave}.yaml").read_text())
    start = (d["points"] if isinstance(d, dict) else d)[0]
    p = robot.pose()
    if trips.distance_m((p["lat"], p["lon"]), (start["lat"], start["lon"])) > 1.0:
        log({"leave": "skipped - not at the waterbutt"})
        return _route(robot, tgt, log, approach)
    # Start from the path point nearest the robot: where it docks varies by
    # ~0.5 m, and the first legs are short, so the recorded start can leave it
    # just outside the first leg's clearance (2026-12-28: 0.50 m vs 0.50 m).
    pts = d["points"] if isinstance(d, dict) else d
    near = min(range(len(pts) - 1), key=lambda i: trips.distance_m((p["lat"], p["lon"]), (pts[i]["lat"], pts[i]["lon"])))
    pts = trips.trim_start(pts[near:])
    ok, code = robot.save_path("planner leave", pts)
    if not ok:
        return False, f"leave: could not save the path ({code})"
    robot.obstacle_stop(False)          # it starts docked against the stand - same as the return path
    robot.clear_navigate()              # 12-29: after a stall abort navigate once still said "a path is already running"
    try:
        st = robot.run_job("planner leave", [
            {"type": "turn_to_heading", "heading_deg": pcfg.get("leave_heading_deg", 210), "tolerance_deg": 20.0},
            {"type": "run_path", "path": "planner leave"}, {"type": "pause", "duration_s": 5}])
    finally:
        robot.obstacle_stop(True)
    log({"leave": st.get("state"), "why": st.get("abort_reason")})
    if st.get("state") != "stopped_ok":
        return False, "leave: " + str(st.get("abort_reason"))
    return _route(robot, tgt, log, approach)


ROUTE_STANDOFF_M = 1.8   # the route ends this far from the target: the whole plant in view, room to turn (12-29: ending 0.64 m away cut the plant off and the turn to the park point was refused)


def stop_short(points, tgt, standoff):
    """The first point along the route that is `standoff` from the target
    (interpolated), or the route's end if it never gets that close - or the
    start if the whole route is already within it."""
    pts = [tuple(p) for p in points]
    if trips.distance_m(pts[0], tgt) <= standoff:
        return pts[0]
    for a, b in zip(pts, pts[1:]):
        da, db = trips.distance_m(a, tgt), trips.distance_m(b, tgt)
        if db <= standoff < da:
            lo, hi = 0.0, 1.0
            for _ in range(30):         # bisect along a-b for the crossing
                m = (lo + hi) / 2
                pm = (a[0] + m * (b[0] - a[0]), a[1] + m * (b[1] - a[1]))
                lo, hi = (m, hi) if trips.distance_m(pm, tgt) > standoff else (lo, m)
            return (a[0] + lo * (b[0] - a[0]), a[1] + lo * (b[1] - a[1]))
    return pts[-1]


def _route(robot, tgt, log, approach=None):
    if approach:
        # (bearing from the target, distance): start the approach from that side,
        # facing the target - 12-29, Ben: the daisies along the border were
        # approached along it, ending on top of the next plant
        b, dist = approach
        goal = ne_to_ll(tgt, (dist * math.cos(math.radians(b)), dist * math.sin(math.radians(b))))
        ok, text = goto(robot, goal, (b + 180) % 360, name="planner route")
        log({"route_approach": text, "from_bearing": b, "dist_m": dist})
        return ok, text
    cor = routes.Corridor.load(HERE / "data" / "routes" / "corridor.npz")
    p = robot.pose()
    r = routes.route_to(cor, (p["lat"], p["lon"]), tgt)
    if not r.get("ok"):
        return False, "no route: " + r.get("why", "")
    end = stop_short(r["points"], tgt, ROUTE_STANDOFF_M)
    ok, text = goto(robot, end, trips.bearing_deg(end, tgt), name="planner route")
    log({"route": text, "length_m": r["length_m"]})
    return ok, text


AFTER_SAME_CONF = 0.6       # after-photo check: Haiku at least this sure it's the same plant -> "same"
AFTER_WRONG_CONF = 0.3      # not in view, or below this -> "not_same" (the fix isn't used); between -> "unsure"


def after_check(ans):
    """Verdict on Haiku's find() answer for the after photo (the robot facing
    the plant ~1.2 m away): {"verdict": same|unsure|not_same|unchecked,
    "confidence", "note"}. Look-alike heather pots came back 0.35-0.6 when
    right (LESSONS.md), so only a clear miss counts as the wrong plant."""
    if not ans or not ans.get("ok"):
        return {"verdict": "unchecked", "confidence": None, "note": (ans or {}).get("reason", "no answer")}
    c = float(ans.get("confidence") or 0)
    if not ans.get("in_view") or c < AFTER_WRONG_CONF:
        v = "not_same"
    elif c >= AFTER_SAME_CONF:
        v = "same"
    else:
        v = "unsure"
    return {"verdict": v, "confidence": round(c, 2), "note": ans.get("note", "")}


def visit(robot, store, pid, pcfg):
    """Approach, water, face, photo; the visit goes in the plant's history."""
    plant = store.get(pid)
    robot.notes = plant.get("notes", "")
    t = plant.get("found") or plant.get("target")
    ok, info = approach(robot, store.photo_path(pid).read_bytes(), plant.get("name", ""), pcfg["spout_landing_m"],
                        logger(HERE / "data" / "looks", pid),
                        prior=(t["lat"], t["lon"], float(t.get("sigma_m", 1.0))) if t else None)
    print("APPROACH", ok, json.dumps({k: v for k, v in info.items() if k != "looks"}, default=str), flush=True)
    if not ok:
        store.add_visit(pid, {"outcome": "not_found", "why": info.get("why")}, photo=robot.camera_jpeg())
        return False, info.get("why")
    steps = trips.water_steps(pcfg, info["park_heading"], info["face_heading"], float(plant.get("amount_l", 1.0)),
                              True, plant.get("name", "plant"))
    st = robot.run_job("planner water", steps)
    failed = next((e for e in st.get("step_log", []) if e.get("outcome") == "aborted"), {})
    if failed.get("index") == 0 and "obstacle" in str(failed.get("reason")):
        # the turn to the park heading refused by the plant itself (12-29 Pool daisy 2,
        # 0.20 m from the bush): soft, and close is the point - once more, stop off
        print("PARK TURN REFUSED - obstacle stop off for the water job", failed.get("reason"), flush=True)
        robot.obstacle_stop(False)
        try:
            st = robot.run_job("planner water", steps)
        finally:
            robot.obstacle_stop(True)
        failed = next((e for e in st.get("step_log", []) if e.get("outcome") == "aborted"), {})
    if failed.get("index") == 2 and "obstacle" in str(failed.get("reason")):
        # Watered, but the turn to face the target was refused: parked
        # alongside one pot of a row, its nose is at the next (2026-12-28,
        # Heather pot 1). Back up and turn from there for the after photo.
        print("FACE TURN REFUSED - backing up", robot.back_up(0.3), flush=True)
        st2 = robot.run_job("planner water", steps[2:])
        st = {**st2, "step_log": st.get("step_log", [])[:2] + st2.get("step_log", [])}
    photo_step = next((e for e in st.get("step_log", []) if e.get("type") == "photo"), {})
    photo = None
    if photo_step.get("file"):
        photo = requests.get(robot.urls["jobs"] + "/photos/" + photo_step["file"], timeout=10).content
    elif st.get("state") != "stopped_ok":
        photo = robot.camera_jpeg()          # what it saw when it stopped
    g = info["target"]
    ok = st.get("state") == "stopped_ok"
    check = None
    if photo_step.get("file") and photo:
        # Haiku compares the after photo with the reference (LESSONS.md: 12-29 Pool
        # daisy 1 watered as daisy 3 - only the after photo showed it)
        try:
            check = after_check(robot.find(store.photo_path(pid).read_bytes(), photo, plant.get("name", "")))
        except (requests.RequestException, ValueError) as e:
            check = {"verdict": "unchecked", "note": f"check failed: {e}"}
        print("AFTER CHECK", json.dumps(check), flush=True)
    wrong = bool(check and check["verdict"] == "not_same")
    visit_rec = {"outcome": "watered" if ok else "failed", "why": st.get("abort_reason"),
                 "litres": float(plant.get("amount_l", 1.0)), "pumped": False,
                 "park_heading_deg": round(info["park_heading"], 1),
                 "park": [float(x) for x in info["park"]] if info.get("park") else None}
    if check:
        visit_rec["after_check"] = check
    if wrong:
        visit_rec["wrong_plant"] = True            # the History page's "Not wrong" button undoes it
        visit_rec["wrong_by"] = "Haiku after-photo check"
    store.add_visit(pid, visit_rec, photo=photo, use_found=not wrong,
                    found={"lat": g["lat"], "lon": g["lon"], "sigma_m": g["sigma_m"],
                           "height_m": float(g.get("height_m") or 0)})
    if "planner" in robot.urls:                  # the map's Plants layer shows the new fix
        try:
            requests.post(robot.urls["planner"] + "/api/publish", timeout=HTTP_TIMEOUT_S)
        except requests.RequestException as e:
            print("couldn't ask the planner to republish:", e, flush=True)
    if wrong:
        return False, "after photo: not the same plant - " + check.get("note", "")
    return ok, "watered" if ok else str(st.get("abort_reason"))


ORBIT_RINGS_M = (3.5, 2.5, 1.5)     # data run: look from these distances...
ORBIT_STEP_DEG = 45             # ...every this many degrees round the plant
ORBIT_SNAP_M = 0.4              # a viewpoint moves at most this far onto driven ground
ORBIT_MIN_APART_M = 0.5         # two viewpoints closer than this are one


def orbit_views(cor, centre, start_bearing, rings=ORBIT_RINGS_M, step=ORBIT_STEP_DEG):
    """Viewpoints all round a plant on ground the robot has driven: for
    each bearing (from start_bearing round), each ring distance, the
    nearest driven cell if it's within ORBIT_SNAP_M and still 1-4 m from
    the plant. Returns [(lat, lon, ring_m, bearing_deg)]."""
    origin = centre
    out = []
    for k in range(int(round(360 / step))):
        b = (start_bearing + k * step) % 360
        for r in rings:
            vp = ne_to_ll(origin, (r * math.cos(math.radians(b)), r * math.sin(math.radians(b))))
            rc, d = cor.nearest_inside(cor.cell(*vp), ORBIT_SNAP_M)
            if rc is None:
                continue
            ll = cor.cell_latlon(rc)
            if not 1.0 <= trips.distance_m(ll, centre) <= 4.0:
                continue
            if any(trips.distance_m(ll, o[:2]) < ORBIT_MIN_APART_M for o in out):
                continue
            out.append((ll[0], ll[1], r, b))
    return out


def orbit(robot, ref, name, centre, log=print):
    """Data run (2026-12-29, Ben): look at a plant from all round, near and
    far, to find out afterwards which looks give good fixes. Moves over the
    safe routes only; a viewpoint it can't reach is looked from wherever it
    stopped. Every look is saved with the plant's id."""
    cor = routes.Corridor.load(HERE / "data" / "routes" / "corridor.npz")
    p = robot.pose()
    views = orbit_views(cor, centre, trips.bearing_deg(centre, (p["lat"], p["lon"])))
    log({"orbit_views": len(views)})
    done = []
    for lat, lon, r, b in views:
        ok, text = goto(robot, (lat, lon), trips.bearing_deg((lat, lon), centre), name="planner orbit")
        p = robot.pose()
        here = (p["lat"], p["lon"])
        log({"orbit_to": text, "ring_m": r, "bearing_deg": b})
        if any(trips.distance_m(here, d) < 0.2 for d in done):
            continue                                   # stuck where the last look was taken
        if not ok:
            turn(robot, trips.bearing_deg(here, centre))
        log(robot.look(ref, name))
        done.append(here)
    return len(done)


def _cfg():
    return yaml.safe_load((ROOT / "config.yaml").read_text())


if __name__ == "__main__":
    robot = Robot(_cfg())
    cmd = sys.argv[1]
    events.start("planner-cli")         # also closes sections a killed earlier run left open
    WHO = "Claude"                      # this command line is how Claude drives the planner
    _name = {}

    def plant_name(pid):
        if pid not in _name:
            try:
                _name[pid] = yaml.safe_load((HERE / "data" / "plants" / pid / "plant.yaml").read_text()).get("name") or pid
            except OSError:
                _name[pid] = pid
        return _name[pid]
    if cmd == "pose":
        print(json.dumps(robot.pose()))
    elif cmd == "look":
        pid = sys.argv[2]
        d = HERE / "data" / "plants" / pid
        plant = yaml.safe_load((d / "plant.yaml").read_text())
        robot.notes = plant.get("notes", "")
        res = robot.look((d / "photo.jpg").read_bytes(), plant.get("name", ""))
        stamp = time.strftime("%y%m%d_%H%M%S")
        out = HERE / "data" / "looks"
        out.mkdir(parents=True, exist_ok=True)
        (out / f"{stamp}.jpg").write_bytes(res.pop("jpeg", b"") or b"")
        (out / f"{stamp}.json").write_text(json.dumps(res, default=str, indent=1))
        print(stamp, json.dumps({k: res.get(k) for k in ("ok", "find", "ground", "turned_during_deg")}, default=str))
    elif cmd == "goto":
        print(goto(robot, (float(sys.argv[2]), float(sys.argv[3])), float(sys.argv[4]) if len(sys.argv) > 4 else None))
    elif cmd == "goto-path-end":
        end, hdg = path_end(sys.argv[2])
        print(goto(robot, end, hdg))
    elif cmd == "search":
        d = HERE / "data" / "plants" / sys.argv[2]
        plant = yaml.safe_load((d / "plant.yaml").read_text())
        robot.notes = plant.get("notes", "")
        res = search(robot, (d / "photo.jpg").read_bytes(), plant.get("name", ""), HERE / "data" / "looks")
        print("looks", res.get("looks"), "ground", res.get("ground"))
    elif cmd == "approach":
        d = HERE / "data" / "plants" / sys.argv[2]
        plant = yaml.safe_load((d / "plant.yaml").read_text())
        robot.notes = plant.get("notes", "")
        landing = _cfg()["services"]["planner"]["spout_landing_m"]
        ok, info = approach(robot, (d / "photo.jpg").read_bytes(), plant.get("name", ""), landing,
                            logger(HERE / "data" / "looks"))
        print("APPROACH", ok, json.dumps(info, default=str))
    elif cmd == "orbit":
        # orbit <pid>: from the waterbutt, round the plant looking, then back to dock
        pid = sys.argv[2]
        pcfg = _cfg()["services"]["planner"]
        import plants as plants_mod
        pl = plants_mod.PlantStore(HERE / "data").get(pid)
        t = pl.get("found") or pl["target"]
        robot.notes = pl.get("notes", "")
        top = events.begin("planner-cli", WHO, f"looking at {plant_name(pid)} from all round")
        ok, text = step_event(BY, f"leaving the waterbutt for {plant_name(pid)}", leave_and_route, robot, pcfg, (t["lat"], t["lon"]))
        print("LEAVE+ROUTE", ok, text, flush=True)
        n = 0
        if ok:
            def go_round():
                k = orbit(robot, (HERE / "data" / "plants" / pid / "photo.jpg").read_bytes(), pl.get("name", ""),
                          (t["lat"], t["lon"]), logger(HERE / "data" / "looks", pid))
                return True, f"{k} looks"
            n = step_event(BY, f"orbiting {plant_name(pid)}", go_round)[1]
            print("ORBIT", n, flush=True)
        robot.back_up(0.3)
        res = step_event(BY, "back to the waterbutt", dock_and_fill, robot, pcfg)
        print("DOCK", res, flush=True)
        events.end(top, "planner-cli", f"{n or 'no looks'}; {res[1]}", bool(ok and res[0]))
    elif cmd == "visit":
        import plants as plants_mod
        print(step_event(WHO, f"finding and parking at {plant_name(sys.argv[2])}", visit,
                         robot, plants_mod.PlantStore(HERE / "data"), sys.argv[2], _cfg()["services"]["planner"]))
    elif cmd == "trip":
        # the whole thing, from docked at the waterbutt, stopping at the first failure
        import plants as plants_mod
        store = plants_mod.PlantStore(HERE / "data")
        pcfg = _cfg()["services"]["planner"]
        pl = store.get(sys.argv[2])
        t = pl.get("found") or pl["target"]
        from_side = None
        if len(sys.argv) > 3:           # trip <pid> <bearing deg | plant id to come from> [distance m]
            a = sys.argv[3]
            if a.replace(".", "", 1).isdigit():
                b = float(a)
            else:
                o = store.get(a)
                ot = o.get("found") or o["target"]
                b = trips.bearing_deg((t["lat"], t["lon"]), (ot["lat"], ot["lon"]))
            from_side = (b, float(sys.argv[4]) if len(sys.argv) > 4 else 3.0)
        name = plant_name(sys.argv[2])
        top = events.begin("planner-cli", WHO, f"trip to {name}", link=f"planner:/pages/history?plant={sys.argv[2]}")
        ok, text = step_event(BY, f"leaving the waterbutt, driving to {name}", leave_and_route,
                              robot, pcfg, (t["lat"], t["lon"]), approach=from_side)
        print("LEAVE+ROUTE", ok, text, flush=True)
        if ok:
            ok, text = step_event(BY, f"finding and parking at {name}", visit, robot, store, sys.argv[2], pcfg)
            print("VISIT", ok, text, flush=True)
        if ok:
            robot.back_up(0.3)              # it ends facing the target ~1.2 m away: room to turn
            ok, text = step_event(BY, "back to the waterbutt to fill", dock_and_fill, robot, pcfg)
            print("DOCK+FILL", ok, text, flush=True)
        events.end(top, "planner-cli", "done" if ok else f"stopped: {text}"[:300], ok)
        print("TRIP", "ok" if ok else "stopped")
    elif cmd == "fill":
        robot.obstacle_stop(False)
        fill = _cfg()["services"]["planner"].get("fill_job", "Fill with water")
        steps = requests.get(robot.urls["jobs"] + "/api/jobs/" + q(fill), timeout=HTTP_TIMEOUT_S).json()["steps"]
        st = robot.run_job(fill, steps)
        print(st.get("state"), st.get("abort_reason"), json.dumps(st.get("step_log"), default=str))
    elif cmd in ("dock", "leave-route"):
        pcfg = _cfg()["services"]["planner"]
        if cmd == "dock":
            print(step_event(WHO, "back to the waterbutt to fill", dock_and_fill, robot, pcfg))
        else:
            import plants as plants_mod
            pl = plants_mod.PlantStore(HERE / "data").get(sys.argv[2])
            t = pl.get("found") or pl["target"]
            print(leave_and_route(robot, pcfg, (t["lat"], t["lon"])))
    elif cmd == "back":
        print(robot.back_up(float(sys.argv[2])))
    elif cmd == "job":
        if len(sys.argv) > 4:
            print("path", robot.save_path(sys.argv[2], json.loads(Path(sys.argv[4]).read_text())))
        print(json.dumps(robot.run_job(sys.argv[2], json.loads(Path(sys.argv[3]).read_text())), default=str))
