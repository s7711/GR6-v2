"""Go to start: a one-off job that takes the robot from wherever it is to
the start of a path (or a job's or mission's first path) and lines it up
- turn to face the start, drive straight to it, turn onto the path's
first heading. Ben (2026-12-07): so he can watch the route for anything
in the way, instead of lining the robot up by hand. Same lead-in as
boresight's (aruco/boresight/drive.py), as a button on the navigate,
jobs and missions pages.

Distance limits, so it can't be sent off from indoors by mistake: up to
CONFIRM_M it just goes (navigate's own entry limit is 1 m); up to MAX_M
the page asks first; beyond MAX_M it's refused. Turns go the short way -
a one-off move, so the xNAV's preference for balanced turns doesn't
apply.
"""
import math

import geometry

PATH_NAME = "Go to start"
JOB_NAME = "Go to start"
CONFIRM_M = 1.0
MAX_M = 3.0
MIN_DRIVE_M = 0.2           # closer than this, only turn
SPEED_MPS = 0.2
CLEARANCE_M = 0.5
HEADING_LOOK_M = 0.3        # the path's first heading: towards its first point this far along


def first_path_of_job(steps):
    """The path of a job's first run_path step (missing type = run_path, as jobs.py)."""
    return next((s["path"] for s in steps if s.get("type", "run_path") == "run_path"), None)


def path_heading(points):
    """Bearing (deg) from a path's first point to the first point at least
    HEADING_LOOK_M along it (or its last point), so a dense or jittery
    start doesn't set it."""
    p0 = points[0]
    for p in points[1:]:
        n, e = geometry.to_local(p["lat"], p["lon"], p0["lat"], p0["lon"])
        if math.hypot(n, e) >= HEADING_LOOK_M:
            break
    n, e = geometry.to_local(p["lat"], p["lon"], p0["lat"], p0["lon"])
    return math.degrees(math.atan2(e, n)) if math.hypot(n, e) > 0.01 else None


def plan(robot, points, confirmed=False):
    """robot: {"lat", "lon", "heading_deg"} (degrees). points: the target
    path's points. Returns {"ok", "reason"?, "needs_confirm"?, "distance_m",
    "bearing_deg", "steps", "path_points"}; path_points is None when the
    robot is close enough only to turn."""
    if len(points) < 2:
        return {"ok": False, "reason": "the path has fewer than 2 points"}
    start = points[0]
    n, e = geometry.to_local(start["lat"], start["lon"], robot["lat"], robot["lon"])
    dist = math.hypot(n, e)
    bearing = math.degrees(math.atan2(e, n)) % 360
    out = {"distance_m": round(dist, 2), "bearing_deg": round(bearing, 1)}
    if dist > MAX_M:
        return {**out, "ok": False,
                "reason": f"the start is {dist:.1f} m away - more than {MAX_M:.0f} m, so drive nearer first"}
    if dist > CONFIRM_M and not confirmed:
        return {**out, "ok": False, "needs_confirm": True,
                "reason": f"the start is {dist:.1f} m away, bearing {bearing:.0f}°"}
    final = path_heading(points)
    steps, path_points = [], None
    if dist >= MIN_DRIVE_M:
        steps.append({"type": "turn_to_heading", "heading_deg": round(bearing, 1)})
        steps.append({"type": "run_path", "path": PATH_NAME})
        path_points = [
            {"lat": robot["lat"], "lon": robot["lon"], "speed_mps": SPEED_MPS, "pump": False, "clearance_m": CLEARANCE_M},
            {"lat": start["lat"], "lon": start["lon"], "speed_mps": SPEED_MPS, "pump": False, "clearance_m": CLEARANCE_M},
        ]
    if final is not None:
        steps.append({"type": "turn_to_heading", "heading_deg": round(final, 1)})
    return {**out, "ok": True, "steps": steps, "path_points": path_points}
