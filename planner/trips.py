"""The jobs a trip is made of - pure functions that build navigate paths and
jobs steps, so they can be tested at a desk. The planner runs them through
the jobs service one at a time, like gr6-ai's moves (gr6-ai/robot_io.py
_run_move_job): save a path in navigate, save a job in jobs, start it, wait.
It never drives the motors itself.

A trip is split where the planner has to look and decide - jobs has no
conditional steps (jobs-prd.md "Deferred: conditional steps"), so the
deciding happens in the planner, between jobs:

  out    turn to the leave heading, "Safe waterbutt leave", pause, the
         planned route to the driven ground nearest the target. Ends
         facing the target's estimated position.
  look   (planner) camera frame -> gr6-ai /api/find -> target.ground_point.
         Not seen: turn in steps and look again. Seen but not sure
         enough of the range: drive closer along the bearing, look again.
  park   drive straight to the park point (target.park_pose), slowly,
         obstacle stop on. (planner) look once more from there - the target
         is ~1.2 m ahead - and check the park point still holds.
  water  turn left to the park heading, water, turn right to face the
         target, photo.
  home   the route back to the start of "Safe waterbutt return", the
         "Safe waterbutt return" (GNSS left on), then the existing
         "Fill with water" job (QC turn + fill).
"""
import math

ROUTE_SPEED_MPS = 0.3
SLOW_SPEED_MPS = 0.15            # the last metres to a target, near walls and pots
CLEARANCE_M = 0.5                # same as the waterbutt paths
TURN_TOL_DEG = 8.0               # before a run_path: navigate's own entry check does the fine work
PARK_TURN_TOL_DEG = 3.0          # the water lands 1.2 m to the side: 3 deg is 6 cm there
LOOK_TURN_TOL_DEG = 5.0


def bearing_deg(a, b):
    """Bearing a -> b (lat, lon degrees), true, over a short distance."""
    dn = b[0] - a[0]
    de = (b[1] - a[1]) * math.cos(math.radians(a[0]))
    return math.degrees(math.atan2(de, dn)) % 360


def distance_m(a, b):
    dn = (b[0] - a[0]) * 111319.49
    de = (b[1] - a[1]) * 111319.49 * math.cos(math.radians(a[0]))
    return math.hypot(dn, de)


def path_points(latlons, speed_mps=ROUTE_SPEED_MPS, clearance_m=CLEARANCE_M):
    """navigate path points (same keys as the hand-taught paths), dropping
    points closer than 5 cm to the one before."""
    out = []
    for lat, lon in latlons:
        if out and distance_m((out[-1]["lat"], out[-1]["lon"]), (lat, lon)) < 0.05:
            continue
        out.append({"lat": round(lat, 8), "lon": round(lon, 8), "speed_mps": speed_mps,
                    "pump": False, "clearance_m": clearance_m})
    return out


def trim_start(points, min_m=0.5):
    """Drop a first leg shorter than min_m: navigate's lookahead (0.4 m) would
    reach past it, and its entry check would judge the robot against the
    second leg's heading instead. navigate accepts a start up to 1 m off the
    path, so starting from the next point is fine."""
    pts = list(points)
    while len(pts) > 2 and distance_m((pts[0]["lat"], pts[0]["lon"]), (pts[1]["lat"], pts[1]["lon"])) < min_m:
        pts.pop(0)
    return pts


def _turn(heading_deg, tol):
    return {"type": "turn_to_heading", "heading_deg": round(heading_deg % 360, 1), "tolerance_deg": tol}


def drive_steps(path_name, points):
    """Face along the first leg, then run the path."""
    a, b = (points[0]["lat"], points[0]["lon"]), (points[1]["lat"], points[1]["lon"])
    return [_turn(bearing_deg(a, b), TURN_TOL_DEG), {"type": "run_path", "path": path_name}]


def out_steps(cfg, route_path, route_points, target_latlon):
    """Leave the waterbutt and drive the planned route; end facing the target."""
    end = (route_points[-1]["lat"], route_points[-1]["lon"])
    steps = [_turn(cfg["leave_heading_deg"], 20.0), {"type": "run_path", "path": cfg["leave_path"]},
             {"type": "pause", "duration_s": 5}]
    if len(route_points) >= 2:
        steps += drive_steps(route_path, route_points)
    steps.append(_turn(bearing_deg(end, target_latlon), LOOK_TURN_TOL_DEG))
    return steps


def water_seconds(cfg, amount_l, last_on_tank):
    """Pumping time for this plant; the last on a tankful also drains the tank."""
    return round(amount_l * cfg["pump_s_per_litre"] + (cfg["drain_s"] if last_on_tank else 0))


def water_steps(cfg, park_heading_deg, face_heading_deg, amount_l, last_on_tank, label):
    return [_turn(park_heading_deg, PARK_TURN_TOL_DEG),
            {"type": "water", "duration_s": water_seconds(cfg, amount_l, last_on_tank)},
            _turn(face_heading_deg, LOOK_TURN_TOL_DEG),
            {"type": "photo", "label": label}]


def home_steps(cfg, home_path, home_points):
    """Back to the start of "Safe waterbutt return", in, and fill."""
    steps = drive_steps(home_path, home_points) if len(home_points) >= 2 else []
    return steps + [{"type": "run_path", "path": cfg["return_path"]}]   # GNSS left on - see robot_client.dock_and_fill
