"""Generate the capture path and drive it.

This is the robot-control half of the bore-sight job, and it belongs
here rather than with the operator: Ben plants the markers and puts the
robot outside, this drives it round the rectangle and produces the data.

The pattern (Ben, 2026-12-03) is a radial fan centred on the panel:

  * every capture leg drives straight in at the panel, from an outer
    radius to an inner one, along one of a set of angles either side of
    square-on. The markers stay near the middle of the image, so the
    whole leg is useful, and as the robot closes in the outer markers
    spread towards the image edges, which is where camera roll shows.
  * the robot only drives forwards, so between capture legs it drives
    back out (camera facing away, at the faster speed) to the start of
    the next one.

It replaced slanted "past" legs (2026-09-16 to 2026-12-02) that, through
a sequencing slip, all slanted the same way: the markers were always on
the right of the image and the southern one was mostly out of frame.

Facing comes from placement.marker_targets(), never from layouts.py's
hard-coded study constant: the two pick opposite ends of the same axis
on this box, and fanning round the wrong end would photograph the backs
of the markers.
"""

import math
import sys
import time
from pathlib import Path

import numpy as np
import requests

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from shared.geodesy import lla_to_ned, ned_to_lla  # noqa: E402

import placement  # noqa: E402

SPEED_MPS = 0.2
# Approach legs (radius decreasing, driving in towards the panel) go
# slower than retreat legs (radius increasing, driving back out): the
# marker is closest to leaving the frame right as the robot arrives at
# the near radius, so slowing down there buys more frames of exactly the
# view that's scarcest — not "more data" in general, since INS heading
# error is correlated over ~30s and extra frames of the same geometry
# are close to free lunch already spent, but more of the specific frames
# where a marker is about to drop off the image edge (Ben, 2026-09-16).
APPROACH_SPEED_MPS = 0.12
RETURN_SPEED_MPS = 0.3
CLEARANCE_M = 0.5

# The fan's shape. Angles are measured from square-on to the panel (0 =
# straight in along its facing), positive clockwise seen from above, so
# the capture legs run in at face_bearing + angle + 180. The inner radius
# keeps the robot off the plank; the outer stays inside ArUco's ~4 m
# range. Ben sets these on the page before planning (see fan_settings);
# these are the defaults.
FAN_DEFAULTS = {
    "start_deg": -60.0,
    "end_deg": 60.0,
    "step_deg": 10.0,
    "r_inner_m": 1.2,
    "r_outer_m": 2.5,
}
FAN_LIMITS_DEG = 90.0     # beyond square-on to the plank's own line is behind it
FAN_MIN_STEP_DEG = 2.0
FAN_MAX_LEGS = 61
FAN_MIN_RADIUS_M = 0.5
FAN_MAX_RADIUS_M = 5.0

LEG_PATH_PREFIX = "Boresight leg"
JOB_NAME = "Boresight capture"
# The lead-in is a ONE-OFF drive to wherever the pattern happens to
# start - valid only for the position the robot was standing in when
# the job was built. A multi-pass run reuses the same saved JOB_NAME job
# for every pass via driver.start(), and after pass 1 the robot is
# wherever the last leg left it, not back at that original position -
# so the lead-in must be its own separate job, run once before the pass
# loop starts, never folded into the job that repeats (found live
# 2026-09-23: pass 3 failed navigate's entry check trying to re-run a
# stale "Boresight leg approach" leg built for pass 1's starting spot).
APPROACH_JOB_NAME = "Boresight approach"
# Below this, the robot is already close enough to leg 0's start that a
# dedicated approach leg would be a near-zero-length run_path step (which
# navigate's entry check would reject anyway) - just turn onto leg 0's
# heading directly.
MIN_APPROACH_LEG_M = 0.3
# Forcing a turn the long way round needs the arc split into pieces each
# comfortably under 180 degrees, or the controller's own shortest-way
# logic just takes the short side of each piece instead. Three is plenty
# (a 359-degree forced turn splits into 120s).
FORCED_TURN_PIECES = 3


def _ne_to_lla(ne, lat0, lon0):
    lat, lon, _ = ned_to_lla(float(ne[0]), float(ne[1]), 0.0, lat0, lon0, 0.0)
    return lat, lon


def fan_settings(raw=None):
    """(settings, problems): raw merged over FAN_DEFAULTS and checked.
    problems is empty when the settings can be used."""
    settings = dict(FAN_DEFAULTS)
    problems = []
    for key, value in (raw or {}).items():
        if key not in FAN_DEFAULTS:
            continue
        try:
            settings[key] = float(value)
        except (TypeError, ValueError):
            problems.append(f"{key} is not a number")
    if problems:
        return settings, problems
    start, end, step = settings["start_deg"], settings["end_deg"], settings["step_deg"]
    inner, outer = settings["r_inner_m"], settings["r_outer_m"]
    if not (-FAN_LIMITS_DEG <= start < end <= FAN_LIMITS_DEG):
        problems.append(f"angles must run from start to a larger end, within +/-{FAN_LIMITS_DEG:g} deg")
    if step < FAN_MIN_STEP_DEG:
        problems.append(f"step must be at least {FAN_MIN_STEP_DEG:g} deg")
    elif not problems and len(fan_angles(settings)) > FAN_MAX_LEGS:
        problems.append(f"more than {FAN_MAX_LEGS} legs - use a bigger step")
    if not (FAN_MIN_RADIUS_M <= inner < outer <= FAN_MAX_RADIUS_M):
        problems.append(f"radii must be {FAN_MIN_RADIUS_M:g} m <= inner < outer <= {FAN_MAX_RADIUS_M:g} m")
    return settings, problems


def fan_angles(settings):
    """start, start+step, ... up to end (end included when it lands on a
    step, give or take rounding)."""
    start, end, step = settings["start_deg"], settings["end_deg"], settings["step_deg"]
    count = int(math.floor((end - start) / step + 1e-6)) + 1
    return [start + k * step for k in range(count)]


def drive_order(n):
    """Order to drive n fan angles in so that each is driven in exactly
    once and the pass ends next to where it began:

      out across the fan on the even indices, back on the odd ones -
      0, 2, 4, ..., then ..., 5, 3, 1.

    Between capture legs the robot drives back out towards the next one,
    so that outward drive runs roughly along the skipped angle in
    between. After the last leg (index 1) the closing drive back out to
    index 0's start is short, so the next pass starts where this one
    began."""
    return list(range(0, n, 2)) + list(range(n - 1 - (n % 2 == 1), 0, -2))


def build_chain(face_bearing_deg, fan=None):
    """The capture legs, in driving order, as (outer_ne, inner_ne) pairs
    relative to the panel: each drives straight in at it."""
    settings = fan if fan is not None else FAN_DEFAULTS
    angles = fan_angles(settings)
    legs = []
    for i in drive_order(len(angles)):
        a = math.radians(face_bearing_deg + angles[i])
        direction = np.array([math.cos(a), math.sin(a)])
        legs.append((settings["r_outer_m"] * direction, settings["r_inner_m"] * direction))
    return legs


def turn_stats(points):
    """Signed heading changes along a path: {net_deg, left, right}.

    `net_deg` near zero and left/right roughly balanced is what keeps the
    xNAV650 happy — a path that only ever turns one way is the thing to
    avoid.
    """
    if len(points) < 3:
        return {"net_deg": 0.0, "left": 0, "right": 0}
    lat0, lon0 = points[0]["lat"], points[0]["lon"]
    local = [lla_to_ned(p["lat"], p["lon"], 0.0, lat0, lon0, 0.0)[:2] for p in points]
    headings = [math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
                for a, b in zip(local, local[1:])]
    net, left, right = 0.0, 0, 0
    for h0, h1 in zip(headings, headings[1:]):
        delta = (h1 - h0 + 180.0) % 360.0 - 180.0
        net += delta
        if delta > 5.0:
            right += 1
        elif delta < -5.0:
            left += 1
    return {"net_deg": net, "left": left, "right": right}


# Turn-in-place tolerance (Ben, 2026-12-10, was 8 deg): near the end of a
# turn the proportional control creeps at ~0.03 m/s per wheel when the
# tolerance is that tight, which stalls on gravel and trips the Pico's
# stall cutoff; path following copes with a larger initial heading error.
# Also the vision capture grid's (vision-maps/capture_grid.py uses turn_steps).
TURN_TOLERANCE_DEG = 20.0


def turn_steps(from_heading_deg, to_heading_deg, want_sign, tolerance_deg=None):
    """turn_to_heading steps taking the robot from one heading to another,
    turning in the direction `want_sign` (+1 right, -1 left, 0 don't care).

    navigate's turn controller is explicitly "shortest-way proportional
    heading control" (turn_control.py), so asking for a heading does NOT
    let you choose which way it goes round. If the shortest way is the
    wrong direction, the only way to force the other is to break the turn
    into intermediate headings, each of which is itself a shortest-way
    turn in the direction wanted. (Ben, 2026-09-16 — without this, the
    intended left/right alternation is silently whatever the controller
    felt like, which for the xNAV650 is the thing being avoided.)
    """
    if tolerance_deg is None:
        tolerance_deg = TURN_TOLERANCE_DEG
    delta = (to_heading_deg - from_heading_deg + 180.0) % 360.0 - 180.0
    if want_sign == 0 or delta == 0 or (delta > 0) == (want_sign > 0):
        return [{"type": "turn_to_heading", "heading_deg": round(to_heading_deg, 1),
                 "tolerance_deg": tolerance_deg}]
    # Go the long way: same total rotation, opposite sign.
    long_way = delta - 360.0 * (1 if delta > 0 else -1)
    steps = []
    for piece in range(1, FORCED_TURN_PIECES + 1):
        heading = from_heading_deg + long_way * piece / FORCED_TURN_PIECES
        steps.append({"type": "turn_to_heading",
                      "heading_deg": round((heading + 180.0) % 360.0 - 180.0, 1),
                      "tolerance_deg": tolerance_deg})
    return steps


# A leg is trimmed to the stretch where the camera can see a marker
# (approach legs) - checked every TRIM_STEP_M along it. Below
# MIN_LEG_M, a leg isn't worth driving at all.
TRIM_STEP_M = 0.05
MIN_LEG_M = 0.8
MIN_RETREAT_M = 0.3  # shorter than this, the robot just turns onto the next approach
DEFAULT_DXC_B = (0.0775, 0.002, -0.07)  # config.yaml aruco.camera_extrinsics.d_xc_b


def marker_layout(markers, face_bearing_deg, lat0, lon0):
    """The surveyed markers as a sim.Layout in the box's local frame.
    The survey gives each marker's position, not its height, so they're
    taken to be at the plank's standard height."""
    import layouts
    import sim

    down = float(layouts.height_to_down(layouts.RECOMMENDED_HEIGHT_M))
    positions = [[*lla_to_ned(m["lat"], m["lon"], 0.0, lat0, lon0, 0.0)[:2], down] for m in markers]
    hprs = [[face_bearing_deg - 180.0, 0.0, 0.0]] * len(markers)
    return sim.Layout([m.get("id", k) for k, m in enumerate(markers)], positions, hprs)


def _sees_a_marker(points_ne, heading_deg, layout, hpr_cb, dxc_b, camera):
    """Boolean mask: from each point, driving along heading_deg, can the
    camera see at least one marker? Same gates as the simulator (range,
    obliquity, size, all corners in frame)."""
    import sim

    n = len(points_ne)
    pos_n = np.column_stack([points_ne, np.zeros(n)])
    hpr = np.column_stack([np.full(n, heading_deg), np.zeros(n), np.zeros(n)])
    camera_matrix, dist_coeffs = camera if camera is not None else (None, None)
    seen = np.zeros(n, dtype=bool)
    for k in range(len(layout)):
        ok, _ = sim.visible(pos_n, hpr, layout, k, np.asarray(hpr_cb, dtype=float),
                            np.asarray(dxc_b, dtype=float), camera_matrix, dist_coeffs)
        seen |= ok
    return seen


def _longest_run(mask):
    """(first, last) index of the longest run of True in mask, or None."""
    best, start = None, None
    for i, v in enumerate(list(mask) + [False]):
        if v and start is None:
            start = i
        elif not v and start is not None:
            if best is None or (i - 1 - start) > (best[1] - best[0]):
                best = (start, i - 1)
            start = None
    return best


def build_job(box_points, face_bearing_deg, panel_lat, panel_lon, markers=None,
              hpr_cb=(0.0, 0.0, 0.0), dxc_b=DEFAULT_DXC_B, camera=None,
              turn_tolerance_deg=None, robot_lat=None, robot_lon=None, robot_heading_deg=None,
              fan=None):
    """Turn the fan into (leg_paths, job_steps, info).

    leg_paths: [(path_name, [point, point]), ...] to save into navigate.
    job_steps: run_path / turn_to_heading, alternating.

    Rules (Ben, 2026-11-30):
      * The boundary is any simple polygon (see placement.boundary_polygon)
        and the robot works right up to it - no inner margin.
      * Each APPROACH leg (driving in towards the plank, slowly) is
        trimmed to the stretch where the camera can actually see a marker
        and that is inside the boundary - driving slowly where nothing
        can be seen is wasted time. The simulator's own visibility gates
        decide (see _sees_a_marker), using the active camera calibration.
        A first idea was to stop at a line square to the plank through
        its end marker; the simulator showed that would throw away the
        most useful approach legs on the open side while still driving
        blind on the other.
      * RETREAT legs (driving back out, camera facing away) see nothing
        and stay as they are: straight from where one approach ends to
        where the next begins, at the faster speed. Reversing would need
        the path follower to drive backwards, which it doesn't.
      * The job is a closed loop (2026-12-03): a last retreat back to the
        first approach's start and a turn onto its heading, so every pass
        starts exactly where the one before ended.
      * Turns between legs alternate right and left, so the xNAV's Kalman
        filter sees both (see turn_steps). Ben, 2026-12-03: keep it that
        simple, whichever side of square-on the robot is.

    fan: the fan's shape (see fan_settings); FAN_DEFAULTS when omitted.

    markers: the survey's markers ([{"id", "lat", "lon"}, ...]). Without
    them (tests of the pattern alone) three are assumed on the plank's
    usual 0.5 m spacing.
    camera: (camera_matrix, dist_coeffs) - the active calibration.
    """
    info = placement.boundary_polygon(box_points)
    if not info["ok"]:
        return None, None, {**info, "is_box": False}

    lat0, lon0 = info["centroid"]
    local = info["local"]
    panel_ne = np.array(lla_to_ned(panel_lat, panel_lon, 0.0, lat0, lon0, 0.0)[:2])
    if markers is None:
        across = math.radians(face_bearing_deg + 90.0)
        markers = []
        for k, offset in enumerate((-0.5, 0.0, 0.5)):
            ne = panel_ne + offset * np.array([math.cos(across), math.sin(across)])
            lat, lon = _ne_to_lla(ne, lat0, lon0)
            markers.append({"id": 20 + k, "lat": lat, "lon": lon})
    layout = marker_layout(markers, face_bearing_deg, lat0, lon0)

    fan, fan_problems = fan_settings(fan)
    if fan_problems:
        return None, None, {**info, "is_box": True, "problems": fan_problems}
    chain = build_chain(face_bearing_deg, fan)
    # As designed, before trimming: in, out to the next, in, ... and back
    # out to the first.
    corners = [panel_ne + q for leg in chain for q in leg] + [panel_ne + chain[0][0]]
    ideal_legs = [[_ne_to_lla(p, lat0, lon0), _ne_to_lla(q, lat0, lon0)]
                  for p, q in zip(corners, corners[1:])]

    approaches, trimmed, dropped = [], 0, 0
    for index in range(len(chain)):
        a, b = panel_ne + chain[index][0], panel_ne + chain[index][1]
        length = float(np.linalg.norm(b - a))
        count = max(2, int(length / TRIM_STEP_M) + 1)
        samples = a + np.outer(np.linspace(0.0, 1.0, count), b - a)
        heading = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        useful = placement.inside_polygon(local, samples) & _sees_a_marker(
            samples, heading, layout, hpr_cb, dxc_b, camera)
        run = _longest_run(useful)
        if run is None or float(np.linalg.norm(samples[run[1]] - samples[run[0]])) < MIN_LEG_M:
            dropped += 1
            continue
        if run != (0, count - 1):
            trimmed += 1
        approaches.append((index, samples[run[0]], samples[run[1]]))

    # The route: approach, retreat to the next approach's start, approach,
    # ... and a last retreat back to the first approach's start. Legs are
    # numbered in driving order.
    legs = []  # (name, start_ne, end_ne, speed)
    retreats_outside = 0

    def retreat(frm, to):
        nonlocal retreats_outside
        count = max(2, int(float(np.linalg.norm(to - frm)) / TRIM_STEP_M) + 1)
        line = frm + np.outer(np.linspace(0.0, 1.0, count), to - frm)
        if not placement.inside_polygon(local, line).all():
            retreats_outside += 1
        legs.append((f"{LEG_PATH_PREFIX} {len(legs):02d}", frm, to, RETURN_SPEED_MPS))

    for k, (index, s, e) in enumerate(approaches):
        if k > 0:
            prev_end = legs[-1][2]
            if float(np.linalg.norm(s - prev_end)) >= MIN_RETREAT_M:
                retreat(prev_end, s)
            else:
                s = prev_end  # close enough: start the approach where the robot already is
        legs.append((f"{LEG_PATH_PREFIX} {len(legs):02d}", s, e, APPROACH_SPEED_MPS))
    closes_loop = False
    if len(legs) > 1:
        home = legs[0][1]
        if float(np.linalg.norm(home - legs[-1][2])) >= MIN_RETREAT_M:
            retreat(legs[-1][2], home)
            closes_loop = True

    leg_paths, steps, turn_signs = [], [], []
    previous_heading = None
    for name, s, e, speed in legs:
        points = []
        for ne in (s, e):
            lat, lon = _ne_to_lla(ne, lat0, lon0)
            points.append({"lat": lat, "lon": lon, "speed_mps": speed,
                           "pump": False, "clearance_m": CLEARANCE_M})
        leg_paths.append((name, points))
        heading = math.degrees(math.atan2(e[1] - s[1], e[0] - s[0]))
        if steps:
            # Alternate which way each turn goes round. turn_to_heading
            # always takes the shortest way, so this has to be forced.
            want = 1 if (len(leg_paths) % 2 == 0) else -1
            steps.extend(turn_steps(previous_heading, heading, want, turn_tolerance_deg))
            turn_signs.append(want)
        steps.append({"type": "run_path", "path": name})
        previous_heading = heading
    if closes_loop:
        # Back onto the first leg's heading, ready for the next pass.
        s0, e0 = legs[0][1], legs[0][2]
        first_heading = math.degrees(math.atan2(e0[1] - s0[1], e0[0] - s0[0]))
        want = 1 if ((len(leg_paths) + 1) % 2 == 0) else -1
        steps.extend(turn_steps(previous_heading, first_heading, want, turn_tolerance_deg))
        turn_signs.append(want)

    if leg_paths and robot_lat is not None and robot_lon is not None and robot_heading_deg is not None:
        lead_in_steps = []
        first_start, first_end = leg_paths[0][1][0], leg_paths[0][1][1]
        robot_ne = np.array(lla_to_ned(robot_lat, robot_lon, 0.0, lat0, lon0, 0.0)[:2])
        start_ne = np.array(lla_to_ned(first_start["lat"], first_start["lon"], 0.0, lat0, lon0, 0.0)[:2])
        end_ne = np.array(lla_to_ned(first_end["lat"], first_end["lon"], 0.0, lat0, lon0, 0.0)[:2])
        current_heading = robot_heading_deg
        approach_dist = float(np.linalg.norm(start_ne - robot_ne))
        if approach_dist >= MIN_APPROACH_LEG_M:
            approach_name = f"{LEG_PATH_PREFIX} approach"
            approach_heading = math.degrees(math.atan2(start_ne[1] - robot_ne[1],
                                                        start_ne[0] - robot_ne[0]))
            lead_in_steps.extend(turn_steps(current_heading, approach_heading, 0, turn_tolerance_deg))
            lead_in_steps.append({"type": "run_path", "path": approach_name})
            leg_paths = [(approach_name, [
                {"lat": robot_lat, "lon": robot_lon, "speed_mps": SPEED_MPS,
                 "pump": False, "clearance_m": CLEARANCE_M},
                dict(first_start),
            ])] + leg_paths
            current_heading = approach_heading
        first_leg_heading = math.degrees(math.atan2(end_ne[1] - start_ne[1], end_ne[0] - start_ne[0]))
        lead_in_steps.extend(turn_steps(current_heading, first_leg_heading, 0, turn_tolerance_deg))
        steps = lead_in_steps + steps

    info = dict(info)
    info["is_box"] = True  # kept for callers that still ask; any simple polygon will do now
    info["approach_count"] = len(approaches)
    info["approaches_designed"] = len(chain)
    info["fan"] = fan
    info["closes_loop"] = closes_loop
    info["approaches_trimmed"] = trimmed
    info["legs_dropped"] = dropped
    info["retreats_outside"] = retreats_outside
    info["ideal_legs"] = [[{"lat": a[0], "lon": a[1]}, {"lat": b[0], "lon": b[1]}] for a, b in ideal_legs]
    info["usable_box"] = [dict(zip(("lat", "lon"), _ne_to_lla(q, lat0, lon0))) for q in local]
    info["panel_inside_box"] = bool(placement.inside_polygon(local, panel_ne)[0])
    info["clearance_ahead_m"] = float(placement._clearance(local, panel_ne, face_bearing_deg))
    info["leg_count"] = len(leg_paths)
    leg_lengths_m = [
        float(np.linalg.norm(np.array(lla_to_ned(p[1]["lat"], p[1]["lon"], 0.0, lat0, lon0, 0.0)[:2])
                             - np.array(lla_to_ned(p[0]["lat"], p[0]["lon"], 0.0, lat0, lon0, 0.0)[:2])))
        for _n, p in leg_paths]
    info["length_m"] = sum(leg_lengths_m)
    # Legs run at different speeds (see APPROACH_SPEED_MPS/RETURN_SPEED_MPS),
    # so a single length/SPEED_MPS estimate would be wrong - sum each leg's
    # own duration instead. Both points of a leg share one speed_mps.
    info["seconds"] = sum(length / p[0]["speed_mps"] for length, (_n, p) in zip(leg_lengths_m, leg_paths))
    info["turn_count"] = sum(1 for s in steps if s["type"] == "turn_to_heading")
    info["turns_left"] = sum(1 for x in turn_signs if x < 0)
    info["turns_right"] = sum(1 for x in turn_signs if x > 0)
    return leg_paths, steps, info


class JobDriver:
    """Saves the legs into navigate and the job into jobs, then runs it.

    Server-to-server on localhost, the same convention jobs/app.py uses
    to reach waterbutt. The run itself goes through jobs rather than
    navigate directly, because jobs is what knows how to sequence
    run_path and turn_to_heading steps — and turning on the spot between
    straight legs is the whole reason this pattern is driveable.
    """

    def __init__(self, navigate_base_url, jobs_base_url, timeout_s=10.0):
        self.navigate = navigate_base_url
        self.jobs = jobs_base_url
        self.timeout_s = timeout_s

    def save(self, leg_paths, steps, job_name=JOB_NAME):
        for name, points in leg_paths:
            # navigate's api_save_path wants {"points": [...]}, not a bare list.
            r = requests.post(f"{self.navigate}/api/paths/{name}",
                              json={"points": points}, timeout=self.timeout_s)
            r.raise_for_status()
        r = requests.post(f"{self.jobs}/api/jobs/{job_name}",
                          json={"steps": steps}, timeout=self.timeout_s)
        r.raise_for_status()
        return r.json() if r.content else {}

    def start(self, job_name=JOB_NAME):
        return requests.post(f"{self.jobs}/control/start", json={"name": job_name},
                             timeout=self.timeout_s).json()

    def resume(self):
        """jobs' Resume: the last job again, from the step it stopped on."""
        return requests.post(f"{self.jobs}/control/resume", json={},
                             timeout=self.timeout_s).json()

    def cleanup(self):
        """Delete the paths and jobs this module generates, and nothing else.

        Ben's own recorded "Boresight limits" and "Boresight figure8"
        share the "Boresight" prefix, so this matches exactly what
        build_job creates (numbered legs, the approach leg, and the path
        an early version saved under the job's name) rather than
        anything starting with "Boresight". Jobs go first so no job is
        left pointing at a deleted path.
        """
        removed_jobs, removed_paths = [], []
        for name in (JOB_NAME, APPROACH_JOB_NAME):
            r = requests.delete(f"{self.jobs}/api/jobs/{name}", timeout=self.timeout_s)
            if r.status_code != 404:
                r.raise_for_status()
                removed_jobs.append(name)
        listed = requests.get(f"{self.navigate}/api/paths", timeout=self.timeout_s).json()
        for entry in listed:
            name = entry["name"]
            if name.startswith(f"{LEG_PATH_PREFIX} ") or name == JOB_NAME:
                r = requests.delete(f"{self.navigate}/api/paths/{name}", timeout=self.timeout_s)
                if r.status_code != 404:
                    r.raise_for_status()
                    removed_paths.append(name)
        return {"removed_jobs": removed_jobs, "removed_paths": removed_paths}

    def stop(self):
        requests.post(f"{self.jobs}/control/stop", timeout=self.timeout_s)

    def status(self):
        return requests.get(f"{self.jobs}/control/status", timeout=self.timeout_s).json()

    def wait_until_idle(self, poll_s=1.0, should_stop=None):
        """Block until the job finishes, returning its final status.

        `should_stop` is checked each poll so stopping the capture from
        the page halts the robot too — otherwise it would carry on round
        the pattern with nothing recording.
        """
        while True:
            status = self.status()
            if status.get("state") != "running":
                return status
            if should_stop is not None and should_stop():
                self.stop()
                return self.status()
            time.sleep(poll_s)
