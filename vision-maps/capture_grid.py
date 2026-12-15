"""Capture grid: a job that drives a convex boundary in straight lines,
SPACING apart, in several directions, for building vision maps.

Ben's design (2026-12-06): each direction is a zigzag over the polygon's
chords - straight along a chord, slanted back to the next chord's start
(A0->B0, B0->A1, A1->B1, ...). Every leg is a straight run_path; between
legs the robot turns on the spot, alternately left and right (boresight's
turn_steps), because the xNAV prefers balanced turns. Directions are
STEP degrees apart from the first edge's direction; a line and its
reverse are the same set, so STEP divides 180.

Convex only (Ben, 2026-12-07): a bigger area is covered by several
convex boundaries, one job each, and their maps merged. A chord of a
concave polygon can leave it.

The boundary is a navigate path, checked by boresight's
boundary_polygon (a last point on top of the first is the closing point,
edges mustn't cross). Saved as the job "Vision grid <boundary>" with
legs "Vision grid <boundary> leg NN".
"""
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
for p in (REPO, REPO / "aruco" / "boresight"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
from drive import turn_steps  # noqa: E402
from placement import boundary_polygon  # noqa: E402
from shared.geodesy import ned_to_lla  # noqa: E402

STEPS_DEG = (30, 45, 60, 90)
MIN_CHORD_M = 1.0
CLEARANCE_M = 0.5
TURN_S = 10.0              # per turn on the spot, for the estimate (grid1: 87 legs, 31 min)
COLLINEAR_DEG = 3.0        # a corner this close to straight isn't a dent
JOB_PREFIX = "Vision grid"


def job_name(boundary):
    return f"{JOB_PREFIX} {boundary}"


def leg_name(boundary, i):
    return f"{job_name(boundary)} leg {i:02d}"


def concave_corners(P):
    """Indices of corners that turn the other way from the polygon as a
    whole (a dent). Nearly straight corners don't count."""
    n = len(P)
    area2 = sum(P[i][0] * P[(i + 1) % n][1] - P[(i + 1) % n][0] * P[i][1] for i in range(n))
    sense = 1 if area2 > 0 else -1
    out = []
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]
        u, v = (b[0] - a[0], b[1] - a[1]), (c[0] - b[0], c[1] - b[1])
        turn = math.degrees(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]))
        if turn * sense < -COLLINEAR_DEG:
            out.append(i)
    return out


def chords(P, bearing_deg, spacing):
    """Chords of convex polygon P [(n, e)] along bearing, `spacing` apart
    across it and centred, at least MIN_CHORD_M long."""
    u = (math.cos(math.radians(bearing_deg)), math.sin(math.radians(bearing_deg)))
    v = (-u[1], u[0])
    off = [p[0] * v[0] + p[1] * v[1] for p in P]
    lo, hi = min(off), max(off)
    n = int((hi - lo) // spacing)
    start = lo + (hi - lo - n * spacing) / 2
    out = []
    for k in range(n + 1):
        c = start + k * spacing
        ts = []
        for i in range(len(P)):
            a, b = P[i], P[(i + 1) % len(P)]
            oa, ob = off[i], off[(i + 1) % len(P)]
            if (oa - c) * (ob - c) < 0:
                f = (c - oa) / (ob - oa)
                ts.append((a[0] + f * (b[0] - a[0])) * u[0] + (a[1] + f * (b[1] - a[1])) * u[1])
        if len(ts) >= 2 and max(ts) - min(ts) >= MIN_CHORD_M:
            def pt(t):
                return (c * v[0] + t * u[0], c * v[1] + t * u[1])
            out.append((pt(min(ts)), pt(max(ts))))
    return out


def heading(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def plan(boundary, points, spacing=0.5, speed=0.3, step_deg=45, first_edge=None):
    """Plan the job for a boundary path (its list of points with lat/lon).

    Returns a dict: ok, problems; edges (length, bearing - for choosing
    the first direction); polygon (local north/east m); sets (each a list
    of points, one per direction); leg_paths [(name, path points)];
    steps (the job); and the summary numbers."""
    out = {"ok": False, "problems": [], "boundary": boundary, "job": job_name(boundary)}
    if step_deg not in STEPS_DEG:
        out["problems"].append(f"angle step must be one of {', '.join(map(str, STEPS_DEG))} degrees")
    if not 0.1 <= spacing <= 5:
        out["problems"].append("line spacing must be 0.1-5 m")
    if not 0.05 <= speed <= 1.0:
        out["problems"].append("speed must be 0.05-1.0 m/s")
    poly = boundary_polygon(points)
    out["problems"] += poly["problems"]
    if poly["local"] is None:
        return out
    P = [tuple(map(float, p)) for p in poly["local"]]
    lat0, lon0 = poly["centroid"]
    n = len(P)
    out["polygon"] = [list(p) for p in P]
    out["edges"] = [{"length_m": round(math.dist(P[i], P[(i + 1) % n]), 2),
                     "bearing_deg": round(heading(P[i], P[(i + 1) % n]) % 360, 1)} for i in range(n)]
    dents = concave_corners(P)
    if dents:
        out["problems"].append(
            f"the boundary is concave at corner{'s' if len(dents) > 1 else ''} {', '.join(map(str, dents))} "
            "- split the area into convex boundaries")
    if first_edge is None:
        first_edge = max(range(n), key=lambda i: out["edges"][i]["length_m"])
    if not 0 <= first_edge < n:
        out["problems"].append(f"first edge must be 0-{n - 1}")
        first_edge = 0
    out["first_edge"] = first_edge
    if out["problems"]:
        return out

    base = heading(P[first_edge], P[(first_edge + 1) % n])
    route, sets, cur = [], [], P[first_edge]
    for k in range(180 // step_deg):
        ch = chords(P, base + k * step_deg, spacing)
        if not ch:
            continue
        options = []
        for order in (ch, ch[::-1]):
            for flip in (False, True):
                seq = []
                for a, b in order:
                    seq += [b, a] if flip else [a, b]
                options.append(seq)
        seq = min(options, key=lambda s: math.dist(cur, s[0]))     # start nearest where we are
        route += seq
        sets.append(seq)
        cur = route[-1]
    if not route:
        out["problems"].append("no line fits - the boundary is too small for this spacing")
        return out

    legs = [(a, b) for a, b in zip(route, route[1:]) if math.dist(a, b) > 0.01]
    steps, leg_paths, total, sign, left, right = [], [], 0.0, +1, 0, 0
    for i, (a, b) in enumerate(legs):
        name = leg_name(boundary, i)
        if i:
            steps += turn_steps(heading(*legs[i - 1]), heading(a, b), sign)
            left, right = left + (sign < 0), right + (sign > 0)
            sign = -sign
        pts = []
        for q in (a, b):
            lat, lon, _ = ned_to_lla(q[0], q[1], 0.0, lat0, lon0, 0.0)
            pts.append({"clearance_m": CLEARANCE_M, "lat": lat, "lon": lon, "pump": False, "speed_mps": speed})
        leg_paths.append((name, pts))
        steps.append({"type": "run_path", "path": name})
        total += math.dist(a, b)
    drive_min, turn_min = total / speed / 60, (len(legs) - 1) * TURN_S / 60
    out.update({
        "ok": True, "sets": [[list(p) for p in s] for s in sets], "leg_paths": leg_paths, "steps": steps,
        "legs": len(legs), "length_m": round(total, 1), "turns": len(legs) - 1, "turns_left": left,
        "turns_right": right, "drive_min": round(drive_min, 1), "turn_min": round(turn_min, 1),
        "minutes": round(drive_min + turn_min), "directions": [round((base + k * step_deg) % 180, 1)
                                                              for k in range(180 // step_deg)],
    })
    return out
