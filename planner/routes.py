"""Safe routes: where the robot has already driven, and the shortest way
through it. See planner-prd.md "Safe routes".

Sources (both lat/lon, read-only):
- navigate's per-run logs (navigate/data/logs/*.jsonl, 10 Hz while a path
  runs): samples with an RTK-grade position (horizontal accuracy under
  `max_accuracy_m`);
- the recorder's `tracks` map layer (recorder/data/layers/tracks/): one
  line per recording, hand-driven or not.

They're rasterised onto a grid of `cell_m` squares in a local
north/east frame (equirectangular about the config's map origin; flat-earth
error is nothing at garden scale). A cell is "driven" if any track
crossed it. The corridor is the driven cells grown by `grow_m`, to join
neighbouring passes. Routes are A* over the corridor, preferring the
middle of well-used ways, then thinned to as few points as stay inside it.
"""

import heapq
import json
import math
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

EARTH_R_M = 6378137.0
MAX_JUMP_M = 1.0                 # consecutive samples further apart than this aren't joined


class Frame:
    """lat/lon <-> local north/east metres about a fixed origin."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.k_lon = math.cos(math.radians(lat0))

    def ne(self, lat, lon):
        lat, lon = np.asarray(lat, float), np.asarray(lon, float)
        return (np.radians(lat - self.lat0) * EARTH_R_M,
                np.radians(lon - self.lon0) * EARTH_R_M * self.k_lon)

    def latlon(self, n, e):
        n, e = np.asarray(n, float), np.asarray(e, float)
        return (self.lat0 + np.degrees(n / EARTH_R_M),
                self.lon0 + np.degrees(e / (EARTH_R_M * self.k_lon)))


def read_tracks(repo: Path, since_t: float = 0.0, max_accuracy_m: float = 0.1):
    """List of tracks, each (t_start, lat array, lon array)."""
    tracks = []
    for f in sorted((repo / "navigate" / "data" / "logs").glob("*.jsonl")):
        lat, lon, t0 = [], [], None
        for line in f.open():
            try:
                d = json.loads(line)
            except ValueError:
                continue            # torn last line
            t, a = d.get("t"), d.get("horizontal_accuracy_m")
            if t is None or t < since_t or d.get("lat") is None or a is None or a > max_accuracy_m:
                continue
            if d.get("state") not in ("running", "stopped_ok", "aborted"):
                continue
            t0 = t if t0 is None else t0
            lat.append(d["lat"])
            lon.append(d["lon"])
        if len(lat) >= 2:
            tracks.append((t0, np.array(lat), np.array(lon)))
    for f in sorted((repo / "recorder" / "data" / "layers" / "tracks").glob("*.jsonl")):
        for line in f.open():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            pts = d.get("line") or []
            if (d.get("t") or 0) < since_t or len(pts) < 2:
                continue
            a = np.array(pts, float)
            tracks.append((d["t"], a[:, 0], a[:, 1]))
    return tracks


class Corridor:
    def __init__(self, frame: Frame, cell_m: float, n0: float, e0: float, count: np.ndarray,
                 last_t: np.ndarray, grow_m: float):
        self.frame, self.cell_m, self.n0, self.e0 = frame, cell_m, n0, e0
        self.count, self.last_t = count, last_t
        driven = count > 0
        r = max(0, int(round(grow_m / cell_m)))
        self.inside = ndimage.binary_dilation(driven, iterations=r) if r else driven
        # distance to the corridor's edge (m) - the middle of a way is preferred
        self.edge_m = ndimage.distance_transform_edt(self.inside) * cell_m

    # ---- building
    @classmethod
    def build(cls, tracks, frame: Frame, cell_m: float = 0.1, grow_m: float = 0.1, margin_m: float = 2.0):
        segs = []
        for t0, lat, lon in tracks:
            n, e = frame.ne(lat, lon)
            segs.append((t0, n, e))
        if not segs:
            raise ValueError("no tracks")
        alln = np.concatenate([s[1] for s in segs])
        alle = np.concatenate([s[2] for s in segs])
        n0, e0 = alln.min() - margin_m, alle.min() - margin_m
        rows = int(math.ceil((alln.max() + margin_m - n0) / cell_m)) + 1
        cols = int(math.ceil((alle.max() + margin_m - e0) / cell_m)) + 1
        count = np.zeros((rows, cols), np.int32)
        last_t = np.zeros((rows, cols), np.float64)
        for t0, n, e in segs:
            # densify each step to < half a cell so no cell along it is skipped
            dn, de = np.diff(n), np.diff(e)
            step = np.hypot(dn, de)
            keep = step <= MAX_JUMP_M
            reps = np.maximum(1, np.ceil(step / (cell_m / 2))).astype(int)
            ns, es = [n[:1]], [e[:1]]
            for i in np.nonzero(keep)[0]:
                f = np.arange(1, reps[i] + 1) / reps[i]
                ns.append(n[i] + dn[i] * f)
                es.append(e[i] + de[i] * f)
            nn, ee = np.concatenate(ns), np.concatenate(es)
            r = ((nn - n0) / cell_m).astype(int)
            c = ((ee - e0) / cell_m).astype(int)
            cells = np.unique(r * cols + c)
            rr, cc = cells // cols, cells % cols
            count[rr, cc] += 1                  # one per track, not per sample
            last_t[rr, cc] = np.maximum(last_t[rr, cc], t0)
        return cls(frame, cell_m, n0, e0, count, last_t, grow_m)

    def save(self, path: Path):
        np.savez_compressed(path, count=self.count, last_t=self.last_t,
                            meta=np.array([self.frame.lat0, self.frame.lon0, self.cell_m, self.n0, self.e0]))

    @classmethod
    def load(cls, path: Path, grow_m: float = 0.1):
        z = np.load(path)
        lat0, lon0, cell_m, n0, e0 = z["meta"]
        return cls(Frame(lat0, lon0), cell_m, n0, e0, z["count"], z["last_t"], grow_m)

    # ---- cells <-> positions
    def cell(self, lat, lon):
        n, e = self.frame.ne(lat, lon)
        return int((n - self.n0) / self.cell_m), int((e - self.e0) / self.cell_m)

    def cell_latlon(self, rc):
        n = self.n0 + (rc[0] + 0.5) * self.cell_m
        e = self.e0 + (rc[1] + 0.5) * self.cell_m
        lat, lon = self.frame.latlon(n, e)
        return float(lat), float(lon)

    def nearest_inside(self, rc, max_m: float = 50.0, within=None):
        """The corridor cell nearest rc (its distance in m), or None.
        within: a boolean grid to search instead of the whole corridor."""
        inside = self.inside if within is None else within
        rows, cols = inside.shape
        r, c = rc
        k = int(max_m / self.cell_m)
        r0, r1, c0, c1 = max(0, r - k), min(rows, r + k + 1), max(0, c - k), min(cols, c + k + 1)
        if r0 >= r1 or c0 >= c1:
            return None, None
        sub = inside[r0:r1, c0:c1]
        rr, cc = np.nonzero(sub)
        if len(rr) == 0:
            return None, None
        d2 = (rr + r0 - r) ** 2 + (cc + c0 - c) ** 2
        i = int(np.argmin(d2))
        return (int(rr[i] + r0), int(cc[i] + c0)), math.sqrt(d2[i]) * self.cell_m

    # ---- planning
    def plan(self, start_rc, goal_rc, edge_pref_m: float = 0.3):
        """A* over corridor cells, 8-connected. Cost per step = length x
        (1 + edge penalty): cells nearer the corridor's edge than
        edge_pref_m cost up to 3x, so routes keep to the middle of a way."""
        inside = self.inside
        rows, cols = inside.shape
        if not (inside[start_rc] and inside[goal_rc]):
            return None
        pen = 1.0 + 2.0 * np.clip(1.0 - self.edge_m / edge_pref_m, 0.0, 1.0)
        g = np.full(inside.shape, np.inf)
        prev = np.full(inside.shape, -1, np.int64)
        g[start_rc] = 0.0
        gr, gc = goal_rc
        heap = [(0.0, start_rc)]
        steps = [(-1, -1, 1.41421356), (-1, 0, 1.0), (-1, 1, 1.41421356), (0, -1, 1.0),
                 (0, 1, 1.0), (1, -1, 1.41421356), (1, 0, 1.0), (1, 1, 1.41421356)]
        while heap:
            f, (r, c) = heapq.heappop(heap)
            if (r, c) == goal_rc:
                break
            gcur = g[r, c]
            if f - math.hypot(r - gr, c - gc) > gcur + 1e-9:
                continue                        # stale entry
            for dr, dc, w in steps:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < rows and 0 <= nc < cols) or not inside[nr, nc]:
                    continue
                ng = gcur + w * 0.5 * (pen[r, c] + pen[nr, nc])
                if ng < g[nr, nc]:
                    g[nr, nc] = ng
                    prev[nr, nc] = r * cols + c
                    heapq.heappush(heap, (ng + math.hypot(nr - gr, nc - gc), (nr, nc)))
        if not np.isfinite(g[goal_rc]):
            return None
        path = [goal_rc]
        while path[-1] != start_rc:
            p = prev[path[-1]]
            path.append((int(p // cols), int(p % cols)))
        return path[::-1]

    def _clear(self, a, b, min_edge_m: float):
        """Is the straight line a -> b inside the corridor, at least
        min_edge_m from its edge, all the way?"""
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
        rr = np.rint(np.linspace(a[0], b[0], n)).astype(int)
        cc = np.rint(np.linspace(a[1], b[1], n)).astype(int)
        return bool(np.all(self.inside[rr, cc]) and np.all(self.edge_m[rr, cc] >= min_edge_m))

    def thin(self, cells, min_edge_m: float = 0.1):
        """Fewest points such that each straight leg stays in the corridor
        (greedy: from each kept point, the furthest cell still reachable)."""
        if len(cells) <= 2:
            return list(cells)
        out, i = [cells[0]], 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self._clear(cells[i], cells[j], min_edge_m):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def stats(self):
        driven = self.count > 0
        return {"driven_m2": round(float(driven.sum()) * self.cell_m ** 2, 1),
                "corridor_m2": round(float(self.inside.sum()) * self.cell_m ** 2, 1),
                "cells": list(self.inside.shape), "cell_m": self.cell_m}


def route_to(cor: Corridor, start_latlon, goal_latlon, max_snap_m: float = 50.0):
    """Plan from a start (snapped onto the corridor) to the corridor point
    nearest the goal. Returns a dict: points [[lat, lon], ...], length_m,
    start/goal snap distances, and the goal's distance from the corridor
    (how far the last leg has to go off the known routes)."""
    s, s_snap = cor.nearest_inside(cor.cell(*start_latlon), max_snap_m)
    if s is None:
        return {"ok": False, "why": "the start is more than %g m from any driven track" % max_snap_m}
    # the target snaps onto the part of the network the start is on - not
    # onto a stray scrap of track that doesn't join it
    lab, _n = ndimage.label(cor.inside, structure=np.ones((3, 3)))
    gl, g_snap = cor.nearest_inside(cor.cell(*goal_latlon), max_snap_m, within=(lab == lab[s]))
    if gl is None:
        return {"ok": False, "why": "the target is more than %g m from the driven tracks the start is on" % max_snap_m}
    cells = cor.plan(s, gl)
    if cells is None:
        return {"ok": False, "why": "the driven tracks near the start and the target don't join up"}
    pts = cor.thin(cells)
    lat_lon = [cor.cell_latlon(p) for p in pts]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(cells, cells[1:])) * cor.cell_m
    return {"ok": True, "points": [[round(a, 8), round(b, 8)] for a, b in lat_lon],
            "length_m": round(length, 1), "start_snap_m": round(s_snap, 2),
            "target_off_route_m": round(g_snap, 2), "planned": time.strftime("%Y-%m-%dT%H:%M:%S")}
