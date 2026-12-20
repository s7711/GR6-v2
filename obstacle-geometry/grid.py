"""Rolling obstacle grid in world (map NED) coordinates around the robot.

Each frame pair's points vote once per cell: "obstacle" if the cell's
confident tall points (more than OBS_H_M above the ground), counted
OBS_WEIGHT times each, outnumber its confident ground points (within
FREE_H_M of it), otherwise "ground". A cell keeps a clamped
log-odds score, so one bad pair can't make or clear an obstacle. Cells
more than KEEP_AHEAD_M from the robot, or more than KEEP_BEHIND_M
behind it, are forgotten (Ben, 2026-12-18: remembering or forgetting is
fine either way; keep about a metre behind for reversing).
"""
import math

import numpy as np

CELL_M = 0.05
OBS_H_M = 0.05              # higher than this above the ground: obstacle. Was 0.08 until 2026-12-20:
                            # heights read ~1.5 cm low at an object's top, so a flat brick (6-7 cm)
                            # needs 5 cm (objects run: brick 1/10 -> 9/10 approaches; false cells
                            # +30-85%, see obstacle-geometry-prd.md). Ben: the robot can't climb even
                            # ~2 cm, but that's beyond this method for now
OBS_SIGMA_K = 3.0           # ...and by at least this many of the point's own height sigma
FREE_H_M = 0.035            # within this of the ground: ground (kept 1.5 cm under OBS_H_M)
FREE_MAX_SIGMA_M = 0.02     # ...if the height is this certain
MAX_SIGMA_M = 0.05          # points with a vaguer height don't vote at all
MAX_RANGE_M = 2.0           # points further than this don't vote: beyond ~2 m ground reads high
                            # (figure-8 261218_132333: height p90 2.5 cm at 1.5-2 m, 9 cm at 2.5-3 m,
                            # 15 cm at 3-3.5 m, while sigma_z said ~1.5 cm) and false obstacles follow
MIN_RANGE_M = 0.5           # ground is first seen ~0.5 m ahead; nearer votes were mostly bad
OBS_WEIGHT = 4.0            # a tall point outweighs this many ground points in its cell. Multi-frame
                            # triangulation makes many more base-of-the-pot points confident ground,
                            # which outvoted the pot (2026-12-20, 132 approaches, links 4): weight 1 ->
                            # pot red at the stop 116, 2 -> 123, 4 -> 128 (pairs alone 119); false
                            # cells 667 / 763 / 822 (pairs 1529); boundary run unchanged
L_OBS, L_FREE = 0.9, -0.45
L_MIN, L_MAX = -2.0, 3.5
L_SHOW_OBS = 1.5            # two agreeing pairs make an obstacle
L_SHOW_FREE = -0.4
KEEP_AHEAD_M = 4.0
KEEP_BEHIND_M = 1.2


class ObstacleGrid:
    def __init__(self):
        self.cells = {}        # (i, j) -> [log-odds, max height, last update t]

    def clear(self):
        self.cells.clear()

    def update(self, X_ned, height, sigma_z, range_m, t, ground_only=False):
        """One frame pair's points (from height.points / height.heights).
        ground_only: the pair's ground plane wasn't fitted (height.heights
        fell back to the robot's own plane), so its heights aren't trusted
        enough to make obstacles - its points only vote ground."""
        vote = (sigma_z < MAX_SIGMA_M) & (range_m < MAX_RANGE_M) & (range_m > MIN_RANGE_M)
        obs = vote & (height > OBS_H_M) & (height > OBS_SIGMA_K * sigma_z) & (not ground_only)
        free = vote & (np.abs(height) < FREE_H_M) & (sigma_z < FREE_MAX_SIGMA_M)
        ij = np.floor(X_ned[:, :2] / CELL_M).astype(np.int64)
        stats = {}
        for k in np.flatnonzero(obs | free):
            key = (int(ij[k, 0]), int(ij[k, 1]))
            s = stats.setdefault(key, [0, 0, -1.0])
            if obs[k]:
                s[0] += 1
                s[2] = max(s[2], float(height[k]))
            else:
                s[1] += 1
        for key, (n_obs, n_free, hmax) in stats.items():
            c = self.cells.setdefault(key, [0.0, 0.0, t])
            tall = OBS_WEIGHT * n_obs > n_free
            c[0] = min(L_MAX, max(L_MIN, c[0] + (L_OBS if tall else L_FREE)))
            if tall:
                c[1] = max(c[1], hmax)
            c[2] = t
        return int(obs.sum()), int(free.sum())

    def prune(self, p_ned, heading_deg):
        h = math.radians(heading_deg)
        fx, fy = math.cos(h), math.sin(h)
        drop = []
        for (i, j) in self.cells:
            dn = (i + 0.5) * CELL_M - p_ned[0]
            de = (j + 0.5) * CELL_M - p_ned[1]
            if dn * dn + de * de > KEEP_AHEAD_M ** 2 or dn * fx + de * fy < -KEEP_BEHIND_M:
                drop.append((i, j))
        for k in drop:
            del self.cells[k]

    def snapshot(self):
        """[(north, east, state, max height)] for the cells worth showing:
        state 1 obstacle, 0 ground."""
        out = []
        for (i, j), (L, hmax, _) in self.cells.items():
            if L >= L_SHOW_OBS:
                out.append(((i + 0.5) * CELL_M, (j + 0.5) * CELL_M, 1, round(hmax, 2)))
            elif L <= L_SHOW_FREE:
                out.append(((i + 0.5) * CELL_M, (j + 0.5) * CELL_M, 0, 0.0))
        return out
