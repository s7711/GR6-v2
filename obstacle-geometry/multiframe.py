"""Multi-frame triangulation: each sampled pixel of the newest frame is
followed back through the last few frame pairs ("links") by chaining their
dense flow, and triangulated from every ray it survives to.

Why: a single pair 0.4 s apart has a ~0.12 m baseline, and points near
the direction of travel (the epipole) have little parallax, so their range
along the ray is poor - tall points on a pot smear out behind it
(replays of the 2026-12-19 pool approaches). Longer gaps in one flow fail
on the near pot; chaining short, checked flows gives the long baseline
without that.

Poses: the newest frame keeps its INS camera pose. Each link's refined
relative pose (height.refine_pose: frame B's attitude and travel
direction corrected from the flow, INS baseline length) is composed back
from there, so the chain is consistent with the flow rather than with
the INS's looser frame-to-frame attitude.

Uncertainty: every ray carries ANG_SIGMA_PX of angular noise; the point's
covariance is the inverse of sum((I - d d') / (r^2 sigma^2)) over its
rays. ANG_SIGMA_PX is chosen so two rays give about the sigma the pair
method gives (height.points), so grid.py's thresholds keep their meaning.
"""
import collections

import cv2
import numpy as np

import height as Hm

MAX_LINKS = 4           # follow a point back through at most this many pairs (5 frames)
MAX_SPAN_S = 2.0        # ...covering at most this much time
ANG_SIGMA_PX = Hm.PX_SIGMA / np.sqrt(2)   # per ray; two rays then match height.points' sigma (checked on replays)
RES_MAX_PX = 1.5        # a track whose rays miss its point by more than this (any ray) is dropped


Link = collections.namedtuple("Link", "t_a t_b flow_ba flow_ab dR dp good")


class Chain:
    def __init__(self, max_links=MAX_LINKS, max_span_s=MAX_SPAN_S):
        self.max_links, self.max_span_s = max_links, max_span_s
        self.links = collections.deque()          # oldest first

    def clear(self):
        self.links.clear()

    def add(self, t_a, t_b, P, pose_a):
        """One pair's result from height.points (needs flow_ba/flow_ab, pb, Rb,
        good) and frame A's INS camera pose. A link joins the chain only if
        its frame A is the previous link's frame B; a refused pair breaks it."""
        if not P["good"]:
            self.links.clear()
            return
        pa, Ra = pose_a
        dR = Ra.T @ P["Rb"]                      # camera B -> camera A
        dp = Ra.T @ (P["pb"] - pa)               # B's centre in camera A
        if self.links and abs(self.links[-1].t_b - t_a) > 1e-6:
            self.links.clear()
        self.links.append(Link(t_a, t_b, P["flow_ba"], P["flow_ab"], dR, dp, True))
        while len(self.links) > self.max_links or (t_b - self.links[0].t_a) > self.max_span_s:
            self.links.popleft()

    def points(self, px_b, pose_b, K, D):
        """Triangulate px_b (pixels of the newest frame, as height.points' px)
        from every frame each one can be followed back to. pose_b: the newest
        frame's camera pose (p NED, R_nC). Returns the arrays height.points
        returns (X, sigma, sigma_z, range_m) for the same pixels plus
        n_rays; points with no usable track get sigma inf."""
        n = len(px_b)
        out = {"X": np.zeros((n, 3)), "sigma": np.full(n, np.inf), "sigma_z": np.full(n, np.inf),
               "range_m": np.full(n, np.inf), "n_rays": np.zeros(n, int)}
        if n == 0 or not self.links:
            return out
        H, W = self.links[-1].flow_ba.shape[:2]
        # camera poses, newest first: frame B of the newest link, then each link's A
        poses = [pose_b]
        for L in reversed(self.links):
            pb, Rb = poses[-1]
            Ra = Rb @ L.dR.T
            poses.append((pb - Ra @ L.dp, Ra))
        # follow the pixels back
        cur = px_b.astype(np.float32)
        alive = np.ones(n, bool)
        pix = [cur.copy()]
        depth = np.ones(n, int)                 # frames reached, newest counted
        for L in reversed(self.links):
            mx, my = cur[:, 0].reshape(1, -1), cur[:, 1].reshape(1, -1)
            f = cv2.remap(L.flow_ba, mx, my, cv2.INTER_LINEAR).reshape(-1, 2)
            nxt = cur + f
            inb = (nxt[:, 0] >= 0) & (nxt[:, 0] <= W - 1) & (nxt[:, 1] >= 0) & (nxt[:, 1] <= H - 1)
            back = cv2.remap(L.flow_ab, nxt[:, 0].reshape(1, -1), nxt[:, 1].reshape(1, -1),
                             cv2.INTER_LINEAR).reshape(-1, 2)
            fb = np.hypot(f[:, 0] + back[:, 0], f[:, 1] + back[:, 1])
            alive &= inb & (fb < Hm.FB_MAX_PX)
            depth += alive
            cur = np.where(alive[:, None], nxt, cur)
            pix.append(cur.copy())
        # rays: (n, frames, 3), with a mask of which frames each point reached
        m = len(poses)
        reach = np.arange(m)[None, :] < depth[:, None]
        rays = np.stack([Hm._rays(pix[k], K, D, poses[k][1]) for k in range(m)], 1)
        ctr = np.stack([poses[k][0] for k in range(m)], 0)            # (frames, 3)
        X, sig, sz, nr = _triangulate(rays, ctr, reach, K[0, 0])
        out.update(X=X, sigma=sig, sigma_z=sz, n_rays=nr)
        out["range_m"] = np.where(np.isfinite(sig), np.linalg.norm((X - pose_b[0])[:, :2], axis=1), np.inf)
        return out


def _triangulate(rays, ctr, reach, f):
    """Least-squares point of each row's reached rays, its covariance from
    ANG_SIGMA_PX per ray, and a reprojection check."""
    n, m, _ = rays.shape
    w = reach.astype(float)
    I = np.eye(3)
    P = I[None, None] - rays[..., :, None] * rays[..., None, :]          # (n, m, 3, 3)
    A = np.einsum("nm,nmij->nij", w, P)
    b = np.einsum("nm,nmij,mj->ni", w, P, ctr)
    ok = reach.sum(1) >= 2
    A_ok = A[ok] + 1e-12 * I
    X = np.zeros((n, 3))
    X[ok] = np.linalg.solve(A_ok, b[ok][..., None])[..., 0]
    v = X[:, None, :] - ctr[None]                                         # (n, m, 3)
    r = np.linalg.norm(v, axis=2)
    along = np.einsum("nmk,nmk->nm", v, rays)
    cosang = np.clip(along / np.maximum(r, 1e-9), -1, 1)
    res_px = np.arccos(cosang) * f
    ok &= np.all(~reach | ((along > 0) & (res_px < RES_MAX_PX)), axis=1)
    s2 = (ANG_SIGMA_PX / f) ** 2
    info = np.einsum("nm,nmij->nij", w / np.maximum(r, 1e-6) ** 2 / s2, P)
    sigma = np.full(n, np.inf)
    sz = np.full(n, np.inf)
    if ok.any():
        cov = np.linalg.inv(info[ok] + 1e-12 * I)
        sigma[ok] = np.sqrt(np.maximum(np.trace(cov, axis1=1, axis2=2), 0))
        sz[ok] = np.sqrt(np.maximum(cov[:, 2, 2], 0))
    return X, sigma, sz, np.where(ok, reach.sum(1), 0)
