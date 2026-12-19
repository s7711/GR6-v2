"""Heights above the ground from two camera frames and their INS poses.

Dense optical flow (OpenCV DIS) from the newer frame B back to the older
frame A, checked forwards-backwards, gives each sampled pixel of B a
match in A. The two INS camera poses turn each match into a 3-D point
(midpoint of the two rays) and an uncertainty: the point is
re-triangulated with ray A turned by PX_SIGMA pixels in the epipolar
plane, which is the direction that changes its range. Points straight
ahead in forward motion (near the epipole) get a huge sigma and are
left out by the caller - a single camera can't range them.

Heights are measured in the body frame of frame B, from a ground plane:
a RANSAC fit to the near points when there are enough of them, held
near the robot's own plane (the plane its wheels stand on, GROUND_Z_B
below the IMU), and that plane itself when there aren't.
"""
import numpy as np
import cv2

REFINE_TRANSLATION = True
MIN_FIT_FRAC = 0.93         # a pair is used only if this share of its flow fits the refined geometry within 1 px...
MAX_DIR_CHANGE_DEG = 8.0    # ...and the direction of travel moved no more than this from the INS's
MAX_ROT_CHANGE_DEG = 1.5    # ...and the rotation no more than this (replays of 261218_093915: 55% of 2 Hz pairs kept, 1 in 10 still poor)
PX_SIGMA = 0.7              # flow noise, pixels
FB_MAX_PX = 1.0             # forwards-backwards flow disagreement allowed
STEP_PX = 8                 # sample every STEP_PX pixels of frame B
GROUND_Z_B = 0.065          # ground below the IMU, body frame z down (m): camera ~13.5 cm up - from replays of 261218_093915
PLANE_FIT_RANGE = (0.4, 2.5)
PLANE_FIT_MAX_SIGMA = 0.03
PLANE_INLIER_M = 0.02
PLANE_MIN_INLIERS = 150
PLANE_MAX_TILT_DEG = 8.0    # a fitted plane further than this from the robot's own is refused
PLANE_MAX_SHIFT_M = 0.05    # ...or further than this above/below it, under the robot

_dis = None


def _flow(a, b):
    global _dis
    if _dis is None:
        _dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    return _dis.calc(a, b, None)


def _rays(px, K, D, R_nC):
    if len(px) == 0:                      # no flow survived (cv2.undistortPoints refuses an empty array)
        return np.zeros((0, 3))
    xn = cv2.undistortPoints(px.reshape(-1, 1, 2).astype(np.float32), K, D).reshape(-1, 2)
    d = np.c_[xn, np.ones(len(xn))] @ R_nC.T
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def _midpoint(pa, da, pb, db):
    """Closest points of rays pa + s da and pb + t db; returns (X, s, t)."""
    w = pa - pb
    b = np.sum(da * db, 1)
    d, e = da @ w, db @ w
    den = 1 - b * b
    den = np.where(den < 1e-12, 1e-12, den)
    s = (b * e - d) / den
    t = (e - b * d) / den
    return 0.5 * ((pa + s[:, None] * da) + (pb + t[:, None] * db)), s, t


def _skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def _rotvec(w):
    return cv2.Rodrigues(np.asarray(w, np.float64).reshape(3, 1))[0]


def _perp_basis(t):
    a = np.array([1.0, 0, 0]) if abs(t[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(t, a)
    u /= np.linalg.norm(u)
    return u, np.cross(t, u)


def refine_pose(pxa, pxb, pa, Ra, pb, Rb, K, D, iters=8, fix_translation=False):
    """Correct frame B's attitude and the direction of travel between the
    frames so the flow fits the epipolar geometry; the INS keeps frame A's
    attitude and the baseline length. The INS relative rotation is off by
    ~0.2 deg and the camera's direction of travel by several degrees on
    gravel (vibration, rolling shutter, timing) - 0.06 deg is a pixel.
    Returns (pb corrected, R_nB corrected, [rotation vector (rad), direction change (rad)])."""
    if len(pxa) < 50 or np.linalg.norm(pb - pa) < 1e-3:
        refine_pose.last_fit = (np.inf, 0.0)
        return pb, Rb, np.zeros(5)
    xa = cv2.undistortPoints(pxa.reshape(-1, 1, 2).astype(np.float32), K, D).reshape(-1, 2)
    xb = cv2.undistortPoints(pxb.reshape(-1, 1, 2).astype(np.float32), K, D).reshape(-1, 2)
    A = np.c_[xa, np.ones(len(xa))]
    B = np.c_[xb, np.ones(len(xb))]
    R0 = Rb.T @ Ra                       # X_B = R_BA X_A + t
    t_raw = Rb.T @ (pa - pb)
    L = np.linalg.norm(t_raw)
    t0 = t_raw / L
    u1, u2 = _perp_basis(t0)
    f = K[0, 0]
    n_par = 3 if fix_translation else 5

    def tdir(q):
        t = t0 + (q[3] * u1 + q[4] * u2 if len(q) > 3 else 0)
        return t / np.linalg.norm(t)

    def resid(q):
        E = _skew(tdir(q)) @ _rotvec(q[:3]) @ R0
        Ea, Etb = A @ E.T, B @ E
        num = np.sum(B * Ea, 1)
        den = np.sqrt(Ea[:, 0] ** 2 + Ea[:, 1] ** 2 + Etb[:, 0] ** 2 + Etb[:, 1] ** 2) + 1e-12
        return f * num / den             # Sampson distance, pixels

    q = np.zeros(n_par)
    for _ in range(iters):
        r = resid(q)
        s = 1.4826 * np.median(np.abs(r)) + 1e-6
        wt = 1.0 / np.maximum(1.0, np.abs(r) / (2 * s))      # Huber
        J = np.empty((len(r), n_par))
        for k in range(n_par):
            dq = np.zeros(n_par)
            dq[k] = 1e-6
            J[:, k] = (resid(q + dq) - r) / 1e-6
        Jw = J * wt[:, None]
        dq = np.linalg.solve(J.T @ Jw + 1e-9 * np.eye(n_par), -(Jw.T @ r))
        q = q + dq
        if np.linalg.norm(dq) < 1e-7:
            break
    r = np.abs(resid(q))
    refine_pose.last_fit = (float(np.median(r)), float(np.mean(r < 1.0)))
    R_BA = _rotvec(q[:3]) @ R0
    Rb2 = Ra @ R_BA.T
    t = tdir(q) * L                      # X_B = R_BA X_A + t  ->  pa - pb = R_nB t
    pb2 = pa - Rb2 @ t
    return pb2, Rb2, np.r_[q, np.zeros(5 - n_par)]


def points(gray_a, gray_b, pose_a, pose_b, K, D, step=STEP_PX):
    """pose = (p_cam NED, R_nC). Returns dict of arrays over the sampled
    pixels of B that matched: px (u, v in B), X (NED), sigma (m, 3-D),
    range_m (horizontal, from camera B), s/t (ray lengths)."""
    H, W = gray_b.shape
    f_ba = _flow(gray_b, gray_a)
    f_ab = _flow(gray_a, gray_b)
    vv, uu = np.mgrid[step // 2:H:step, step // 2:W:step]
    u, v = uu.ravel(), vv.ravel()
    fu, fv = f_ba[v, u, 0], f_ba[v, u, 1]
    ua, va = u + fu, v + fv
    inb = (ua >= 0) & (ua <= W - 1) & (va >= 0) & (va <= H - 1)
    ia, ja = np.clip(np.rint(va), 0, H - 1).astype(int), np.clip(np.rint(ua), 0, W - 1).astype(int)
    back = f_ab[ia, ja]
    fb = np.hypot(fu + back[:, 0], fv + back[:, 1])
    ok = inb & (fb < FB_MAX_PX)
    pxb = np.c_[u, v][ok].astype(np.float64)
    pxa = np.c_[ua, va][ok]
    (pa, Ra), (pb, Rb) = pose_a, pose_b
    pb, Rb, omega = refine_pose(pxa, pxb, pa, Ra, pb, Rb, K, D, fix_translation=not REFINE_TRANSLATION)
    db = _rays(pxb, K, D, Rb)
    da = _rays(pxa, K, D, Ra)
    X, s, t = _midpoint(pa, da, pb, db)
    # uncertainty: turn ray A by PX_SIGMA/f within the plane (da, baseline)
    base = pb - pa
    e = base[None, :] - (da @ base)[:, None] * da
    en = np.linalg.norm(e, axis=1, keepdims=True)
    e = np.where(en > 1e-9, e / np.maximum(en, 1e-9), 0.0)
    dth = PX_SIGMA / K[0, 0]
    da2 = da + dth * e
    da2 /= np.linalg.norm(da2, axis=1, keepdims=True)
    X2, _, _ = _midpoint(pa, da2, pb, db)
    sigma = np.linalg.norm(X2 - X, axis=1) + t * dth
    sigma = np.where((s > 0) & (t > 0) & (en[:, 0] > 1e-9), sigma, np.inf)
    rng = np.linalg.norm((X - pb)[:, :2], axis=1)
    fit = getattr(refine_pose, "last_fit", (np.inf, 0.0))
    good = bool(fit[1] >= MIN_FIT_FRAC and np.degrees(np.linalg.norm(omega[3:])) <= MAX_DIR_CHANGE_DEG
                and np.degrees(np.linalg.norm(omega[:3])) <= MAX_ROT_CHANGE_DEG)
    return {"good": good, "omega_deg": np.degrees(omega), "pb": pb, "Rb": Rb, "fit": fit, "px": pxb, "px_a": pxa, "X": X, "sigma": sigma, "range_m": rng, "s": s, "t": t,
            "flow_ba": f_ba, "flow_ab": f_ab,                # for multiframe.Chain
            "sigma_z": np.abs(X2[:, 2] - X[:, 2]) + t * dth}


def heights(pts, p_imu, C_nb, ground_z_b, rng_seed=0):
    """Height above the ground (m, up positive) of each point, in frame B's
    body frame. Returns (height, plane) where plane = (c, gx, gy): ground
    z_b = c + gx * x_b + gy * y_b, and how it was chosen."""
    Xb = (pts["X"] - p_imu) @ C_nb          # NED -> body (C_nb maps body to NED)
    r = pts["range_m"]
    use = ((r > PLANE_FIT_RANGE[0]) & (r < PLANE_FIT_RANGE[1]) & (pts["sigma"] < PLANE_FIT_MAX_SIGMA)
           & (np.abs(Xb[:, 2] - ground_z_b) < 0.15))
    plane = np.array([ground_z_b, 0.0, 0.0])
    how = "robot"
    P = Xb[use]
    if len(P) >= PLANE_MIN_INLIERS:
        rs = np.random.default_rng(rng_seed)
        A = np.c_[np.ones(len(P)), P[:, :2]]
        best_n, best = 0, None
        for _ in range(100):
            idx = rs.choice(len(P), 3, replace=False)
            try:
                coef = np.linalg.solve(A[idx], P[idx, 2])
            except np.linalg.LinAlgError:
                continue
            n = int((np.abs(A @ coef - P[:, 2]) < PLANE_INLIER_M).sum())
            if n > best_n:
                best_n, best = n, coef
        if best is not None and best_n >= PLANE_MIN_INLIERS:
            inl = np.abs(A @ best - P[:, 2]) < PLANE_INLIER_M
            coef, *_ = np.linalg.lstsq(A[inl], P[inl, 2], rcond=None)
            tilt = np.degrees(np.arctan(np.hypot(coef[1], coef[2])))
            if tilt < PLANE_MAX_TILT_DEG and abs(coef[0] - ground_z_b) < PLANE_MAX_SHIFT_M:
                plane, how = coef, f"fit {int(inl.sum())}"
    zg = plane[0] + plane[1] * Xb[:, 0] + plane[2] * Xb[:, 1]
    return zg - Xb[:, 2], Xb, plane, how
