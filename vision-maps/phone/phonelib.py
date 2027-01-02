"""Pure maths for the phone-walk pipeline (numpy and OpenCV only, no
pycolmap or torch), so every stage can import it and it can be tested on
any machine: blur measure and frame picking, pair lists and trimming,
similarity fits, the walk-plane up vector, the ground peak, and the
sanity checks that decide whether a GLOMAP model is trusted.
"""
import itertools
import math
import re

import numpy as np

# --------------------------------------------------------------- image names
VIDEO_NAME = re.compile(r"v([^/]+)/[^/]*_(\d+)\.jpg$")


def video_frame(name):
    """'v25405/25405_0123.jpg' -> ('25405', 123); stills and others -> None."""
    m = VIDEO_NAME.match(name)
    return (m.group(1), int(m.group(2))) if m else None


# --------------------------------------------------------------- blur (item 24)
def _tensor(gx, gy):
    return np.array([[np.mean(gx * gx), np.mean(gx * gy)], [np.mean(gx * gy), np.mean(gy * gy)]])


def sharpness(img, width=640, sigma=2.0):
    """Blur measure that also catches motion smear in one direction.

    Gradient energy in every direction at a fine scale, divided by the same
    at a coarse scale (the image blurred by `sigma` px): the structure
    tensors T_fine and T_coarse give the ratio for every direction at once,
    and the smallest generalised eigenvalue of (T_fine, T_coarse) is the
    worst direction. Smear along the walking/turning direction removes fine
    detail in that direction only, which an overall measure such as the
    Laplacian variance misses on busy texture (gravel). Dividing by the
    coarse energy makes it mostly independent of how much texture the
    scene has. Returns (worst, best); higher is sharper, the two close
    together means no preferred smear direction."""
    import cv2
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    g = g.astype(np.float32)
    if width and g.shape[1] != width:
        g = cv2.resize(g, (width, round(g.shape[0] * width / g.shape[1])), interpolation=cv2.INTER_AREA)
    fx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    fy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    b = cv2.GaussianBlur(g, (0, 0), sigma)
    cx = cv2.Sobel(b, cv2.CV_32F, 1, 0, ksize=3)
    cy = cv2.Sobel(b, cv2.CV_32F, 0, 1, ksize=3)
    tf, tc = _tensor(fx, fy), _tensor(cx, cy)
    w = np.linalg.eigvals(np.linalg.solve(tc + 1e-6 * np.eye(2), tf)).real
    return float(w.min()), float(w.max())


BLURRED_BELOW = 0.75          # worst-direction sharpness / the video's median: below this = blurred


def pick_windows(times, scores, window_s=0.5):
    """Index of the sharpest frame in each `window_s` window of a video
    (times in seconds, scores from sharpness()[0]); windows with no frame
    are skipped. Returns [(window number, frame index)]."""
    best = {}
    for i, (t, s) in enumerate(zip(times, scores)):
        k = int(math.floor(t / window_s + 1e-9))
        if k not in best or s > scores[best[k]]:
            best[k] = i
    return sorted(best.items())


# --------------------------------------------------------------- pairs
SEQ_WINDOW = 8                # neighbours within a video always matched
COARSE_EVERY = 3              # every Nth video frame matched all-vs-all (across videos too)


def make_pairs(names):
    """Pairs to match, as the 2026-12-30/31 builds: each video frame with its
    next SEQ_WINDOW frames, every COARSE_EVERY-th video frame with every
    other such frame (all videos), each still with every image."""
    vids, stills = {}, []
    for n in sorted(names):
        vf = video_frame(n)
        if vf:
            vids.setdefault(vf[0], []).append(n)
        else:
            stills.append(n)
    pairs = set()
    for L in vids.values():
        for i in range(len(L)):
            for j in range(i + 1, min(i + 1 + SEQ_WINDOW, len(L))):
                pairs.add((L[i], L[j]))
    coarse = [n for L in vids.values() for n in L[::COARSE_EVERY]]
    pairs.update(itertools.combinations(sorted(coarse), 2))
    everything = sorted(names)
    for s in stills:
        for n in everything:
            if n != s:
                pairs.add(tuple(sorted((s, n))))
    return sorted(tuple(sorted(p)) for p in pairs)


TRIM_SEQ = 8                  # fallback: same-video pairs within this many frames kept ...
TRIM_LONG_INLIERS = 250       # ... plus any pair with at least this many verified inliers
TRIM_STILL_INLIERS = 50       # pairs with a still: kept with at least this many


def keep_pair(name1, name2, inliers):
    """The trimmed view graph (2026-12-31): fewer, stronger pairs."""
    if inliers <= 0:
        return False
    a, b = video_frame(name1), video_frame(name2)
    if a and b:
        return (a[0] == b[0] and abs(a[1] - b[1]) <= TRIM_SEQ) or inliers >= TRIM_LONG_INLIERS
    return inliers >= TRIM_STILL_INLIERS


# --------------------------------------------------------------- fits
def umeyama(A, B, scale=True):
    """Least-squares similarity B ~ s R A + t (any dimension). Returns s, R, t."""
    A, B = np.asarray(A, float), np.asarray(B, float)
    ma, mb = A.mean(0), B.mean(0)
    U, S, Vt = np.linalg.svd((B - mb).T @ (A - ma))
    D = np.eye(A.shape[1])
    D[-1, -1] = np.sign(np.linalg.det(U @ Vt)) or 1.0
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() / ((A - ma) ** 2).sum() if scale else 1.0
    return s, R, mb - s * R @ ma


def apply(sim, X):
    s, R, t = sim
    return s * np.asarray(X, float) @ R.T + t


def trimmed_fit(A, B, keep_pct=90, rounds=3, scale=True):
    """Similarity refitted `rounds` times without the worst (100-keep_pct)%.
    Returns (s, R, t), residuals of all points."""
    keep = np.ones(len(A), bool)
    for _ in range(rounds):
        sim = umeyama(A[keep], B[keep], scale)
        e = np.linalg.norm(apply(sim, A) - B, axis=1)
        keep = e <= np.percentile(e, keep_pct)
    return sim, e


def ransac_fit(A, B, thresh, iters=3000, seed=0, scale=True):
    """Similarity by RANSAC over 3-point samples, refined on the inliers
    (distance < thresh, in B's units). Returns (s, R, t), inlier mask, residuals."""
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        k = rng.choice(len(A), 3, replace=False)
        try:
            sim = umeyama(A[k], B[k], scale)
        except np.linalg.LinAlgError:
            continue
        inl = np.linalg.norm(apply(sim, A) - B, axis=1) < thresh
        if best is None or inl.sum() > best.sum():
            best = inl
    inl = best
    for _ in range(3):
        sim = umeyama(A[inl], B[inl], scale)
        e = np.linalg.norm(apply(sim, A) - B, axis=1)
        inl = e < thresh
    return sim, inl, e


def fit_2d_robust(H, G, scale=False, min_keep_m=1.0, rounds=4):
    """2D rotation + translation (scale fixed unless `scale`) taking H to G,
    dropping points beyond max(2 x the median residual of all points,
    min_keep_m) - the phone GPS lags at corners, so the first photo there is
    often metres off. (The median of all, not of the kept ones: that one
    shrinks every round and throws away good photos.)
    Returns (s, R, t), kept mask, residuals."""
    keep = np.ones(len(H), bool)
    for _ in range(rounds):
        sim = umeyama(H[keep], G[keep], scale)
        r = np.linalg.norm(apply(sim, H) - G, axis=1)
        keep = r <= max(2.0 * np.median(r), min_keep_m)
    return sim, keep, r


def walk_up(centres, cam_ups):
    """Up direction of a walk (model frame): the normal of the plane the
    camera centres lie in, signed to agree with the phones' own up vectors
    (the image's -y axis in the world). Returns unit up, tilt to the phones'
    mean up in degrees."""
    C = np.asarray(centres, float)
    up = np.linalg.svd(C - C.mean(0))[2][2]
    cu = np.asarray(cam_ups, float).mean(0)
    if up @ cu < 0:
        up = -up
    tilt = math.degrees(math.acos(np.clip(up @ cu / np.linalg.norm(cu), -1, 1)))
    return up, tilt


def level_rotation(up):
    """A rotation whose rows are (horizontal 1, horizontal 2, down), down = -up."""
    up = np.asarray(up, float) / np.linalg.norm(up)
    x = np.cross(up, [1.0, 0, 0] if abs(up[0]) < 0.9 else [0, 1.0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(up, x)
    R = np.array([x, y, -up])
    if np.linalg.det(R) < 0:
        R[1] = -R[1]
    return R


def ground_peak(depth_below_camera, lo=0.3, hi=2.5, bin_m=0.05):
    """Camera height above the ground: the peak of the histogram of landmark
    depths below nearby cameras (flat ground makes a sharp peak; walls and
    hedges spread out). Returns metres, or None if there is no clear peak."""
    d = np.asarray(depth_below_camera, float)
    d = d[(d > lo) & (d < hi)]
    if len(d) < 200:
        return None
    h, e = np.histogram(d, bins=np.arange(lo, hi + bin_m, bin_m))
    k = int(h.argmax())
    if h[k] < 2.0 * np.median(h):
        return None
    lo_k, hi_k = max(k - 1, 0), min(k + 2, len(h))
    c = (e[lo_k:hi_k] + bin_m / 2)
    return float((c * h[lo_k:hi_k]).sum() / h[lo_k:hi_k].sum())


def ned_from_latlon(lat_deg, lon_deg, lat0, lon0, r_earth=6378137.0):
    """Flat-earth north/east (m) from the map origin (lat0/lon0 in radians,
    as common.ned_origin()), the same formula as common.camera_pose."""
    return np.array([(math.radians(lat_deg) - lat0) * r_earth,
                     (math.radians(lon_deg) - lon0) * r_earth * math.cos(lat0)])


# --------------------------------------------------------------- sanity checks
MIN_REGISTERED = 0.95         # fraction of images a trusted model must place
AGREE_MEDIAN_PCT = 1.0        # two GLOMAP runs agree: median camera difference < 1 % of the walk's size ...
AGREE_P90_PCT = 3.0           # ... and 90 % of cameras within 3 %
EVEN_WINDOW = 40              # frames (~20 s at 2 frames/s)
EVEN_LO, EVEN_HI = 0.3, 2.5   # rolling median step / whole-video median step outside this: collapsed / stretched


def agreement(C1, C2):
    """Two models of the same walk ({name: centre}): similarity fit of the
    common cameras (trimmed), residuals as % of the walk's size.
    Returns dict(n, median_pct, p90_pct)."""
    n = sorted(set(C1) & set(C2))
    if len(n) < 10:
        return {"n": len(n), "median_pct": float("inf"), "p90_pct": float("inf")}
    A = np.array([C1[k] for k in n])
    B = np.array([C2[k] for k in n])
    _, e = trimmed_fit(A, B)
    ext = float(np.linalg.norm(B.max(0) - B.min(0)))
    return {"n": len(n), "median_pct": round(float(np.median(e)) / ext * 100, 3),
            "p90_pct": round(float(np.percentile(e, 90)) / ext * 100, 3)}


def step_evenness(C):
    """Per video: rolling median (EVEN_WINDOW frames) of the camera step
    length divided by the video's median step. A stretch GLOMAP collapsed
    onto a line shows as a very small ratio, a blown-up one as a large one.
    Walking speed is roughly constant; a stop longer than ~half the window
    also shows as small. Returns {video: dict(lo, hi, lo_at, hi_at)}."""
    vids = {}
    for name, c in C.items():
        vf = video_frame(name)
        if vf:
            vids.setdefault(vf[0], []).append((vf[1], np.asarray(c, float)))
    out = {}
    for v, L in vids.items():
        L.sort(key=lambda x: x[0])
        f = np.array([a for a, _ in L])
        P = np.array([c for _, c in L])
        if len(P) < EVEN_WINDOW + 2:
            continue
        st = np.linalg.norm(np.diff(P, axis=0), axis=1) / np.maximum(np.diff(f), 1)
        med = float(np.median(st)) or 1e-12
        rm = np.array([np.median(st[i:i + EVEN_WINDOW]) for i in range(len(st) - EVEN_WINDOW + 1)]) / med
        out[v] = {"lo": round(float(rm.min()), 3), "hi": round(float(rm.max()), 3),
                  "lo_at": int(f[int(rm.argmin())]), "hi_at": int(f[int(rm.argmax())])}
    return out


JUMP_STEPS = 15               # a video frame this many median steps from its neighbours is misplaced
STILL_FAR = 0.25              # a still further than this fraction of the walk's size from every video frame is misplaced


def misplaced(C):
    """Images a model put somewhere impossible (GLOMAP once put one pool
    frame 1.7 km away): video frames far from the median of their +-4
    neighbours, stills far from every video frame. Returns sorted names."""
    vids, stills, bad = {}, [], []
    for name, c in C.items():
        vf = video_frame(name)
        if vf:
            vids.setdefault(vf[0], []).append((vf[1], name, np.asarray(c, float)))
        else:
            stills.append(name)
    allv = []
    for L in vids.values():
        L.sort(key=lambda x: x[0])
        P = np.array([c for *_, c in L])
        allv.append(P)
        if len(P) < 10:
            continue
        step = float(np.median(np.linalg.norm(np.diff(P, axis=0), axis=1))) or 1e-12
        for i in range(len(P)):
            nb = np.r_[P[max(i - 4, 0):i], P[i + 1:i + 5]]
            if np.linalg.norm(P[i] - np.median(nb, axis=0)) > JUMP_STEPS * step:
                bad.append(L[i][1])
    if stills and allv:
        V = np.vstack(allv)
        ext = float(np.linalg.norm(np.percentile(V, 95, axis=0) - np.percentile(V, 5, axis=0)))
        for s in stills:
            if np.linalg.norm(V - np.asarray(C[s], float), axis=1).min() > STILL_FAR * ext:
                bad.append(s)
    return sorted(bad)


def judge(n_images, C_a, C_b=None):
    """Is model A trustworthy? Registered fraction, agreement with a second
    independent run B (if given), step evenness. Returns (ok, report)."""
    bad = misplaced(C_a)
    C_a = {k: v for k, v in C_a.items() if k not in set(bad)}
    rep = {"registered": len(C_a), "images": n_images, "misplaced": bad,
           "registered_ok": len(C_a) >= MIN_REGISTERED * n_images}
    ev = step_evenness(C_a)
    rep["evenness"] = ev
    rep["evenness_ok"] = all(EVEN_LO <= e["lo"] and e["hi"] <= EVEN_HI for e in ev.values())
    ok = rep["registered_ok"] and rep["evenness_ok"]
    if C_b is not None:
        ag = agreement(C_a, C_b)
        rep["agreement"] = ag
        rep["agreement_ok"] = ag["median_pct"] < AGREE_MEDIAN_PCT and ag["p90_pct"] < AGREE_P90_PCT
        ok = ok and rep["agreement_ok"]
    rep["ok"] = bool(ok)
    return bool(ok), rep
