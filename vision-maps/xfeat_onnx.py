"""XFeat through ONNX Runtime instead of PyTorch - for the live pose's
time budget (vision-maps-prd.md queue 5c, test 18).

One ONNX graph holds XFeat's network plus the cheap tensor steps that
follow it (descriptor-map normalisation, keypoint heatmap, the 5x5
non-maximum-suppression mask); picking the mask's points, scoring them,
keeping the top k and sampling descriptors follow in numpy, reproducing
XFeat's InterpolateSparse2d. In fp32 the keypoints and descriptors are
identical to XFeat's detectAndCompute (checked on real frames: 100 % of
keypoints, descriptor cosine 1.000000); the numpy steps match the
earlier PyTorch ones to ~1e-6 (2026-12-11).

The graph is fixed to one image size (the recorder's 640x480, already a
multiple of 32, so XFeat's resize is a no-op and is skipped here).

  export:  ~/venv-torch/bin/python -I xfeat_onnx.py export OUT.onnx
  int8:    ~/venv-torch/bin/python -I xfeat_onnx.py int8 IN.onnx OUT.onnx CALIB_IMG...
           (static, Conv only, per-channel; calibrate on frames from a
           drive other than the one being tested)
Models live in vision-maps/data/models/ (git-ignored, rebuilt by the above).
export and int8 need the torch venv; XFeatOnnx needs only onnxruntime
(not yet in the services' venv - see vision-maps-prd.md).
"""
import sys
from pathlib import Path

import cv2
import numpy as np

XFEAT = Path.home() / "xfeat"
WIDTH, HEIGHT = 640, 480


def _xfeat(top_k):
    sys.path.insert(0, str(XFEAT))
    from modules.xfeat import XFeat
    return XFeat(top_k=top_k)


def export(out_path):
    import torch
    import torch.nn.functional as F
    xf = _xfeat(1024)

    class Head(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.xf = xf

        def forward(self, x):
            M1, K1, H1 = self.xf.net(x)
            K1h = self.xf.get_kpts_heatmap(K1)
            local_max = F.max_pool2d(K1h, 5, stride=1, padding=2)     # XFeat's NMS, kernel 5
            mask = (K1h == local_max) & (K1h > self.xf.detection_threshold)
            return F.normalize(M1, dim=1), K1h, H1, mask

    x = torch.zeros(1, 3, HEIGHT, WIDTH)
    torch.onnx.export(Head().eval(), (x,), str(out_path), input_names=["image"],
                      output_names=["M1", "K1h", "H1", "mask"], opset_version=17, dynamo=False)


def _as_input(img):
    return np.ascontiguousarray(img.transpose(2, 0, 1)[None], dtype=np.float32)


def int8(src, dst, calib_imgs):
    from onnxruntime.quantization import quantize_static, CalibrationDataReader, QuantFormat, QuantType
    from onnxruntime.quantization.shape_inference import quant_pre_process

    class Reader(CalibrationDataReader):
        def __init__(self):
            self.it = iter(calib_imgs)

        def get_next(self):
            p = next(self.it, None)
            return None if p is None else {"image": _as_input(cv2.imread(str(p)))}

    pre = str(dst) + ".pre.onnx"
    quant_pre_process(str(src), pre)
    quantize_static(pre, str(dst), Reader(), quant_format=QuantFormat.QDQ, per_channel=True,
                    activation_type=QuantType.QUInt8, weight_type=QuantType.QInt8, op_types_to_quantize=["Conv"])
    Path(pre).unlink()


def _src(pos, size, ref):
    """grid_sample's source coordinate (align_corners=False) for pixel
    positions normalised by (ref - 1), as XFeat's InterpolateSparse2d does."""
    return pos * size / (ref - 1) - 0.5


def _taps(m, iy, ix):
    """m (H, W, C) at integer (iy, ix) arrays, zero outside: (N, C).
    Channels last, so each tap is one contiguous gather (channels-first
    made the bicubic descriptor sampling ~60 ms on the Pi 4)."""
    H, W, _ = m.shape
    ok = (iy >= 0) & (iy < H) & (ix >= 0) & (ix < W)
    return m[np.clip(iy, 0, H - 1), np.clip(ix, 0, W - 1)] * ok[:, None]


def sample_nearest(m, pos, H, W):
    """m (H', W', C) sampled at pixel positions pos (N, 2) of an H x W image."""
    x, y = _src(pos[:, 0], m.shape[1], W), _src(pos[:, 1], m.shape[0], H)
    return _taps(m, np.rint(y).astype(int), np.rint(x).astype(int))      # rint: half to even, as torch


def sample_bilinear(m, pos, H, W):
    x, y = _src(pos[:, 0], m.shape[1], W), _src(pos[:, 1], m.shape[0], H)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    tx, ty = (x - x0)[:, None], (y - y0)[:, None]
    return ((1 - ty) * ((1 - tx) * _taps(m, y0, x0) + tx * _taps(m, y0, x0 + 1)) +
            ty * ((1 - tx) * _taps(m, y0 + 1, x0) + tx * _taps(m, y0 + 1, x0 + 1)))


def _cubic(t, A=-0.75):
    """torch's bicubic weights for the taps at -1, 0, 1, 2."""
    w0 = ((A * (t + 1) - 5 * A) * (t + 1) + 8 * A) * (t + 1) - 4 * A
    w1 = ((A + 2) * t - (A + 3)) * t * t + 1
    u = 1 - t
    w2 = ((A + 2) * u - (A + 3)) * u * u + 1
    return (w0, w1, w2, 1 - w0 - w1 - w2)


def sample_bicubic(m, pos, H, W):
    x, y = _src(pos[:, 0], m.shape[1], W), _src(pos[:, 1], m.shape[0], H)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    wx, wy = _cubic(x - x0), _cubic(y - y0)
    out = 0
    for a in range(4):
        row = 0
        for b in range(4):
            row = row + wx[b][:, None] * _taps(m, y0 + a - 1, x0 + b - 1)
        out = out + wy[a][:, None] * row
    return out


class XFeatOnnx:
    """detectAndCompute for one 640x480 BGR frame: (keypoints (N, 2) float32,
    descriptors (N, 64) float32). Numpy after the network - no torch - so it
    runs in the robot's services venv; the sampling reproduces XFeat's
    InterpolateSparse2d (grid_sample, align_corners=False, zero padding)."""
    def __init__(self, model, top_k, threads):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads, so.inter_op_num_threads = threads, 1
        self.sess = ort.InferenceSession(str(model), so, providers=["CPUExecutionProvider"])
        self.top_k = top_k

    def detect_and_compute(self, img):
        if img.shape[:2] != (HEIGHT, WIDTH):
            raise ValueError(f"the ONNX graph is fixed to {WIDTH}x{HEIGHT}, got {img.shape[1]}x{img.shape[0]}")
        M1, K1h, H1, mask = self.sess.run(None, {"image": _as_input(img)})
        ys, xs = np.nonzero(mask[0, 0])            # row-major, the same order as XFeat's torch nonzero
        mk = np.stack([xs, ys], -1).astype(np.float64)
        hwc = lambda t: np.ascontiguousarray(t[0].transpose(1, 2, 0))
        scores = (sample_nearest(hwc(K1h), mk, HEIGHT, WIDTH) * sample_bilinear(hwc(H1), mk, HEIGHT, WIDTH))[:, 0]
        idx = np.argsort(-scores, kind="stable")[:self.top_k]
        mk, scores = mk[idx], scores[idx]
        des = sample_bicubic(hwc(M1), mk, HEIGHT, WIDTH)
        des /= np.maximum(np.linalg.norm(des, axis=1, keepdims=True), 1e-12)
        valid = scores > 0
        return mk[valid].astype(np.float32), des[valid].astype(np.float32)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "export" and len(sys.argv) == 3:
        export(sys.argv[2])
    elif cmd == "int8" and len(sys.argv) > 4:
        int8(sys.argv[2], sys.argv[3], sys.argv[4:])
    else:
        sys.exit(__doc__)
