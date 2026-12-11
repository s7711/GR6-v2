"""XFeat through ONNX Runtime instead of PyTorch - for the live pose's
time budget (vision-prd.md queue 5c, test 18).

One ONNX graph holds XFeat's network plus the cheap tensor steps that
follow it (descriptor-map normalisation, keypoint heatmap, the 5x5
non-maximum-suppression mask); picking the mask's points, scoring them,
keeping the top k and sampling descriptors are XFeat's own code, run in
PyTorch as before. In fp32 the keypoints and descriptors are identical
to XFeat's detectAndCompute (checked on real frames: 100 % of
keypoints, descriptor cosine 1.000000).

The graph is fixed to one image size (the recorder's 640x480, already a
multiple of 32, so XFeat's resize is a no-op and is skipped here).

  export:  ~/venv-torch/bin/python -I xfeat_onnx.py export OUT.onnx
  int8:    ~/venv-torch/bin/python -I xfeat_onnx.py int8 IN.onnx OUT.onnx CALIB_IMG...
           (static, Conv only, per-channel; calibrate on frames from a
           drive other than the one being tested)
Models live in vision/data/models/ (git-ignored, rebuilt by the above).
Runs in the torch venv (needs onnxruntime there).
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


class XFeatOnnx:
    """detectAndCompute for one 640x480 BGR frame: (keypoints (N, 2) float32, descriptors (N, 64) float32)."""
    def __init__(self, model, top_k, threads):
        import onnxruntime as ort
        import torch
        torch.set_num_threads(threads)
        so = ort.SessionOptions()
        so.intra_op_num_threads, so.inter_op_num_threads = threads, 1
        self.sess = ort.InferenceSession(str(model), so, providers=["CPUExecutionProvider"])
        self.torch, self.top_k = torch, top_k
        self.xf = _xfeat(top_k)            # for its descriptor interpolator only
        from modules.interpolator import InterpolateSparse2d
        self.near, self.bil = InterpolateSparse2d("nearest"), InterpolateSparse2d("bilinear")

    def detect_and_compute(self, img):
        torch = self.torch
        import torch.nn.functional as F
        if img.shape[:2] != (HEIGHT, WIDTH):
            raise ValueError(f"the ONNX graph is fixed to {WIDTH}x{HEIGHT}, got {img.shape[1]}x{img.shape[0]}")
        M1, K1h, H1, mask = self.sess.run(None, {"image": _as_input(img)})
        ys, xs = np.nonzero(mask[0, 0])            # row-major, the same order as XFeat's torch nonzero
        with torch.inference_mode():
            mk = torch.from_numpy(np.stack([xs, ys], -1)[None].astype(np.int64))
            K1h, H1, M1 = torch.from_numpy(K1h), torch.from_numpy(H1), torch.from_numpy(M1)
            scores = (self.near(K1h, mk, HEIGHT, WIDTH) * self.bil(H1, mk, HEIGHT, WIDTH)).squeeze(-1)
            idx = torch.argsort(-scores)[:, :self.top_k]
            mk = torch.stack([torch.gather(mk[..., 0], -1, idx), torch.gather(mk[..., 1], -1, idx)], -1)
            scores = torch.gather(scores, -1, idx)
            feats = F.normalize(self.xf.interpolator(M1, mk, H=HEIGHT, W=WIDTH), dim=-1)
            valid = scores[0] > 0
            return mk[0][valid].float().numpy(), feats[0][valid].numpy().astype(np.float32)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "export" and len(sys.argv) == 3:
        export(sys.argv[2])
    elif cmd == "int8" and len(sys.argv) > 4:
        int8(sys.argv[2], sys.argv[3], sys.argv[4:])
    else:
        sys.exit(__doc__)
