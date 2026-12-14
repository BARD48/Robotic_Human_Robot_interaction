"""ROS-free face detection core (OpenCV DNN).

Backends:
  yunet  YuNet 2022mar (opencv_zoo, MIT), converted for OpenCV 4.2 by tools/onnx_legacy_slice.py.
         ~85 ms per 320x240 frame on the Jetson Nano CPU and it returns 5 landmarks per face
         (eyes, nose, mouth corners), which face_identity uses to align faces for SFace.
  res10  res10 SSD (Caffe): ~300 ms per frame, boxes only. Used when the YuNet file is missing
         or FACE_DETECTOR=res10.

Kept separate from the teleop server so it can be tested on a laptop without ROS.
Frames are processed in memory only; nothing is written to disk (see proposal §5.6/§6).
"""

import os
import re
import tempfile
import time

try:
    import cv2
    import numpy as np
except Exception as exc:  # pragma: no cover - depends on robot image
    cv2 = None
    np = None
    IMPORT_ERROR = str(exc)
else:
    IMPORT_ERROR = None

PROTOTXT = "deploy.prototxt"
WEIGHTS = "res10_300x300_ssd_iter_140000_fp16.caffemodel"
INPUT_SIZE = (300, 300)  # OpenCV 4.2 on the robot only accepts 300x300 for this SSD (measured)
MEAN_BGR = (104.0, 177.0, 123.0)

YUNET = "face_detection_yunet_2022mar_cv42.onnx"
# OpenCV 4.2 fixes the net's shapes at the first forward, so one input size per net (measured).
YUNET_SIZE = (320, 240)
YUNET_MIN_SIZES = [[10, 16, 24], [32, 48], [64, 96], [128, 192, 256]]
YUNET_STEPS = [8, 16, 32, 64]
YUNET_VARIANCE = (0.1, 0.2)
YUNET_CONF = 0.8   # score = sqrt(class score * IoU score), as OpenCV's FaceDetectorYN computes it
YUNET_NMS = 0.3


def _yunet_priors(w, h):
    """Prior boxes (cx, cy, pw, ph), normalized, in the order YuNet 2022mar emits them."""
    f2 = [int(int((h + 1) / 2) / 2), int(int((w + 1) / 2) / 2)]
    f3 = [int(f2[0] / 2), int(f2[1] / 2)]
    f4 = [int(f3[0] / 2), int(f3[1] / 2)]
    f5 = [int(f4[0] / 2), int(f4[1] / 2)]
    f6 = [int(f5[0] / 2), int(f5[1] / 2)]
    priors = []
    for k, (rows, cols) in enumerate([f3, f4, f5, f6]):
        for i in range(rows):
            for j in range(cols):
                for ms in YUNET_MIN_SIZES[k]:
                    priors.append(((j + 0.5) * YUNET_STEPS[k] / w, (i + 0.5) * YUNET_STEPS[k] / h, ms / w, ms / h))
    return np.asarray(priors, dtype=np.float32)


def _prototxt_for_this_opencv(proto_path):
    """Path to a prototxt OpenCV can parse.

    The res10 deploy.prototxt has `clip: 1` inside detection_output_param, a field OpenCV 4.2's
    caffe.proto does not know ("has no field named clip"). Boxes are clamped to 0..1 below anyway,
    so that line is dropped into a temp copy. PriorBox `clip: false` lines are valid and kept.
    """
    with open(proto_path, "r", encoding="utf-8") as f:
        text = f.read()
    out, depth, in_det = [], 0, False
    for line in text.splitlines():
        stripped = line.strip()
        if re.match(r"detection_output_param\s*\{", stripped):
            in_det, depth = True, 0
        if in_det:
            depth += line.count("{") - line.count("}")
            if re.match(r"clip\s*:", stripped):
                continue
            if depth <= 0 and "}" in line:
                in_det = False
        out.append(line)
    if len(out) == len(text.splitlines()):
        return proto_path  # nothing to drop
    fd, tmp = tempfile.mkstemp(prefix="face_deploy_", suffix=".prototxt")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write("\n".join(out) + "\n")
    return tmp


class _Res10:
    name = "res10"

    def __init__(self, model_dir, conf_threshold=0.5):
        proto = os.path.join(model_dir, PROTOTXT)
        weights = os.path.join(model_dir, WEIGHTS)
        for path in (proto, weights):
            if not os.path.isfile(path):
                raise RuntimeError(f"Model file missing: {path}")
        usable = _prototxt_for_this_opencv(proto)
        try:
            self.net = cv2.dnn.readNetFromCaffe(usable, weights)
        finally:
            if usable != proto:
                os.remove(usable)
        self.conf_threshold = float(conf_threshold)

    def detect_image(self, img):
        blob = cv2.dnn.blobFromImage(cv2.resize(img, INPUT_SIZE), 1.0, INPUT_SIZE, MEAN_BGR)
        self.net.setInput(blob)
        out = self.net.forward()  # shape (1, 1, N, 7): [_, _, conf, x1, y1, x2, y2]
        faces = []
        for det in out[0, 0]:
            conf = float(det[2])
            if conf < self.conf_threshold:
                continue
            x1, y1, x2, y2 = (min(1.0, max(0.0, float(v))) for v in det[3:7])
            if x2 <= x1 or y2 <= y1:
                continue
            faces.append({
                "x": round(x1, 4),
                "y": round(y1, 4),
                "w": round(x2 - x1, 4),
                "h": round(y2 - y1, 4),
                "conf": round(conf, 3),
            })
        return faces


class _YuNet:
    name = "yunet"

    def __init__(self, model_dir, conf_threshold=YUNET_CONF):
        path = os.path.join(model_dir, YUNET)
        if not os.path.isfile(path):
            raise RuntimeError(f"Model file missing: {path}")
        self.net = cv2.dnn.readNetFromONNX(path)
        self.conf_threshold = float(conf_threshold)
        self.w, self.h = YUNET_SIZE
        self.priors = _yunet_priors(self.w, self.h)

    def detect_image(self, img):
        ih, iw = img.shape[:2]
        # letterbox: keep the aspect ratio, pad right/bottom (no face is stretched)
        s = min(self.w / iw, self.h / ih)
        nw, nh = max(1, int(round(iw * s))), max(1, int(round(ih * s)))
        canvas = np.zeros((self.h, self.w, 3), dtype=np.uint8)
        canvas[:nh, :nw] = cv2.resize(img, (nw, nh))
        self.net.setInput(cv2.dnn.blobFromImage(canvas))
        loc, conf, iou = self.net.forward(["loc", "conf", "iou"])
        if loc.shape[0] != self.priors.shape[0]:
            raise RuntimeError(f"YuNet output {loc.shape[0]} rows, expected {self.priors.shape[0]}")
        score = np.sqrt(conf[:, 1] * np.clip(iou[:, 0], 0.0, 1.0))
        keep = np.where(score >= self.conf_threshold)[0]
        if keep.size == 0:
            return []
        p, l, score = self.priors[keep], loc[keep], score[keep]
        v0, v1 = YUNET_VARIANCE
        cx = p[:, 0] + l[:, 0] * v0 * p[:, 2]
        cy = p[:, 1] + l[:, 1] * v0 * p[:, 3]
        bw = p[:, 2] * np.exp(l[:, 2] * v0)  # sic: OpenCV's FaceDetectorYN (v1 decoding) uses variance[0] for w
        bh = p[:, 3] * np.exp(l[:, 3] * v1)
        lm = np.empty((len(keep), 10), dtype=np.float32)
        lm[:, 0::2] = p[:, 0:1] + l[:, 4::2] * v0 * p[:, 2:3]
        lm[:, 1::2] = p[:, 1:2] + l[:, 5::2] * v0 * p[:, 3:4]
        # canvas-normalized -> image-normalized
        sx, sy = self.w / nw, self.h / nh
        cx, bw, lm[:, 0::2] = cx * sx, bw * sx, lm[:, 0::2] * sx
        cy, bh, lm[:, 1::2] = cy * sy, bh * sy, lm[:, 1::2] * sy
        x1, y1 = cx - bw / 2, cy - bh / 2
        boxes = [[float(a * iw), float(b * ih), float(c * iw), float(d * ih)] for a, b, c, d in zip(x1, y1, bw, bh)]
        idx = cv2.dnn.NMSBoxes(boxes, [float(v) for v in score], self.conf_threshold, YUNET_NMS)
        faces = []
        for i in np.asarray(idx).reshape(-1):
            fx1, fy1 = max(0.0, float(x1[i])), max(0.0, float(y1[i]))
            fx2, fy2 = min(1.0, float(x1[i] + bw[i])), min(1.0, float(y1[i] + bh[i]))
            if fx2 <= fx1 or fy2 <= fy1:
                continue
            faces.append({
                "x": round(fx1, 4), "y": round(fy1, 4), "w": round(fx2 - fx1, 4), "h": round(fy2 - fy1, 4),
                "conf": round(float(score[i]), 3),
                "lm": [round(float(v), 4) for v in lm[i]],  # re, le, nose, rmouth, lmouth (x, y) in 0..1
            })
        return faces


class FaceDetector:
    """Loads the model once; detect() takes JPEG bytes and returns normalized boxes.

    backend: "auto" (YuNet if its model file is present, else res10), "yunet" or "res10".
    """

    def __init__(self, model_dir, conf_threshold=None, threads=None, backend=None):
        if cv2 is None:
            raise RuntimeError(f"OpenCV/numpy not importable: {IMPORT_ERROR}")
        if threads:  # leave cores for ROS, camera and wheels (Jetson Nano: 4 cores, no CUDA in this cv2)
            cv2.setNumThreads(int(threads))
        backend = (backend or os.environ.get("FACE_DETECTOR", "auto")).lower()
        if backend == "auto":
            backend = "yunet" if os.path.isfile(os.path.join(model_dir, YUNET)) else "res10"
        if backend == "yunet":
            self.impl = _YuNet(model_dir, **({"conf_threshold": conf_threshold} if conf_threshold else {}))
        elif backend == "res10":
            self.impl = _Res10(model_dir, **({"conf_threshold": conf_threshold} if conf_threshold else {}))
        else:
            raise RuntimeError(f"unknown face detector backend: {backend}")
        self.backend = self.impl.name
        self.conf_threshold = self.impl.conf_threshold
        self.opencv_version = cv2.__version__

    @staticmethod
    def decode(jpeg_bytes):
        """JPEG bytes -> BGR image (None if undecodable)."""
        return cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)

    def detect(self, jpeg_bytes):
        """Return (faces, latency_s). faces = [{x, y, w, h, conf[, lm]}] in 0..1 image coords."""
        t0 = time.monotonic()
        img = self.decode(jpeg_bytes)
        if img is None:
            return [], time.monotonic() - t0
        return self.detect_image(img)[0], time.monotonic() - t0

    def detect_image(self, img):
        """Same as detect() for an already decoded BGR image. Faces are sorted largest first."""
        t0 = time.monotonic()
        faces = self.impl.detect_image(img)
        faces.sort(key=lambda f: f["w"] * f["h"], reverse=True)
        return faces, time.monotonic() - t0
