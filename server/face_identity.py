"""One-shot face recognition: enroll a participant from ONE camera frame, recognize them later.

ROS-free so it can be tested on a laptop. Embeddings come from SFace (opencv_zoo, 128-d), loaded
with cv2.dnn.readNetFromONNX, which works with the OpenCV 4.2 in duckiebot-interface. OpenCV 4.2 has
no FaceRecognizerSF, so its alignment is reproduced here: the 5 YuNet landmarks are mapped onto
SFace's 112x112 template with the same similarity transform. Faces without landmarks (res10
detector) fall back to a plain square crop, which is clearly less accurate (see
tools/bench_face_id.py for the measured numbers).

Privacy (ethics approval for face recognition, 2026-12): the gallery stores ONLY the 128 numbers
per sample and a pseudonymous participant code (e.g. P07). No images, no names. remove() deletes a
participant completely (withdrawal). The gallery lives on the robot's /data so it survives reboots.
"""

import datetime
import json
import os
import re
import threading

try:
    import cv2
    import numpy as np
except Exception as exc:  # pragma: no cover - depends on robot image
    cv2 = None
    np = None
    IMPORT_ERROR = str(exc)
else:
    IMPORT_ERROR = None

EMBED_MODEL = "face_recognition_sface_2021dec.onnx"
EMBED_SIZE = (112, 112)
EMBED_DIM = 128
CODE_RE = re.compile(r"^[A-Za-z0-9_-]{1,16}$")  # pseudonymous codes only, never names
MAX_SAMPLES = 5            # one is enough (one-shot); a few more make matching steadier
MAX_PEOPLE = 5             # gallery capacity: at most 5 enrolled participants
DEFAULT_THRESHOLD = 0.45   # cosine similarity; calibrate with tools/test_face_id_offline.py
DEFAULT_MARGIN = 0.05      # best match must beat the next participant by this much
MIN_FACE_PX = 40           # smaller crops give unreliable embeddings (unaligned fallback)
MIN_EYE_PX = 12            # aligned path: eye distance below this gives unreliable embeddings
ENROLL_MIN_EYE_PX = 14     # LFW shrunk to 15 px eye distance, 5 samples: 99.4 % correct, 0 % impostors
ENROLL_MAX_YAW = 0.30      # enrollment wants a roughly frontal face (see face_quality)
ENROLL_MIN_SHARP = 40.0    # Laplacian variance of the face box (robot faces 70-190, motion-blurred ~35)

# SFace's alignment template (OpenCV FaceRecognizerSF::alignCrop): right eye, left eye, nose,
# right and left mouth corner, in the 112x112 crop. "Right" = the person's right = image left.
SFACE_TEMPLATE = [[38.2946, 51.6963], [73.5318, 51.5014], [56.0252, 71.7366],
                  [41.5493, 92.3655], [70.7299, 92.2041]]


def _landmarks_px(img, face):
    lm = face.get("lm")
    if not lm or len(lm) != 10:
        return None
    ih, iw = img.shape[:2]
    pts = np.asarray(lm, dtype=np.float64).reshape(5, 2)
    pts[:, 0] *= iw
    pts[:, 1] *= ih
    return pts


def _similarity_transform(src, dst):
    """2x3 similarity (rotation, uniform scale, shift) mapping src points onto dst (Umeyama)."""
    n = src.shape[0]
    sm, dm = src.mean(axis=0), dst.mean(axis=0)
    sc, dc = src - sm, dst - dm
    a = dc.T @ sc / n
    d = np.ones(2)
    if np.linalg.det(a) < 0:
        d[1] = -1.0
    u, sv, vt = np.linalg.svd(a)
    r = u @ np.diag(d) @ vt
    var = (sc ** 2).sum() / n
    scale = (sv * d).sum() / var if var > 0 else 1.0
    t = dm - scale * (r @ sm)
    return np.hstack([scale * r, t.reshape(2, 1)])


def face_quality(img, face):
    """{eye_px, yaw, sharp} for a face with landmarks, else None.

    eye_px: distance between the eyes in pixels. yaw: nose offset from the eye midpoint in eye
    distances (0 = frontal, about +-0.5 = strong profile). sharp: Laplacian variance of the face box
    at its own resolution (focus or motion blur makes it small)."""
    pts = _landmarks_px(img, face)
    if pts is None:
        return None
    eye_vec = pts[1] - pts[0]
    eye_px = float(np.hypot(*eye_vec))
    if eye_px < 1.0:
        return None
    mid = (pts[0] + pts[1]) / 2
    yaw = float(np.dot(pts[2] - mid, eye_vec) / (eye_px * eye_px))
    # sharpness on the face's own pixels: upscaling a small face to 112x112 would make every far
    # face look blurred, whatever the focus or motion
    ih, iw = img.shape[:2]
    x1, y1 = max(0, int(face["x"] * iw)), max(0, int(face["y"] * ih))
    x2, y2 = min(iw, int((face["x"] + face["w"]) * iw)), min(ih, int((face["y"] + face["h"]) * ih))
    if x2 - x1 < 8 or y2 - y1 < 8:
        return None
    gray = cv2.cvtColor(img[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY)
    sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    return {"eye_px": round(eye_px, 1), "yaw": round(yaw, 3), "sharp": round(sharp, 1)}


def enroll_quality_problem(q):
    """Why a face is not good enough to enroll (text for the operator), or None if it is."""
    if q is None:
        return "no face landmarks"
    if q["eye_px"] < ENROLL_MIN_EYE_PX:
        return "face too far away: come closer to the camera"
    if abs(q["yaw"]) > ENROLL_MAX_YAW:
        return "face turned sideways: look at the camera"
    if q["sharp"] < ENROLL_MIN_SHARP:
        return "image blurred: hold still"
    return None


def default_gallery_path(fallback_dir):
    """/data/hri/face_gallery.json on the robot (host-mounted), else next to the code."""
    if os.path.isdir("/data") and os.access("/data", os.W_OK):
        return "/data/hri/face_gallery.json"
    return os.path.join(fallback_dir, "face_gallery.json")


class FaceEmbedder:
    """Face crop -> L2-normalized 128-d embedding."""

    def __init__(self, model_dir):
        if cv2 is None:
            raise RuntimeError(f"OpenCV/numpy not importable: {IMPORT_ERROR}")
        path = os.path.join(model_dir, EMBED_MODEL)
        if not os.path.isfile(path):
            raise RuntimeError(f"Model file missing: {path}")
        self.net = cv2.dnn.readNetFromONNX(path)

    @staticmethod
    def align(img, face):
        """112x112 face aligned to SFace's template from the 5 landmarks (OpenCV's alignCrop)."""
        pts = _landmarks_px(img, face)
        m = _similarity_transform(pts, np.asarray(SFACE_TEMPLATE, dtype=np.float64))
        return cv2.warpAffine(img, m, EMBED_SIZE)

    @staticmethod
    def crop(img, face, margin=0.0):
        """Square crop around a normalized face box {x, y, w, h}; None if too small."""
        ih, iw = img.shape[:2]
        cx = (face["x"] + face["w"] / 2) * iw
        cy = (face["y"] + face["h"] / 2) * ih
        side = max(face["w"] * iw, face["h"] * ih) * (1.0 + margin)
        if side < MIN_FACE_PX:
            return None
        x1, y1 = int(round(cx - side / 2)), int(round(cy - side / 2))
        x2, y2 = int(round(cx + side / 2)), int(round(cy + side / 2))
        x1, y1, x2, y2 = max(0, x1), max(0, y1), min(iw, x2), min(ih, y2)
        if x2 - x1 < MIN_FACE_PX or y2 - y1 < MIN_FACE_PX:
            return None
        return img[y1:y2, x1:x2]

    def embed(self, img, face):
        """Embedding of one detected face, or None if the face is too small."""
        pts = _landmarks_px(img, face)
        if pts is not None:
            if float(np.hypot(*(pts[1] - pts[0]))) < MIN_EYE_PX:
                return None
            crop = self.align(img, face)
        else:
            crop = self.crop(img, face)
        if crop is None:
            return None
        # same preprocessing as OpenCV's FaceRecognizerSF: RGB, 0..255, 112x112
        blob = cv2.dnn.blobFromImage(crop, 1.0, EMBED_SIZE, (0, 0, 0), swapRB=True, crop=False)
        self.net.setInput(blob)
        vec = self.net.forward().reshape(-1).astype(np.float32)
        n = float(np.linalg.norm(vec))
        return vec / n if n > 0 else None


class GalleryFull(ValueError):
    """Raised when a NEW participant is enrolled into a gallery already holding max_people."""


class FaceGallery:
    """Thread-safe participant gallery stored as JSON (atomic writes), at most max_people people."""

    def __init__(self, path, threshold=DEFAULT_THRESHOLD, margin=DEFAULT_MARGIN, max_people=MAX_PEOPLE):
        if np is None:
            raise RuntimeError(f"numpy not importable: {IMPORT_ERROR}")
        self.path = path
        self.threshold = float(threshold)
        self.margin = float(margin)
        self.max_people = int(max_people)
        self.lock = threading.Lock()
        self.people = {}  # code -> {"enrolled": iso, "aligned": bool, "slot": int, "samples": [...]}
        self._load()

    def _load(self):
        if not os.path.isfile(self.path):
            return
        with open(self.path, "r", encoding="utf-8") as f:
            data = json.load(f)
        for code, p in data.get("people", {}).items():
            samples = [np.asarray(s, dtype=np.float32) for s in p.get("samples", [])]
            samples = [s for s in samples if s.shape == (EMBED_DIM,)]
            if CODE_RE.match(code) and samples:
                # galleries before landmark alignment have no "aligned": those samples match
                # aligned faces poorly, so the UI asks to enroll that person again
                self.people[code] = {"enrolled": p.get("enrolled", ""), "aligned": bool(p.get("aligned", False)),
                                     "slot": p.get("slot"), "samples": samples}
        used = set()
        for p in self.people.values():  # older galleries have no slot; duplicates get a new one
            if not isinstance(p["slot"], int) or p["slot"] in used:
                p["slot"] = None
            else:
                used.add(p["slot"])
        for p in self.people.values():
            if p["slot"] is None:
                p["slot"] = self._free_slot(used)
                used.add(p["slot"])

    @staticmethod
    def _free_slot(used):
        """Lowest unused slot. A slot is a participant's colour in the UI: it stays theirs when
        others are deleted, and a deleted participant's slot is reused by the next one."""
        slot = 0
        while slot in used:
            slot += 1
        return slot

    def _save(self):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        data = {
            "format": "hri-face-gallery-2",
            "model": EMBED_MODEL,
            "note": "embeddings only, no images; codes are pseudonymous",
            "people": {
                code: {"enrolled": p["enrolled"], "aligned": p["aligned"], "slot": p["slot"],
                       "samples": [[round(float(v), 6) for v in s] for s in p["samples"]]}
                for code, p in self.people.items()
            },
        }
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f)
        os.replace(tmp, self.path)

    @staticmethod
    def valid_code(code):
        return isinstance(code, str) and bool(CODE_RE.match(code))

    def enroll(self, code, vec, aligned=True):
        """Add one sample for `code` (creates the participant). Returns the sample count."""
        return self.enroll_many(code, [vec], aligned)

    def enroll_many(self, code, vecs, aligned=True):
        """Add samples for `code` (creates the participant); keeps the newest MAX_SAMPLES.
        Aligned samples replace a participant's old unaligned ones (they do not mix well)."""
        if not self.valid_code(code):
            raise ValueError("participant code must be 1-16 letters, digits, - or _ (no names)")
        if not vecs or any(v is None or np.asarray(v).shape != (EMBED_DIM,) for v in vecs):
            raise ValueError("no usable face embedding")
        with self.lock:
            if code not in self.people and len(self.people) >= self.max_people:
                raise GalleryFull(
                    f"Full ({len(self.people)}/{self.max_people} enrolled): delete a participant first."
                )
            if code not in self.people:
                self.people[code] = {
                    "enrolled": datetime.datetime.now().isoformat(timespec="seconds"), "aligned": aligned,
                    "slot": self._free_slot({q["slot"] for q in self.people.values()}), "samples": [],
                }
            p = self.people[code]
            if aligned and not p["aligned"]:
                p["samples"], p["aligned"] = [], True
            p["samples"] = (p["samples"] + [np.asarray(v, dtype=np.float32) for v in vecs])[-MAX_SAMPLES:]
            self._save()
            return len(p["samples"])

    def mean_similarities(self, vec):
        """{code: cosine similarity of vec to that participant's mean embedding}."""
        with self.lock:
            out = {}
            for c, p in self.people.items():
                m = np.sum(p["samples"], axis=0)
                out[c] = float(np.dot(vec, m)) / max(1e-9, float(np.linalg.norm(m)))
            return out

    def sample_count(self, code):
        with self.lock:
            p = self.people.get(code)
            return len(p["samples"]) if p else 0

    def count(self):
        with self.lock:
            return len(self.people)

    def remove(self, code):
        with self.lock:
            if self.people.pop(code, None) is None:
                return False
            self._save()
            return True

    def listing(self):
        with self.lock:
            return [
                {"code": c, "samples": len(p["samples"]), "enrolled": p["enrolled"], "aligned": p["aligned"],
                 "slot": p["slot"]}
                for c, p in sorted(self.people.items())
            ]

    def match(self, vec):
        """Return (code or None, best_similarity, second_best_similarity)."""
        if vec is None:
            return None, 0.0, 0.0
        with self.lock:
            scores = sorted(
                ((max(float(np.dot(s, vec)) for s in p["samples"]), c) for c, p in self.people.items()),
                reverse=True,
            )
        if not scores:
            return None, 0.0, 0.0
        best, code = scores[0]
        second = scores[1][0] if len(scores) > 1 else 0.0
        if best >= self.threshold and best - second >= self.margin:
            return code, best, second
        return None, best, second
