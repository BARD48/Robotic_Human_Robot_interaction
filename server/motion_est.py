"""Robust distance and motion of the person in front of the robot (face box + front ToF). No ROS.

Why: the face box comes from a 320x240 detection at ~4 Hz. At 2 m a face is ~14 px tall, so one pixel of box
jitter is ~0.18 m of distance. Comparing two short medians, or the two ends of a 0.5 s window, turns that noise
into "approaching" / "moving away" that never happened (and hides real slow steps). Here:
  - distance uses the box height AND width (width scaled by the learned h/w ratio of this detector), which
    averages two noisy measurements; a box clipped by the image edge only uses the side that is whole;
  - speed is a Theil-Sen slope (median of pairwise slopes) over ~1.2 s of samples: robust to single bad boxes;
  - the thresholds grow with distance, as the noise does (sigma_d ~ d^2), so far away needs a clearer movement;
  - near the robot the front ToF (mm accurate) is used instead, when it agrees with the face distance.
"""

import math
import threading
import time
from collections import deque

# distance ~ FACE_A / face box height (share of the image height) + FACE_B. Measured on chicken 2026-12-09.
FACE_A = 0.137
FACE_B = -0.40
SIGMA_SIZE = 0.0045      # face size jitter, share of image height (~1 px at 240 rows), one box
SIGMA_SIZE_FUSED = 0.0034  # height and width averaged
SIGMA_D0 = 0.03          # floor of the distance noise (m)
SIGMA_TOF = 0.02         # ToF noise (m)
TOF_AGREE_M = 0.45       # ToF used only when within this of the face distance (it may see something else)
TOF_RANGE_M = 1.0        # ToF readings beyond this are ignored

WINDOW_S = 1.2           # speed window (decisions)
LIVE_WINDOW_S = 1.5      # speed window of the live label (steadier, a little slower)
MOVE_SE = 2.5            # walking: speed at least this many standard errors
MIN_SPAN_S = 0.6         # a window must cover at least this much time
MIN_SAMPLES = 3
MOVE_V_MIN = 0.18        # m/s: below this nothing counts as walking, however clean the data
STILL_V_MIN = 0.10       # m/s: always "still" below this
NET_MIN_M = 0.12         # a movement must also change the distance at least this much over the window
HOLD_S = 0.35            # live label: a new label must hold this long before it is shown

# encounter observe rule (shared by encounter.py and the motion test's replay)
REF_SPAN_S = 1.0         # reference distance: median over this long when observation starts
CUR_SPAN_S = 0.75        # current distance: median over this long
APPROACH_HOLD_S = 0.5    # approach must hold this long (2-3 face frames at 4 Hz)
MOVED_HOLD_S = 0.8       # a part-way step closer must hold this long to count ("late" yield)
APPROACH_SIGMAS = 1.6    # approach threshold >= this many sigma of the distance at the reference
STILL_SIGMAS = 1.3
PASS_REF_SPAN_S = 1.5    # while the robot starts to pass: reference = median of the last 1.5 s before going
PASS_HOLD_S = 0.4        # ... and the person must come closer for this long to stop the robot again


def _median(vals):
    vals = sorted(vals)
    n = len(vals)
    if not n:
        return None
    return vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])


# Close up the fit above stops being true: it reached 0 m at a face 34% of the image tall and was clamped to
# 0.10 m, so a face coming closer than ~0.4 m kept "the same distance" and looked like a person standing still.
# Below NEAR_D the distance goes on as a pinhole camera does (size ~ 1/distance): it keeps falling as the face
# grows, never saturates. The motion rules close up use the face's growth (looming) anyway, not this number.
NEAR_D = 0.5
NEAR_S = FACE_A / (NEAR_D - FACE_B)


def dist_of_size(s):
    """Face size (share of the image height) -> distance (m), monotone: a bigger face is always closer."""
    s = max(float(s), 1e-3)
    if s <= NEAR_S:
        return FACE_A / s + FACE_B
    return NEAR_D * NEAR_S / s


def size_of_dist(d):
    """Inverse of dist_of_size."""
    d = max(float(d), 1e-3)
    if d >= NEAR_D:
        return FACE_A / (d - FACE_B)
    return NEAR_D * NEAR_S / d


# Looming: the face's size grows as the person comes closer (size ~ 1/distance), whatever the calibration, the
# person's face size or the distance. Growth is measured as log(size now / smallest size since the person had
# time to react to the robot stopping): +0.17 = the face is 18% bigger = the person is ~15% closer than at their
# furthest (0.15 m at 1 m, 0.07 m at 0.5 m). Used by the encounter as the decisive "came closer" evidence.
REACT_S = 1.5            # after the robot stops: a person still walking in this long is only reacting
GROW_MIN = 0.166         # log growth that counts as coming closer: ln(1.18)
GROW_SIGMAS = 5.0        # ... and at least this many per-box noise sigmas (far away the box is small and noisy)
GROW_SPAN_S = 0.75       # face size now: median over this long (~3 detections)
GROW_HOLD_S = 0.5        # the growth must hold this long (2-3 detections)


def grow_thr(size, fused=True):
    """Log growth that is clearly more than box noise, for a face of this size (share of the image height)."""
    s = SIGMA_SIZE_FUSED if fused else SIGMA_SIZE
    return max(GROW_MIN, GROW_SIGMAS * s / max(float(size), 1e-3))


class FaceRanger:
    """Face box -> distance (m). Learns the detector's height/width ratio from whole, unclipped boxes."""

    def __init__(self):
        self.lock = threading.Lock()
        self._ratios = deque(maxlen=120)
        self.ratio = None

    @staticmethod
    def _clipped(face):
        x, y, w, h = face["x"], face["y"], face["w"], face["h"]
        return (x <= 0.002 or x + w >= 0.998), (y <= 0.002 or y + h >= 0.998)

    def size(self, face):
        """Face size as a share of the image height (fused height/width)."""
        h, w = float(face["h"]), float(face.get("w") or 0.0)
        cx, cy = self._clipped(face)
        with self.lock:
            if w > 0 and not cx and not cy and 0.6 <= h / w <= 2.2:
                self._ratios.append(h / w)
                if len(self._ratios) >= 8:
                    self.ratio = _median(self._ratios)
            r = self.ratio
        if r is None or w <= 0:
            return h
        if cy and not cx:       # top/bottom cut off: height is short, width is whole
            return w * r
        if cx and not cy:       # side cut off: width is short
            return h
        return 0.5 * (h + w * r)

    def dist(self, face):
        return dist_of_size(self.size(face))

    def fused(self):
        return self.ratio is not None


RANGER = FaceRanger()

CAMERA_HFOV_DEG = 120.0  # horizontal field of view of the wide-angle camera, approximately


def ahead_dist(d, cx):
    """Distance along the robot's heading to a face d metres away whose box centre is at image x = cx (0..1).
    A person walking past beside the robot keeps coming closer in this, while the straight distance levels off
    at their sideways offset and looks like standing; a person stepping aside does not come closer in it."""
    b = (float(cx) - 0.5) * math.radians(CAMERA_HFOV_DEG)
    return d * max(0.2, math.cos(b))


def sigma_d(d, fused=True, tof=False):
    """Expected noise (1 sigma) of one distance sample at distance d."""
    if tof:
        return SIGMA_TOF
    s = SIGMA_SIZE_FUSED if fused else SIGMA_SIZE
    d = max(0.2, float(d))
    return SIGMA_D0 + (d - FACE_B) ** 2 / FACE_A * s


def theil_sen(pts):
    """[(t, d)] -> (slope, level at the last t). Median of pairwise slopes; pairs closer than 0.15 s skipped."""
    slopes = []
    n = len(pts)
    for i in range(n):
        ti, di = pts[i]
        for j in range(i + 1, n):
            tj, dj = pts[j]
            if tj - ti >= 0.15:
                slopes.append((dj - di) / (tj - ti))
    if not slopes:
        return None, None
    m = _median(slopes)
    t_last = pts[-1][0]
    level = _median([d - m * (t - t_last) for t, d in pts])
    return m, level


def pick_series(face_pts, tof_pts):
    """Prefer ToF when it has enough readings over a long enough time and agrees with the face distance.
    (A person crossing the narrow ToF cone gives a few readings over a moment: the faces say more then.)
    -> (pts, is_tof)."""
    tof_ok = [(t, d) for t, d in tof_pts if d is not None and d < TOF_RANGE_M]
    if len(tof_ok) >= MIN_SAMPLES and (tof_ok[-1][0] - tof_ok[0][0] >= MIN_SPAN_S or len(face_pts) < MIN_SAMPLES):
        fd = _median([d for _, d in face_pts[-3:]]) if face_pts else None
        td = _median([d for _, d in tof_ok[-3:]])
        if fd is None or abs(fd - td) <= TOF_AGREE_M:
            return tof_ok, True
    return face_pts, False


def estimate(face_pts, tof_pts=(), now=None, window=WINDOW_S, centre=False, fused=True):
    """Motion over a window ending at now (or centred on it, for a recording looked at afterwards).
    -> {"kind": approach|retreat|still|unsure|none, "d", "v" (+ = coming closer), "se", "src"}"""
    if now is None:
        last = [t for t, _ in list(face_pts)[-1:] + list(tof_pts)[-1:]]
        if not last:
            return {"kind": "none", "d": None, "v": None, "se": None, "src": None}
        now = max(last)
    lo, hi = (now - window / 2, now + window / 2) if centre else (now - window, now)
    f = [(t, d) for t, d in face_pts if lo - 1e-9 <= t <= hi + 1e-9]
    tf = [(t, d) for t, d in tof_pts if lo - 1e-9 <= t <= hi + 1e-9]
    pts, is_tof = pick_series(f, tf)
    if len(pts) < MIN_SAMPLES or pts[-1][0] - pts[0][0] < MIN_SPAN_S:
        d = _median([d for _, d in pts]) if pts else None
        return {"kind": "none" if not pts else "unsure", "d": d, "v": None, "se": None,
                "src": "tof" if is_tof else "face"}
    slope, level = theil_sen(pts)
    if slope is None:
        return {"kind": "unsure", "d": _median([d for _, d in pts]), "v": None, "se": None, "src": None}
    v = -slope
    ts = [t for t, _ in pts]
    tm = sum(ts) / len(ts)
    stt = sum((t - tm) ** 2 for t in ts)
    sd = sigma_d(level, fused=fused, tof=is_tof)
    se = sd / max(stt, 1e-6) ** 0.5
    span = ts[-1] - ts[0]
    move_v = max(MOVE_V_MIN, MOVE_SE * se)
    still_v = max(STILL_V_MIN, 1.0 * se)
    net = v * span
    net_min = max(NET_MIN_M, 1.5 * sd / max(1.0, (len(pts) / 3.0) ** 0.5))
    if v >= move_v and net >= net_min:
        kind = "approach"
    elif v <= -move_v and -net >= net_min:
        kind = "retreat"
    elif abs(v) < still_v:
        kind = "still"
    else:
        kind = "unsure"
    return {"kind": kind, "d": round(level, 3), "v": round(v, 3), "se": round(se, 3),
            "src": "tof" if is_tof else "face", "t": ts[-1]}


def walking_closer(face_pts, tof_pts, now, fused=True):
    """Robust slope over the last WINDOW_S says the person walks towards the robot (robot standing)."""
    lo = now - WINDOW_S - 0.05
    f = [(t, d) for t, d in face_pts if lo <= t <= now + 1e-9]
    tf = [(t, d) for t, d in tof_pts if lo <= t <= now + 1e-9]
    return estimate(f, tf, now=now, window=WINDOW_S, fused=fused)["kind"] == "approach"


def observe_thresholds(approach_m, still_m, d_ref, fused=True, tof=False):
    """Encounter observe thresholds at this distance: never below the configured ones."""
    if d_ref is None:
        return approach_m, still_m
    s = sigma_d(d_ref, fused=fused, tof=tof)
    return max(approach_m, APPROACH_SIGMAS * s), max(still_m, STILL_SIGMAS * s)


class LiveLabel:
    """Live label with hysteresis: a new label is shown only after it held HOLD_S."""

    TEXT = {"approach": "YAKLAŞIYOR", "retreat": "UZAKLAŞIYOR", "still": "DURUYOR"}

    def __init__(self):
        self.kind = None
        self.cand = None
        self.cand_t = None

    def update(self, kind, now):
        if kind in ("none",):
            self.kind, self.cand, self.cand_t = None, None, None
            return None
        if kind == "unsure":   # not clear: keep the label a moment, then let it go
            if self.cand != "unsure":
                self.cand, self.cand_t = "unsure", now
            elif now - self.cand_t >= 2 * HOLD_S:
                self.kind, self.cand, self.cand_t = None, None, None
            return self.kind
        if kind == self.kind:
            self.cand, self.cand_t = None, None
            return self.kind
        if self.kind is None:
            self.kind = kind
            return kind
        if kind != self.cand:
            self.cand, self.cand_t = kind, now
        elif now - self.cand_t >= HOLD_S:
            self.kind, self.cand, self.cand_t = kind, None, None
        return self.kind


TOF_MAX_AGE_S = 1.0      # no usable ToF message this long: the last reading is not used any more
TOF_MAX_RANGE_M = 1.2    # the sensor's range when the message does not say (VL53L0X, default mode)


class FrontTof:
    """The front ToF's latest reading and its age. get() -> metres, or None when nothing is in range (the
    sensor then sends a value at or beyond its max_range, ~8.19 m), the last message is older than
    max_age_s, or the sensor never spoke. Before 12-20 the server kept the last reading below 5 m for
    ever: an obstacle that left the sensor's range stayed "in front" and the robot waited for good."""

    def __init__(self, clock=time.monotonic, max_age_s=TOF_MAX_AGE_S):
        self._clock = clock
        self._max_age = float(max_age_s)
        self._lock = threading.Lock()
        self._d = None      # metres; None: the last message said "nothing in range"
        self._t = None      # when the last usable message came (None: never)

    def update(self, rng, min_range=None, max_range=None, now=None):
        """One sensor_msgs/Range message: its range, min_range and max_range."""
        try:
            v = float(rng)
        except (TypeError, ValueError):
            return
        if v != v:                       # NaN: not a reading
            return
        try:
            hi = float(max_range)
        except (TypeError, ValueError):
            hi = TOF_MAX_RANGE_M
        if not (math.isfinite(hi) and 0.3 <= hi <= 5.0):
            hi = TOF_MAX_RANGE_M
        if v == float("-inf"):
            v = 0.0                      # REP 117: closer than the sensor can measure
        elif v <= 0.0:
            return                       # 0 or negative: a failed measurement (the last one ages out)
        now = self._clock() if now is None else now
        with self._lock:
            self._t = now
            self._d = v if v < hi else None

    def get(self, now=None):
        now = self._clock() if now is None else now
        with self._lock:
            if self._t is None or now - self._t > self._max_age:
                return None
            return self._d

    def state(self, now=None):
        """"ok" (something in range), "clear" (fresh, nothing in range) or "none" (no fresh message)."""
        now = self._clock() if now is None else now
        with self._lock:
            if self._t is None or now - self._t > self._max_age:
                return "none"
            return "clear" if self._d is None else "ok"
