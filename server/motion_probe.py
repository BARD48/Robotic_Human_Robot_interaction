"""Motion understanding test: does the robot really tell "yielded" from "did not yield"?

The robot stands still. A person in front of it does one of four things while a short window is recorded:
  approach  walks towards the robot without stopping        (in a mission: did not yield, 0)
  stop_go   stands still for a moment, then walks on         (in a mission: did not yield, 0 - it went first)
  stop      stands still / stays back                        (in a mission: yielded, +1)
  retreat   walks away from the robot                        (in a mission: yielded, +1)
Two answers are given for every trial and both are compared with what the person meant to do:
  motion   the whole window as a sequence of runs ("still 1.2 s -> approached 0.8 m")
  mission  the real encounter rule (encounter.EncounterManager, the same code a mission runs) replayed on the
           recording, so a wrong answer here is what a real encounter would score wrongly.
Distance and speed come from motion_est.py (fused face box, robust slope, distance-dependent thresholds).
No ROS here: faces, ToF, config and clock come through callables (testable).
"""

import bisect
import json
import os
import threading
import time
from collections import deque

from encounter import (
    FACE_FRESH_S, LOST_S, MIN_STOP_S, PATH_BAND, APPROACH_M, TOF_NEAR_M, WAIT_DETECT_S, EncounterManager,
)
import motion_est as me
from motion_est import LiveLabel, RANGER, estimate, sigma_d, size_of_dist

KINDS = ("approach", "stop_go", "stop", "retreat")
LABELS = {
    "approach": "İLERLEDİ",
    "stop_go": "DURUP İLERLEDİ",
    "stop": "DURDU",
    "retreat": "UZAKLAŞTI",
    "none": "YÜZ GÖRÜLMEDİ",
    "yield": "YOL VERDİ",
    "no_yield": "YOL VERMEDİ",
}
# the right mission answer for each expected motion: who goes first decides, a pause does not
MISSION_OK = {"approach": ("no_yield",), "stop_go": ("no_yield",), "stop": ("yield",), "retreat": ("yield",)}
PAUSE_MIN_S = 0.7   # motion description only: a stand this long between walking counts as "stopped, then walked"
COUNTDOWN_S = 3.0
MIN_RUN_S = 0.4  # shorter runs are noise and join their neighbours
RUN_WINDOW_S = 1.0


def _median(vals):
    vals = sorted(vals)
    return vals[len(vals) // 2] if vals else None


def motion_runs(face, tof=(), step=0.1, window=RUN_WINDOW_S, fused=True):
    """Recording -> runs [{"kind": approach|still|retreat, "t0", "t1", "d0", "d1"}], each moment judged on a
    window centred on it (no lag: the whole recording is known)."""
    times = [t for t, _ in face] + [t for t, _ in tof]
    if len(times) < 3:
        return []
    t, t_end = min(times), max(times)
    raw = []
    while t <= t_end + 1e-9:
        e = estimate(face, tof, now=t, window=window, centre=True, fused=fused)
        raw.append((round(t, 2), e["kind"] if e["kind"] in ("approach", "retreat", "still") else None, e["d"]))
        t += step
    first = next((k for _, k, _ in raw if k), "still")
    states, prev, last_d = [], first, None
    for tt, k, d in raw:
        prev = k or prev
        last_d = d if d is not None else last_d
        states.append((tt, prev, last_d))
    runs = []
    for tt, k, d in states:
        if runs and runs[-1]["kind"] == k:
            runs[-1]["t1"], runs[-1]["d1"] = tt, d if d is not None else runs[-1]["d1"]
        else:
            runs.append({"kind": k, "t0": tt, "t1": tt, "d0": d, "d1": d})
    merged = []
    for r in runs:
        if merged and (r["t1"] - r["t0"]) < MIN_RUN_S:
            merged[-1]["t1"], merged[-1]["d1"] = r["t1"], r["d1"]
        elif merged and merged[-1]["kind"] == r["kind"]:
            merged[-1]["t1"], merged[-1]["d1"] = r["t1"], r["d1"]
        else:
            merged.append(dict(r))
    if len(merged) > 1 and (merged[0]["t1"] - merged[0]["t0"]) < MIN_RUN_S:   # a short first run joins the next
        merged[1]["t0"], merged[1]["d0"] = merged[0]["t0"], merged[0]["d0"]
        merged.pop(0)
    return merged


def _ends(face, span=0.8):
    """Robust start and end distance of a recording (medians of the first and last span seconds)."""
    t0, t1 = face[0][0], face[-1][0]
    a = _median([d for t, d in face if t <= t0 + span])
    b = _median([d for t, d in face if t >= t1 - span])
    return a, b


def analyze_motion(samples, t_start, approach_m=APPROACH_M, pause_min_s=PAUSE_MIN_S, tof=(), fused=True):
    """The whole window as a sequence -> (kind, description, runs)."""
    if len(samples) < 5:
        return "none", "Yüz yeterince görülmedi.", []
    runs = motion_runs(samples, tof, fused=fused)
    a, b = _ends(samples)
    total = a - b                                     # + = came closer
    thr = max(approach_m, 1.5 * sigma_d(min(a, b), fused=fused))
    parts = []
    for r in runs:
        dur = r["t1"] - r["t0"]
        dd = (r["d0"] or 0) - (r["d1"] or 0)
        if r["kind"] == "still":
            parts.append(f"durdu {dur:.1f} s")
        elif r["kind"] == "approach":
            parts.append(f"yaklaştı {dd:.2f} m")
        else:
            parts.append(f"uzaklaştı {-dd:.2f} m")
    desc = " → ".join(parts) or "-"
    moved_in = any(r["kind"] == "approach" and r["t1"] - r["t0"] >= 0.6 for r in runs)
    moved_out = any(r["kind"] == "retreat" and r["t1"] - r["t0"] >= 0.6 for r in runs)
    if total <= -thr or (moved_out and not moved_in and total <= -0.5 * thr):
        return "retreat", desc, runs
    if total < thr and not (moved_in and total >= 0.5 * thr):
        return "stop", desc, runs
    first_move = next((r for r in runs if r["kind"] == "approach"), None)
    lead = max(0.0, first_move["t0"] - max(t_start, samples[0][0])) if first_move else 0.0
    mid_stop = False
    seen_move = False
    for r in runs:
        if r["kind"] == "approach":
            seen_move = True
        elif r["kind"] == "still" and seen_move and (r["t1"] - r["t0"]) >= pause_min_s:
            if any(x["kind"] == "approach" and x["t0"] > r["t1"] - 1e-9 for x in runs):
                mid_stop = True
    if lead >= pause_min_s or mid_stop:
        return "stop_go", desc, runs
    return "approach", desc, runs


class _ReplayBook:
    """A yield book for the replay: everyone is new (not yet labelled), nothing is stored."""
    enabled = True

    @staticmethod
    def klass(code):
        return "new"

    @staticmethod
    def summary(code):
        return {"code": code, "scores": [], "encounters": 0, "window_count": 0, "min_encounters": 5, "window": 5,
                "total": 0.0, "max_total": 5.0, "yielded": 0, "not_yielded": 0, "good_min": 0.6, "score": None,
                "score_pct": None, "analyzed": False, "needed": 5, "class": "new", "label": None}

    @staticmethod
    def record(code, score):
        pass


class _ReplayConfig:
    """The mission settings, but the encounter starts at once (the person is placed in front for the test and the
    robot does not move, so it must not wait to come up to the stopping distance first)."""

    def __init__(self, cfg):
        self._cfg = cfg

    def get(self, key, default=None):
        if key in ("engage_m", "identify_m"):
            return 99.0
        if key == "stop_det_n":   # the person stands there from the first frame: start on it
            return 1
        return self._cfg(key, default) if self._cfg is not None else default


def mission_rule(face_samples, tof_samples, t_start, t_end, cfg, fused=True):
    """The real encounter rule (encounter.EncounterManager, as in a mission, for a person not yet labelled)
    replayed on the recording at 20 Hz, with the robot standing still as it does in this test.
    face_samples: [(t, distance, box centre x[, face size])], one per detection (the face size, share of the
    image height, is what the rule's looming check uses; without it the size is worked back from the distance);
    tof_samples: [(t, distance)].
    -> (kind "yield" | "no_yield" | "none", score text, decided after s (from the first sample), why)."""
    faces = sorted(face_samples)
    tofs = sorted(tof_samples)
    if not faces and not tofs:
        return "none", "-", None, "kimse görülmedi"
    if not faces:
        return "none", "-", None, "yüz görülmedi (yalnız ToF): görev kişiyi yüzünden başlatır"
    t0 = faces[0][0]
    face_t = [x[0] for x in faces]
    tof_t = [x[0] for x in tofs]
    clock = {"now": t0}

    def get_faces():
        i = bisect.bisect_right(face_t, clock["now"] + 1e-9) - 1
        if i < 0:
            return [], None
        t, d, cx = faces[i][:3]
        h = faces[i][3] if len(faces[i]) > 3 and faces[i][3] else size_of_dist(d)   # w=0: the height is the size
        return [{"x": cx, "y": 0.3, "w": 0.0, "h": h, "id": "deneme"}], clock["now"] - t

    def get_tof():
        i = bisect.bisect_right(tof_t, clock["now"] + 1e-9) - 1
        if i < 0 or clock["now"] - tofs[i][0] > 0.3:
            return None
        return tofs[i][1]

    mgr = EncounterManager(_ReplayBook(), get_faces, get_tof, lambda: 0.0, clock=lambda: clock["now"],
                           config=_ReplayConfig(cfg))
    now = t0
    while now <= t_end + 1e-9:
        clock["now"] = now
        mgr.gate(now=now)
        if mgr.log:                               # the encounter is over
            break
        now = round(now + 0.05, 6)

    view = mgr.last_view if mgr.log else (mgr._view(mgr.cur, now) if mgr.cur is not None else None)
    if view is None:
        return "none", "-", None, "görev karşılaşması başlamadı"
    at = view["stages"].get("result")
    at = None if at is None else round(at, 1)
    if mgr.log:
        score = mgr.log[-1]["encounter_score"]
        why = view.get("result_text") or mgr.log[-1]["person_did"]
        if score is None:
            return "none", "-", at, why
        return ("yield", "+1 yol verdi", at, why) if score > 0 else ("no_yield", "0 yol vermedi", at, why)
    c = mgr.cur
    if mgr.state == "pass":
        return "yield", "+1 yol verdi", at, (c.get("result_text") or "yerinde bekledi") + " (robot bu testte kalkmaz)"
    if mgr.state == "let_pass":
        if c.get("final"):
            return "no_yield", "0 yol vermedi", at, c.get("result_text") or "yol vermedi"
        at = round(c["t_let_pass"] - c["t0"], 1)
        return "no_yield", "0 yol vermedi", at, ("robota doğru yürüyordu; kayıt bittiğinde hâlâ önündeydi "
                                                 "(görevde robot bekler, önce o geçince 0 yazılır)")
    wait = float(cfg("min_stop_s", MIN_STOP_S)) + float(cfg("wait_detect_s", WAIT_DETECT_S))
    return "none", "-", None, f"kayıt karar anından önce bitti (yol verdi kararı en erken {wait:.1f} s'de)"


class MotionProbe:
    def __init__(self, get_faces, get_tof, config=None, clock=time.monotonic, wall=time.time, trace_path=None):
        self._get_faces = get_faces
        self._get_tof = get_tof
        self.config = config
        self._clock = clock
        self._wall = wall
        self.lock = threading.Lock()
        self.phase = "idle"        # idle | countdown | recording | done
        self.expected = None
        self.duration = 6.0
        self.t0 = None             # countdown start
        self.t_rec = None          # recording start
        self.face = deque(maxlen=400)
        self.tof = deque(maxlen=400)
        self.result = None
        self.history = deque(maxlen=30)
        self.trial = 0
        self.trace_path = trace_path   # optional jsonl: each recording (face sizes) for checking offline
        self.live = {"d": None, "v": None, "label": "YÜZ YOK", "src": None}
        self._live = deque(maxlen=60)
        self._last_det = None
        self._live_tof = deque(maxlen=60)
        self._label = LiveLabel()

    def _cfg(self, key, default):
        if self.config is None:
            return default
        return float(self.config.get(key, default))

    def start(self, expected, duration=6.0):
        if expected not in KINDS:
            raise ValueError(f"Unknown expected motion: {expected}")
        duration = max(3.0, min(15.0, float(duration)))
        with self.lock:
            self.phase, self.expected, self.duration = "countdown", expected, duration
            self.t0 = self._clock()
            self.t_rec = self.t0 + COUNTDOWN_S
            self.face.clear()
            self.tof.clear()
            self.result = None

    def cancel(self):
        with self.lock:
            if self.phase in ("countdown", "recording"):
                self.phase = "idle"
                self.result = None

    def reset_history(self):
        with self.lock:
            self.history.clear()
            self.trial = 0
            if self.phase == "done":
                self.phase, self.result = "idle", None

    def busy(self):
        with self.lock:
            return self.phase in ("countdown", "recording")

    def _target_d(self):
        """-> (distance or None, box centre x or "aside", time of the detection or None, face size or None)"""
        faces, age = self._get_faces()
        if not faces or age is None or age > FACE_FRESH_S:
            return None, None, None, None
        ahead = [f for f in faces if PATH_BAND[0] <= f["x"] + f["w"] / 2 <= PATH_BAND[1]]
        f = max(ahead, key=lambda f: f["h"], default=None)
        if f is None:
            return None, "aside", None, None     # a face is seen, but not in front of the robot
        return RANGER.dist(f), f["x"] + f["w"] / 2, self._clock() - age, RANGER.size(f)

    def tick(self):
        now = self._clock()
        d, _x, t_det, size = self._target_d()
        self._aside = (_x == "aside")
        tof = self._get_tof()
        with self.lock:
            # one sample per face detection (~4 Hz), at the time it was made: this loop runs at 10 Hz
            new_det = d is not None and (self._last_det is None or t_det > self._last_det + 1e-4)
            if new_det:
                self._last_det = t_det
                self._live.append((t_det, d))
            if tof is not None and tof < TOF_NEAR_M:
                self._live_tof.append((now, tof))
            for q in (self._live, self._live_tof):
                while q and now - q[0][0] > me.LIVE_WINDOW_S + 0.3:
                    q.popleft()
            self.live = self._live_view(now)
            if self.phase == "countdown" and now >= self.t_rec:
                self.phase = "recording"
            if self.phase == "recording":
                if new_det and t_det >= self.t_rec - 1e-6:
                    self.face.append((t_det, d, _x, size))
                if tof is not None and tof < TOF_NEAR_M:
                    self.tof.append((now, tof))
                if now - self.t_rec >= self.duration:
                    self._finish(now)

    def _live_view(self, now):
        face = list(self._live)
        if not face or now - face[-1][0] > LOST_S:
            self._label.update("none", now)
            label = "YOLDA DEĞİL" if getattr(self, "_aside", False) else "YÜZ YOK"
            return {"d": None, "v": None, "label": label, "src": None}
        e = estimate(face, list(self._live_tof), now=now, window=me.LIVE_WINDOW_S, fused=RANGER.fused())
        kind = self._label.update(e["kind"], now)
        if kind is None:
            label = "ÖLÇÜLÜYOR" if e["v"] is None else "HAFİF HAREKET"
        else:
            label = LiveLabel.TEXT[kind]
        d = e["d"] if e["d"] is not None else face[-1][1]
        return {"d": round(d, 2), "v": None if e["v"] is None else round(e["v"], 2), "label": label,
                "src": e["src"]}

    def _finish(self, now):
        face3 = list(self.face)
        face = [(x[0], x[1]) for x in face3]
        tof = list(self.tof)
        t_end = now
        fused = RANGER.fused()
        mk, mdesc, runs = analyze_motion(face, self.t_rec, self._cfg("approach_m", APPROACH_M), PAUSE_MIN_S,
                                         tof=tof, fused=fused)
        rk, rscore, rt, rwhy = mission_rule(face3, tof, self.t_rec, t_end, self._cfg, fused=fused)
        self.trial += 1
        self.result = {
            "trial": self.trial,
            "time": time.strftime("%H:%M:%S", time.localtime(self._wall())),
            "expected": self.expected,
            "motion": mk,
            "motion_desc": mdesc,
            "motion_ok": mk == self.expected,
            "mission": rk,
            "mission_score": rscore,
            "mission_at_s": rt,
            "mission_why": rwhy,
            "mission_ok": rk in MISSION_OK[self.expected],
            "samples": len(face),
            "runs": [{"kind": r["kind"], "t0": round(r["t0"] - self.t_rec, 2), "t1": round(r["t1"] - self.t_rec, 2)}
                     for r in runs],
        }
        self.history.append({k: v for k, v in self.result.items() if k != "runs"})
        self._write_trace(face3, tof)
        self.phase = "done"

    def _write_trace(self, face3, tof):
        if not self.trace_path:
            return
        try:
            rec = {k: v for k, v in self.result.items() if k != "runs"}
            rec["ratio"] = RANGER.ratio
            rec["faces"] = [[round(x[0] - self.t_rec, 2), round(x[1], 3), round(x[2], 3),
                             round(x[3], 4) if len(x) > 3 and x[3] else None] for x in face3]
            rec["tof"] = [[round(t - self.t_rec, 2), round(d, 3)] for t, d in tof[::2]]
            os.makedirs(os.path.dirname(self.trace_path) or ".", exist_ok=True)
            if os.path.exists(self.trace_path) and os.path.getsize(self.trace_path) > 400_000:
                with open(self.trace_path, encoding="utf-8") as f:
                    lines = f.readlines()
                with open(self.trace_path, "w", encoding="utf-8") as f:
                    f.writelines(lines[len(lines) // 2:])
            with open(self.trace_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
        except (OSError, ValueError, TypeError):
            pass

    def status(self):
        now = self._clock()
        with self.lock:
            base = self.t_rec if self.t_rec is not None else now
            series = [(round(x[0] - base, 2), round(x[1], 2)) for x in self.face]
            if self.phase == "countdown":
                left = max(0.0, self.t_rec - now)
            elif self.phase == "recording":
                left = max(0.0, self.duration - (now - self.t_rec))
            else:
                left = 0.0
            hist = list(self.history)
            n = len(hist)
            return {
                "phase": self.phase,
                "expected": self.expected,
                "duration": self.duration,
                "left_s": round(left, 1),
                "live": dict(self.live),
                "series": series[-150:],
                "result": self.result,
                "history": hist[::-1],
                "accuracy": {
                    "n": n,
                    "motion_ok": sum(1 for h in hist if h["motion_ok"]),
                    "mission_ok": sum(1 for h in hist if h["mission_ok"]),
                },
                "labels": LABELS,
            }
