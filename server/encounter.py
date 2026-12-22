"""One human-robot encounter at a time: stop, recognize/enroll, observe, score, decide.

The route follower asks gate() on every control step while it drives. gate() answers:
  DRIVE           nothing to do: drive as usual
  ("hold", msg)   stand still (the follower stops the wheels; the run goes on)
  ("slow", msg)   drive, at most encounter_speed (the follower's obstacle stop still applies)
  ("pause", msg)  give up: the follower pauses the run (an encounter that never ends)

  idle --face ahead, closer than engage_m, farther than identify_m--> approach:
          ("slow", msg), no encounter yet: the robot drives on slowly up to identify_m (the stopping
          distance), recognized or not. 12-20: a recognized person used to be met at once at engage_m
          (~1.5 m), which the user found too far. Not for a person walking in (face growing, robot travel
          taken out): that one is met at once, as before
  idle --anyone ahead closer than identify_m, or walking in closer than engage_m--> stop
          (always; recognize or wait for auto-enroll)
  stop --non_yielder (bad)-->  go          red LED flash + drive on without yielding
  stop --yielder (good)----->  yield_good  blue LED flash + hold to yield (pass if person waits long)
  stop --new (< 5 encounters)->  observe   one of two outcomes, nothing in between:
          +1 yielded       stood still / stepped back / stepped aside, and stayed so while the robot passed
           0 did not yield went first: kept walking towards or past the robot (also after a pause), walked
                           off just as the robot started to pass, or came into the safety distance
  Decisive "came closer" evidence is the face's growth (looming), which needs no calibration and works from
  2 m down to a face filling the camera: once the person had REACT_S to react to the robot stopping, a face that
  grows clearly past the smallest it was since then means the person came closer: 0, final (a later rest does
  not turn it into +1). "Yielded" needs the face steady (not growing) as well as the person resting.
No ROS here: faces, ToF, odometry, LEDs, config and clock come through callables (testable).
"""

import json
import math
import os
import threading
import time
from collections import deque

from motion_est import (
    APPROACH_HOLD_S, CUR_SPAN_S, GROW_HOLD_S, MOVED_HOLD_S, PASS_HOLD_S,
    PASS_REF_SPAN_S, RANGER, REACT_S, REF_SPAN_S, TOF_AGREE_M, WINDOW_S,
    ahead_dist, dist_of_size, estimate, grow_thr, observe_thresholds, theil_sen, walking_closer,
)
from yield_policy import SCORE_CLEAR, SCORE_NONE

ENGAGE_M = 2.0          # a face ahead closer than this is noticed: the robot slows down and comes up to identify_m
IDENTIFY_M = 1.0        # stopping distance: a face ahead (recognized or not) is approached slowly up to this close
ENGAGE_OVER_ID_M = 0.5  # a face is always noticed at least this much farther than identify_m. 12-19
                        # evening the plan had set engage_m 1.0 = identify_m: the robot noticed a person
                        # only at 1 m and stopped at once, with no approach to recognize them
APPROACH_LABEL = "KİŞİ GÖRÜLDÜ · YAKLAŞIYOR"
PATH_BAND = (0.2, 0.8)  # "ahead": face centre within this share of the image width
FACE_FRESH_S = 1.0      # faces older than this are not looked at
MIN_STOP_S = 1.5        # default stop duration before deciding (good / observe)
ID_WAIT_S = 2.0         # wait up to this long for a known face to be recognized
ENROLL_WAIT_S = 3.5     # wait up to this long while auto-enrollment is collecting samples
BAD_STOP_S = 4.0        # pause before a bad person gets red-flash pass (12-20: was 0.5, seemed to ignore them)
GOOD_YIELD_WAIT_S = 5.0 # max wait while yielding with blue flash before proceeding if person stays still
GOOD_YIELD_MIN_S = 3.0  # 12-22: yield_good always stands at least this long (a lost face ended it after 1.6 s)
WAIT_DETECT_S = 3.0     # standing still this long while the robot waits = yielding
OBSERVE_MAX_S = 6.0     # max observation window before deciding
APPROACH_M = 0.20       # came this much closer = kept coming
STILL_M = 0.10          # came less than this much closer = standing / stepping back / aside
LOST_S = 1.5            # no face ahead this long after the last detection = person left the path ahead
TOF_NEAR_M = 1.0        # without a face, ToF gives the distance below this
TOF_CLEAR_M = 0.5       # ToF beyond this (or nothing) = nobody right in front
SAFETY_M = 0.15         # obstacle safety distance
CLEAR_S = 1.5           # let_pass / yield_good: path must be clear this long (since the last detection)
PASS_TRAVEL_M = 0.3     # pass / go: done once robot drove this far and person is out of view
PASS_COMPLETE_M = 0.60  # pass: done once robot drove past this distance even if target still nearby
PASS_MAX_S = 5.0        # pass: finish cleanly after this long so waiting person is never stalled
LET_PASS_MAX_S = 8.0    # let_pass: timeout when ToF > safety_m so robot cannot deadlock
GO_MAX_S = 8.0          # go: max duration before finishing
ENCOUNTER_MAX_S = 30.0  # longer than this: give up and pause the run
COOLDOWN_S = 6.0        # same person does not start a new encounter this soon (12-20 eve: unless the robot
                        # has turned round since: after a U-turn the person ahead is met again)
STOP_DET_N = 2          # a face ahead must be seen on this many detections (within STOP_DET_S) before the robot
STOP_DET_S = 1.0        # slows or stops for it: 12-20 eve, single false faces stopped the robot for ~2 s
STOP_MED_N = 3          # the stopping distance is the median of this many newest detections (robot travel out)
COOLDOWN_ANY_S = 2.0    # nobody starts one this soon after the last
STALE_S = 1.0           # gate() not called this long (run stopped): encounter dropped
SIDE_EXIT = 0.25        # last seen this far from image centre = stepped aside
SIDE_TREND = 0.08       # ... and the face moved this much further out over its last second (a real sideways step)
OBSERVE_GRACE_S = 3.0   # observe_max_s reached while the face still grows a little: wait this much longer
TRACE_MAX_BYTES = 400_000  # encounter_traces.jsonl is cut to its newer half beyond this
PRE_S = 1.5             # faces ahead seen this long before the encounter tell whether the person was walking in
WALKIN_CHECK_S = 1.0    # ... and so does the face still growing over this long after the stop
GRACE_MIN_D = 1.0       # REACT_S is given only to a person at least this far away when the robot stopped: closer,
                        # one walking on will reach or pass the robot, a face that grows came closer, full stop
PASS_GROW_X = 1.5       # while the robot passes, its own travel is taken out of the growth: a margin for that
GROW_N = 3              # face size now = median of the last 3 boxes (by count, so missed detections leave no gap)
GROW_MAX_GAP_S = 1.5    # ... none older than this before the newest
FLOOR_Q = 0.0           # reference = the smallest of those medians since react_t
GROW_BOXES = 3          # the growth must be seen on this many boxes in a row (and for GROW_HOLD_S)
GROW_NOISE_K = 4.0      # the growth threshold is also at least this many times the box noise measured on this face
GROW_CAP = 0.35         # ... but never above this (a face 42% bigger is always "came closer")
CONFIRM_S = 1.0         # "yielded": the robot holds this much longer and checks the face is still not growing

APPR_LOST_S = 2.0       # approach: no face ahead this long = the person left the path, the robot drives on
APPR_KEEP_M = 0.3       # approach: goes on while the face is within engage_m + this (no flicker at the edge)
APPR_FAR_N = 2          # ... and ends on distance only after this many boxes in a row beyond that (one false far
                        # box while the person's own face is missed no longer ends it)
APPR_BLIND_S = 0.6      # approach, no face on this step, the person at the stopping distance (front ToF, or the
                        # last box moved on by the robot's travel): the robot stands, and after this long the
                        # encounter starts there without a face (it never drives on into them)
APPR_NEAR_HYST_M = 0.1  # ... while it stands for that, up to this much farther still counts (ToF noise at the edge)
APPR_EST_V_MIN = 0.08   # approach with the face lost and nothing saying the person left: it goes on to the stopping
APPR_EST_SLACK_S = 1.0  # distance for as long as covering the rest at this speed (m/s) would take, plus this
AFTER_SLOW_S = 8.0      # this long after an encounter the robot leaves slowly (not at walk speed) while the front
AFTER_SLOW_OVER_M = 0.2  # ToF still has something within identify_m + this (the person it just met), until it turns
SAFETY_START_M = 0.05   # an encounter that starts with the ToF already within safety_m + this: the robot drove
                        # there itself, "came into the safety distance" is not held against the person
HOLD_STATES = ("stop", "observe", "yield_good", "let_pass")   # the robot stands for the person: the leg is kept
STOP_USE_TOF = True     # the stop is decided on the front ToF's distance when it measures the same person
TOF_STOP_X = 0.15       # ... the face centre within this of the image centre (the ToF looks straight ahead)
TOF_STOP_FACE_SLACK_M = 0.35  # ... and the face not already this much closer than the stopping distance
WALKIN_V_MIN = 0.3      # a person coming closer faster than this (m/s, the robot's travel taken out) walks in:
STOP_LEAD_S = 1.0       # ... the stop is decided on where they will be this much later. 12-20 eve (after
                        # "approach everyone to identify_m"): the median of 3 boxes lagged a walking person,
                        # the robot stopped 0.35-0.6 m from them or not at all (bench: 23-34 of 40 runs)

DRIVE = ("drive", None)


def fmt_score(v):
    return "(puansız)" if v is None else (f"+{v:g}" if v > 0 else f"{v:g}")
MODES = {
    "stop": "wait",
    "observe": "wait",
    "yield_good": "you_go",
    "let_pass": "you_go",
    "pass": "i_go",
    "go": "i_go",
}
PHASE_LABELS = {
    "idle": "HAZIR / İZLİYOR",
    "stop": "DURDU / TANIYOR",
    "observe": "DAVRANIŞ GÖZLÜYOR",
    "yield_good": "İYİ İNSAN · MAVİ SELEKTÖR + YOL VERİYOR",
    "let_pass": "YOL VERİYOR (BEKLİYOR)",
    "pass": "GEÇİYOR",
    "go": "KÖTÜ İNSAN · KIRMIZI SELEKTÖR + GEÇİYOR",
}


class EncounterManager:
    def __init__(self, book, get_faces, get_tof, get_travel, clock=time.monotonic, log_path=None,
                 wall=time.time, known=None, config=None, on_led=None, is_enrolling=None):
        self.book = book                # yield_policy.YieldBook
        self._get_faces = get_faces     # -> (faces [{x, y, w, h, id?}], age in s)
        self._get_tof = get_tof         # -> metres or None
        self._get_travel = get_travel   # -> odometry distance driven so far, metres
        self._clock = clock
        self._wall = wall
        self.lap_fn = None              # () -> laps done in an experiment run, or None (no experiment)
        self.act_done = 0               # 12-22: label-acting encounters in this experiment run (server resets it)
        self._known = known             # code -> still a participant?
        self.config = config            # optional MissionConfig
        self._on_led = on_led           # optional callback(mode) or callback(mode, duration=...)
        self._is_enrolling = is_enrolling  # optional () -> bool
        self.log_path = log_path
        self.lock = threading.Lock()
        self.state = "idle"
        self.cur = None
        self.cool = {}
        self.cool_any = 0.0
        self.last_gate = None
        self.n = 0
        self.log = deque(maxlen=50)
        self.message = ""
        self._led_mode = "off"
        # Step tracker + notifications for the page: each encounter goes through
        # detected -> stopped -> identified -> analyzed -> decided -> (result) -> continued -> done.
        self.events = deque(maxlen=40)
        self.ev_seq = 0
        self.last_view = None
        self.demo = None
        self._pre = deque(maxlen=12)    # (t_det, log size, size, travel) of the face ahead before an encounter
        self._pivots = 0                # pivots the route started (a cooldown holds only within one leg)
        self._was_turning = False
        self._pre_t = None
        self._appr_t = None             # approaching a face to recognize it: since when (None: not)
        self._appr_seen = 0.0           # ... the face was last seen then
        self._appr_d = None             # ... at about this distance
        self._meet_now = False          # the route cannot come closer (leg extension used up): meet here
        self._appr_ref = None           # ... the last face ahead of the approach: (distance, travel, t_det, face)
        self._appr_near = None          # ... standing at the stopping distance without a face since
        self._appr_far = (0, None)      # ... boxes beyond the limit in a row, time of the last one
        self._resume = False            # the run paused while a person was approached / met: look again on resume
        self._travel_gate = 0.0         # travel at the last gate()
        self._met = None                # the last encounter's end: (time, pivots then, met without a face)

    def _cfg(self, key, default):
        if self.config is None:
            return default
        return self.config.get(key, default)

    def _set_led(self, mode, duration=None):
        if self._on_led is None:
            self._led_mode = mode
            return
        if duration is None and mode == self._led_mode:
            return
        self._led_mode = mode
        if self.cur is not None and mode in ("red_flash", "blue_flash", "red_solid", "blue_solid"):
            self.cur["led_used"] = mode
        try:
            if duration is not None:
                try:
                    self._on_led(mode, duration=duration)
                    return
                except TypeError:
                    pass
            self._on_led(mode)
        except Exception:
            pass

    # ---- helpers ----
    def _faces(self):
        """(faces of the latest detection, its age in s); ([], None) when there is no fresh detection."""
        faces, age = self._get_faces()
        if age is None or age > FACE_FRESH_S:
            return [], None
        return list(faces or []), age

    @staticmethod
    def _target(faces):
        ahead = [f for f in faces if PATH_BAND[0] <= f["x"] + f["w"] / 2 <= PATH_BAND[1]]
        return max(ahead, key=lambda f: f["h"], default=None)

    @staticmethod
    def _beside(faces, h):
        """A face of about this size outside the ahead band: the same person stepping aside or walking past
        (coming closer, the face grows: up to twice the size still counts; stepping aside close up, the face
        gets further away and smaller: down to half the size still counts)."""
        if not h:
            return None
        near = [f for f in faces if 0.5 * h <= f["h"] <= 2.0 * h]
        return max(near, key=lambda f: f["h"], default=None)

    @staticmethod
    def _face_dist(face):
        return RANGER.dist(face)  # fused box height/width (motion_est.py)

    def _steady_dist(self, now_travel, t_det):
        """Distance to the face ahead for the stop: median of the STOP_MED_N newest detections, each moved on
        by the robot's travel since (one noisy box no longer stops the robot early or late)."""
        ds = [dist_of_size(sz) - (now_travel - tr) for t, _z, sz, tr in self._pre if t_det - STOP_DET_S <= t <= t_det + 1e-6]
        ds = sorted(ds[-STOP_MED_N:])
        return ds[len(ds) // 2] if ds else None

    def _walk_speed(self, now_travel, t_det):
        """The person's own speed towards the robot (m/s; the robot's travel taken out) over the last PRE_S of
        detections; None with too few of them."""
        pts = [(t, dist_of_size(sz) - (now_travel - tr)) for t, _z, sz, tr in self._pre
               if t_det - PRE_S <= t <= t_det + 1e-6]
        if len(pts) < 3 or pts[-1][0] - pts[0][0] < 0.4:
            return None
        m, _lvl = theil_sen(pts)
        return None if m is None else -m

    def _stop_dist(self, d_face, face, tof, identify_m):
        """Distance the stop is decided on: the front ToF when it clearly measures the same person (fresh,
        the face near the image centre, within TOF_AGREE_M of the face distance), else the face distance.
        -> (metres, "tof" | "face")"""
        if not STOP_USE_TOF or tof is None:
            return d_face, "face"
        cx = face["x"] + face["w"] / 2
        if abs(cx - 0.5) > TOF_STOP_X or abs(tof - d_face) > TOF_AGREE_M:
            return d_face, "face"
        if d_face <= max(0.15, identify_m - TOF_STOP_FACE_SLACK_M):
            return d_face, "face"     # the face says far closer than the stopping distance: stop on it
        return tof, "tof"

    def leg_hold(self, now=None, at_limit=False):
        """Asked by the route follower before it leaves a leg (turn point): True while a noticed person is
        being approached, or met standing: the follower keeps straight on instead of turning away.
        at_limit: the follower cannot go further: the next gate() meets the person where the robot is."""
        now = self._clock() if now is None else now
        with self.lock:
            if not self.book.enabled or self.last_gate is None:
                return False
            if now - self.last_gate > STALE_S:
                # the run is back after a pause (page outage, Duraklat/Devam, drive key): the gate, asked
                # right after this, looks for the person again (APPR_LOST_S): no turning away before that
                return self._resume or self._appr_t is not None or self.state in HOLD_STATES
            if self.state == "idle":
                hold = self._appr_t is not None and now - self._appr_seen < APPR_LOST_S
                if hold and at_limit:
                    self._meet_now = True
                return hold
            return self.state in HOLD_STATES

    def _seen_n(self, t_det):
        return sum(1 for t, _z, _s, _tr in self._pre if t_det - STOP_DET_S <= t <= t_det + 1e-6)

    def _cooling(self, code, now):
        """Same person too soon, and the robot has not turned round since."""
        until, piv = self.cool.get(code or "", (0.0, -1))
        return now < until and piv == self._pivots

    @staticmethod
    def _face_ahead(face):
        """Distance along the robot's heading (what the encounter's motion rules use)."""
        return ahead_dist(RANGER.dist(face), face["x"] + face["w"] / 2)

    @staticmethod
    def _z_comp(size, moved):
        """log face size with the robot's own travel towards the person (moved, m, since a reference) taken
        out: a person standing still keeps the same value while the robot drives up to them."""
        z = math.log(max(size, 1e-3))
        if abs(moved) < 1e-3:
            return z
        d = dist_of_size(size)
        return z - math.log(max(d + moved, 0.05) / d)

    def _add_sample(self, c, t_det, face, travel):
        """One face detection of the encounter's person: distance along the heading, and the face's size
        (log, the robot's travel since the encounter began taken out)."""
        c["face_samples"].append((t_det, self._face_ahead(face)))
        c["face_travel"].append((t_det, travel))
        size = RANGER.size(face)
        c["scale"].append((t_det, self._z_comp(size, travel - c["travel0"]), face["x"] + face["w"] / 2, size))

    def _walking_in_before(self, t0, travel0):
        """Was the face ahead growing (robot's travel taken out) in the PRE_S before the encounter began?
        Then the person was walking in when the robot stopped and gets REACT_S to react; a face that just
        appeared, or stood, gets no such time: any clear growth after the stop counts."""
        pre = [(t, self._z_comp(sz, tr - travel0), sz) for t, _z, sz, tr in self._pre if t0 - PRE_S <= t <= t0 + 1e-6]
        if len(pre) < 3 or pre[-1][0] - pre[0][0] < 0.5:
            return False
        m, _lvl = theil_sen([(t, z) for t, z, _s in pre])
        thr = grow_thr(min(sz for _t, _z, sz in pre), RANGER.fused())
        return m is not None and m * 1.0 >= 0.5 * thr

    # ---- looming: the face grows as the person comes closer ----
    def _thr(self, c):
        """Growth threshold for this encounter: grow_thr for the smallest face seen (pixel noise), and the box
        jitter measured on this face (head turns, pose; second differences: a steady walk adds nothing),
        capped at GROW_CAP."""
        sc = list(c["scale"])
        if not sc:
            return grow_thr(0.05, RANGER.fused())
        base = grow_thr(min(x[3] for x in sc), RANGER.fused())
        zs = [x[1] for x in sc[-40:]]
        if len(zs) >= 6:
            e = sorted(abs(zs[i + 1] - 2 * zs[i] + zs[i - 1]) for i in range(1, len(zs) - 1))
            sigma = 1.4826 * e[len(e) // 2] / math.sqrt(6.0)
            base = max(base, min(GROW_CAP, GROW_NOISE_K * sigma))
        return base

    def _scale_update(self, c, now, k=1.0):
        """After REACT_S from the stop: the smallest face since (median of ~3 boxes) and the growth since then.
        Sets c["grew"] once the growth has held GROW_HOLD_S above grow_thr (the person clearly came closer)."""
        if not c.get("react_checked"):
            # walking in when the robot stopped? (seen before the stop, or the face still grows clearly just after)
            if now - c["t0"] < WALKIN_CHECK_S:
                return
            c["react_checked"] = True
            if c["d0"] < GRACE_MIN_D:
                c["walking_in"] = False
            elif not c["walking_in"] and c["scale"]:   # (met without a face: no box to compare yet)
                # the face at the stop (last box before it and the first one) against the last two boxes now
                sc = list(c["scale"])
                first = (c.get("pre_z") or [])[-1:] + [sc[0][1]]
                if len(first) < 2 and len(sc) >= 3:
                    first.append(sc[1][1])
                late = [z for t, z, _x, _s in sc[-2:] if t >= c["t0"] + 0.4]
                thr = grow_thr(min(x[3] for x in sc), RANGER.fused())
                if len(late) >= 1 and sum(late) / len(late) - sum(first) / len(first) >= 0.5 * thr:
                    c["walking_in"] = True
            c["react_t"] = c["t0"] + (REACT_S if c["walking_in"] else 0.0)
        react_t = c["react_t"]
        pts = [(t, z) for t, z, _x, _s in c["scale"] if t >= react_t - 1e-6]
        if len(pts) < 2:
            return

        def med_upto(i):    # median of the last GROW_N boxes up to box i (by count: missed detections do not
            win = [z for t, z in pts[max(0, i - GROW_N + 1):i + 1] if t >= pts[i][0] - GROW_MAX_GAP_S]
            if len(win) < 2:  # leave a hole in the reference)
                return None
            win.sort()
            return win[len(win) // 2] if len(win) % 2 else 0.5 * (win[len(win) // 2 - 1] + win[len(win) // 2])

        last_t = c.get("z_last_t")
        new_box = False
        for i, (t, _z) in enumerate(pts):          # each box once: the small end of the face since react_t
            if last_t is not None and t <= last_t + 1e-9:
                continue
            new_box = True
            m = med_upto(i)
            if m is not None:
                c.setdefault("z_meds", []).append(m)
        c["z_last_t"] = pts[-1][0]
        meds = sorted(c.get("z_meds") or [])
        if not meds:
            return
        # not the very smallest (that is the trough of noise and body sway): the 20th percentile
        c["z_floor"] = meds[int(FLOOR_Q * (len(meds) - 1))]
        zc = med_upto(len(pts) - 1)
        if zc is None:
            return
        c["z_cur"] = zc
        grow = zc - c["z_floor"]
        c["grow"] = grow
        c["grow_max"] = max(c.get("grow_max", 0.0), grow)
        if grow >= k * self._thr(c):
            c["grow_since"] = c.get("grow_since") or now
            if new_box:
                c["grow_boxes"] = c.get("grow_boxes", 0) + 1
            if now - c["grow_since"] >= GROW_HOLD_S and c.get("grow_boxes", 0) >= GROW_BOXES:
                c["grew"] = True
        else:
            c["grow_since"], c["grow_boxes"] = None, 0

    def _scale_steady(self, c, now):
        """The face is not growing now: not clearly above its smallest, and its size trend over the last
        WINDOW_S is not upwards by more than half the growth threshold. (No face now: not steady.)"""
        sc = [x for x in c["scale"] if x[0] >= now - WINDOW_S - 0.3]
        if len(sc) < 2 or now - sc[-1][0] > 0.8:
            return False
        pts = [(t, z) for t, z, _x, _s in sc]
        thr = self._thr(c)
        if c.get("z_floor") is not None and c.get("grow", 0.0) >= 0.5 * thr:
            return False
        if c.get("rest_since") is not None:   # the newest boxes are not bigger than the face during the rest
            rest = sorted(z for t, z, _x, _s in c["scale"] if t >= c["rest_since"] - CUR_SPAN_S)
            last = sorted(z for _t, z in pts[-2:])
            if rest and sum(last) / len(last) - rest[len(rest) // 2] >= thr / 3:
                return False
        m, _lvl = theil_sen(pts)
        return m is None or m * WINDOW_S < 0.5 * thr

    def _grow_pct(self, c):
        return int(round((math.exp(c.get("grow_max", 0.0)) - 1.0) * 100))

    def _growth_at_loss(self, c):
        """Log growth of the face when it was last seen: vs the smallest since REACT_S, or (lost earlier) vs the
        first boxes. -> (growth, threshold) or (None, None)."""
        sc = list(c["scale"])
        if len(sc) < 2:
            return None, None
        if c.get("z_floor") is not None and c.get("z_cur") is not None:
            return c["z_cur"] - c["z_floor"], self._thr(c)

        def med(v):
            v = sorted(v)
            return v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2])
        ref = med([z for _t, z, _x, _s in sc[:GROW_N]])
        zl = med([z for _t, z, _x, _s in sc[-GROW_N:]])
        return zl - ref, self._thr(c)

    def _went_sideways(self, c):
        """Last seen off-centre AND the face moved outwards over its last second (not a face that just vanished
        near the edge, e.g. a big face close to the camera)."""
        sc = list(c["scale"])
        if not sc or abs(c["x"] - 0.5) < SIDE_EXIT:
            return False
        t_last = sc[-1][0]
        before = sorted(abs(x - 0.5) for t, _z, x, _s in sc if t_last - 2.0 <= t <= t_last - 0.6)
        if not before:
            return True        # seen only briefly: the off-centre exit is all there is
        if abs(c["x"] - 0.5) - before[len(before) // 2] >= SIDE_TREND:
            return True
        # 12-20: the robot now stops closer, so a person may step aside and stand off the path for a few
        # seconds before they count as gone; their last second shows no move then. Compare with where the
        # face was at the stop as well (twice the step, as the span is longer).
        at_stop = sorted(abs(x - 0.5) for t, _z, x, _s in sc if t <= c["t0"] + 1.0)
        return bool(at_stop) and abs(c["x"] - 0.5) - at_stop[len(at_stop) // 2] >= 2 * SIDE_TREND

    @staticmethod
    def _median_recent(samples, now, span):
        vals = sorted(d for t, d in samples if now - t <= span)
        return vals[len(vals) // 2] if vals else None

    def _recent_face_d(self, now, span=CUR_SPAN_S):
        return self._median_recent(self.cur["face_samples"], now, span)

    def _recent_tof_d(self, now, span=0.4):
        return self._median_recent(self.cur["tof_samples"], now, span)

    def _recent_d(self, now, span=CUR_SPAN_S):
        df = self._recent_face_d(now, span)
        return df if df is not None else self._recent_tof_d(now, min(span, 0.4))

    def _walked_in(self, c, now, approach_m, still_m):
        """During the stop phase: the person keeps walking towards the robot (robust slope + distance)."""
        if now - c["t0"] < 0.75:
            return False
        ref = self._median_recent([x for x in c["face_samples"] if x[0] <= c["t0"] + 0.5], c["t0"] + 0.5, 0.55)
        cur = self._recent_face_d(now)
        if ref is None or cur is None:
            return False
        a_eff, _ = observe_thresholds(approach_m, still_m, ref, fused=RANGER.fused())
        walking = walking_closer(list(c["face_samples"]), list(c["tof_samples"]), now, fused=RANGER.fused())
        if ref - cur >= a_eff and (walking or ref - cur >= 1.5 * a_eff):
            if c.get("stop_appr_since") is None:
                c["stop_appr_since"] = now
        else:
            c["stop_appr_since"] = None
        return c.get("stop_appr_since") is not None and now - c["stop_appr_since"] >= APPROACH_HOLD_S

    def _motion(self, c, now):
        """Robust slope over the last WINDOW_S: approach | retreat | still | unsure | none."""
        return estimate(list(c["face_samples"]), list(c["tof_samples"]), now=now, window=WINDOW_S,
                        fused=RANGER.fused())["kind"]

    def _rest_update(self, c, now, kind, a_eff, s_eff):
        """Is the person standing (not walking towards the robot)? Keeps rest_since.
        A rest starts only on clear evidence (the slope says still or moving away). It ends when the slope says
        walking towards the robot and the person is closer than where they rest, or when they stay a whole
        approach step closer for MOVED_HOLD_S (whatever the slope says: faces may be few just then).
        One noisy box ends nothing."""
        d = self._recent_d(now)
        if d is None:
            return
        if c.get("rest_since") is not None:
            if kind == "approach" and self._rest_d(c, now) - d >= s_eff:
                c["rest_since"] = None
            elif self._rest_d(c, now) - d >= a_eff:
                c["closer_since"] = c.get("closer_since") or now
                if now - c["closer_since"] >= MOVED_HOLD_S:
                    c["rest_since"] = None
            else:
                c["closer_since"] = None
        if c.get("rest_since") is None and kind in ("still", "retreat"):
            c["rest_since"], c["closer_since"] = now, None

    def _rest_d(self, c, now):
        """Where the person rests: the median distance since the rest began (steadier the longer it lasts)."""
        t0 = c["rest_since"] - CUR_SPAN_S
        vals = [d for t, d in c["face_samples"] if t >= t0] or [d for t, d in c["tof_samples"] if t >= t0]
        if not vals:
            return self._recent_d(now) or 0.0
        vals.sort()
        return vals[len(vals) // 2]

    @staticmethod
    def _rest_s(c, now):
        return 0.0 if c.get("rest_since") is None else now - c["rest_since"]

    def _resting_now(self, c, now, a_eff):
        """Resting, seen right now (no face lately is no evidence), and not a step closer than where the rest is."""
        if c.get("rest_since") is None:
            return False
        d = self._recent_d(now)
        return d is not None and self._rest_d(c, now) - d < a_eff

    def _came_closer(self, pts, a_eff, start=None):
        """[(t, distance)] up to the moment the person was lost: were they clearly walking towards the robot?
        The robust slope; or, with too few faces for it, a clear drop from `start`, or each face clearly closer
        than the one before."""
        if not pts:
            return False
        if estimate(pts, [], now=pts[-1][0], window=WINDOW_S, fused=RANGER.fused())["kind"] == "approach":
            return True
        last = self._median_recent(pts, pts[-1][0], CUR_SPAN_S)
        if start is not None and last is not None and start - last >= 2 * a_eff:
            return True
        recent = [d for t, d in pts if t >= pts[-1][0] - WINDOW_S]
        return len(recent) >= 3 and all(b < a for a, b in zip(recent, recent[1:])) and recent[0] - recent[-1] >= 2 * a_eff

    def _left_how(self, c, a_eff):
        """The person is no longer ahead: how did they leave?
        -> "past" (walked on, towards and past the robot), "aside", "back", or None (no evidence)."""
        face, tof = list(c["face_samples"]), list(c["tof_samples"])
        if c["safety"] or c.get("grew"):
            return "past"
        g, thr = self._growth_at_loss(c)
        if g is not None and g >= 0.5 * thr:
            return "past"                # the face was growing when it was lost: came closer (into the camera)
        sc = list(c["scale"])
        if g is not None and c.get("z_floor") is not None and sc and sc[-1][1] - c["z_floor"] >= thr:
            return "past"                # its very last box alone was clearly bigger (walked past beside the robot)
        for pts in (face, tof):          # faces and ToF on their own: either one seeing the walk is enough
            if pts and estimate(pts, [], now=pts[-1][0], window=WINDOW_S, fused=RANGER.fused())["kind"] == "approach":
                return "past"            # still walking towards the robot when last seen
        if c.get("came_in") and c.get("rest_since") is None:
            return "past"                # had walked in and never settled
        if c.get("rest_since") is None and face:
            # came clearly closer and never stood (too fast, too few faces for the slope)
            first = self._median_recent([x for x in face if x[0] <= c["t0"] + 0.5], c["t0"] + 0.5, 0.55)
            starts = [d for d in (first, c.get("d_face_ref")) if d is not None]
            last = self._median_recent(face, face[-1][0], CUR_SPAN_S)
            if starts and last is not None and max(starts) - last >= 2 * a_eff:
                return "past"
            # very fast: only a few faces, but each one clearly closer than the one before
            pts = [d for t, d in face if t >= face[-1][0] - WINDOW_S]
            if len(pts) >= 3 and all(b < a for a, b in zip(pts, pts[1:])) and pts[0] - pts[-1] >= 2 * a_eff:
                return "past"
        if self._went_sideways(c):
            return "aside"
        if c.get("away_max", 0.0) >= a_eff or (g is not None and -g >= thr):
            return "back"
        return None

    def _set_refs(self, c, now):
        """Reference distance: where the person stood when the robot stopped (median of the first REF_SPAN_S),
        so walking on during identification counts too."""
        if c.get("refs_set"):
            return
        c["refs_set"] = True
        t_ref = c["t0"] + REF_SPAN_S
        c["d_face_ref"] = self._median_recent([x for x in c["face_samples"] if x[0] <= t_ref], t_ref, REF_SPAN_S + 0.05) \
            or self._recent_face_d(now, REF_SPAN_S)
        c["d_tof_ref"] = self._median_recent([x for x in c["tof_samples"] if x[0] <= t_ref], t_ref, REF_SPAN_S + 0.05) \
            or self._recent_tof_d(now)
        c["d_ref"] = c["d_face_ref"] if c["d_face_ref"] is not None else c["d_tof_ref"]

    def _came_closer_final(self, c, now):
        """Looming after the reaction time: the person came closer. 0, final."""
        if c.get("decision") is None:
            c["decision"] = "observe"
            self._stage(c, "decided", now)
        self._set_refs(c, now)
        pct = self._grow_pct(c)
        return self._no_yield_final(c, now, "came closer",
                                    f"Robot durduktan sonra robota yaklaştı (yüzü %{pct} büyüdü): yol vermedi (0). "
                                    "Robot bekliyor.")

    def _no_yield_final(self, c, now, why, text):
        """Clear: the person did not yield. The robot keeps standing until they are out of the way."""
        self.state, c["robot"] = "let_pass", "waited"
        c["t_let_pass"] = now
        c["final"] = True
        c["pending_text"] = None
        c["score"], c["why"] = SCORE_NONE, why
        self._stage(c, "result", now)
        c["result_text"] = text
        self._emit("result", "bad", f"{self._name()} yol vermedi (0)", text)
        return ("hold", self._say(f"{self._name()} yol vermedi (0): geçmesi bekleniyor."))

    def _walked_as_robot_went(self, c, now):
        """In the pass: the person walks towards the robot as it starts. Stop again and let them pass."""
        self.state, c["robot"] = "let_pass", "waited"
        c["t_let_pass"] = now
        c["final"] = True
        self._set_led("off")
        if c.get("decision") == "observe":
            # it went first after all: did not yield (the +1 given when the robot started is taken back)
            c["score"], c["why"] = SCORE_NONE, "walked as the robot went"
            c["result_text"] = "Robot kalkarken robota doğru yürüdü, önce o geçti: yol vermedi (0)."
            self._emit("result", "bad", f"{self._name()} yol vermedi (0) — robot yeniden DURUYOR",
                       c["result_text"] + " Kişinin geçmesi bekleniyor.")
        else:
            c["why"] = "good person walked as the robot went"
            c["result_text"] = "Robot kalkarken kişi yürümeye başladı: robot yeniden durdu."
            self._emit("result", "info", f"{self._name()} yürümeye başladı — robot yeniden DURUYOR",
                       c["result_text"] + " Kişinin geçmesi bekleniyor.")
        c["continued"] = False
        c["continue_text"] = "Kişi geçti, yol açık: robot yoluna devam ediyor."
        return ("hold", self._say(f"{self._name()} yürümeye başladı: robot yeniden durdu."))

    def _to_let_pass(self, c, now, pending_text):
        """The person seems to go first: the robot keeps standing. Scored once it is clear what happened."""
        self.state, c["robot"] = "let_pass", "waited"
        c["t_let_pass"] = now
        c["came_in"] = True
        c["final"] = False
        c["confirm_since"] = None
        c["pending_text"] = pending_text
        self._emit("approach", "warn", f"{self._name()} robota doğru yürüyor — robot BEKLİYOR",
                   "Önce o geçerse: yol vermedi (0). Durup beklerse: yol verdi (+1).")

    def _to_pass(self, c, now, travel, result_text, title):
        """The person yielded: the robot goes; a walk towards it while it starts still turns this into 0."""
        self.state, c["robot"] = "pass", "went"
        c["score"], c["why"] = SCORE_CLEAR, "yielded"
        c["t_pass"], c["travel_pass"] = now, travel
        c["d_pass"] = self._recent_face_d(now, PASS_REF_SPAN_S)
        c["pass_since"] = None
        c["pending_text"] = None
        self._stage(c, "result", now)
        c["result_text"] = result_text
        self._emit("result", "good", title, result_text + " Robot geçerken kişi yürürse sonuç 'yol vermedi' olur.")
        c["continue_text"] = "Kişi yol verdi: robot geçiyor."
        self._continue(now, c["continue_text"])
        return ("slow", self._say(f"{self._name()} yol verdi (+1): robot geçiyor."))

    # ---- step tracker / notifications ----
    def _emit(self, kind, level, title, text="", person=None):
        """One notification for the page (toast + feed). level: warn|info|ok|good|bad."""
        if person is None and self.cur is not None:
            person = self.cur["code"]
        self.ev_seq += 1
        if self.cur is not None and "trace_ev" in self.cur:
            self.cur["trace_ev"].append((round(self._clock() - self.cur["t0"], 2), kind, title))
        self.events.append({
            "id": self.ev_seq,
            "time": time.strftime("%H:%M:%S", time.localtime(self._wall())),
            "kind": kind, "level": level, "title": title, "text": text,
            "person": person,
        })

    @staticmethod
    def _stage(c, name, now):
        c["stages"].setdefault(name, round(max(0.0, now - c["t0"]), 1))

    @staticmethod
    def _verdict(klass):
        return {"yielder": "good", "non_yielder": "bad"}.get(klass, "unknown")

    def _continue(self, now, how):
        """The robot drives on again: notify once per encounter."""
        c = self.cur
        if c is None or c.get("continued"):
            return
        c["continued"] = True
        self._stage(c, "continued", now)
        self._emit("continue", "ok", "Robot: Tamam, yola devam ediyorum", how)

    def _view(self, c, now, done=False, after=None, cancelled=False):
        if c.get("demo"):
            dist = c.get("dist")
        else:
            d = self._recent_d(now) if not done else None
            dist = round(d, 2) if d is not None else c["d0"]
        hist = c.get("hist")
        return {
            "person": c["code"],
            "d0": c["d0"],
            "distance_m": dist,
            "id_how": c.get("id_how"),
            "klass": c.get("klass"),
            "verdict": c.get("verdict"),
            "hist": hist,
            "decision": c.get("decision"),
            "state": "done" if done else (c.get("dstate") if c.get("demo") else self.state),
            "score": c.get("score"),
            "why": c.get("why"),
            "result_text": c.get("result_text"),
            "pending_text": c.get("pending_text"),
            "continue_text": c.get("continue_text"),
            "stages": dict(c["stages"]),
            "elapsed": round(max(0.0, now - c["t0"]), 1),
            "done": done,
            "cancelled": cancelled,
            "demo": bool(c.get("demo")),
            "after": ({k: after.get(k) for k in ("score", "label", "class", "window_count", "min_encounters", "scores",
                                                 "yielded", "not_yielded", "good_min")}
                      if after else None),
        }

    def _say(self, msg):
        self.message = msg
        return msg

    def _name(self):
        return (self.cur["code"] if self.cur else None) or "Biri"

    def _approach_end(self):
        """Idle and nobody to approach (any more): drive as usual."""
        if self._appr_t is not None:
            self._appr_t, self._appr_d = None, None
            self.message = ""
        self._appr_ref, self._appr_near, self._appr_far = None, None, (0, None)
        return DRIVE

    def _approach_blind(self, now, faces, tof, travel, identify_m, engage_m, meet_now):
        """Approaching, and no face ahead on this step (a missed box, the head turned away, out of the band).
        Once noticed, the person is taken to be where the last box put them (moved on by the robot's travel)
        until something says they left: their face seen outside the band (stepped aside), or the time the
        rest of the way can take at the slowest (APPR_EST_V_MIN, APPR_EST_SLACK_S) is over. So the approach
        goes on slowly and never ends in driving on at full speed into them: at the stopping distance (front
        ToF, or that estimate) the robot stands, and after APPR_BLIND_S the encounter starts without a face."""
        t = tof if STOP_USE_TOF else None
        ref = self._appr_ref
        if ref is None and t is not None and t <= engage_m:
            # back after a pause and no face seen yet: what the ToF has ahead is taken as the person
            ref = self._appr_ref = (t, travel, now, None)
        pred = None if ref is None else ref[0] - (travel - ref[1])   # where the last face would be now
        fc = None if ref is None else ref[3]
        alive = (ref is not None
                 and now - ref[2] <= max(0.0, ref[0] - identify_m) / APPR_EST_V_MIN + APPR_EST_SLACK_S)
        lim = identify_m + (APPR_NEAR_HYST_M if self._appr_near is not None else 0.0)
        # the ToF measures the approached person: their last face near the image centre, and the ToF not
        # farther than that face would be now (nearer: they walked in)
        tof_person = (t is not None and ref is not None
                      and (fc is None or abs(fc["x"] + fc["w"] / 2 - 0.5) <= TOF_STOP_X) and t <= pred + TOF_AGREE_M)
        # their face (about the last box's size) in view outside the band: they stepped aside
        aside = fc is not None and self._beside(faces, fc["h"]) is not None
        est = ref is not None and not aside
        if t is not None and t <= lim:
            d, src = t, "tof"
        elif est and pred <= lim:
            d, src = max(0.05, pred), "est"
        elif meet_now and alive and (tof_person or est):
            d, src = (t, "tof") if tof_person else (max(0.05, pred), "est")   # the leg cannot go on: met from here
        else:
            self._appr_near = None
            if alive and (tof_person or est):
                self._appr_seen = now
            return ("slow", self.message)
        self._appr_seen = now
        if self._appr_near is None:
            self._appr_near = now
        if now - self._appr_near < APPR_BLIND_S:
            return ("hold", self.message)
        d_face = None if pred is None else round(pred, 2)
        if fc is None:               # (after a pause: nobody seen yet since)
            return self._begin(now, self._pre_t or 0.0, travel, tof, None, d, src, d_face, 0.5, None, None, seen=now)
        return self._begin(now, ref[2], travel, tof, fc.get("id"), d, src, d_face,
                           fc["x"] + fc["w"] / 2, fc["h"], None)

    def _begin(self, now, t_det, travel, tof, code, d, d_src, d_face, cx, h, face, seen=None):
        """The encounter starts: the robot stops. face None: started without a face on this step (ToF / the
        last box): no face sample yet, the person's side and size are the last box's."""
        self._appr_t = None
        self._appr_ref, self._appr_near, self._appr_far = None, None, (0, None)
        tof_init = [(now, tof)] if (tof is not None and tof < TOF_NEAR_M) else []
        # one face sample per detection (~4 Hz), at the time it was made; the gate runs at 20 Hz
        self.cur = {
            "t0": now, "code": code, "d0": round(d, 2), "d0_src": d_src, "d0_face": d_face,
            "blind": face is None, "faced_n": 0, "tof0": tof,
            "face_samples": deque(maxlen=80),
            "face_travel": deque(maxlen=80),
            "scale": deque(maxlen=120),
            "z_floor": None, "z_last_t": None, "grow": 0.0, "grow_max": 0.0, "grow_since": None,
            "grew": False, "trace_ev": [], "travel0": travel,
            "walking_in": self._walking_in_before(t_det, travel),
            "pre_z": [self._z_comp(sz, tr - travel) for t, _z, sz, tr in self._pre
                      if t_det - PRE_S <= t < t_det - 1e-4],
            "tof_samples": deque(tof_init, maxlen=160),
            "t_det": t_det, "seen": t_det if seen is None else seen, "x": cx, "h": h,
            "klass": None, "before": None, "score": None, "why": "",
            "approach_max": 0.0, "safety": False, "robot": None,
            "last_obs_t": now, "led_used": "off",
            "d_face_ref": None, "d_tof_ref": None,
            "approach_since": None, "t_let_pass": None,
            "rest_since": None, "closer_since": None, "away_max": 0.0, "came_in": False, "final": False,
            "pending_text": None,
            "stages": {}, "id_how": None, "verdict": None, "hist": None, "decision": None,
            "continued": False, "saw_enroll": False, "known_at_start": bool(code), "pivots0": self._pivots,
            "result_text": None, "continue_text": None,
        }
        self.cur["react_t"] = now + (REACT_S if self.cur["walking_in"] and d >= GRACE_MIN_D else 0.0)
        if face is not None:
            self._add_sample(self.cur, t_det, face, travel)
        self._pre.clear()
        self.state = "stop"
        self._set_led("off")
        self._stage(self.cur, "detected", now)
        self._stage(self.cur, "stopped", now)
        who = f"{code} tespit edildi" if code else "Yeni insan tespit edildi"
        self._emit("detect", "warn", f"{who} — robot DURUYOR",
                   f"Yaklaşık {d:.1f} m önde, yolun üzerinde. Robot duruyor ve kişiyi tanımaya çalışıyor.")
        return ("hold", self._say(f"{self._name()} önde: duruluyor."))

    def _approaching(self, now):
        return self.state == "idle" and self._appr_t is not None and now - self._appr_seen < APPR_LOST_S

    def _drop_if_stale(self, now):
        """Run stopped mid-encounter: forget it, turn LEDs off, nothing is scored."""
        if self._appr_t is not None and self.last_gate is not None and now - self.last_gate > STALE_S:
            self._appr_t, self._appr_d = None, None   # the run stopped while approaching
            self._appr_ref, self._appr_near, self._appr_far = None, None, (0, None)
            self._meet_now = False
            self._resume = True                       # ... if it goes on, the gate looks for the person again
            if self.state == "idle":
                self.message = ""
        if self.state != "idle" and self.last_gate is not None and now - self.last_gate > STALE_S:
            if self.state in HOLD_STATES:
                self._resume = True
            if self.cur is not None:
                self.last_view = self._view(self.cur, now, done=True, cancelled=True)
                self._emit("cancel", "info", "Karşılaşma iptal edildi", "Görev durduruldu; bu karşılaşma puanlanmadı.")
            self.state, self.cur, self.message = "idle", None, ""
            self._set_led("off")

    # ---- the gate ----
    def gate(self, now=None, turning=False):
        now = self._clock() if now is None else now
        act = self._gate(now, turning)
        if act[0] == "drive" and not turning:
            with self.lock:
                if self._leaving_slow(now):
                    return ("slow", act[1])
        return act

    def _leaving_slow(self, now):
        """Just after an encounter (AFTER_SLOW_S, and the robot has not turned since): slow instead of walk
        speed while the front ToF still has something within the stopping distance + AFTER_SLOW_OVER_M, and
        after an encounter that never had a face (nothing says the person left) whatever the ToF says."""
        if self._met is None or self.state != "idle" or not self.book.enabled:
            return False
        t_end, pivots, no_face = self._met
        if now - t_end > AFTER_SLOW_S or pivots != self._pivots:
            return False
        if no_face:
            return True
        tof = self._get_tof()
        return tof is not None and tof <= float(self._cfg("identify_m", IDENTIFY_M)) + AFTER_SLOW_OVER_M

    def _gate(self, now, turning):
        with self.lock:
            self._drop_if_stale(now)
            self.last_gate = now
            if turning and not self._was_turning:
                self._pivots += 1           # turning round: whoever is ahead next is a new encounter
                self.cool_any = 0.0
            self._was_turning = bool(turning)
            if not self.book.enabled:
                self.state, self.cur, self.message = "idle", None, ""
                self._resume = False
                self._set_led("off")
                return DRIVE

            faces, age = self._faces()
            face = self._target(faces)
            t_det = None if age is None else now - age   # when the latest face detection was made
            tof = self._get_tof()
            travel = self._get_travel() or 0.0
            if self._resume:
                # back after a pause in which a person was being approached or met (dropped as stale): the
                # approach is on again for APPR_LOST_S (slow, the leg kept); one box at the stopping distance
                # then stops the robot at once, and with nobody seen in that time the robot drives on.
                # (Not at a new start: the odometry begins again from 0 there.)
                self._resume = False
                if self.state == "idle" and not turning and travel >= self._travel_gate - 0.05:
                    self._appr_t, self._appr_seen, self._appr_d = now, now, None
                    self._appr_ref, self._appr_near, self._appr_far = None, None, (0, None)
            self._travel_gate = travel

            engage_m = max(float(self._cfg("engage_m", ENGAGE_M)),
                           float(self._cfg("identify_m", IDENTIFY_M)) + ENGAGE_OVER_ID_M)
            safety_m = float(self._cfg("safety_m", SAFETY_M))
            approach_m = float(self._cfg("approach_m", APPROACH_M))
            still_m = float(self._cfg("still_m", STILL_M))
            score_yield, score_no_yield = SCORE_CLEAR, SCORE_NONE
            update_after = bool(self._cfg("update_score_after_label", True))

            if self.state == "idle":
                if face is not None and t_det is not None and (self._pre_t is None or t_det > self._pre_t + 1e-4):
                    self._pre_t = t_det
                    sz = RANGER.size(face)
                    self._pre.append((t_det, math.log(max(sz, 1e-3)), sz, travel))
                approaching = self._appr_t is not None and now - self._appr_seen < APPR_LOST_S
                meet_now, self._meet_now = self._meet_now, False
                identify_m = min(engage_m, float(self._cfg("identify_m", IDENTIFY_M)))
                if turning or face is None or now < self.cool_any:
                    if approaching and not turning and now >= self.cool_any:
                        # a missed detection or more: keep the slow approach instead of speeding up; with
                        # the person at the stopping distance (ToF / last box) stand, then meet them there
                        return self._approach_blind(now, faces, tof, travel, identify_m, engage_m, meet_now)
                    return self._approach_end()
                self._appr_near = None
                d = self._steady_dist(travel, t_det)
                if d is None:
                    d = self._face_dist(face)
                code = face.get("id")
                limit = engage_m + (APPR_KEEP_M if approaching else 0.0)
                if approaching and self._pre and d > limit and not self._cooling(code, now):
                    # beyond the noticing distance: the newest box alone decides (the median of 3 still holds
                    # a far one after it), and only APPR_FAR_N far boxes in a row end the approach
                    d_new = dist_of_size(self._pre[-1][2]) - (travel - self._pre[-1][3])
                    if d_new <= limit:
                        d, self._appr_far = d_new, (0, None)
                    else:
                        n_far, t_far = self._appr_far
                        if t_far != t_det:
                            n_far += 1
                            self._appr_far = (n_far, t_det)
                        if n_far < APPR_FAR_N:
                            return ("slow", self.message)   # (not "seen": APPR_LOST_S goes on counting)
                elif approaching:
                    self._appr_far = (0, None)
                if d > limit or self._cooling(code, now):
                    return self._approach_end()
                if not approaching and self._seen_n(t_det) < int(self._cfg("stop_det_n", STOP_DET_N)):
                    # one detection only (could be a false face): neither stop nor slow down for it yet.
                    # (Once the approach is on, the person is confirmed: one box at the stopping distance stops)
                    return self._approach_end()
                lead = 0.0
                v_p = self._walk_speed(travel, t_det)
                if v_p is not None and v_p >= WALKIN_V_MIN and self._pre:
                    # walking in: the median of 3 boxes lags them, the newest box says where they are, and
                    # the stop is decided on where they will be STOP_LEAD_S from now
                    d = min(d, dist_of_size(self._pre[-1][2]) - (travel - self._pre[-1][3]))
                    lead = v_p * STOP_LEAD_S
                d, d_src = self._stop_dist(d, face, tof, identify_m)
                if d_src == "face":
                    lead += max(0.0, v_p or 0.0) * (now - t_det) if lead else 0.0   # the box's own age
                if d - lead > identify_m and not (meet_now and approaching):
                    # still farther than the stopping distance: come closer slowly, recognized or not (a face
                    # not recognized yet gets recognized on the way). 12-20 eve: someone walking in too (they
                    # were met at once, 0.9-1.3 m away, and the user saw the robot stop far from the person)
                    if not approaching:
                        self._appr_t = now
                        self._emit("approach", "info", "Kişi görüldü — yaklaşıyor",
                                   f"Yaklaşık {d:.1f} m önde. Robot yavaşlayıp {identify_m:.1f} m'ye kadar "
                                   f"yaklaşacak, sonra duracak.")
                    self._appr_seen, self._appr_d = now, round(d, 2)
                    self._appr_ref = (d, travel, t_det, face)
                    return ("slow", self._say(f"Kişi {d:.1f} m önde: yavaşça yaklaşıyor."))
                return self._begin(now, t_det, travel, tof, code, d, d_src, round(self._face_dist(face), 2),
                                   face["x"] + face["w"] / 2, face["h"], face)

            c = self.cur
            new_det = t_det is not None and t_det > c["t_det"] + 1e-4
            # pass / go, and the robot turns or has turned since the stop (the U-turn right after an encounter
            # past the turn point): the camera and the ToF sweep the room. Nothing they give is about the person
            # any more: no samples, no "came closer" (the distance along the heading shrinks as the robot turns
            # away: a standing person's +1 became 0), no "blocked" from a wall
            away = self.state in ("pass", "go") and (turning or self._pivots != c.get("pivots0", self._pivots))
            if away:
                face, faces = None, []
            if face is not None:
                c["seen"], c["x"], c["h"] = t_det, face["x"] + face["w"] / 2, face["h"]
                if (c.get("blind") and not c.get("faced") and new_det and self.state in HOLD_STATES
                        and abs(self._face_dist(face) - c["d0"]) <= TOF_AGREE_M
                        and (not c["code"] or face.get("id") in (None, c["code"]))):
                    # met without a face: scored only once their face is back ahead, STOP_DET_N boxes at about
                    # the distance of the stop (not any box, not somebody else's)
                    c["faced_n"] = c.get("faced_n", 0) + 1
                    c["faced"] = c["faced_n"] >= STOP_DET_N
                if face.get("id") and not c["code"] and self.state == "stop":
                    c["code"] = face["id"]
                    if self._cooling(c["code"], now):  # recognized only now: same person too soon
                        self._emit("skip", "info", f"{c['code']} az önce karşılaşıldı",
                                   "Aynı kişiyle yeni karşılaşma için bekleme süresi dolmadı: robot yola devam ediyor.")
                        self.state, self.cur, self.message = "idle", None, ""
                        self._set_led("off")
                        return DRIVE
                if new_det:
                    self._add_sample(c, t_det, face, travel)
            else:
                # out of the path band: keep following the same person (stepping aside, or walking past beside
                # the robot), but they are no longer "ahead"
                side = self._beside(faces, c["h"])
                if side is not None:
                    c["x"], c["h"] = side["x"] + side["w"] / 2, side["h"]
                    if new_det:
                        self._add_sample(c, t_det, side, travel)
            if new_det:
                c["t_det"] = t_det
            if tof is not None and tof < TOF_NEAR_M and not away:
                c["tof_samples"].append((now, tof))

            safety_now = ((tof is not None and tof < safety_m) and not away
                          and not (c.get("tof0") is not None and c["tof0"] < safety_m + SAFETY_START_M))
            if safety_now:
                c["safety"] = True

            if now - c["t0"] > ENCOUNTER_MAX_S:
                score = c["score"]
                if self.state == "go":
                    if update_after and (c["safety"] or c["approach_max"] >= approach_m):
                        score = score_no_yield
                    elif not update_after:
                        score = None
                self._emit("pause", "warn", "Karşılaşma çok uzadı — görev DURAKLATILDI",
                           "Robot bekliyor. Yol açıksa Mission sekmesinde Devam'a basın.")
                self._finish(now, score, c["why"] or "took too long", drive_on=False)
                return ("pause", self._say("Karşılaşma çok uzadı: duraklatıldı. Devam'a basın."))

            gone = now - c["seen"] > LOST_S and (away or tof is None or tof > TOF_CLEAR_M)

            if self.state == "stop":
                min_stop_s = float(self._cfg("min_stop_s", MIN_STOP_S))
                id_wait_s = float(self._cfg("id_wait_s", ID_WAIT_S))
                enroll_wait_s = float(self._cfg("enroll_wait_s", ENROLL_WAIT_S))
                bad_stop_s = float(self._cfg("bad_stop_s", BAD_STOP_S))

                # walks straight in while the robot is still identifying: that is the answer already
                # 12-20: observe_after_label (default on): a labeled person is stopped for and watched like a
                # new one on every pass; the label keeps updating. Off: the old blue-yield / red-pass shortcut.
                act_label = not bool(self._cfg("observe_after_label", True))
                lap = self.lap_fn() if self.lap_fn is not None else None
                exp_laps = False
                if lap is not None:   # 12-20 experiment: observe in the first detect_laps laps, then act on the label
                    act_label = exp_laps = lap >= int(self._cfg("detect_laps", 3))
                # 12-22: after the detect laps a labelled person (min_encounters scores) is not watched or scored
                # again; a person still without a label is watched and scored until they have one.
                watch = (not c["code"]) or self.book.klass(c["code"]) == "new" or not act_label
                if watch:   # standing counts from the stop on
                    a_s, s_s = observe_thresholds(approach_m, still_m, self._recent_d(now), fused=RANGER.fused())
                    self._rest_update(c, now, self._motion(c, now), a_s, s_s)
                    self._scale_update(c, now)
                if watch and c["grew"]:
                    c["klass"] = self.book.klass(c["code"]) if c["code"] else "new"
                    c["before"] = self.book.summary(c["code"])["score"] if c["code"] else None
                    if "analyzed" not in c["stages"]:
                        self._identify_and_analyze(now)
                    return self._came_closer_final(c, now)
                if watch and self._walked_in(c, now, approach_m, still_m):
                    c["klass"] = self.book.klass(c["code"]) if c["code"] else "new"
                    c["before"] = self.book.summary(c["code"])["score"] if c["code"] else None
                    if "analyzed" not in c["stages"]:
                        self._identify_and_analyze(now)
                    c["decision"] = "observe"
                    self._stage(c, "decided", now)
                    self._set_refs(c, now)
                    self._to_let_pass(c, now, "Robot dururken robota doğru yürümeye devam ediyor: robot bekliyor. "
                                              "Önce o geçerse yol vermedi (0), durup beklerse yol verdi (+1).")
                    return ("hold", self._say(f"{self._name()} robota doğru yürüyor: bekleniyor."))

                if not c["code"]:
                    enrolling = bool(self._is_enrolling()) if self._is_enrolling else False
                    if enrolling:
                        c["saw_enroll"] = True
                    wait_limit = max(min_stop_s, enroll_wait_s if enrolling else id_wait_s)
                    if now - c["t0"] < wait_limit:
                        msg = "yeni kişi kaydediliyor..." if enrolling else "kişi tanınıyor..."
                        return ("hold", self._say(f"Durdu: {msg}"))

                exp_act = exp_laps and ((not c["code"]) or self.book.klass(c["code"]) != "new")
                if exp_act:
                    c["frozen"] = True      # nothing scored (see _finish); not recognized: treated as good
                    c["klass"] = self.book.klass(c["code"]) if c["code"] else "yielder"
                else:
                    c["klass"] = self.book.klass(c["code"]) if c["code"] else "new"
                c["before"] = self.book.summary(c["code"])["score"] if c["code"] else None
                if "analyzed" not in c["stages"]:
                    self._identify_and_analyze(now)

                if act_label and c["klass"] == "non_yielder":
                    # 12-20 eve: the same stop as everyone (min_stop_s), longer if bad_stop_s says so ("always
                    # the same process"; at 0.5 s the robot seemed not to stop for a recognized person at all).
                    # 12-22 experiment act laps: no extra stop: red flash + voice and go once identified.
                    if not exp_act and now - c["t0"] < max(bad_stop_s, min_stop_s):
                        return ("hold", self._say(f"{self._name()} (kötü): kısa duruş."))
                    self.state, c["robot"] = "go", "went"
                    c["t_go"], c["travel_go"], c["d_go"] = now, travel, self._recent_d(now)
                    self._set_led("red_flash")
                    c["decision"] = "go_red"
                    if exp_act:
                        self.act_done += 1
                    self._stage(c, "decided", now)
                    self._emit("decide", "bad", f"Karar: {self._name()} KÖTÜ — yol verilmeyecek",
                               "Kırmızı selektör yanıyor; robot yol vermeden geçecek (ön ToF güvenlik kilidi açık).")
                    c["continue_text"] = "Kırmızı selektörle, yol vermeden geçiyor."
                    self._continue(now, c["continue_text"])
                    return ("slow", self._say(f"{self._name()} (kötü): yol vermiyor, kırmızı selektörle geçiyor."))

                if now - c["t0"] < min_stop_s:
                    return ("hold", self._say(f"{self._name()} önde: durdu, analiz ediliyor."))

                if act_label and c["klass"] == "yielder":
                    self.state, c["robot"] = "yield_good", "yielded_blue"
                    c["t_good"], c["d_good"] = now, self._recent_d(now)
                    if exp_act:
                        self.act_done += 1
                    self._set_led("blue_flash")
                    c["decision"] = "yield_blue"
                    self._stage(c, "decided", now)
                    self._emit("decide", "good", f"Karar: {self._name()} İYİ — yol veriliyor",
                               "Mavi selektör yanıyor; robot bekliyor, kişinin geçmesine izin veriyor.")
                    return ("hold", self._say(f"{self._name()} (iyi): durdu, mavi selektörle yol veriyor."))

                self.state = "observe"
                c["decision"] = "observe"
                self._stage(c, "decided", now)
                self._emit("decide", "warn", f"Gözlem: {self._name()} yol verecek mi?",
                           "Kişinin henüz etiketi yok: robot durup kişinin ne yaptığını izliyor. "
                           "Durup beklerse ya da kenara çekilirse yol verdi (+1), yürümeye devam ederse yol vermedi (0).")
                c["t_obs"] = now
                self._set_refs(c, now)
                c["approach_since"] = None
                return ("hold", self._say(f"Gözleniyor: {self._name()} yol verecek mi?"))

            if self.state == "observe":
                wait_detect_s = float(self._cfg("wait_detect_s", WAIT_DETECT_S))
                observe_max_s = float(self._cfg("observe_max_s", OBSERVE_MAX_S))

                df = self._recent_face_d(now)
                dt_med = self._recent_tof_d(now)
                if c["d_face_ref"] is None and df is not None:
                    c["d_face_ref"] = df
                # thresholds grow with distance as the face-size noise does (never below the settings)
                approach_m, still_m = observe_thresholds(approach_m, still_m, c["d_face_ref"], fused=RANGER.fused())
                if c["d_tof_ref"] is None and dt_med is not None:
                    c["d_tof_ref"] = dt_med

                # only the readings there are (a missing ToF is not "0 m closer": that hid every step back)
                approaches = [a for a in (
                    (c["d_face_ref"] - df) if (c["d_face_ref"] is not None and df is not None) else None,
                    (c["d_tof_ref"] - dt_med) if (c["d_tof_ref"] is not None and dt_med is not None) else None,
                ) if a is not None]
                approach = max(approaches) if approaches else 0.0
                has_reading = (df is not None) or (dt_med is not None)
                if has_reading:
                    c["away_max"] = max(c["away_max"], -approach)

                if approach >= approach_m:
                    if c["approach_since"] is None:
                        c["approach_since"] = now
                elif has_reading:
                    c["approach_since"] = None
                # face-box noise: a closer distance alone is not enough, the robust slope must say "walking
                # closer" too (or the distance dropped twice the threshold)
                kind = self._motion(c, now)
                walking = kind == "approach"
                sustained_approach = (
                    c["approach_since"] is not None and (now - c["approach_since"]) >= APPROACH_HOLD_S
                    and (walking or approach >= 2 * approach_m)
                )
                if kind in ("unsure", "none") and -approach >= approach_m:
                    kind = "retreat"          # far away the slope is unsure, but clearly further back than at the stop
                self._rest_update(c, now, kind, approach_m, still_m)
                self._scale_update(c, now)

                if gone:
                    self._stage(c, "result", now)
                    how = self._left_how(c, approach_m)
                    if how == "past":
                        c["robot"] = "waited"
                        self._finish(now, score_no_yield, "walked past")
                    elif how in ("aside", "back"):
                        c["robot"] = "went"
                        self._finish(now, score_yield, "stepped aside" if how == "aside" else "stepped back")
                    else:
                        c["robot"] = "went"
                        self._finish(now, None, "left the view")
                    return DRIVE

                if safety_now:
                    return self._no_yield_final(c, now, "came into the safety distance",
                                                "Robotun güvenlik mesafesine kadar geldi: yol vermedi (0). Robot bekliyor.")

                if c["grew"]:
                    return self._came_closer_final(c, now)

                if sustained_approach:
                    c["approach_max"] = max(c["approach_max"], approach)
                    self._to_let_pass(c, now, "Robot beklerken robota doğru yürüyor: robot bekliyor. "
                                              "Önce o geçerse yol vermedi (0), durup beklerse yol verdi (+1).")
                    return ("hold", self._say(f"{self._name()} robota doğru yürüyor: bekleniyor."))

                elapsed = now - c["t_obs"]
                rest_s = self._rest_s(c, now)
                steady = self._scale_steady(c, now)
                rested = (elapsed >= wait_detect_s and rest_s >= wait_detect_s and not walking and steady
                          and self._resting_now(c, now, approach_m))
                # long enough and it never came closer: the robot goes (a face still growing a little waits more)
                timed = elapsed >= observe_max_s and (steady or elapsed >= observe_max_s + OBSERVE_GRACE_S)
                # clearly backed off: further away AND the face clearly smaller than its biggest since react_t
                meds = c.get("z_meds") or []
                backed = (steady and c.get("away_max", 0.0) >= approach_m and bool(meds)
                          and c.get("z_cur") is not None and max(meds) - c["z_cur"] >= self._thr(c))
                if rested or timed or backed:
                    # looks like yielding: hold CONFIRM_S more, the face must stay steady all along
                    c["confirm_since"] = c.get("confirm_since") or now
                    if now - c["confirm_since"] >= CONFIRM_S:
                        if backed and not rested:
                            return self._to_pass(c, now, travel, "Robottan geri çekildi, uzaklaştı: yol verdi (+1).",
                                                 f"{self._name()} geri çekildi, yol verdi (+1)")
                        if rested:
                            return self._to_pass(c, now, travel,
                                                 f"{rest_s:.1f} s yerinde durup bekledi, yaklaşmadı: yol verdi (+1).",
                                                 f"{self._name()} yol verdi (+1)")
                        return self._to_pass(c, now, travel,
                                             f"{elapsed:.1f} s boyunca robota yaklaşmadı, önünden geçmedi: yol verdi (+1).",
                                             f"{self._name()} yol verdi (+1)")
                    return ("hold", self._say(f"{self._name()} bekliyor gibi: doğrulanıyor..."))
                c["confirm_since"] = None
                return ("hold", self._say(f"Gözleniyor: {self._name()} yol verecek mi?"))

            if self.state == "yield_good":
                self._set_led("blue_flash")
                good_wait_s = float(self._cfg("good_yield_wait_s", GOOD_YIELD_WAIT_S))
                good_pass = bool(self._cfg("good_pass_if_waits", True))
                if (now - c["t_good"] >= GOOD_YIELD_MIN_S and now - c["seen"] > CLEAR_S
                        and (tof is None or tof > TOF_CLEAR_M)):
                    # passed while the robot yielded: as offered (+1), unless they came into the safety distance
                    score = (score_no_yield if c["safety"] else score_yield) if update_after else None
                    self._finish(now, score, "passed after blue yield" + (" (too close)" if c["safety"] else ""))
                    return DRIVE
                if good_pass and (now - c["t_good"] >= good_wait_s):
                    self._set_led("off")
                    self.state, c["robot"] = "pass", "went"
                    c["score"] = score_yield if update_after else None
                    c["why"] = "good person waited: robot went"
                    c["t_pass"], c["travel_pass"] = now, travel
                    c["d_pass"] = self._recent_face_d(now, PASS_REF_SPAN_S)
                    c["pass_since"] = None
                    c["continue_text"] = "Kişi geçmedi, bekledi: robot geçiyor."
                    self._continue(now, c["continue_text"])
                    return ("slow", self._say(f"{self._name()} (iyi) bekledi: robot geçiyor."))
                return ("hold", self._say(f"{self._name()} (iyi): durdu, mavi selektörle yol veriyor."))

            if self.state == "let_pass":
                wait_detect_s = float(self._cfg("wait_detect_s", WAIT_DETECT_S))
                a_eff, _ = observe_thresholds(approach_m, still_m, c.get("d_face_ref"), fused=RANGER.fused())
                if not c["final"]:
                    self._rest_update(c, now, self._motion(c, now), a_eff,
                                      observe_thresholds(approach_m, still_m, c.get("d_face_ref"), fused=RANGER.fused())[1])
                    self._scale_update(c, now)
                    if c["grew"]:
                        return self._came_closer_final(c, now)
                clear = now - c["seen"] > CLEAR_S and (tof is None or tof > TOF_CLEAR_M)
                if clear:
                    if c["final"]:
                        self._finish(now, c["score"], c["why"])
                        return DRIVE
                    self._stage(c, "result", now)
                    how = self._left_how(c, a_eff)
                    if how in ("aside", "back") and c.get("rest_since") is not None:
                        # walked in a little, stopped, then stepped out of the way: that is yielding
                        self._finish(now, score_yield, "stepped aside" if how == "aside" else "stepped back")
                    else:
                        self._finish(now, score_no_yield, "walked past")
                    return DRIVE
                if not c["final"] and safety_now:
                    return self._no_yield_final(c, now, "came into the safety distance",
                                                "Robotun güvenlik mesafesine kadar geldi: yol vermedi (0). Robot bekliyor.")
                if not c["final"] and self._rest_s(c, now) >= wait_detect_s and self._resting_now(c, now, a_eff) \
                        and self._scale_steady(c, now):
                    c["confirm_since"] = c.get("confirm_since") or now
                else:
                    c["confirm_since"] = None
                if c.get("confirm_since") is not None and now - c["confirm_since"] >= CONFIRM_S:
                    # it walked in, then stopped and waits for the robot: it let the robot go first
                    return self._to_pass(c, now, travel,
                                         f"Robota doğru geldi ama durdu ve {self._rest_s(c, now):.1f} s bekledi: yol verdi (+1).",
                                         f"{self._name()} durdu, yol verdi (+1)")
                if now - (c.get("t_let_pass") or c["t0"]) >= LET_PASS_MAX_S and (tof is None or tof > safety_m):
                    if c["final"]:
                        self._finish(now, c["score"], c["why"])
                    else:
                        self._stage(c, "result", now)
                        self._finish(now, score_no_yield, "kept walking in front")
                    return DRIVE
                return ("hold", self._say(f"{self._name()} geçiyor: bekleniyor."))

            if self.state == "pass":
                moved = travel - c["travel_pass"]
                # the person starts walking just as the robot goes: stop again and let them pass
                dn = self._recent_face_d(now)
                comp = [(t, d + (tr - c["travel_pass"])) for (t, d), (_, tr) in zip(c["face_samples"], c["face_travel"])
                        if t >= c["t_pass"] - PASS_REF_SPAN_S]
                if not c.get("final") and not away:   # (pivoting: the camera sweeps, the face says nothing)
                    # looming with the robot's own travel taken out (a margin for that estimate)
                    self._scale_update(c, now, k=PASS_GROW_X)
                    if c["grew"]:
                        return self._walked_as_robot_went(c, now)
                # the distance rule needs the face to be growing too (box jitter alone moves the distance)
                if not away and dn is not None and c.get("d_pass") is not None \
                        and c.get("grow", 0.0) >= self._thr(c):
                    a_eff, _ = observe_thresholds(approach_m, still_m, c["d_pass"], fused=RANGER.fused())
                    walked = (c["d_pass"] - dn) - moved   # robot's own travel taken out
                    # the slope too, on distances with the robot's travel added back
                    walking = walking_closer(comp, [], now, fused=RANGER.fused())
                    if walked >= a_eff and (walking or walked >= 2 * a_eff):
                        if c.get("pass_since") is None:
                            c["pass_since"] = now
                    else:
                        c["pass_since"] = None
                    if c.get("pass_since") is not None and now - c["pass_since"] >= PASS_HOLD_S:
                        return self._walked_as_robot_went(c, now)
                else:
                    c["pass_since"] = None
                if gone and not away and c.get("decision") == "observe" and comp:
                    # out of sight while the robot starts: did they walk on towards and past it?
                    a_eff, _ = observe_thresholds(approach_m, still_m, c.get("d_pass"), fused=RANGER.fused())
                    sc = list(c["scale"])
                    last_big = (c.get("z_floor") is not None and sc and sc[-1][0] >= c["t_pass"]
                                and sc[-1][1] - c["z_floor"] >= self._thr(c))
                    if c.get("pass_since") is not None or last_big or self._came_closer(comp, a_eff, c.get("d_pass")):
                        self._walked_as_robot_went(c, now)
                        self._finish(now, c["score"], c["why"])
                        return DRIVE
                if (moved >= PASS_TRAVEL_M and gone) or moved >= PASS_COMPLETE_M or now - c["t_pass"] > PASS_MAX_S:
                    self._finish(now, c["score"], c["why"])
                    return DRIVE
                return ("slow", self._say(f"{self._name()} yol verdi: robot geçiyor."))

            # go: bad person — red LED flash + drive on (obstacle safety still stops robot in RouteFollower)
            self._set_led("red_flash")
            moved = travel - c["travel_go"]
            dn = self._recent_d(now)
            if not away and dn is not None and c["d_go"] is not None:
                c["approach_max"] = max(c["approach_max"], (c["d_go"] - dn) - moved)
            if (moved >= PASS_TRAVEL_M and gone) or now - c["t_go"] > GO_MAX_S:
                blocked = c["safety"] or c["approach_max"] >= approach_m
                score = (score_no_yield if blocked else score_yield) if update_after else None
                why = "red flash pass (blocked)" if blocked else "red flash pass"
                self._finish(now, score, why)
                return DRIVE
            return ("slow", self._say(f"{self._name()} (kötü): yol vermiyor, kırmızı selektörle geçiyor."))

    def _append_log_locked(self, entry):
        self.log.append(entry)
        if self.log_path:
            try:
                os.makedirs(os.path.dirname(self.log_path) or ".", exist_ok=True)
                with open(self.log_path, "a", encoding="utf-8") as f:
                    f.write(json.dumps(entry) + "\n")
            except OSError:
                pass

    def _write_trace(self, c, now, entry):
        """Raw data of the encounter (face sizes, positions, distances, ToF, notifications) to
        encounter_traces.jsonl next to the log: real encounters can be replayed and checked offline."""
        if not self.log_path or c.get("demo"):
            return
        t0 = c["t0"]
        path = os.path.join(os.path.dirname(self.log_path) or ".", "encounter_traces.jsonl")
        try:
            rec = {
                "time": entry["time"], "person": entry["person"], "person_did": entry["person_did"],
                "score": entry["encounter_score"], "seconds": entry["seconds"],
                "grow_max_pct": self._grow_pct(c), "grew": bool(c.get("grew")),
                "ratio": RANGER.ratio,
                "faces": [[round(t - t0, 2), round(s, 4), round(x, 3), round(d, 3), round(tr - c["travel0"], 3)]
                          for (t, _z, x, s), (_t2, d), (_t3, tr) in zip(c["scale"], c["face_samples"], c["face_travel"])],
                "d0": c["d0"], "d0_src": c.get("d0_src"), "d0_face": c.get("d0_face"), "blind": bool(c.get("blind")),
                "walking_in": bool(c.get("walking_in")),
                "tof": [[round(t - t0, 2), round(d, 3)] for t, d in list(c["tof_samples"])[::2]],
                "events": c.get("trace_ev", []),
            }
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            if os.path.exists(path) and os.path.getsize(path) > TRACE_MAX_BYTES:
                with open(path, encoding="utf-8") as f:
                    lines = f.readlines()
                with open(path, "w", encoding="utf-8") as f:
                    f.writelines(lines[len(lines) // 2:])
            with open(path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
        except (OSError, ValueError, TypeError):
            pass

    def _identify_and_analyze(self, now):
        """Stop phase is over: say who it is and what the 5-encounter history says."""
        c = self.cur
        code = c["code"]
        self._stage(c, "identified", now)
        if not code:
            c["id_how"] = "unknown"
            self._emit("identify", "info", "Kimlik belirlenemedi",
                       "Yüz tanınamadı ve kayıt tamamlanmadı: kişi 'bilinmeyen' olarak gözlenecek, puan kaydedilmez.")
        elif c["saw_enroll"] or (not c["known_at_start"] and not self.book.summary(code)["window_count"]):
            c["id_how"] = "enrolled"
            self._emit("identify", "info", f"Yeni kişi kaydedildi: {code}",
                       "Yüz otomatik kaydedildi (yalnız yüz vektörü, fotoğraf yok).")
        else:
            c["id_how"] = "known"
            self._emit("identify", "info", f"Kimlik: {code} (kayıtlı kişi)", "Yüz galeride bulundu.")
        hist = self.book.summary(code) if code else None
        c["hist"] = ({k: hist.get(k) for k in ("scores", "window_count", "min_encounters", "score", "total", "label", "class",
                                               "yielded", "not_yielded", "good_min")}
                     if hist else None)
        c["verdict"] = self._verdict(c["klass"])
        self._stage(c, "analyzed", now)
        base = self._hist_text(hist) if hist else "Geçmiş yok."
        if c["verdict"] == "good":
            self._emit("analyze", "good", f"Analiz: {code} → İYİ İNSAN", base + " Robot yol verecek.")
        elif c["verdict"] == "bad":
            self._emit("analyze", "bad", f"Analiz: {code} → KÖTÜ İNSAN", base + " Robot yol vermeyecek.")
        else:
            who = code or "Kişi"
            self._emit("analyze", "warn", f"Analiz: {who} → YENİ · veri az",
                       base + " Etiket için yeterli karşılaşma yok: robot gözleyip yol verdi / vermedi diye puanlayacak.")

    @staticmethod
    def _hist_text(h):
        """'Son 4/5 karşılaşma: 3 yol verdi, 1 yol vermedi.'"""
        n, need = h["window_count"], h["min_encounters"]
        yes = h.get("yielded")
        if yes is None:
            yes = sum(1 for v in h.get("scores") or [] if v >= SCORE_CLEAR)
        return f"Son {n}/{need} karşılaşma: {yes} yol verdi, {n - yes} yol vermedi."

    def _labelled_in_act_laps(self, code):
        """12-22: True in an experiment's act laps (after detect_laps laps) for a person who already has a
        label: their label is frozen, so nothing more is scored for them."""
        lap = self.lap_fn() if self.lap_fn is not None else None
        if lap is None or lap < int(self._cfg("detect_laps", 3)) or not code:
            return False
        return self.book.klass(code) != "new"

    def _finish(self, now, score, why, drive_on=True):
        c = self.cur
        code = c["code"]
        led_used = c.get("led_used", "off")
        if c.get("blind") and not c.get("faced"):
            score = None    # met without a face (ToF / the last box) and none came back ahead: nothing to score
        if c.get("frozen") or self._labelled_in_act_laps(code):
            score = None    # 12-22 experiment act laps: the label comes from the detect laps only
        if c.get("tof0") is not None and c["tof0"] < float(self._cfg("safety_m", SAFETY_M)) + SAFETY_START_M:
            score = None    # began with the robot already at the person's feet (it drove there): nothing to score
        if drive_on and not c.get("continued"):
            if not c.get("result_text") and c.get("decision") == "observe":
                c["result_text"] = {
                    "walked past": "Robotun yanından geçti, önce o gitti: yol vermedi (0).",
                    "kept walking in front": "Robotun önünde yürümeye devam etti, durmadı: yol vermedi (0).",
                    "came closer": "Robot durduktan sonra robota yaklaştı: yol vermedi (0).",
                    "walked as the robot went": "Robot kalkarken robota doğru yürüdü, önce o geçti: yol vermedi (0).",
                    "stepped aside": "Yoldan kenara çekildi: yol verdi (+1).",
                    "stepped back": "Geri çekildi ve uzaklaştı: yol verdi (+1).",
                    "left the view": "Yaklaşmadan kameradan çıktı: kanıt yok, puanlanmadı.",
                }.get(why, why)
                lvl = "info" if score is None else ("good" if score >= SCORE_CLEAR else "bad")
                self._emit("result", lvl, f"{self._name()}: {c['result_text']}", "")
            c["continue_text"] = c.get("continue_text") or {
                "yield_blue": "Kişi geçti, yol açık: robot yoluna devam ediyor.",
                "observe": "Kişi geçti / yol açık: robot yoluna devam ediyor.",
            }.get(c.get("decision"), "Yol açık: robot yoluna devam ediyor.")
            self._continue(now, c["continue_text"])
        self._set_led("off")
        recorded = False
        known = bool(code) and (self._known is None or self._known(code))
        if known and score is not None:
            try:
                self.book.record(code, score)
                recorded = True
            except Exception:
                pass
        after = self.book.summary(code) if code else None
        entry = {
            "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self._wall())),
            "person": code or "unknown",
            "class": c["klass"] or "new",
            "score_before": c["before"],
            "seen_at_m": c["d0"],
            "person_did": why,
            "encounter_score": score,
            "robot": c["robot"] or "",
            "led_signal": led_used,
            "seconds": round(now - c["t0"], 1),
            "safety_stop": c["safety"],
            "score_after": after["score"] if after else None,
            "label_after": after["label"] if after else None,
        }
        self._append_log_locked(entry)
        self._write_trace(c, now, entry)
        cooldown_s = float(self._cfg("cooldown_s", COOLDOWN_S))
        self.cool[code or ""] = (now + cooldown_s, c.get("pivots0", self._pivots))
        self.cool_any = now + COOLDOWN_ANY_S
        self._met = (now, self._pivots, bool(c.get("blind") and not c.get("faced")))
        c["score"] = score
        self._stage(c, "done", now)
        self.last_view = self._view(c, now, done=True, after=after)
        # 12-20 eve (user: "kullanıcı ekranında bildirim yapsın kişiye puan verildi mi diye"): every encounter
        # ends with "score given" or "no score" and why
        if recorded and after:
            lbl = {"good": "İYİ", "bad": "KÖTÜ"}.get(after["label"]) or "YENİ · veri az"
            self._emit("done", {"good": "good", "bad": "bad"}.get(after["label"], "info"),
                       f"Puan verildi: {code} {fmt_score(score)}", f"{self._hist_text(after)} → {lbl}.")
        elif c.get("verdict") in ("good", "bad") and code and score is None:
            lbl = "İYİ" if c["verdict"] == "good" else "KÖTÜ"
            self._emit("done", "info", f"Puan verilmedi: {code}",
                       f"Etiket zaten belli ({lbl}); ayar gereği puan değişmedi.")
        elif not code:
            self._emit("done", "info", "Puan verilmedi: bilinmeyen kişi",
                       "Kişi tanınmadı: puan yalnız kayıtlı kişilere verilir.")
        elif not known:
            self._emit("done", "info", f"Puan verilmedi: {code}", "Kişi kayıtlı değil (Kişiler sekmesi).")
        else:
            self._emit("done", "info", f"Puan verilmedi: {code}",
                       "Kanıt yok (kişi yaklaşmadan gitti ya da görev durdu): bu karşılaşma puanlanmadı.")
        self.state, self.cur = "idle", None
        self.n += 1
        score_txt = "" if score is None else " (yol verdi, +1)" if score > 0 else " (yol vermedi, 0)"
        self.message = f"Son: {entry['person']} {why}{score_txt}."

    def simulate_encounter(self, code, action):
        """Record one simulated encounter (+1 yielded / 0 did not yield) and preview red/blue flash when analyzed."""
        code = str(code or "Sim-1").strip()
        if not code:
            raise ValueError("Participant code cannot be empty.")
        score_map = {"yield": SCORE_CLEAR, "no_yield": SCORE_NONE}
        why_map = {"yield": "sim: yielded", "no_yield": "sim: did not yield"}
        robot_map = {"yield": "went", "no_yield": "waited"}
        if action not in score_map:
            raise ValueError(f"Unknown simulation action: {action}")
        score = score_map[action]
        with self.lock:
            before = self.book.summary(code)
            self.book.record(code, score)
            after = self.book.summary(code)
            triggered = (
                "blue_flash" if after["label"] == "good"
                else ("red_flash" if after["label"] == "bad" else "off")
            )
            entry = {
                "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self._wall())),
                "person": code,
                "class": before["class"],
                "score_before": before["score"],
                "seen_at_m": 1.2,
                "person_did": why_map[action],
                "encounter_score": score,
                "robot": robot_map[action],
                "led_signal": triggered,
                "seconds": 0.0,
                "safety_stop": False,
                "score_after": after["score"],
                "label_after": after["label"],
            }
            self._append_log_locked(entry)
            self.n += 1
            self.message = f"Simülasyon: {code} ({why_map[action]}) → yol verme oranı {after['score']}."
            lbl = {"good": "İYİ", "bad": "KÖTÜ"}.get(after["label"]) or "YENİ · veri az"
            self._emit("done", {"good": "good", "bad": "bad"}.get(after["label"], "info"),
                       f"Simülasyon kaydı: {code} {fmt_score(score)}",
                       f"{self._hist_text(after)} → {lbl}. Tekerlek hareket etmedi.")
        if triggered in ("blue_flash", "red_flash"):
            self._set_led(triggered, duration=3.0)
        return {"summary": after, "triggered_led": triggered, "entry": entry}

    # ---- live walkthrough test (no wheels, no score) ----
    DEMO_KINDS = ("good", "bad", "new")

    def demo_walkthrough(self, kind):
        """Play one fake encounter through every step + notification (wheels never move, nothing is scored)."""
        if kind not in self.DEMO_KINDS:
            raise ValueError(f"Unknown walkthrough: {kind}")
        with self.lock:
            if self.state != "idle" or self.demo is not None:
                raise RuntimeError("Şu an bir karşılaşma ya da test sürüyor; bitmesini bekleyin.")
            now = self._clock()
            self.demo = {
                "demo": True, "t0": now, "code": None, "d0": 1.3, "dist": 1.3, "dstate": "stop",
                "stages": {}, "id_how": None, "klass": None, "verdict": None, "hist": None, "decision": None,
                "score": None, "why": "", "result_text": None, "continue_text": None, "continued": False,
            }
            self._stage(self.demo, "detected", now)
            self._stage(self.demo, "stopped", now)
            self._emit("detect", "warn", "TEST · Yeni insan tespit edildi — robot DURUYOR",
                       "Yaklaşık 1.3 m önde, yolun üzerinde. (Canlı akış testi: tekerlekler hareket etmez.)", person="")
        threading.Thread(target=self._run_demo, args=(kind,), daemon=True).start()

    def _run_demo(self, kind):
        code = {"good": "Demo-İyi", "bad": "Demo-Kötü", "new": "Demo-Yeni"}[kind]
        fake = {
            "good": [1.0, 1.0, 0.0, 1.0, 1.0],
            "bad": [0.0, 0.0, 1.0, 0.0, 0.0],
            "new": [],
        }[kind]
        min_enc = int(self._cfg("min_encounters", 5))
        mean = round(sum(fake) / len(fake), 2) if fake else None

        def step(delay, fn):
            time.sleep(delay)
            with self.lock:
                if self.demo is None:
                    return False
                fn(self.demo, self._clock())
                return True

        def identify(c, now):
            c["code"], c["dist"] = code, 1.15
            c["id_how"] = "enrolled" if kind == "new" else "known"
            self._stage(c, "identified", now)
            if kind == "new":
                self._emit("identify", "info", f"TEST · Yeni kişi kaydedildi: {code}", "Yüz otomatik kaydedildi.", person=code)
            else:
                self._emit("identify", "info", f"TEST · Kimlik: {code} (kayıtlı kişi)", "Yüz galeride bulundu.", person=code)
            c["klass"] = {"good": "yielder", "bad": "non_yielder", "new": "new"}[kind]
            c["verdict"] = self._verdict(c["klass"])
            yes = sum(1 for v in fake if v >= SCORE_CLEAR)
            c["hist"] = {"scores": fake, "window_count": len(fake), "min_encounters": min_enc,
                         "score": mean, "total": round(sum(fake), 2), "label": {"good": "good", "bad": "bad"}.get(kind),
                         "class": c["klass"], "yielded": yes, "not_yielded": len(fake) - yes}
            self._stage(c, "analyzed", now)
            base = self._hist_text(c["hist"])
            if kind == "good":
                self._emit("analyze", "good", f"TEST · Analiz: {code} → İYİ İNSAN", base + " Robot yol verecek.", person=code)
            elif kind == "bad":
                self._emit("analyze", "bad", f"TEST · Analiz: {code} → KÖTÜ İNSAN", base + " Robot yol vermeyecek.", person=code)
            else:
                self._emit("analyze", "warn", f"TEST · Analiz: {code} → YENİ · veri az",
                           base + " Etiket için yeterli karşılaşma yok: gözlenecek.", person=code)

        def decide(c, now):
            self._stage(c, "decided", now)
            c["dist"] = 1.0
            if kind == "good":
                c["decision"], c["dstate"] = "yield_blue", "yield_good"
                self._set_led("blue_flash", duration=3.0)
                self._emit("decide", "good", f"TEST · Karar: {code} İYİ — yol veriliyor",
                           "Mavi selektör yanıyor; robot bekliyor.", person=code)
            elif kind == "bad":
                c["decision"], c["dstate"] = "go_red", "go"
                self._set_led("red_flash", duration=3.0)
                self._emit("decide", "bad", f"TEST · Karar: {code} KÖTÜ — yol verilmeyecek",
                           "Kırmızı selektör yanıyor; robot yol vermeden geçecek.", person=code)
                c["continue_text"] = "Kırmızı selektörle, yol vermeden geçiyor."
                c["continued"] = True
                self._stage(c, "continued", now)
                self._emit("continue", "ok", "TEST · Robot: Tamam, yola devam ediyorum", c["continue_text"], person=code)
            else:
                c["decision"], c["dstate"] = "observe", "observe"
                self._emit("decide", "warn", f"TEST · Gözlem: {code} yol verecek mi?",
                           "Robot durup kişinin ne yaptığını izliyor: yol verdi (+1) ya da yol vermedi (0).", person=code)

        def result(c, now):
            if kind == "new":
                self._stage(c, "result", now)
                c["score"], c["result_text"] = 1.0, "Yerinde bekledi: yol verdi (+1)."
                c["dstate"] = "pass"
                self._emit("result", "good", f"TEST · {code} yol verdi (+1)", c["result_text"], person=code)
            if not c["continued"]:
                c["continue_text"] = "Kişi geçti / yol verdi: robot yoluna devam ediyor."
                c["continued"] = True
                self._stage(c, "continued", now)
                self._emit("continue", "ok", "TEST · Robot: Tamam, yola devam ediyorum", c["continue_text"], person=code)

        def done(c, now):
            self._stage(c, "done", now)
            self.last_view = self._view(c, now, done=True)
            self.last_view["after"] = None
            self._emit("done", "info", f"TEST bitti: {code}", "Canlı akış testi puan kaydetmez.", person=code)
            self.demo = None

        try:
            for delay, fn in ((1.8, identify), (1.8, decide), (2.2, result), (1.8, done)):
                if not step(delay, fn):
                    return
        except Exception:
            with self.lock:
                self.demo = None

    # ---- for the page and the screen ----
    def display_state(self):
        """(person code or None, "wait" | "you_go" | "i_go") during an encounter, else None."""
        with self.lock:
            self._drop_if_stale(self._clock())
            if self.state == "idle" or self.cur is None:
                return None
            return self.cur["code"], MODES[self.state]

    def brief(self):
        with self.lock:
            self._drop_if_stale(self._clock())
            now = self._clock()
            appr = self._approaching(now)
            return {
                "enabled": self.book.enabled,
                "state": self.state,
                "approach": appr,
                "phase_label": APPROACH_LABEL if appr else PHASE_LABELS.get(self.state, self.state),
                "person": self.cur["code"] if self.cur else None,
                "distance_m": (round(self._recent_d(now) or self.cur["d0"], 2) if self.cur
                               else (self._appr_d if appr else None)),
                "led_signal": self._led_mode,
                "message": self.message,
                "n": self.n,
                "encounter": (self._view(self.cur, self._clock()) if self.cur is not None
                              else (self._view(self.demo, self._clock()) if self.demo is not None else None)),
                "last_encounter": self.last_view,
                "events": list(self.events)[-15:],
                "ev_seq": self.ev_seq,
            }

    def status(self, codes=None):
        out = self.brief()
        with self.lock:
            out["log"] = list(self.log)[-10:][::-1]
        out["people"] = self.book.listing(codes)
        return out
