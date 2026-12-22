"""Drive a route of waypoints using odometry, and keep named routes on the robot.

The route is in the odometry frame: the robot starts at (0, 0) facing +y. Starting a run resets
the odometry, so a route always begins where the robot stands, in the direction it faces.

Per waypoint: pivot towards it while the heading error is large (outer wheel forward, inner wheel
still: turns never depend on a wheel's reverse power; the left wheel cannot drive backwards), else
drive along the leg. A pivot keeps one direction until it is done (no flipping at +-180 degrees), a
U-turn goes left (the strong right wheel pushes), and the outer wheel is pushed harder when the heading
stops changing (stick-slip on the floor), so turns neither stutter nor stall:
  - pure pursuit: aim at a point LOOKAHEAD_M ahead on the line between the two waypoints, so a
    sideways drift is steered back onto the line (not only re-aimed at the waypoint);
  - damping: the measured turn rate (gyro) is subtracted, so corrections do not zig-zag;
  - drift correction: a steady pull to one side (unequal friction or motors) is integrated into a
    trim that cancels it. The trim is kept after each run (on_trim), so the next run starts with it;
    12-20: also after each lap of a loop and when STOP ends a run (the corridor never ended "done", so
    the robot kept 0.0 and every run learned the pull again from the start).
Corridor (12-20 pm): there and back on the same drawn line; only the last END_RAMP_M before each
U-turn moves a little right, so the pivot (which shifts the robot left) puts it back next to the line.
A pivot that starts while driving stops the wheels first, so the robot does not roll into the turn.
Safety: the run pauses while no page is polling, does not drive forward while the front ToF sees
an obstacle (pivoting away is allowed), pauses when it makes no progress (Otonoma Al tries again),
and a manual drive key pauses it (the operator takes over; STOP ends it).
Optional gate (the HRI encounter, encounter.py): asked every step; it can hold the robot still,
cap its speed, or pause the run. Optional loop: after the last waypoint start again at the first
(corridor mode: there and back until stopped).
"""
import json
import math
import os
import threading
import time
from collections import deque

RATE_HZ = 20
REACH_M = 0.04                     # a waypoint is reached this close
PASS_M = 0.12                      # ... or when passed (beyond it along the leg) within this distance
TURN_START_RAD = math.radians(35)  # heading error above this: stop and turn in place
TURN_DONE_RAD = math.radians(4)    # turning ends below this (12-19 evening: 8 left the robot short)
TURN_MIN, TURN_MAX = 0.45, 0.62    # outer wheel command while pivoting. 12-19 on the floor: at 0.40 the
                                   # robot stalled half-way through a U-turn, at 0.50 it turned in jerks
TURN_GAIN = 0.25                   # ... TURN_MIN + this per radian of error still to turn
TURN_STALL_S = 0.25                # heading unchanged this long while pivoting = stuck: push harder ...
TURN_STALL_RAD = 0.02              # ... (changed by less than this)
TURN_KICK_STEP = 0.05              # ... by this much each time (and back down while it turns)
TURN_KICK_MAX = 0.25               # ... at most this much on top
TURN_CMD_MAX = 0.85                # the outer wheel's command never above this
U_TURN_LEFT_RAD = math.radians(150)  # a turn bigger than this either way goes left (right wheel pushes)
PIVOT_SHIFT_M = 0.12               # a U-turn on the still left wheel moves the robot this far to its left
                                   # (the wheel base, 0.10 m, plus slip; 12-19 evening trace: 0.12-0.14).
                                   # On a route of U-turns only (the there-and-back corridor) both legs run
                                   # on the drawn line; only the last END_RAMP_M before a U-turn moves to
                                   # half of it right of the line, so the pivot puts the robot as far left
                                   # of the way back, and it merges onto the same line. 12-19 to 12-20: each
                                   # whole leg ran 6 cm off the line (two parallel tracks 12 cm apart, and a
                                   # swerve right at the start); the user wants one track there and back
END_RAMP_M = 0.30                  # ... over this much of the leg's end
TURN_LEAD_S = 0.05                 # end the pivot this early at the (smoothed) turn rate. Measured on the
                                   # robot 12-19 evening: after the stop it turns on only 2-5 degrees (at
                                   # ~1 rad/s). 0.25 s / 18 degrees (from a model) left it ~20 degrees short,
                                   # and driving cannot take that out quickly (see STEER_* below)
TURN_LEAD_MAX_RAD = math.radians(5)  # ... but never more than this early. A little short is the better
                                   # side: it never pivots back, and driving corrects a few degrees
TURN_BRAKE_MIN_S = 0.1             # a pivot that starts while driving first stops the wheels at least this
TURN_BRAKE_MAX_S = 0.4             # ... and until the wheels stand, at most this long: 12-20 pm trace, the
                                   # robot rolled on 5-7 cm into the U-turn and swung it wide
TURN_SETTLE_S = 0.15               # after a pivot the wheels stand this long: the turn dies out first
TURN_SETTLE_MAX_S = 0.5            # ... and longer, up to this, while the heading still moves: 12-20 trace,
                                   # 4-12 degrees on after the stop (the reading came in bursts), and driving
                                   # off at once swung the robot 7-11 degrees past its line
SETTLE_STILL_RAD = math.radians(0.5)  # ... still: the heading changed less than this in a step ...
SETTLE_STILL_W = 0.15              # ... and turns slower than this (rad/s), two steps in a row
TURN_SLOW_RAD = math.radians(45)   # the extra push is dropped this close to the end of a pivot
STEER_GAIN = 1.8                   # steering per radian of heading error while driving. On the floor the
                                   # robot turns at most ~0.5 rad/s while driving (even at 0.15 / 0.70),
                                   # a pivot ~1 rad/s: so heading is set by the pivot, driving only trims it
STEER_MAX = 0.85                   # at most this share of the base speed
LOOKAHEAD_M = 0.35                 # pure pursuit: aim this far ahead on the leg
STEER_DAMP = 0.25                  # steering taken off per rad/s of measured turning
TRIM_GAIN = 0.35                   # drift correction: trim change per radian-second of error
TRIM_MAX = 0.25                    # the trim never steers more than this share of the base speed
TRIM_LEARN_RAD = 0.12              # only learn while on course (not while re-aiming) ...
TRIM_LEARN_M = 0.05                # ... and on the line: not while coming back to it after a pivot, which
                                   # taught the trim a steady left pull and swung the robot past the line.
                                   # 12-20: 0.03 -> 0.05 (TRIM_HOLDOFF_S now covers the way back): a strong
                                   # pull held the robot ~4 cm off its line, where it never learned
TRIM_KEEP_S = 1.5                  # a run with this much driving keeps its trim fully; shorter: in part
TRIM_HOLDOFF_S = 0.6               # no learning this long after the robot starts driving again (after a
                                   # pivot, a hold or a wait): 12-20 trace, the trim learned each pivot's
                                   # left-over turn and swung by 0.04-0.07 from leg to leg
TRIM_LEARN_W = 0.3                 # ... nor while it turns faster than this (rad/s)
TRIM_SAVE_STEP = 0.005             # the kept trim is written when it moved at least this much
SPEED_MIN, SPEED_MAX = 0.15, 0.5   # allowed route speeds (wheel command)
SLOW_SHARE = 0.75                  # slowing down keeps at least this share of the route speed
WHEEL_MIN = 0.17                   # while driving, neither wheel below this: under it a wheel stops
                                   # (dead zone) and steering stops working; both are shifted up
SLOW_M = 0.15                      # slow down this close to the last waypoint
OBSTACLE_M = 0.15                  # front ToF closer than this: wait
OBSTACLE_CLEAR_S = 0.6             # path clear this long: go on
CLIENT_TIMEOUT_S = 3.0             # no page polled this long: pause (12-20 eve: 1.5 -> 3.0, phone hotspot hiccups)
CLIENT_RESUME_MAX_S = 30.0         # ... and the page back within this long: go on by itself (user: "otonomda
                                   # durmasın"); longer away: stays paused until Otonoma Al
EXPERIMENT_DONE_MSG = "Deney bitti. Katılımınız için teşekkürler!"
STUCK_S = 4.0                      # no progress towards the waypoint this long: stop
STUCK_PROGRESS_M = 0.02            # driving: at least this much closer to the waypoint ...
STUCK_PROGRESS_RAD = 0.1           # turning: ... or this much less heading error, every STUCK_S
MAX_POINTS = 200
MAX_COORD_M = 10.0
MAX_RUN_S = 900
MAX_LOOP_RUN_S = 4 * 3600          # loop (autonomous drive): runs until STOP, at most 4 hours
ENCOUNTER_CAP = 0.25               # speed while the gate says "slow" (an HRI encounter)
EXTEND_MAX_M = 1.0                 # a leg goes straight on at most this far past its end towards a noticed
                                   # person (leg_hold) instead of turning away from them at the turn point

ACTIVE = ("running", "paused", "waiting")


def _shift_right(px, py, tx, ty, d):
    """The leg (px, py) -> (tx, ty) moved d metres to its right."""
    lx, ly = tx - px, ty - py
    n = math.hypot(lx, ly)
    if n <= 1e-6:
        return px, py, tx, ty
    rx, ry = ly / n * d, -lx / n * d
    return px + rx, py + ry, tx + rx, ty + ry


def _u_turns_only(pts, loop):
    """True for a looping route whose every corner is a U-turn (the there-and-back corridor)."""
    if not loop or len(pts) < 2:
        return False
    n = len(pts)
    for k in range(n):
        a, b, c = pts[k - 1], pts[k], pts[(k + 1) % n]
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        if a == b or b == c or abs(_wrap(h2 - h1)) < U_TURN_LEFT_RAD:
            return False
    return True


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def clean_points(points):
    """[[x, y], ...] from a request -> list of (x, y) floats, or raise ValueError."""
    if not isinstance(points, list) or not points:
        raise ValueError("The route has no points.")
    if len(points) > MAX_POINTS:
        raise ValueError(f"The route has too many points (max {MAX_POINTS}).")
    out = []
    for p in points:
        x, y = float(p[0]), float(p[1])
        if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > MAX_COORD_M or abs(y) > MAX_COORD_M:
            raise ValueError(f"Route points must be within {MAX_COORD_M:g} m of the start.")
        out.append((round(x, 3), round(y, 3)))
    return out


class RouteFollower:
    def __init__(self, get_pose, reset_pose, set_wheels, stop_wheels, get_tof, client_alive,
                 clock=time.monotonic, sleep=time.sleep, trim=0.0, on_trim=None, gate=None,
                 get_obstacle_m=None, get_encounter_cap=None, leg_hold=None, driver_alive=None,
                 max_laps=None):
        self._get_pose = get_pose          # -> dict with ok, x, y, theta
        self._reset_pose = reset_pose
        self._set_wheels = set_wheels
        self._stop_wheels = stop_wheels
        self._get_tof = get_tof            # -> metres or None
        self._client_alive = client_alive  # -> bool
        self._clock = clock
        self._sleep = sleep
        self.lock = threading.Lock()
        self.state = "idle"
        self.points = []
        self.index = 0
        self.speed = 0.3
        self.message = ""
        self._run = 0                      # bumps on every start/stop: an old loop exits
        self._turning = False
        self._turn_dir = 0                  # +1 left / -1 right while pivoting
        self._kick = 0.0                    # extra outer-wheel push against a stalled pivot
        self._turn_ref = (0.0, 0.0)         # (heading, when) last time the pivot made headway
        self._turn_rate = 0.0               # smoothed |turn rate| while pivoting (stick-slip makes it jumpy)
        self._settle_until = 0.0            # after a pivot: wheels still until then ...
        self._settle_max = 0.0              # ... and while the heading still moves, until at most then
        self._settle_th, self._settle_n = 0.0, 0  # last heading while settling, steps it stood still
        self._brake_until = self._brake_max = 0.0  # before a pivot: wheels still until then, at most then
        self._brake_d, self._brake_n = 0.0, 0     # last odometry distance while braking, steps unchanged
        self._learn_from = 0.0              # the trim learns again from then (after a pivot, hold or wait)
        self._clear_since = None
        self._started = 0.0
        self._prog = (None, float("inf"), 0.0)  # (waypoint, best progress value, when)
        self.trace = deque(maxlen=600)      # last ~30 s of steps, for tuning (GET /route/trace)
        self.trim = _clamp(float(trim or 0.0), -TRIM_MAX, TRIM_MAX)  # learned drift correction
        self._on_trim = on_trim             # called with the new trim after a run (and each lap)
        self._trim_saved = self.trim        # the value last written
        self._i = self.trim                 # this run's drift correction (starts at the kept one)
        self._t_last = None
        self._drive_s = 0.0
        self._gate = gate                   # (now, turning) -> ("drive"|"hold"|"slow"|"pause", message)
        self._get_obstacle_m = get_obstacle_m
        self._get_encounter_cap = get_encounter_cap
        self.loop = False                   # corridor: start over after the last waypoint
        self._side = 0.0                    # a leg's end this far right of the drawn line (U-turn routes)
        self.laps = 0
        self._held = False
        self._client_pause = None           # when the run paused because no page polled (it resumes by itself)
        self._max_laps = max_laps           # () -> laps of a back-and-forth experiment (0: endless)
        self.experiment_done = False
        self._driver_alive = driver_alive   # () -> False while the wheel driver takes no commands (I2C hiccup)
        self._leg_hold = leg_hold           # (now, at_limit) -> True: a noticed person ahead, do not leave the leg
        self._ext = None                    # index of the waypoint whose leg is being driven on past its end

    def _hold_leg(self, now, at_limit):
        if self._leg_hold is None:
            return False
        try:
            return bool(self._leg_hold(now, at_limit))
        except Exception:
            return False

    def _corner(self, pts, i):
        """Turn (rad) from the leg into waypoint i onto the next leg; None when the route ends there."""
        n = len(pts)
        if i + 1 >= n and not self.loop:
            return None
        a = pts[i - 1] if (i > 0 or self.loop) else (0.0, 0.0)
        b, c = pts[i], pts[(i + 1) % n]
        if tuple(a) == tuple(b) or tuple(b) == tuple(c):
            return None
        return abs(_wrap(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])))

    def _drive_msg(self):
        """What the run says while it drives (call with the lock held or after start set points/loop)."""
        if not self.loop:
            return "Rotayı sürüyor."
        back = len(self.points) == 2 and tuple(self.points[1]) == (0.0, 0.0)
        return "İleri-geri sürüyor." if back else "Rotayı STOP'a kadar tekrar sürüyor."

    def _obstacle_m(self):
        v = self._get_obstacle_m() if self._get_obstacle_m is not None else OBSTACLE_M
        return float(OBSTACLE_M if v is None else v)

    def _encounter_cap(self):
        v = self._get_encounter_cap() if self._get_encounter_cap is not None else ENCOUNTER_CAP
        return float(ENCOUNTER_CAP if v is None else v)

    # ---- control (called from HTTP threads) ----
    def start(self, points, speed=0.3, background=True, loop=False):
        pts = clean_points(points)
        speed = _clamp(float(speed), SPEED_MIN, SPEED_MAX)
        pose = self._get_pose()
        if not pose or not pose.get("ok"):
            raise ValueError("Odometri yok: teker enkoderleri veri göndermiyor.")
        with self.lock:
            self._run += 1
            run = self._run
            self.points, self.index, self.speed = pts, 0, speed
            self.loop, self.laps, self._held = bool(loop), 0, False
            self.experiment_done = False
            self._client_pause = None
            self._ext = None
            self._side = PIVOT_SHIFT_M / 2 if _u_turns_only(pts, self.loop) else 0.0
            self.state, self.message = "running", self._drive_msg()
            self._turning, self._clear_since = False, None
            self._settle_max = self._brake_max = 0.0
            self._started = self._clock()
            self._prog = (None, float("inf"), self._started)
            self._i, self._t_last, self._drive_s = self.trim, None, 0.0
            self.trace.clear()
        self._reset_pose()
        if background:
            threading.Thread(target=self._loop, args=(run,), daemon=True).start()
        return run

    def stop(self, message="Durduruldu."):
        keep = None
        with self.lock:
            was_active = self.state in ACTIVE
            self._run += 1
            if was_active:
                self.state, self.message = "stopped", message
                keep = self._keep_trim()     # STOP ends the corridor: keep what it learned
        if was_active:
            self._stop_wheels()
        self._save_trim(keep)
        return was_active

    def pause(self, message="Duraklatıldı.", stop_wheels=True):
        with self.lock:
            if self.state not in ("running", "waiting"):
                return False
            self.state, self.message = "paused", message
            self._client_pause = None       # a deliberate pause never resumes by itself
        if stop_wheels:
            self._stop_wheels()
        return True

    def state_now(self):
        with self.lock:
            return self.state

    def resume(self):
        with self.lock:
            if self.state != "paused":
                return False
            self.state, self.message = "running", self._drive_msg()
            self._client_pause = None
            self._turning = False
            self._prog = (None, float("inf"), self._clock())
        return True

    def active(self):
        with self.lock:
            return self.state in ACTIVE

    def _lap_limit(self):
        try:
            return int(self._max_laps()) if self._max_laps is not None else 0
        except (TypeError, ValueError):
            return 0

    def status(self):
        with self.lock:
            return {
                "state": self.state,
                "index": self.index,
                "total": len(self.points),
                "points": [list(p) for p in self.points],
                "speed": self.speed,
                "message": self.message,
                "trim": round(self.trim, 3),
                "loop": self.loop,
                "laps": self.laps,
                "max_laps": self._lap_limit(),
                "experiment_done": self.experiment_done,
                "extending": self._ext is not None,
            }

    # ---- the loop ----
    def reset_trim(self, value=0.0):
        """Reset learned wheel drift trim and persist via callback."""
        with self.lock:
            val = round(_clamp(float(value), -TRIM_MAX, TRIM_MAX), 3)
            self.trim = val
            self._i = val
            self._trim_saved = val
        if self._on_trim:
            try:
                self._on_trim(val)
            except Exception:
                pass
        return val

    def _keep_trim(self):
        """Fold this run's drift correction into the kept trim (call with the lock held).
        -> the value to write, or None (too little driving, or hardly changed since the last write)."""
        if self._drive_s < 1.0:
            return None
        share = min(1.0, self._drive_s / TRIM_KEEP_S)  # short runs teach a little
        self.trim = round(self.trim + share * (self._i - self.trim), 3)
        if abs(self.trim - self._trim_saved) < TRIM_SAVE_STEP:
            return None
        self._trim_saved = self.trim
        return self.trim

    def _save_trim(self, keep):
        if keep is not None and self._on_trim:
            try:
                self._on_trim(keep)
            except Exception:
                pass

    def _finish(self, run, state, message):
        keep = None
        with self.lock:
            if run != self._run:
                return
            self._run += 1
            if self._drive_s >= 1.0 and state == "done":
                keep = self._keep_trim()
                message += f" Drift correction now {self.trim:+.2f}."
            self.state, self.message = state, message
        self._stop_wheels()
        self._save_trim(keep)

    def step(self, run):
        """One control step. Returns False when the run is over."""
        with self.lock:
            if run != self._run or self.state not in ACTIVE:
                return False
            state = self.state
        now = self._clock()
        if now - self._started > (MAX_LOOP_RUN_S if self.loop else MAX_RUN_S):
            self._finish(run, "stopped", "Durdu: sürüş çok uzun sürdü.")
            return False
        if not self._client_alive():
            with self.lock:
                if run == self._run and self.state in ("running", "waiting"):
                    self.state = "paused"
                    self.message = "Duraklatıldı: sayfa cevap vermedi. Sayfa dönünce kendiliğinden devam eder."
                    self._client_pause = now
            self._stop_wheels()
            return True
        if state == "paused":
            self._prog = (None, float("inf"), now)
            with self.lock:   # the page is back after a short outage: go on (a deliberate pause stays)
                if (run == self._run and self.state == "paused" and self._client_pause is not None
                        and now - self._client_pause <= CLIENT_RESUME_MAX_S):
                    self.state, self.message = "running", self._drive_msg()
                    self._turning, self._t_last = False, None
                self._client_pause = None
            return True

        pose = self._get_pose()
        if not pose or not pose.get("ok"):
            self._finish(run, "error", "Durdu: odometri kayboldu (teker enkoderinden veri yok).")
            return False
        x, y, th = pose["x"], pose["y"], pose["theta"]

        with self.lock:
            if run != self._run:
                return False
            pts, i = self.points, self.index
        ext = at_limit = False
        while True:
            tx, ty = pts[i]
            px, py = pts[i - 1] if i > 0 or self.loop else (0.0, 0.0)
            ex, ey = _shift_right(px, py, tx, ty, self._side)[2:] if self._side else (tx, ty)  # leg's end
            dx, dy = ex - x, ey - y
            dist = math.hypot(dx, dy)
            lx, ly = tx - px, ty - py  # the leg towards this waypoint
            llen = math.hypot(lx, ly)
            beyond = ((x - ex) * lx + (y - ey) * ly) / llen if llen > 1e-6 else 0.0  # past the leg's end, m
            if self._ext == i:
                # a noticed person ahead: straight on past the turn point, until met, gone or the limit
                at_limit = beyond >= EXTEND_MAX_M - REACH_M
                if llen > 1e-6 and self._hold_leg(now, at_limit):
                    ext = True
                    break
                self._ext = None            # met or gone: on to the next waypoint from here
            else:
                passed = dist < PASS_M and beyond > 0
                if dist >= REACH_M and not passed:
                    break
                corner = self._corner(pts, i)
                if (corner is not None and corner > TURN_START_RAD and llen > 1e-6
                        and self._hold_leg(now, False)):
                    self._ext, ext, self._turning = i, True, False
                    break
            i += 1
            self._turning = False
            if i >= len(pts) and self.loop:
                i = 0
                with self.lock:
                    self.laps += 1
                    keep = self._keep_trim() if run == self._run else None
                self._save_trim(keep)      # each lap: a long loop keeps what it learned
                try:
                    lim = int(self._max_laps()) if self._max_laps is not None else 0
                except (TypeError, ValueError):
                    lim = 0
                if lim > 0 and self.laps >= lim:   # 12-20: the experiment is this many laps, then it ends
                    with self.lock:
                        if run == self._run:
                            self.index = 0
                    self._finish(run, "done", EXPERIMENT_DONE_MSG)
                    with self.lock:
                        if self.state == "done":
                            self.message, self.experiment_done = EXPERIMENT_DONE_MSG, True
                    return False
                continue
            if i >= len(pts):
                with self.lock:
                    if run == self._run:
                        self.index = i
                self._finish(run, "done", "Rota tamamlandı.")
                return False
        with self.lock:
            if run == self._run:
                self.index = i

        side = self._side
        if ext:   # the leg goes on from its end in its own direction (no side ramp: the robot is on it)
            px, py, side = ex, ey, 0.0
            tx, ty = ex + lx / llen * EXTEND_MAX_M, ey + ly / llen * EXTEND_MAX_M
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
        err = _wrap(math.atan2(dy, dx) - th)  # > 0: the waypoint is to the left
        aim, cross = self._pursuit(x, y, th, px, py, tx, ty, err, side)
        if ext:
            self._turning = False            # never pivots while it comes up to the person
        elif not self._turning and abs(err) > TURN_START_RAD:
            self._turning = True
            self._turn_dir = 1 if (err > 0 or err < -U_TURN_LEFT_RAD) else -1
            self._kick, self._turn_ref, self._turn_rate = 0.0, (th, now), 0.0
            moving = self._t_last is not None   # it was driving a step ago: stop first, then pivot
            self._brake_until = now + TURN_BRAKE_MIN_S if moving else 0.0
            self._brake_max = now + TURN_BRAKE_MAX_S if moving else 0.0
            self._brake_d, self._brake_n = float(pose.get("distance") or 0.0), 0
        turn_left = 0.0  # angle still to turn, in the pivot's own direction
        if self._turning:
            # Pivot onto the heading driving will want: the pure-pursuit aim from where the robot is
            # now. A pivot on one wheel moves the robot ~10 cm sideways; aiming at the far waypoint
            # (as before 12-19 evening) then left it ~15 degrees off the line, and driving needed
            # most of a leg to come back.
            turn_left = aim * self._turn_dir
            if turn_left < -0.5:          # across +-180 degrees: the same way round, not back
                turn_left += 2 * math.pi
            self._turn_rate = 0.6 * self._turn_rate + 0.4 * abs(float(pose.get("w") or 0.0))
            lead = min(TURN_LEAD_MAX_RAD, self._turn_rate * TURN_LEAD_S)
            if turn_left <= TURN_DONE_RAD + lead:  # done (an overshoot also ends it: never pivots back)
                self._turning = False
                self._settle_until = now + TURN_SETTLE_S
                self._settle_max = now + TURN_SETTLE_MAX_S
                self._settle_th, self._settle_n = th, 0

        # HRI encounter: a person ahead may hold the robot still or slow it down.
        cap = None
        if self._gate is not None:
            action, gmsg = self._gate(now, self._turning)
            if action == "pause":
                with self.lock:
                    if run == self._run and self.state in ("running", "waiting"):
                        self.state, self.message = "paused", gmsg or "Duraklatıldı."
                self._stop_wheels()
                return True
            if action == "hold":
                with self.lock:
                    if run == self._run:
                        self.message = gmsg or self.message
                self._held = True
                self._set_wheels(0.0, 0.0)
                self._prog = (None, float("inf"), now)  # holding is not being stuck
                self._t_last = None
                self._log(now, i, x, y, th, err, "hold", 0.0, 0.0)
                return True
            if action == "slow":
                cap = self._encounter_cap()
                with self.lock:
                    if run == self._run:
                        self.message = gmsg or self.message
                self._held = True
            elif self._held:
                self._held = False
                with self.lock:
                    if run == self._run and self.state == "running":
                        self.message = self._drive_msg()

        # An obstacle in front (ToF) only stops driving forward: pivoting stays allowed, so the
        # robot can turn away from a wall. Waiting does not count as being stuck.
        if not self._turning:
            tof = self._get_tof()
            blocked = tof is not None and tof < self._obstacle_m()
            if blocked:
                self._clear_since = None
            elif state == "waiting" and self._clear_since is None:
                self._clear_since = now
            if blocked or (state == "waiting" and now - self._clear_since < OBSTACLE_CLEAR_S):
                with self.lock:
                    if run == self._run and self.state == "running":
                        self.state, self.message = "waiting", "Önde engel: yolun açılması bekleniyor."
                self._set_wheels(0.0, 0.0)
                self._prog = (None, float("inf"), now)
                self._t_last = None  # waiting is not driving time
                self._log(now, i, x, y, th, err, "wait", 0.0, 0.0)
                return True
        if state == "waiting":
            with self.lock:
                if run == self._run and self.state == "waiting":
                    self.state, self.message = "running", self._drive_msg()

        if ext and at_limit:
            # as far as the leg may go on: stand. The gate meets the person from here, or they are gone
            self._set_wheels(0.0, 0.0)
            self._prog = (None, float("inf"), now)
            self._t_last = None
            self._log(now, i, x, y, th, err, "extwait", 0.0, 0.0)
            return True

        # Stuck: wheels turning but the robot neither turns towards the point (while pivoting; a
        # pivot moves the centre, so distance says nothing then) nor gets closer (while driving).
        # Wheels in the air, slipping, blocked, or a wrong heading sign.
        key = (i, self._turning, ext)
        value, need = (turn_left, STUCK_PROGRESS_RAD) if self._turning else (dist, STUCK_PROGRESS_M)
        wp, best, since = self._prog
        deaf = self._driver_alive is not None and not self._driver_alive()
        if deaf:
            # 12-20: the wheel driver sometimes takes no commands for ~10 s (I2C bus hiccup, IMU "Comm
            # Loss" at the same time): the wheels never got the command, so this is not being stuck.
            self._prog = (key, value, now)
            self._turn_ref = (th, now)
        elif wp != key or value < best - need:
            self._prog = (key, value, now)
        elif now - since > STUCK_S:
            # paused, not ended: the operator frees the robot and Otonoma Al tries again
            with self.lock:
                if run == self._run and self.state == "running":
                    self.state = "paused"
                    self.message = (f"Takıldı: {STUCK_S:g} s boyunca {i + 1}. noktaya ilerleyemedi. "
                                    "Robotu serbest bırakın, Otonoma Al ile tekrar dener.")
            self._stop_wheels()
            self._turning = False
            self._log(now, i, x, y, th, err, "stuck", 0.0, 0.0)
            return True

        if self._turning:
            self._t_last = None
            if now < self._brake_max:   # stop rolling before the pivot: it then turns on the spot
                d = float(pose.get("distance") or 0.0)
                self._brake_n = self._brake_n + 1 if d == self._brake_d else 0
                self._brake_d = d
                if now < self._brake_until or self._brake_n < 2:
                    self._set_wheels(0.0, 0.0)
                    self._turn_ref = (th, now)      # standing is not a stalled pivot
                    self._log(now, i, x, y, th, aim, "brake", 0.0, 0.0)
                    return True
                self._brake_max = 0.0
            ref_th, ref_t = self._turn_ref
            if abs(_wrap(th - ref_th)) > TURN_STALL_RAD:   # turning: ease the extra push off again
                self._turn_ref = (th, now)
                self._kick = max(0.0, self._kick - TURN_KICK_STEP / 2)
            elif now - ref_t > TURN_STALL_S:              # stuck in place (stick-slip): push harder
                self._turn_ref = (ref_th, now)
                self._kick = min(TURN_KICK_MAX, self._kick + TURN_KICK_STEP)
            if turn_left < TURN_SLOW_RAD and abs(_wrap(th - ref_th)) > TURN_STALL_RAD:
                self._kick = 0.0                           # nearly there and turning: no extra push
            w = min(TURN_CMD_MAX, _clamp(TURN_MIN + TURN_GAIN * turn_left, TURN_MIN, TURN_MAX) + self._kick)
            left, right = (0.0, w) if self._turn_dir > 0 else (w, 0.0)  # pivot on the inner wheel
            self._set_wheels(left, right)
            self._log(now, i, x, y, th, aim, "turn", left, right)
            return True
        if now < self._settle_max:             # just after a pivot: let the turn die out before driving
            still = (abs(_wrap(th - self._settle_th)) < SETTLE_STILL_RAD
                     and abs(float(pose.get("w") or 0.0)) < SETTLE_STILL_W)
            self._settle_n = self._settle_n + 1 if still else 0
            self._settle_th = th
            if now < self._settle_until or self._settle_n < 2:
                self._set_wheels(0.0, 0.0)
                self._t_last = None
                self._log(now, i, x, y, th, aim, "settle", 0.0, 0.0)
                return True
            self._settle_max = 0.0
        base = self.speed if cap is None else min(self.speed, cap)
        if not self.loop and i == len(pts) - 1 and dist < SLOW_M:
            base = max(base * SLOW_SHARE, base * dist / SLOW_M)

        # Drift correction: integrate the aiming error while moving and roughly on course, not while the
        # robot is still finding its line after a pivot, a hold or a wait.
        if self._t_last is None:
            self._learn_from = now + TRIM_HOLDOFF_S
        dt = 0.0 if self._t_last is None else _clamp(now - self._t_last, 0.0, 0.2)
        self._t_last = now
        self._drive_s += dt
        v_meas = abs(float(pose.get("v") or 0.0))
        w_meas = float(pose.get("w") or 0.0)
        # 12-22 robot trace: learning while slowed for a person, on the extension and near the leg's end (where
        # the aim swings to the U-turn's shifted end) took the trim from +0.03 to -0.13 in one leg; every later
        # leg then pulled to one side. Only the plain middle of a leg teaches it now.
        if (v_meas > 0.03 and now >= self._learn_from and abs(w_meas) < TRIM_LEARN_W
                and abs(aim) < TRIM_LEARN_RAD and abs(cross) < TRIM_LEARN_M
                and cap is None and not ext and dist > END_RAMP_M + LOOKAHEAD_M):
            self._i = _clamp(self._i + TRIM_GAIN * aim * dt, -TRIM_MAX, TRIM_MAX)

        s = _clamp(STEER_GAIN * aim - STEER_DAMP * w_meas + self._i, -STEER_MAX, STEER_MAX)
        left, right = base * (1 - s), base * (1 + s)
        low = min(left, right)
        if low < WHEEL_MIN:  # keep the inner wheel turning: shift both up, the difference stays
            left, right = left + WHEEL_MIN - low, right + WHEEL_MIN - low
        self._set_wheels(left, right)
        self._log(now, i, x, y, th, aim, "ext" if ext else "drive", left, right)
        return True

    @staticmethod
    def _pursuit(x, y, th, px, py, tx, ty, err, end_shift=0.0):
        """Pure pursuit on the leg (px, py) -> (tx, ty): (heading error to a point LOOKAHEAD_M ahead
        on the leg, > 0 to the left; distance from the line, m, > 0 to the right). end_shift: the line
        moves this far to the right over the leg's last END_RAMP_M (the corridor's U-turns)."""
        lx, ly = tx - px, ty - py
        llen = math.hypot(lx, ly)
        if llen <= 1e-6:
            return err, 0.0
        ux, uy = lx / llen, ly / llen
        rx, ry = uy, -ux                   # to the right of the leg
        ramp = min(END_RAMP_M, llen)

        def off(s):                        # the line's shift to the right at s along the leg
            return end_shift * _clamp((s - (llen - ramp)) / ramp, 0.0, 1.0) if end_shift else 0.0

        along = _clamp((x - px) * ux + (y - py) * uy, 0.0, llen)
        cross = (x - px) * rx + (y - py) * ry - off(along)
        ahead = min(llen, along + LOOKAHEAD_M)
        ax, ay = px + ux * ahead + rx * off(ahead), py + uy * ahead + ry * off(ahead)
        ex, ey = tx + rx * end_shift, ty + ry * end_shift
        if math.hypot(ex - x, ey - y) < LOOKAHEAD_M:  # close to the waypoint: aim at it
            ax, ay = ex, ey
        return _wrap(math.atan2(ay - y, ax - x) - th), cross

    def _log(self, now, i, x, y, th, err, mode, left, right):
        self.trace.append([round(now - self._started, 2), i, round(x, 3), round(y, 3), round(th, 3),
                           round(err, 3), mode, round(left, 3), round(right, 3), round(self._i, 3)])

    def _loop(self, run):
        period = 1.0 / RATE_HZ
        try:
            while self.step(run):
                self._sleep(period)
        except Exception as exc:  # never leave the wheels turning
            self._finish(run, "error", f"Durdu: {exc}")


class RouteStore:
    """Named routes in a small JSON file: {"name": [[x, y], ...]}."""

    MAX_ROUTES = 20
    MAX_NAME = 24

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()

    def _read(self):
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except (OSError, ValueError):
            return {}

    def _write(self, data):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f)
        os.replace(tmp, self.path)

    def list(self):
        with self.lock:
            data = self._read()
        return [{"name": k, "points": v} for k, v in sorted(data.items(), key=lambda kv: kv[0].lower())]

    def save(self, name, points):
        name = str(name or "").strip()
        if not name:
            raise ValueError("Type a name for the route first.")
        if len(name) > self.MAX_NAME:
            raise ValueError(f"The name is too long (max {self.MAX_NAME} characters).")
        pts = [list(p) for p in clean_points(points)]
        with self.lock:
            data = self._read()
            if name not in data and len(data) >= self.MAX_ROUTES:
                raise ValueError(f"Full ({self.MAX_ROUTES} routes): delete one first.")
            data[name] = pts
            self._write(data)

    def delete(self, name):
        with self.lock:
            data = self._read()
            if name not in data:
                return False
            del data[name]
            self._write(data)
            return True
