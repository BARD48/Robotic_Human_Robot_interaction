"""Drive a route of waypoints using odometry, and keep named routes on the robot.

The route is in the odometry frame: the robot starts at (0, 0) facing +y. Starting a run resets
the odometry, so a route always begins where the robot stands, in the direction it faces.

Per waypoint: pivot towards it while the heading error is large (outer wheel forward, inner wheel
still: turns never depend on a wheel's reverse power), else drive along the leg:
  - pure pursuit: aim at a point LOOKAHEAD_M ahead on the line between the two waypoints, so a
    sideways drift is steered back onto the line (not only re-aimed at the waypoint);
  - damping: the measured turn rate (gyro) is subtracted, so corrections do not zig-zag;
  - drift correction: a steady pull to one side (unequal friction or motors) is integrated into a
    trim that cancels it. The trim is kept after each run (on_trim), so the next run starts with it.
Safety: the run pauses while no page is polling, does not drive forward while the front ToF sees
an obstacle (pivoting away is allowed), stops when it makes no progress, and ends on any manual
drive command (the server calls stop()).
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
TURN_DONE_RAD = math.radians(8)    # turning ends below this
TURN_MIN, TURN_MAX = 0.26, 0.50    # outer wheel command while pivoting
TURN_GAIN = 0.35                   # outer wheel command per radian of error while pivoting
STEER_GAIN = 1.8                   # steering per radian of heading error while driving
STEER_MAX = 0.85                   # at most this share of the base speed
LOOKAHEAD_M = 0.35                 # pure pursuit: aim this far ahead on the leg
STEER_DAMP = 0.25                  # steering taken off per rad/s of measured turning
TRIM_GAIN = 0.35                   # drift correction: trim change per radian-second of error
TRIM_MAX = 0.25                    # the trim never steers more than this share of the base speed
TRIM_LEARN_RAD = 0.25              # only learn while roughly on course (not while re-aiming)
TRIM_KEEP_S = 1.5                  # a run with this much driving keeps its trim fully; shorter: in part
SPEED_MIN, SPEED_MAX = 0.15, 0.5   # allowed route speeds (wheel command)
SLOW_SHARE = 0.75                  # slowing down keeps at least this share of the route speed
WHEEL_MIN = 0.17                   # while driving, neither wheel below this: under it a wheel stops
                                   # (dead zone) and steering stops working; both are shifted up
SLOW_M = 0.15                      # slow down this close to the last waypoint
OBSTACLE_M = 0.15                  # front ToF closer than this: wait
OBSTACLE_CLEAR_S = 0.6             # path clear this long: go on
CLIENT_TIMEOUT_S = 1.5             # no page polled this long: pause
STUCK_S = 4.0                      # no progress towards the waypoint this long: stop
STUCK_PROGRESS_M = 0.02            # driving: at least this much closer to the waypoint ...
STUCK_PROGRESS_RAD = 0.1           # turning: ... or this much less heading error, every STUCK_S
MAX_POINTS = 200
MAX_COORD_M = 10.0
MAX_RUN_S = 900
MAX_LOOP_RUN_S = 3600              # corridor mode: there and back for up to an hour
ENCOUNTER_CAP = 0.25               # speed while the gate says "slow" (an HRI encounter)

ACTIVE = ("running", "paused", "waiting")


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
                 get_obstacle_m=None, get_encounter_cap=None):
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
        self._clear_since = None
        self._started = 0.0
        self._prog = (None, float("inf"), 0.0)  # (waypoint, best progress value, when)
        self.trace = deque(maxlen=600)      # last ~30 s of steps, for tuning (GET /route/trace)
        self.trim = _clamp(float(trim or 0.0), -TRIM_MAX, TRIM_MAX)  # learned drift correction
        self._on_trim = on_trim             # called with the new trim after a run
        self._i = self.trim                 # this run's drift correction (starts at the kept one)
        self._t_last = None
        self._drive_s = 0.0
        self._gate = gate                   # (now, turning) -> ("drive"|"hold"|"slow"|"pause", message)
        self._get_obstacle_m = get_obstacle_m
        self._get_encounter_cap = get_encounter_cap
        self.loop = False                   # corridor: start over after the last waypoint
        self.laps = 0
        self._held = False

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
            raise ValueError("No odometry: the wheel encoders are not reporting.")
        with self.lock:
            self._run += 1
            run = self._run
            self.points, self.index, self.speed = pts, 0, speed
            self.loop, self.laps, self._held = bool(loop), 0, False
            self.state, self.message = "running", "Driving the corridor." if loop else "Driving the route."
            self._turning, self._clear_since = False, None
            self._started = self._clock()
            self._prog = (None, float("inf"), self._started)
            self._i, self._t_last, self._drive_s = self.trim, None, 0.0
            self.trace.clear()
        self._reset_pose()
        if background:
            threading.Thread(target=self._loop, args=(run,), daemon=True).start()
        return run

    def stop(self, message="Stopped."):
        with self.lock:
            was_active = self.state in ACTIVE
            self._run += 1
            if was_active:
                self.state, self.message = "stopped", message
        if was_active:
            self._stop_wheels()
        return was_active

    def pause(self):
        with self.lock:
            if self.state not in ("running", "waiting"):
                return False
            self.state, self.message = "paused", "Paused."
        self._stop_wheels()
        return True

    def resume(self):
        with self.lock:
            if self.state != "paused":
                return False
            self.state, self.message = "running", "Driving the corridor." if self.loop else "Driving the route."
            self._turning = False
            self._prog = (None, float("inf"), self._clock())
        return True

    def active(self):
        with self.lock:
            return self.state in ACTIVE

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
            }

    # ---- the loop ----
    def reset_trim(self, value=0.0):
        """Reset learned wheel drift trim and persist via callback."""
        with self.lock:
            val = round(_clamp(float(value), -TRIM_MAX, TRIM_MAX), 3)
            self.trim = val
            self._i = val
        if self._on_trim:
            try:
                self._on_trim(val)
            except Exception:
                pass
        return val

    def _finish(self, run, state, message):
        keep = None
        with self.lock:
            if run != self._run:
                return
            self._run += 1
            if self._drive_s >= 1.0 and state == "done":
                share = min(1.0, self._drive_s / TRIM_KEEP_S)  # short runs teach a little
                self.trim = keep = round(self.trim + share * (self._i - self.trim), 3)
                message += f" Drift correction now {self.trim:+.2f}."
            self.state, self.message = state, message
        self._stop_wheels()
        if keep is not None and self._on_trim:
            try:
                self._on_trim(keep)
            except Exception:
                pass

    def step(self, run):
        """One control step. Returns False when the run is over."""
        with self.lock:
            if run != self._run or self.state not in ACTIVE:
                return False
            state = self.state
        now = self._clock()
        if now - self._started > (MAX_LOOP_RUN_S if self.loop else MAX_RUN_S):
            self._finish(run, "stopped", "Stopped: the run took too long.")
            return False
        if not self._client_alive():
            with self.lock:
                if run == self._run and self.state in ("running", "waiting"):
                    self.state, self.message = "paused", "Paused: the page stopped answering. Press Resume."
            self._stop_wheels()
            return True
        if state == "paused":
            self._prog = (None, float("inf"), now)
            return True

        pose = self._get_pose()
        if not pose or not pose.get("ok"):
            self._finish(run, "error", "Stopped: odometry lost (no wheel encoder data).")
            return False
        x, y, th = pose["x"], pose["y"], pose["theta"]

        with self.lock:
            if run != self._run:
                return False
            pts, i = self.points, self.index
        while True:
            tx, ty = pts[i]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            px, py = pts[i - 1] if i > 0 or self.loop else (0.0, 0.0)
            lx, ly = tx - px, ty - py  # the leg towards this waypoint
            passed = dist < PASS_M and (x - tx) * lx + (y - ty) * ly > 0
            if dist >= REACH_M and not passed:
                break
            i += 1
            self._turning = False
            if i >= len(pts) and self.loop:
                i = 0
                with self.lock:
                    self.laps += 1
                continue
            if i >= len(pts):
                with self.lock:
                    if run == self._run:
                        self.index = i
                self._finish(run, "done", "Route finished.")
                return False
        with self.lock:
            if run == self._run:
                self.index = i

        err = _wrap(math.atan2(dy, dx) - th)  # > 0: the waypoint is to the left
        if self._turning or abs(err) > TURN_START_RAD:
            self._turning = abs(err) > TURN_DONE_RAD

        # HRI encounter: a person ahead may hold the robot still or slow it down.
        cap = None
        if self._gate is not None:
            action, gmsg = self._gate(now, self._turning)
            if action == "pause":
                with self.lock:
                    if run == self._run and self.state in ("running", "waiting"):
                        self.state, self.message = "paused", gmsg or "Paused."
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
                        self.message = "Driving the corridor." if self.loop else "Driving the route."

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
                        self.state, self.message = "waiting", "Obstacle ahead: waiting for the path to clear."
                self._set_wheels(0.0, 0.0)
                self._prog = (None, float("inf"), now)
                self._t_last = None  # waiting is not driving time
                self._log(now, i, x, y, th, err, "wait", 0.0, 0.0)
                return True
        if state == "waiting":
            with self.lock:
                if run == self._run and self.state == "waiting":
                    self.state, self.message = "running", "Driving the route."

        # Stuck: wheels turning but the robot neither turns towards the point (while pivoting; a
        # pivot moves the centre, so distance says nothing then) nor gets closer (while driving).
        # Wheels in the air, slipping, blocked, or a wrong heading sign.
        key = (i, self._turning)
        value, need = (abs(err), STUCK_PROGRESS_RAD) if self._turning else (dist, STUCK_PROGRESS_M)
        wp, best, since = self._prog
        if wp != key or value < best - need:
            self._prog = (key, value, now)
        elif now - since > STUCK_S:
            self._finish(run, "error", f"Stopped: no progress towards point {i + 1} for {STUCK_S:g} s. "
                         "Are the wheels on the floor? (In the air they turn but the robot does not move.)")
            return False

        if self._turning:
            self._t_last = None
            w = _clamp(abs(err) * TURN_GAIN, TURN_MIN, TURN_MAX)
            left, right = (0.0, w) if err > 0 else (w, 0.0)  # pivot on the inner wheel
            self._set_wheels(left, right)
            self._log(now, i, x, y, th, err, "turn", left, right)
            return True
        base = self.speed if cap is None else min(self.speed, cap)
        if not self.loop and i == len(pts) - 1 and dist < SLOW_M:
            base = max(base * SLOW_SHARE, base * dist / SLOW_M)

        # Pure pursuit: aim at a point a little ahead on the leg (previous waypoint -> this one).
        llen = math.hypot(lx, ly)
        if llen > 1e-6:
            ux, uy = lx / llen, ly / llen
            along = _clamp((x - px) * ux + (y - py) * uy, 0.0, llen)
            ahead = min(llen, along + LOOKAHEAD_M)
            ax, ay = px + ux * ahead, py + uy * ahead
            if math.hypot(tx - x, ty - y) < LOOKAHEAD_M:  # close to the waypoint: aim at it
                ax, ay = tx, ty
            aim = _wrap(math.atan2(ay - y, ax - x) - th)
        else:
            aim = err

        # Drift correction: integrate the aiming error while moving and roughly on course.
        dt = 0.0 if self._t_last is None else _clamp(now - self._t_last, 0.0, 0.2)
        self._t_last = now
        self._drive_s += dt
        v_meas = abs(float(pose.get("v") or 0.0))
        if v_meas > 0.03 and abs(aim) < TRIM_LEARN_RAD:
            self._i = _clamp(self._i + TRIM_GAIN * aim * dt, -TRIM_MAX, TRIM_MAX)

        w_meas = float(pose.get("w") or 0.0)
        s = _clamp(STEER_GAIN * aim - STEER_DAMP * w_meas + self._i, -STEER_MAX, STEER_MAX)
        left, right = base * (1 - s), base * (1 + s)
        low = min(left, right)
        if low < WHEEL_MIN:  # keep the inner wheel turning: shift both up, the difference stays
            left, right = left + WHEEL_MIN - low, right + WHEEL_MIN - low
        self._set_wheels(left, right)
        self._log(now, i, x, y, th, aim, "drive", left, right)
        return True

    def _log(self, now, i, x, y, th, err, mode, left, right):
        self.trace.append([round(now - self._started, 2), i, round(x, 3), round(y, 3), round(th, 3),
                           round(err, 3), mode, round(left, 3), round(right, 3), round(self._i, 3)])

    def _loop(self, run):
        period = 1.0 / RATE_HZ
        try:
            while self.step(run):
                self._sleep(period)
        except Exception as exc:  # never leave the wheels turning
            self._finish(run, "error", f"Stopped: {exc}")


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
