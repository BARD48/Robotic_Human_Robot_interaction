"""ROS-free odometry for the Duckiebot: wheel encoder ticks + IMU gyro -> pose (x, y, heading).

Frame: metres on the floor, the robot starts at (0, 0) facing +y ("up" on the map); heading is
in radians, counter-clockwise from +x, so the start heading is pi/2.

Distance comes from the encoders (135 ticks per wheel turn on the DB21M; the encoder node signs
the ticks with the commanded direction). Heading comes from the gyro while it is fresh, because
wheels slip most when turning; the encoders' heading is the fallback. The gyro's bias is learned
while the wheels stand still, and the heading is frozen then, so the pose does not drift at rest.
While the wheels move, every gyro sample turns the heading (not only when a tick arrives).
The gyro's sign (how the IMU is mounted) is learned from the first real turns: only turns where the
gyro also sees the body rotate count, so spinning the wheels in the air (or slipping) teaches nothing.
"""

import math
import threading
import time

WHEEL_RADIUS = 0.0318   # m, /data/config/calibrations/kinematics/<robot>.yaml
BASELINE = 0.1          # m, distance between the wheels
STILL_S = 0.4           # no tick for this long: standing still
GYRO_FRESH_S = 0.3      # gyro older than this is not used
SIGN_LEARN_RAD = 0.6    # encoder turning needed before the gyro sign is decided
BIAS_INIT_N = 60        # gyro samples at rest averaged for the first bias estimate
BIAS_INIT_MAX = 0.3     # rad/s: a real bias is smaller; faster is the robot starting to turn
GYRO_STILL_RATE = 0.05  # rad/s: slower than this with the wheels still = bias, not a turn
SIGN_MIN_RATIO = 0.4    # ... with the gyro seeing at least this share of it (else: wheels in the air)


class Odometry:
    def __init__(self, radius=WHEEL_RADIUS, baseline=BASELINE, gyro_sign=None, use_gyro=True):
        self.lock = threading.Lock()
        self.radius = float(radius)
        self.baseline = float(baseline)
        self.use_gyro = use_gyro
        self.gyro_sign = gyro_sign          # None: learn it; +1/-1: fixed
        self._sign_votes = 0.0
        self._sign_turn = 0.0
        self._sign_gyro = 0.0
        self.gyro_bias = 0.0
        self._bias_n = 0                    # samples averaged into the first bias estimate
        self._ticks = {"left": None, "right": None}
        self._prev = {"left": None, "right": None}
        self._last_motion = float("-inf")  # start standing still
        self._gyro_theta = 0.0              # integrated, bias-corrected, unsigned gyro heading
        self._gyro_used = 0.0
        self._gyro_t = None
        self._gyro_seen = 0.0
        self._gyro_rate = 0.0               # signed, bias-corrected yaw rate (rad/s), smoothed
        self._v = 0.0
        self._w = 0.0
        self._t_step = None
        self.reset()

    def reset(self):
        with self.lock:
            self.x = 0.0
            self.y = 0.0
            self.theta = math.pi / 2
            self.distance = 0.0
            self._gyro_used = self._gyro_theta
            self._prev = dict(self._ticks)

    # -- inputs -------------------------------------------------------------------------------
    def on_ticks(self, side, ticks, resolution=135, now=None):
        """One encoder message for side 'left' or 'right' (cumulative signed ticks)."""
        now = time.monotonic() if now is None else now
        with self.lock:
            self._ticks[side] = (int(ticks), int(resolution) or 135)
            if self._prev[side] is None:
                self._prev[side] = self._ticks[side]
            self._step(now)

    def on_gyro(self, gz, now=None):
        """Yaw rate (rad/s) from the IMU."""
        now = time.monotonic() if now is None else now
        with self.lock:
            dt = 0.0 if self._gyro_t is None else min(0.2, max(0.0, now - self._gyro_t))
            self._gyro_t = now
            self._gyro_seen = now
            rate = float(gz) - self.gyro_bias
            if self.gyro_sign is not None:
                self._gyro_rate = 0.6 * self._gyro_rate + 0.4 * self.gyro_sign * rate
            still = now - self._last_motion > STILL_S
            if still and self._bias_n < BIAS_INIT_N and abs(rate) < BIAS_INIT_MAX:  # first estimate: plain average
                self._bias_n += 1
                self.gyro_bias += (float(gz) - self.gyro_bias) / self._bias_n
                self._gyro_used = self._gyro_theta
                return
            if still and abs(rate) < GYRO_STILL_RATE:
                self.gyro_bias = 0.98 * self.gyro_bias + 0.02 * float(gz)  # learn bias at rest
                self._gyro_used = self._gyro_theta  # wheels still: the robot is not turning
                return
            # moving, or turning before the first encoder tick of a move (that is not bias)
            dth = rate * dt
            self._gyro_theta += dth
            if self.use_gyro and self.gyro_sign is not None:
                self.theta = (self.theta + self.gyro_sign * dth + math.pi) % (2 * math.pi) - math.pi

    # -- integration --------------------------------------------------------------------------
    def _step(self, now):
        if self._ticks["left"] is None or self._ticks["right"] is None:
            return
        if self._prev["left"] is None or self._prev["right"] is None:
            self._prev = dict(self._ticks)
            return
        per_tick = {s: 2 * math.pi * self.radius / self._ticks[s][1] for s in ("left", "right")}
        dl = (self._ticks["left"][0] - self._prev["left"][0]) * per_tick["left"]
        dr = (self._ticks["right"][0] - self._prev["right"][0]) * per_tick["right"]
        self._prev = dict(self._ticks)
        if dl == 0.0 and dr == 0.0:
            self._decay(now)
            return
        self._last_motion = now
        d = (dl + dr) / 2
        dth_enc = (dr - dl) / self.baseline
        dth_gyro_raw = self._gyro_theta - self._gyro_used
        self._gyro_used = self._gyro_theta
        if self.gyro_sign is None and self.use_gyro:
            self._sign_votes += dth_enc * dth_gyro_raw
            self._sign_turn += abs(dth_enc)
            self._sign_gyro += abs(dth_gyro_raw)
            if self._sign_turn >= SIGN_LEARN_RAD:
                if self._sign_gyro >= SIGN_MIN_RATIO * self._sign_turn and self._sign_votes != 0.0:
                    self.gyro_sign = 1.0 if self._sign_votes > 0 else -1.0
                else:  # the body hardly turned (wheels in the air, slipping): start over
                    self._sign_votes = self._sign_turn = self._sign_gyro = 0.0
        gyro_ok = self.use_gyro and self.gyro_sign is not None and now - self._gyro_seen < GYRO_FRESH_S
        # With the gyro, on_gyro has already turned the heading; else the encoders turn it here.
        dth = self.gyro_sign * dth_gyro_raw if gyro_ok else dth_enc
        if not gyro_ok:
            self.theta = (self.theta + dth_enc + math.pi) % (2 * math.pi) - math.pi
        mid = self.theta - dth / 2
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.distance += abs(d)
        self.source = "gyro" if gyro_ok else "encoders"
        if self._t_step is not None and now > self._t_step:
            dt = now - self._t_step
            self._v = 0.7 * self._v + 0.3 * (d / dt)
            self._w = 0.7 * self._w + 0.3 * (dth / dt)
        self._t_step = now

    def _decay(self, now):
        if now - self._last_motion > STILL_S:
            self._v = self._w = 0.0
        self._t_step = now

    # -- output -------------------------------------------------------------------------------
    def state(self):
        with self.lock:
            fresh = self._ticks["left"] is not None and self._ticks["right"] is not None
            return {
                "ok": fresh,
                "x": round(self.x, 4),
                "y": round(self.y, 4),
                "theta": round(self.theta, 4),
                "v": round(self._v, 3),
                # turn rate: the gyro's own reading when it is in use (encoder steps make spikes)
                "w": round(self._gyro_rate if getattr(self, "source", None) == "gyro" and fresh else self._w, 3),
                "distance": round(self.distance, 3),
                "source": getattr(self, "source", "encoders") if fresh else None,
                "gyro": self._gyro_t is not None,
                "gyro_sign": self.gyro_sign,
                "raw": {  # for diagnosis: cumulative encoder ticks and the integrated raw gyro angle
                    "left": self._ticks["left"][0] if self._ticks["left"] else None,
                    "right": self._ticks["right"][0] if self._ticks["right"] else None,
                    "gyro": round(self._gyro_theta, 4),
                },
            }
