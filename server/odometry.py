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
12-20: the IMU samples come with gaps (on the robot at rest up to ~0.1 s between samples, plus delivery
delays up to ~0.1 s; while pivoting it stalls up to ~0.25 s). Each sample is integrated over its own time
step from the IMU's stamps, the rate shared between the samples on both sides of a gap (trapezoid); before,
the arrival gap went to one sample, so a pivot's last fast sample counted for the whole gap after it.
A gap is integrated whole up to GYRO_FRESH_S (after that the encoders carry the heading): with a 0.2 s cap
the rest of a long stall was lost, and the robot turned on past the heading it reported.
12-20 pm: the reported heading is the gyro's alone again. Carrying it on between samples with the encoders
(12-20 am) made it 5x noisier while driving (one wheel's ticks arrive before the other's: +-5 degrees
step to step) and jump 10-30 degrees in a pivot (the driven wheel slips), and the follower steered on that.
"""

import math
import threading
import time
from collections import deque

WHEEL_RADIUS = 0.0318   # m, /data/config/calibrations/kinematics/<robot>.yaml
BASELINE = 0.1          # m, distance between the wheels
STILL_S = 0.4           # no tick for this long: standing still
GYRO_FRESH_S = 0.3      # gyro older than this is not used
SIGN_LEARN_RAD = 0.6    # encoder turning needed before the gyro sign is decided
BIAS_INIT_N = 60        # gyro samples at rest averaged for the first bias estimate
BIAS_INIT_MAX = 0.3     # rad/s: a real bias is smaller; faster is the robot starting to turn
GYRO_STILL_RATE = 0.05  # rad/s: slower than this with the wheels still = bias, not a turn
SIGN_MIN_RATIO = 0.4    # ... with the gyro seeing at least this share of it (else: wheels in the air)
ENC_RATE_S = 0.15       # without the gyro, the encoders' turn rate is taken over this long (one wheel's
                        # tick alone is a spike)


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
        self._gyro_stamp = None             # the IMU's stamp of the last sample (s), if it sends one
        self._rate_prev = 0.0               # last sample's bias-corrected rate (trapezoid)
        self._enc_theta = 0.0               # heading from the encoders alone (counter-clockwise)
        self._w_enc = 0.0                   # encoder turn rate (rad/s), over ENC_RATE_S
        self._enc_hist = deque(maxlen=32)   # (time, encoder heading) for that rate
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

    def on_gyro(self, gz, now=None, stamp=None):
        """Yaw rate (rad/s) from the IMU; stamp: the message's own time (s), when it has one."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if stamp and self._gyro_stamp and stamp > self._gyro_stamp:
                dt = stamp - self._gyro_stamp    # the sample's own time step (bursts do not shift it)
            else:
                dt = 0.0 if self._gyro_t is None else max(0.0, now - self._gyro_t)
            dt = min(GYRO_FRESH_S, dt)           # longer: the encoders carried the heading after that
            self._gyro_stamp = stamp or None
            self._gyro_t = now
            self._gyro_seen = now
            rate = float(gz) - self.gyro_bias
            prev, self._rate_prev = self._rate_prev, rate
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
            dth = 0.5 * (prev + rate) * dt   # trapezoid: a gap is shared by the samples on both sides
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
            self._enc_rate(now)
            return
        self._last_motion = now
        d = (dl + dr) / 2
        dth_enc = (dr - dl) / self.baseline
        self._enc_theta += dth_enc
        self._enc_rate(now)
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

    def _enc_rate(self, now):
        h = self._enc_hist
        h.append((now, self._enc_theta))
        while len(h) > 2 and now - h[1][0] >= ENC_RATE_S:
            h.popleft()
        if now - h[0][0] >= 0.05:
            self._w_enc = (self._enc_theta - h[0][1]) / (now - h[0][0])

    def _decay(self, now):
        if now - self._last_motion > STILL_S:
            self._v = self._w = self._w_enc = 0.0
        self._t_step = now

    # -- output -------------------------------------------------------------------------------
    def state(self, now=None):   # now: kept for callers (the reading no longer depends on it)
        with self.lock:
            fresh = self._ticks["left"] is not None and self._ticks["right"] is not None
            gyro = getattr(self, "source", None) == "gyro" and fresh
            # turn rate: the gyro's own reading while it is in use (also between samples: after a pivot
            # its last, still fast reading keeps the follower settling, which is the safe side); without
            # it the encoders' over ENC_RATE_S (one wheel's step alone is a spike)
            w = self._gyro_rate if gyro else self._w_enc
            return {
                "ok": fresh,
                "x": round(self.x, 4),
                "y": round(self.y, 4),
                "theta": round(self.theta, 4),
                "v": round(self._v, 3),
                "w": round(w, 3),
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
