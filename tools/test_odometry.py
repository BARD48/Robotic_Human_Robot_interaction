"""Odometry with a gappy IMU, and the corridor driven on it, without the robot.

    python tools/test_odometry.py
Prints PASS/FAIL per check; exit code 1 on any failure.

12-20 on the robot (rostopic, at rest): IMU 30 Hz with missed samples (gaps up to ~0.1 s) and delivery
delays up to ~0.1 s (more under load), header stamps true; encoders 30 Hz per wheel, steady; gyro bias
-0.0192 rad/s, noise 0.0018 rad/s. The last route trace showed the heading frozen for up to 0.2 s, then
jumping, and the follower steering on a pivot's stale turn rate.
"""

import heapq
import math
import os
import random
import statistics
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "server"))

import odometry as od  # noqa: E402
import route_follow as rf  # noqa: E402

RESULTS = []
PER_TICK = 2 * math.pi * od.WHEEL_RADIUS / 135


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail and not ok else ""))


def pivot_with_stall(use_stamps):
    """Pivot left at 1 rad/s for 0.5 s on the right wheel, then stand. The IMU's delivery stalls from 0.40 s
    to 0.65 s: the samples of that time arrive together at 0.65 s. -> heading turned (rad)."""
    o = od.Odometry(gyro_sign=1.0)
    o.on_ticks("left", 0, 135, now=-1.0)
    o.on_ticks("right", 0, 135, now=-1.0)
    for k in range(60):                      # bias learned at rest first (none here)
        o.on_gyro(0.0, now=-2.0 + k / 30, stamp=100.0 - 2.0 + k / 30)
    start = o.state(now=0.0)["theta"]
    queue = []
    right = 0.0
    for k in range(45):
        t = k / 30
        turning = k < 15                     # 15 samples at 1 rad/s: 0.5 rad
        if turning:
            right += 1.0 * o.baseline * (1 / 30)
        o.on_ticks("left", 0, 135, now=t)
        o.on_ticks("right", int(right / PER_TICK), 135, now=t)
        arrival = 0.65 if 0.40 <= t < 0.65 else t
        heapq.heappush(queue, (arrival, k, t, 1.0 if turning else 0.0))
        while queue and queue[0][0] <= t + 1e-9:
            _a, _k, ts, gz = heapq.heappop(queue)
            o.on_gyro(gz, now=t, stamp=(100.0 + ts) if use_stamps else None)
    return rf._wrap(o.state(now=t)["theta"] - start)


turned = pivot_with_stall(True)
check("IMU stall over a pivot's end: integrated by the IMU's stamps, the heading is right (0.50 rad)",
      abs(turned - 0.5) < 0.02, round(turned, 3))
turned_arrival = pivot_with_stall(False)
check("... (by arrival times, as before 12-20, the pivot's last sample took the stall: off by > 0.05 rad)",
      abs(turned_arrival - 0.5) > 0.05, round(turned_arrival, 3))


def long_stall(gap):
    """Pivot at 1 rad/s for 1.5 s (wheels and gyro), the gyro silent from 0.6 s for gap seconds (the IMU
    stalls like this mid-pivot, 12-20 pm trace). -> heading turned when the pivot is over (rad)."""
    o = od.Odometry(gyro_sign=1.0)
    o.on_ticks("left", 0, 135, now=-1.0)
    o.on_ticks("right", 0, 135, now=-1.0)
    for k in range(60):
        o.on_gyro(0.0, now=-2.0 + k / 30, stamp=100.0 - 2.0 + k / 30)
    th0 = o.state()["theta"]
    right, t, jitter, last = 0.0, 0.0, 0.0, None
    while t <= 1.5 + 1e-9:
        right += 1.0 * o.baseline * (1 / 30)
        o.on_ticks("left", 0, 135, now=t)
        o.on_ticks("right", int(right / PER_TICK), 135, now=t)
        if not 0.6 < t < 0.6 + gap:
            o.on_gyro(1.0, now=t, stamp=100.0 + t)
        t = round(t + 1 / 30, 6)
    return rf._wrap(o.state()["theta"] - th0)


turned = long_stall(0.27)
check("IMU stall of 0.27 s mid-pivot: integrated whole by the stamps (1.50 rad; a 0.2 s cap lost ~0.07)",
      abs(turned - 1.5) < 0.04, round(turned, 3))

# 12-20 pm: the reported heading is the gyro's alone: driving straight with one wheel's ticks arriving
# before the other's, it does not jitter (the encoder bridge made +-5 degrees step to step on the robot)
o = od.Odometry(gyro_sign=1.0)
o.on_ticks("left", 0, 135, now=-1.0)
o.on_ticks("right", 0, 135, now=-1.0)
for k in range(60):
    o.on_gyro(0.0, now=-2.0 + k / 30, stamp=100.0 - 2.0 + k / 30)
seen, dist = [], 0.0
for k in range(60):
    t = k / 30
    dist += 0.25 / 30
    o.on_ticks("left", int(dist / PER_TICK), 135, now=t)
    seen.append(o.state(now=t + 0.002)["theta"])
    o.on_gyro(0.0, now=t + 0.005, stamp=100.0 + t)
    o.on_ticks("right", int(dist / PER_TICK), 135, now=t + 0.012)
    seen.append(o.state(now=t + 0.014)["theta"])
check("driving straight: the heading does not jump with one wheel's ticks (gyro alone)",
      max(seen) - min(seen) < 0.005, round(max(seen) - min(seen), 4))

# driving straight, the two wheels' ticks arriving at different moments: no spikes in the encoder turn rate
o = od.Odometry(gyro_sign=1.0)
o.on_ticks("left", 0, 135, now=-1.0)
o.on_ticks("right", 0, 135, now=-1.0)
worst, dist = 0.0, 0.0
for k in range(90):
    t = k / 30
    dist += 0.16 / 30
    o.on_ticks("left", int(dist / PER_TICK), 135, now=t)
    o.on_ticks("right", int(dist / PER_TICK), 135, now=t + 0.012)
    if k > 10:
        worst = max(worst, abs(o._w_enc))
check("encoder turn rate (no gyro) while driving straight stays small (no one-wheel tick spikes)", worst < 0.15, round(worst, 3))


# ---- the corridor on the real Odometry with a gappy IMU (floor fitted to the 12-20 trace) ----
def corridor(seed, seconds=90, L=1.3, trim=0.0, pull=0.07, stall_max=0.2, stall_p=0.04, miss_p=0.04):
    rng = random.Random(seed)
    true = {"x": 0.0, "y": 0.0, "th": math.pi / 2, "w": 0.0}
    wheel = {"left": 0.0, "right": 0.0}
    cmd, act = [0.0, 0.0], [0.0, 0.0]
    o = od.Odometry(gyro_sign=1.0)
    kept, clock = [], {"t": 0.0}
    bias = -0.0192

    def physics(dt):
        a = dt / (0.06 + dt)
        act[0] += a * (cmd[0] - act[0])
        act[1] += a * (cmd[1] - act[1])
        if (cmd[0] == 0.0) != (cmd[1] == 0.0) or (cmd == [0.0, 0.0] and max(act) > 0.3 and min(act) < 0.05):
            outer = max(act)
            turning = not (outer < 0.42 or rng.random() < 0.15 * dt / 0.05)
            w_abs = min(1.4, 5.0 * (outer - 0.42)) if turning else 0.0
            w = w_abs if act[1] > act[0] else -w_abs
            v = w_abs * 0.06
            wheel["right" if w > 0 else "left"] += w_abs * 0.1 * 1.15 * dt
        else:
            v = 0.55 * (act[0] + act[1]) / 2
            e = act[1] - act[0] - pull
            if abs(e) < 0.03:
                e = 0.0 if rng.random() < 0.7 else e
            else:
                e -= math.copysign(0.03, e)
            w = max(-0.55, min(0.55, 1.1 * e + rng.gauss(0, 0.03))) if v > 0.02 else 0.0
            wheel["left"] += (v - w * 0.05) * dt
            wheel["right"] += (v + w * 0.05) * dt
        true["th"] = rf._wrap(true["th"] + w * dt)
        true["x"] += v * math.cos(true["th"]) * dt
        true["y"] += v * math.sin(true["th"]) * dt
        true["w"] = w

    def reset():
        o.reset()
        true.update(x=0.0, y=0.0, th=math.pi / 2)

    def set_wheels(left, right):
        cmd[0], cmd[1] = left, right

    def stop():
        cmd[0] = cmd[1] = 0.0

    f = rf.RouteFollower(lambda: o.state(now=clock["t"]), reset, set_wheels, stop, lambda: None, lambda: True,
                         clock=lambda: clock["t"], sleep=lambda s: None, trim=trim, on_trim=kept.append)
    o.on_ticks("left", 0, 135, now=-3.0)
    o.on_ticks("right", 0, 135, now=-3.0)
    for k in range(90):     # the server runs long before a drive: the bias is learned at rest
        o.on_gyro(bias + rng.gauss(0, 0.0018), now=-3.0 + k / 30, stamp=7.0 + k / 30)
    r = f.start([[0.0, L], [0.0, 0.0]], 0.3, background=False, loop=True)
    DT = 0.005
    t_ctrl = t_tick = t_gyro = 0.0
    deliver, stall_until, acc = [], 0.0, [0.0, 0.0]
    offs, alive = [], True
    while clock["t"] < seconds and alive:
        t = clock["t"]
        if t >= t_tick - 1e-9:
            t_tick += 1 / 30
            o.on_ticks("left", int(wheel["left"] / PER_TICK), 135, now=t)
            o.on_ticks("right", int(wheel["right"] / PER_TICK), 135, now=t + 0.004)
        if t >= t_gyro - 1e-9:
            t_gyro += 1 / 30
            if rng.random() >= miss_p:
                if t >= stall_until and rng.random() < stall_p * 0.5:
                    stall_until = t + rng.uniform(0.04, stall_max)
                w_avg = acc[0] / acc[1] if acc[1] > 0 else true["w"]   # the IMU's filter averages
                heapq.heappush(deliver, (max(t + 0.008, stall_until), t, w_avg + bias + rng.gauss(0, 0.0018)))
            acc[0] = acc[1] = 0.0
        while deliver and deliver[0][0] <= t + 1e-9:
            _a, ts, gz = heapq.heappop(deliver)
            o.on_gyro(gz, now=t, stamp=10.0 + ts)
        if t >= t_ctrl - 1e-9:
            t_ctrl += 1 / rf.RATE_HZ
            alive = f.step(r) and f.status()["state"] == "running"
            along = true["y"] if f.index == 0 else L - true["y"]
            if not f._turning and f.laps >= 1 and 0.45 < along < L - rf.END_RAMP_M and cmd != [0.0, 0.0]:
                offs.append(abs(true["x"]))   # 12-20 pm: both legs on the drawn line (middle of the leg)
        physics(DT)
        acc[0] += true["w"] * DT
        acc[1] += DT
        clock["t"] = round(t + DT, 6)
    laps_seen = len(kept)
    f.stop()
    return f, offs, kept, laps_seen


for seed, kw, name in ((1, {"seconds": 130}, "12-20 floor and IMU"),
                       (2, {"stall_max": 0.3, "stall_p": 0.08, "seconds": 130}, "IMU stalls up to 0.3 s"),
                       (3, {"pull": 0.12, "seconds": 150}, "a strong pull to the right (learned from 0)")):
    f, offs, kept, laps_kept = corridor(seed, **kw)
    late, worst = statistics.mean(offs[len(offs) * 2 // 3:]), max(offs)
    check(f"corridor, {name}: the TRUE path stays on its line (last third mean < 2.5 cm, max < 9 cm)",
          f.status()["laps"] >= 4 and late < 0.025 and worst < 0.09,
          (f.status()["laps"], round(late * 100, 1), round(worst * 100, 1)))
    check(f"corridor, {name}: the drift correction is kept during the loop and at STOP",
          laps_kept >= 1 and kept and abs(kept[-1] - f.trim) <= rf.TRIM_SAVE_STEP + 1e-9
          and (f.trim > 0.03 or kw.get("pull", 0.07) < 0.1),   # 12-20 pm: at 0.07 the line holds with ~no trim
          (laps_kept, kept[-3:], f.trim))

f1, offs1, kept1, _ = corridor(4, pull=0.12, seconds=60)
f2, offs2, kept2, _ = corridor(5, pull=0.12, seconds=60, trim=f1.trim)
early = lambda offs: statistics.mean(offs[:max(1, len(offs) // 3)])  # noqa: E731
check("the next run starts with the kept correction: its first laps are closer to the line",
      early(offs2) < early(offs1), (round(early(offs1) * 100, 1), round(early(offs2) * 100, 1)))

print()
print(f"{sum(RESULTS)} PASS / {len(RESULTS) - sum(RESULTS)} FAIL")
sys.exit(0 if all(RESULTS) else 1)
