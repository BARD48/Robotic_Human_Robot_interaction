"""Autonomous drive without the robot: U-turns on a crude floor model, the endless loop, and the slow
approach to a face that is not recognized yet.

    python tools/test_route_turns.py
Prints PASS/FAIL per check; exit code 1 on any failure.

Floor model (from the 12-19 trace on the robot): the left wheel is weak and cannot drive backwards, a pivot
stalls below an outer-wheel command of ~0.47 and sticks now and then (stick-slip). The old follower stalled
half-way through the first U-turn there and ended the run ("ilerleyemedi").
"""

import math
import os
import random
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "server"))

import encounter as en  # noqa: E402
import motion_est as me  # noqa: E402
import route_follow as rf  # noqa: E402
import yield_policy as yp  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail and not ok else ""))


# ---- route follower on the floor model ----
def drive(points, loop, seconds, seed=1, stall_at=0.47, start_th=math.pi / 2):
    rng = random.Random(seed)
    pose = {"x": 0.0, "y": 0.0, "th": start_th, "v": 0.0, "w": 0.0}
    cmd = [0.0, 0.0]
    clock = [0.0]

    def eff(c, weak):
        dead, gain = (0.25, 0.5) if weak else (0.12, 1.0)
        return 0.0 if c < dead else (c - dead) * gain + 0.05

    def physics(dt):
        left, right = cmd
        el, er = eff(left, True), eff(right, False)
        if (left == 0.0) != (right == 0.0):                     # a pivot
            if max(left, right) < stall_at or rng.random() < 0.15:  # too weak a push, or stick-slip
                el = er = 0.0
        v, w = 0.6 * (el + er) / 2, 0.6 * (er - el) / 0.1
        pose["th"] = rf._wrap(pose["th"] + w * dt)
        pose["x"] += v * math.cos(pose["th"]) * dt
        pose["y"] += v * math.sin(pose["th"]) * dt
        pose["v"], pose["w"] = v, w

    def set_wheels(left, right):
        cmd[0], cmd[1] = left, right

    def stop():
        cmd[0] = cmd[1] = 0.0

    f = rf.RouteFollower(lambda: dict(pose, ok=True, theta=pose["th"]),
                         lambda: pose.update(x=0.0, y=0.0, th=start_th), set_wheels, stop, lambda: None,
                         lambda: True, clock=lambda: clock[0], sleep=lambda s: None)
    run = f.start(points, 0.3, background=False, loop=loop)
    dt = 1.0 / rf.RATE_HZ
    out = {"flips": 0, "reverse": False, "max_cmd": 0.0, "dirs": []}
    last = 0
    while clock[0] < seconds:
        alive = f.step(run)
        if min(cmd) < 0:
            out["reverse"] = True
        if f._turning:
            if last and f._turn_dir != last:
                out["flips"] += 1
            if f._turn_dir != last:
                out["dirs"].append(f._turn_dir)
            last = f._turn_dir
            out["max_cmd"] = max(out["max_cmd"], *cmd)
        else:
            last = 0
        if not alive or f.status()["state"] == "paused":
            break
        physics(dt)
        clock[0] = round(clock[0] + dt, 6)
    out["status"] = f.status()
    out["f"] = f
    return out


for seed in (1, 2, 3):
    r = drive([[0.0, 1.0], [0.0, 0.0]], True, 120, seed=seed)
    s = r["status"]
    check(f"corridor 1 m keeps going for 120 s (seed {seed})", s["state"] == "running" and s["laps"] >= 3,
          (s["state"], s["laps"], s["message"]))
    check(f"U-turns never flip direction (seed {seed})", r["flips"] == 0, r["flips"])
    check(f"U-turns go left, right wheel pushes (seed {seed})", set(r["dirs"]) == {1}, r["dirs"])
    check(f"no wheel ever driven backwards (seed {seed})", not r["reverse"])

r = drive([[0.0, 1.0], [0.0, 0.0]], True, 120, seed=4, stall_at=0.60)
check("floor needing 0.60 to pivot: the push grows and the run goes on",
      r["status"]["state"] == "running" and r["status"]["laps"] >= 2 and r["max_cmd"] > 0.6,
      (r["status"]["state"], r["status"]["laps"], r["max_cmd"]))
check("push never above TURN_CMD_MAX", r["max_cmd"] <= rf.TURN_CMD_MAX + 1e-9, r["max_cmd"])

r = drive([[0.5, 0.5], [0.5, -0.3], [0.0, 0.0]], True, 120, seed=5)
check("saved route loops until STOP", r["status"]["state"] == "running" and r["status"]["laps"] >= 2,
      (r["status"]["state"], r["status"]["laps"]))
check("saved route loop says so", r["status"]["message"] == "Rotayı STOP'a kadar tekrar sürüyor.", r["status"]["message"])

for x_back, name in ((0.002, "a hair left of straight back"), (-0.002, "a hair right of straight back")):
    r = drive([[0.0, 1.0], [x_back, 0.0]], True, 30, seed=6)
    check(f"U-turn to a point {name}: turns left, completes", r["dirs"][:1] == [1] and r["status"]["laps"] >= 1,
          (r["dirs"][:3], r["status"]["laps"]))

r = drive([[0.0, 1.0], [0.0, 0.0]], True, 60, seed=7, stall_at=5.0)
check("cannot turn at all: paused (Takıldı), not ended", r["status"]["state"] == "paused"
      and r["status"]["message"].startswith("Takıldı"), (r["status"]["state"], r["status"]["message"]))
check("... and Otonoma Al (resume) goes on", r["f"].resume() and r["f"].status()["state"] == "running")
check("loop runs may last 4 hours", rf.MAX_LOOP_RUN_S >= 4 * 3600, rf.MAX_LOOP_RUN_S)


# ---- the same follower on a floor model fitted to the 12-19 evening robot trace ----
def drive_real(seed, seconds=120, L=1.3, delay_steps=1, lag=0.04, pivot_r=0.06, bias=0.03, pts=None, on_trim=None):
    """Fitted to the 12-19 evening trace: pivot at 0.62 ~ 1 rad/s with stick-slip, 2-5 degrees on after
    the stop, a U-turn moves the robot 0.10-0.14 m to its left (pivot_r = half of it); driving 0.3 ~
    0.165 m/s and steering weak: ~1 rad/s per unit of command difference, never above 0.55 rad/s.
    Returns (status, pivots, CW pivots, offsets from each leg's own line in m, follower)."""
    from collections import deque
    rng = random.Random(seed)
    pose = {"x": 0.0, "y": 0.0, "th": math.pi / 2, "v": 0.0, "w": 0.0}
    hist = deque([dict(pose)] * (delay_steps + 1), maxlen=delay_steps + 1)
    cmd, act, clock = [0.0, 0.0], [0.0, 0.0], [0.0]

    def physics(dt):
        a = dt / (lag + dt)
        act[0] += a * (cmd[0] - act[0])
        act[1] += a * (cmd[1] - act[1])
        if (cmd[0] == 0.0) != (cmd[1] == 0.0) or (cmd == [0.0, 0.0] and max(act) > 0.3 and min(act) < 0.05):
            outer = max(act)
            w_abs = 0.0 if (outer < 0.42 or rng.random() < 0.15) else min(1.4, 5.0 * (outer - 0.42))
            w = w_abs if act[1] > act[0] else -w_abs
            v = w_abs * pivot_r
        else:
            v = 0.55 * (act[0] + act[1]) / 2
            w = max(-0.55, min(0.55, act[1] - act[0] - bias)) if v > 0.02 else 0.0
        pose["th"] = rf._wrap(pose["th"] + w * dt)
        pose["x"] += v * math.cos(pose["th"]) * dt
        pose["y"] += v * math.sin(pose["th"]) * dt
        pose["v"], pose["w"] = v, w
        hist.append(dict(pose))

    def reset():
        pose.update(x=0.0, y=0.0, th=math.pi / 2)
        hist.clear()
        hist.extend(dict(pose) for _ in range(delay_steps + 1))

    def set_wheels(left, right):
        cmd[0], cmd[1] = left, right

    def stop():
        cmd[0] = cmd[1] = 0.0

    f = rf.RouteFollower(lambda: dict(hist[0], ok=True, theta=hist[0]["th"]), reset, set_wheels, stop, lambda: None,
                         lambda: True, clock=lambda: clock[0], sleep=lambda s: None, on_trim=on_trim)
    run = f.start(pts or [[0.0, L], [0.0, 0.0]], 0.3, background=False, loop=True)
    dt = 1.0 / rf.RATE_HZ
    pivots = cw = 0
    was, offs = False, []
    while clock[0] < seconds:
        if not f.step(run) or f.status()["state"] != "running":
            break
        if f._turning and not was:
            pivots += 1
            cw += f._turn_dir < 0
        was = f._turning
        along = pose["y"] if f.index == 0 else L - pose["y"]
        if pts is None and not f._turning and 0.45 < along < L - rf.END_RAMP_M and f.laps >= 1:
            offs.append(abs(pose["x"]))   # 12-20 pm: both legs on the drawn line (after the merge, before the ramp)
        physics(dt)
        clock[0] = round(clock[0] + dt, 6)
    return f.status(), pivots, cw, offs, f


for name, kw in (("U-turn moves it 10 cm", dict(pivot_r=0.05)), ("12 cm", dict(pivot_r=0.06)),
                 ("14 cm", dict(pivot_r=0.07)), ("slow sensors and motors", dict(lag=0.12, delay_steps=2)),
                 ("drifting the other way", dict(bias=-0.03))):
    st, pivots, cw, offs, f = drive_real(1, **kw)
    laps = st["laps"]
    mean = sum(offs) / len(offs)
    p90 = sorted(offs)[int(0.9 * len(offs))]
    check(f"fitted floor, {name}: one pivot per U-turn", st["state"] == "running" and laps >= 4
          and pivots <= 2 * laps + 2, (st["state"], laps, pivots))
    check(f"fitted floor, {name}: never pivots right on the weak left wheel", cw == 0, cw)
    check(f"fitted floor, {name}: there and back on the drawn line, mid-leg (mean < 2 cm, 90% < 3 cm)",
          mean < 0.02 and p90 < 0.03, (round(mean * 100, 1), round(p90 * 100, 1)))

st, pivots, cw, offs, f = drive_real(1)
check("corridor: a leg's end moves half a pivot's shift right of the drawn line", abs(f._side - rf.PIVOT_SHIFT_M / 2) < 1e-9,
      f._side)
check("U-turn routes only: a square loop keeps to its drawn lines",
      rf._u_turns_only([[0, 1], [1, 1], [1, 0], [0, 0]], True) is False
      and rf._u_turns_only([[0, 1.3], [0, 0]], True) and rf._u_turns_only([[0, 1.3], [0, 0]], False) is False)
st, pivots, cw, offs, f = drive_real(1, pts=[[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]], seconds=60)
check("square loop: no side shift, still drives", f._side == 0.0 and st["state"] == "running" and st["laps"] >= 1,
      (f._side, st["state"], st["laps"]))


# ---- 12-20: wait for the heading to stand after a pivot, no learning right after, loops keep the trim ----
def follower_on(pose, **kw):
    clock = [0.0]
    f = rf.RouteFollower(lambda: dict(pose), lambda: None, lambda left, right: None, lambda: None, lambda: None,
                         lambda: True, clock=lambda: clock[0], sleep=lambda s: None, **kw)
    return f, clock


def settle_modes(moving_steps):
    """Just after a pivot the heading still moves 1 degree a step for moving_steps steps. -> [(t, mode)]"""
    pose = {"ok": True, "x": 0.0, "y": 0.0, "theta": math.pi / 2 - math.radians(moving_steps), "v": 0.0, "w": 0.0}
    f, clock = follower_on(pose)
    run = f.start([[0.0, 1.0]], 0.3, background=False)
    f._settle_until, f._settle_max = rf.TURN_SETTLE_S, rf.TURN_SETTLE_MAX_S
    f._settle_th, f._settle_n = pose["theta"], 0
    out = []
    for k in range(14):
        clock[0] = round(k * 0.05, 6)
        if k <= moving_steps:
            pose["theta"] = math.pi / 2 - math.radians(moving_steps - k)
            pose["w"] = math.radians(1) / 0.05 if k < moving_steps else 0.0
        f.step(run)
        out.append((clock[0], f.trace[-1][6]))
    return out


m = settle_modes(6)
first_drive = next(t for t, mode in m if mode == "drive")
check("after a pivot: waits while the heading still moves, drives two still steps later",
      all(mode == "settle" for t, mode in m if t < 0.35) and abs(first_drive - 0.40) < 1e-6, m[:10])
m = settle_modes(20)
first_drive = next(t for t, mode in m if mode == "drive")
check("... but never longer than TURN_SETTLE_MAX_S", abs(first_drive - rf.TURN_SETTLE_MAX_S) < 1e-6, first_drive)
m = settle_modes(0)
first_drive = next(t for t, mode in m if mode == "drive")
check("... and a heading that stands drives after TURN_SETTLE_S as before", first_drive <= rf.TURN_SETTLE_S + 0.05 + 1e-6,
      first_drive)

pose = {"ok": True, "x": 0.0, "y": 0.0, "theta": math.pi / 2 - math.radians(3), "v": 0.16, "w": 0.0}
f, clock = follower_on(pose)
run = f.start([[0.0, 2.0]], 0.3, background=False)
seen = {}
for k in range(21):
    clock[0] = round(k * 0.05, 6)
    f.step(run)
    seen[clock[0]] = f._i
check("no drift learning in the first TRIM_HOLDOFF_S of driving, learning after",
      seen[0.55] == 0.0 and seen[1.0] > 0.0, (seen[0.55], seen[1.0]))

kept = []
st, pivots, cw, offs, f = drive_real(1, bias=0.06, on_trim=kept.append, seconds=60)
laps_kept = len(kept)
f.stop()
check("corridor (endless loop): the drift correction is written during the loop and kept at STOP (12-20 robot: 0.0)",
      laps_kept >= 1 and f.trim > 0.02 and abs(kept[-1] - f.trim) <= rf.TRIM_SAVE_STEP + 1e-9,
      (laps_kept, kept[-3:], f.trim))
kept = []
st, pivots, cw, offs, f = drive_real(1, bias=0.06, on_trim=kept.append, seconds=0.6)
f.stop()
check("... a run with under 1 s of driving keeps nothing", kept == [] and f.trim == 0.0, (kept, f.trim))


def face_at(d, ident=None, cx=0.5):
    h = me.size_of_dist(d)
    f = {"x": cx - h * 0.4, "y": 0.3, "w": h * 0.8, "h": h}
    if ident:
        f["id"] = ident
    return f


class World:
    def __init__(self):
        self.t, self.faces, self.face_t, self.travel = 0.0, [], None, 0.0


def manager(world, tmp_name):
    import tempfile
    me.RANGER.__init__()
    book = yp.YieldBook(os.path.join(tempfile.mkdtemp(prefix=tmp_name), "y.json"))
    return en.EncounterManager(book, get_faces=lambda: (world.faces, None if world.face_t is None else world.t - world.face_t),
                               get_tof=lambda: None, get_travel=lambda: world.travel, clock=lambda: world.t)


def approach_run(person_d0, walk_v=0.0, ident_below=None, ident_always=None, seconds=12.0):
    """Robot drives at 0.3 m/s (0.25 while 'slow'); a person stands (or walks in at walk_v). Returns the
    distance at which the encounter started, and the gate actions seen before that."""
    w = World()
    m = manager(w, "approach-")
    robot, person, acts, started_at = 0.0, person_d0, [], None
    next_face = 0.0
    while w.t < seconds:
        d = person - robot
        if w.t >= next_face:
            next_face += 0.25
            ident = ident_always or (ident_below and d <= ident_below and "P") or None
            w.faces, w.face_t = [face_at(d, ident)], w.t
        act = m.gate(now=w.t)[0]
        if m.state != "idle":
            started_at = d
            break
        acts.append(act)
        v = {"drive": 0.30, "slow": 0.25, "hold": 0.0}[act]
        robot += v * 0.05
        w.travel += v * 0.05
        person -= walk_v * 0.05
        w.t = round(w.t + 0.05, 6)
    return started_at, acts, m


class _Cfg(dict):
    pass


def approach_with(cfg, *a, **kw):
    real = manager
    globals()["manager"] = lambda w, n: _with_cfg(real(w, n), cfg)
    try:
        return approach_run(*a, **kw)
    finally:
        globals()["manager"] = real


def _with_cfg(m, cfg):
    m.config = cfg
    return m


start_d, acts, m = approach_with(_Cfg(engage_m=1.0, identify_m=1.0), 2.6, ident_below=0.9)
check("plan noticing distance 1.0 = identify 1.0 (12-19 evening): the face is still noticed by 1.5 m and approached",
      "slow" in acts and start_d is not None and start_d <= 1.05, (sorted(set(acts)), start_d))

start_d, acts, m = approach_run(2.6, ident_below=1.15)
check("standing person, recognizable only within 1.15 m: robot slows instead of stopping at 2 m",
      "slow" in acts and "hold" not in acts, sorted(set(acts)))
check("... and the encounter starts at the stopping distance (identify_m), not as soon as recognized",
      start_d is not None and en.IDENTIFY_M - 0.1 <= start_d <= en.IDENTIFY_M + 0.02, start_d)
check("approach told on the page", any(e["kind"] == "approach" for e in m.events), [e["kind"] for e in m.events])

start_d, acts, m = approach_run(2.6)
check("never recognized: the robot comes up to identify_m, then stops there",
      start_d is not None and en.IDENTIFY_M - 0.1 <= start_d <= en.IDENTIFY_M + 0.02, start_d)

start_d, acts, m = approach_run(2.6, ident_always="P")
check("recognized from afar (12-20): also approached slowly up to the stopping distance, not stopped at 2 m",
      "slow" in acts and start_d is not None and en.IDENTIFY_M - 0.1 <= start_d <= en.IDENTIFY_M + 0.02,
      (start_d, sorted(set(acts))))

start_d, acts, m = approach_with(_Cfg(engage_m=1.5, identify_m=0.7), 2.6, ident_always="P")
check("robot's settings (notice 1.5 m, stop 0.7 m): a known person is met at about 0.7 m, not 1.5 m",
      "slow" in acts and start_d is not None and 0.6 <= start_d <= 0.72, (start_d, sorted(set(acts))))

start_d, acts, m = approach_run(3.2, walk_v=0.8)
check("unknown person walking in: the robot stops early (they keep walking while it stops), not at identify_m",
      start_d is not None and start_d > en.IDENTIFY_M + 0.3, start_d)

w = World()
m = manager(w, "approach-brief-")
for t in (0.0, 0.25):   # two detections confirm the approach (one could be a false face)
    w.t = t
    w.faces, w.face_t = [face_at(1.7)], t
    m.gate(now=t)
b = m.brief()
check("brief: approach flag, label and distance", b["approach"] and b["phase_label"] == en.APPROACH_LABEL
      and b["distance_m"] is not None and b["state"] == "idle", (b["approach"], b["phase_label"], b["distance_m"]))
w.faces, w.face_t, w.t = [], 0.5, 0.5
check("a missed detection keeps the slow approach", m.gate(now=0.5)[0] == "slow")
def gate_until(t_end):   # the gate keeps running (a gap over STALE_S is a pause: the approach is on again after it)
    act = None
    while w.t < t_end - 1e-9:
        w.t = round(w.t + 0.05, 6)
        w.face_t = w.t
        act = m.gate(now=w.t)[0]
    return act


# 12-20 night: a noticed person whose face is lost is taken to be where the last box put them (1.7 m; nothing
# says they left, the robot does not move here): the approach goes on for the time the rest of the way to the
# stopping distance may take, (1.7 - IDENTIFY_M) / APPR_EST_V_MIN + APPR_EST_SLACK_S after the last box (0.25 s)
t_est = 0.25 + (1.7 - en.IDENTIFY_M) / en.APPR_EST_V_MIN + en.APPR_EST_SLACK_S
check("face lost, nothing says the person left: still the slow approach 3 s later",
      gate_until(3.0) == "slow" and m.brief()["approach"])
check("face gone for good (that time + APPR_LOST_S over): drive again, approach over",
      gate_until(t_est + en.APPR_LOST_S + 0.3) == "drive" and not m.brief()["approach"], round(t_est, 2))

print()
print(f"{sum(RESULTS)} PASS / {len(RESULTS) - sum(RESULTS)} FAIL")
sys.exit(0 if all(RESULTS) else 1)
