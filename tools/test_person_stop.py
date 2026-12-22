"""Stopping for a person on the autonomous drive, without the robot (12-20 evening fix).

    python tools/test_person_stop.py
Prints PASS/FAIL per check; exit code 1 on any failure.

What is checked:
  - motion_est.FrontTof: the front ToF reading ages out and "nothing in range" clears it (before, the last
    in-range value stayed for ever: the robot waited at a phantom obstacle).
  - route_follow + encounter: a person noticed before the turn point is approached up to the stopping distance
    (the leg goes on past its end, at most EXTEND_MAX_M), instead of the robot taking its U-turn.
  - the stop distance (ToF-assisted, walking in), the approach keeping on through missed boxes, leg_hold.
  - the plan on the page: the stopping-distance slider, its English.
Floor model: the one fitted in tools/test_route_turns.py (drive_real), faces at 4 Hz, robot settings
(corridor 1.3 m, noticing 1.5 m, stopping 0.7 m) unless said.
"""

import math
import os
import random
import re
import sys
import tempfile

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
HERE = os.path.dirname(os.path.abspath(__file__))
SERVER = os.path.join(HERE, "..", "server")
sys.path.insert(0, SERVER)

import encounter as en  # noqa: E402
import motion_est as me  # noqa: E402
import route_follow as rf  # noqa: E402
import ui_lang_en  # noqa: E402
import yield_policy as yp  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail and not ok else ""))


class Cfg(dict):
    pass


def robot_cfg(**kw):
    c = Cfg(engage_m=1.5, identify_m=0.7, min_stop_s=1.5, cooldown_s=6.0, safety_m=0.15)
    c.update(kw)
    return c


def new_book(prefix):
    return yp.YieldBook(os.path.join(tempfile.mkdtemp(prefix=prefix), "y.json"))


# ======================================================================================================
# 1-5. FrontTof
# ======================================================================================================
t = me.FrontTof(clock=lambda: 0.0)
t.update(0.42, 0.05, 1.2, now=10.0)
check("1. ToF: an in-range reading is returned, state ok", t.get(now=10.1) == 0.42 and t.state(now=10.1) == "ok",
      (t.get(now=10.1), t.state(now=10.1)))

ok2 = True
for far in (8.19, 1.2):
    t.update(0.42, 0.05, 1.2, now=11.0)
    t.update(far, 0.05, 1.2, now=11.05)
    ok2 = ok2 and t.get(now=11.1) is None and t.state(now=11.1) == "clear"
check("2. ToF: a reading at/above max_range (8.19 and exactly 1.2) -> None, state clear", ok2)

t.update(0.10, 0.05, 1.2, now=20.0)
a, b = t.get(now=20.9), t.get(now=21.01)
check("3. ToF: last reading 0.10 kept 0.9 s, gone after 1.01 s (state none)",
      a == 0.10 and b is None and t.state(now=21.01) == "none", (a, b, t.state(now=21.01)))

t.update(0.30, 0.05, 1.2, now=30.0)
for bad in (0.0, -0.2, float("nan"), "abc", None):
    t.update(bad, 0.05, 1.2, now=30.5)
kept = t.get(now=30.6) == 0.30 and t.get(now=31.05) is None      # ignored: the 0.30 still ages from 30.0
t.update(0.30, 0.05, 1.2, now=40.0)
t.update(float("inf"), 0.05, 1.2, now=40.1)
inf_clear = t.get(now=40.2) is None and t.state(now=40.2) == "clear"
t.update(float("-inf"), 0.05, 1.2, now=40.3)
ninf = t.get(now=40.4) == 0.0 and t.state(now=40.4) == "ok"
check("4. ToF: 0, negative, NaN, text ignored (previous kept until it ages); +inf clear; -inf -> 0.0",
      kept and inf_clear and ninf, (kept, inf_clear, ninf))

ok5 = []
for mr in (None, 0, float("nan")):
    t.update(3.0, 0.05, mr, now=50.0)
    far = t.get(now=50.1)
    t.update(1.19, 0.05, mr, now=50.2)
    ok5.append(far is None and t.get(now=50.3) == 1.19)
check("5. ToF: max_range None / 0 / NaN -> 1.2 used (3.0 -> None, 1.19 -> 1.19)", all(ok5), ok5)


# ======================================================================================================
# Follower on the fitted floor model (as tools/test_route_turns.drive_real), optional encounter manager
# ======================================================================================================
def run(P=None, L=1.3, seconds=60.0, cfg=None, det_hz=4.0, face_bias=0.0, tof=None, leave_at=None, drop=0.0,
        pts=None, seed=1, person_x=0.0, use_hold=True, appear_at=0.0, hri=True, tof_script=None, client=None,
        face_on=None):
    """tof: None (the sensor never speaks), "person" (sees the person straight ahead within 1.2 m, else
    out of range), a number (that reading every step). tof_script(t) -> number, "out" or None overrides it.
    client(t) -> the page is alive (default: always); face_on(t, d) -> a box can be detected (default: always).
    Returns what happened."""
    rng = random.Random(seed)
    pose = {"x": 0.0, "y": 0.0, "th": math.pi / 2, "v": 0.0, "w": 0.0, "distance": 0.0}
    cmd = [0.0, 0.0]
    act = [0.0, 0.0]
    clock = [0.0]
    world = {"faces": [], "face_t": None}
    front = me.FrontTof(clock=lambda: clock[0])
    me.RANGER.__init__()
    m = None
    acts = []
    gate = None
    if hri:
        m = en.EncounterManager(new_book("pstop-"),
                                get_faces=lambda: (world["faces"], None if world["face_t"] is None else clock[0] - world["face_t"]),
                                get_tof=front.get, get_travel=lambda: pose["distance"], clock=lambda: clock[0],
                                config=cfg if cfg is not None else robot_cfg())

        def gate(now, turning):
            r = m.gate(now, turning)
            acts.append((round(now, 2), r[0]))
            return r
    wheels = []

    def set_wheels(left, right):
        cmd[0], cmd[1] = left, right
        wheels.append((clock[0], left, right))

    f = rf.RouteFollower(lambda: dict(pose, ok=True, theta=pose["th"]), lambda: None, set_wheels,
                         lambda: cmd.__setitem__(slice(0, 2), [0.0, 0.0]), front.get, (lambda: client(clock[0])) if client else (lambda: True),
                         clock=lambda: clock[0], sleep=lambda s: None, gate=gate,
                         leg_hold=(m.leg_hold if (m is not None and use_hold) else None),
                         get_encounter_cap=lambda: 0.25)
    r = f.start(pts or [[0.0, L], [0.0, 0.0]], 0.3, background=False, loop=True)
    dt, nxt = 0.05, 0.0
    out = {"stops": [], "maxy": 0.0, "offs": [], "states": [], "ext_t": [], "modes": [], "turning": [],
           "wheels": wheels, "acts": acts}
    was = "idle"
    while clock[0] < seconds:
        here = P is not None and (leave_at is None or clock[0] < leave_at) and clock[0] >= appear_at
        if P is not None:
            dx, dy = person_x - pose["x"], P - pose["y"]
            d = math.hypot(dx, dy)
            bearing = rf._wrap(math.atan2(dy, dx) - pose["th"])
        else:
            d, bearing = 99.0, math.pi
        if clock[0] >= nxt - 1e-9:
            nxt += 1.0 / det_hz
            if here and (face_on is None or face_on(clock[0], d)) and abs(bearing) < math.radians(55) and d > 0.12 and rng.random() >= drop:
                cx = 0.5 - bearing / math.radians(120)
                h = me.size_of_dist(max(0.05, d - face_bias))
                fc = {"x": cx - h * 0.4, "y": 0.3, "w": h * 0.8, "h": h}
                if d < 1.2:
                    fc["id"] = "P"
                world["faces"] = [fc]
            else:
                world["faces"] = []
            world["face_t"] = clock[0]
        val = tof
        if tof == "person":
            val = d + rng.gauss(0, 0.005) if (here and abs(bearing) < math.radians(12.5) and d < 1.2) else "out"
        if tof_script is not None:
            val = tof_script(clock[0])
        if val == "out":
            front.update(8.19, 0.05, 1.2)
        elif val is not None:
            front.update(val, 0.05, 1.2)
        if not f.step(r):
            break
        st = f.status()
        out["states"].append((clock[0], st["state"]))
        if st["extending"]:
            out["ext_t"].append(clock[0])
        mode = f.trace[-1][6] if f.trace else None
        out["modes"].append((clock[0], mode))
        out["turning"].append((clock[0], f._turning))
        if m is not None:
            if m.state == "stop" and was == "idle":
                out["stops"].append({"t": round(clock[0], 2), "x": round(pose["x"], 3), "y": round(pose["y"], 3),
                                     "true_d": round(d, 3), "d0": m.cur["d0"], "src": m.cur.get("d0_src")})
            was = m.state
        out["maxy"] = max(out["maxy"], pose["y"])
        out["mind"] = min(out.get("mind", 9.0), d)
        out.setdefault("trk", []).append((clock[0], round(pose["y"], 3), round(d, 3), f._turning,
                                          acts[-1][1] if acts else None))
        if pts is None and out["stops"] and f.index == 1 and not f._turning and 0.3 < pose["y"] < L - 0.45:
            out["offs"].append(abs(pose["x"]))   # the way back after an encounter, mid-leg
        # fitted floor
        a = dt / (0.04 + dt)
        act[0] += a * (cmd[0] - act[0])
        act[1] += a * (cmd[1] - act[1])
        if (cmd[0] == 0.0) != (cmd[1] == 0.0) or (cmd == [0.0, 0.0] and max(act) > 0.3 and min(act) < 0.05):
            outer = max(act)
            w_abs = 0.0 if (outer < 0.42 or rng.random() < 0.15) else min(1.4, 5.0 * (outer - 0.42))
            w = w_abs if act[1] > act[0] else -w_abs
            v = w_abs * 0.06
        else:
            v = 0.55 * (act[0] + act[1]) / 2
            w = max(-0.55, min(0.55, act[1] - act[0] - 0.03)) if v > 0.02 else 0.0
        pose["th"] = rf._wrap(pose["th"] + w * dt)
        pose["x"] += v * math.cos(pose["th"]) * dt
        pose["y"] += v * math.sin(pose["th"]) * dt
        pose["distance"] += abs(v) * dt
        pose["v"], pose["w"] = v, w
        clock[0] = round(clock[0] + dt, 6)
    out.update(m=m, f=f, n=m.n if m is not None else 0, laps=f.laps, state=f.status()["state"], pose=dict(pose))
    return out


def driven(wheels, since=-1.0, until=1e9):
    return [w for w in wheels if since <= w[0] <= until and (w[1] != 0.0 or w[2] != 0.0)]


# ======================================================================================================
# 6-9. Follower + ToF
# ======================================================================================================
T_SWITCH = 10.0
o = run(seconds=T_SWITCH + 3.0, hri=False, tof_script=lambda tt: 0.10 if tt < T_SWITCH else "out")
blocked = [s for tt, s in o["states"] if tt < T_SWITCH]
check("6. obstacle at 0.10 m for 10 s: waiting the whole time, wheels never driven",
      blocked and all(s == "waiting" for s in blocked) and not driven(o["wheels"], until=T_SWITCH - 1e-6),
      (set(blocked), len(driven(o["wheels"], until=T_SWITCH - 1e-6))))
t_run = next((tt for tt, s in o["states"] if tt >= T_SWITCH and s == "running"), None)
t_drv = next((w[0] for w in driven(o["wheels"], since=T_SWITCH)), None)
lim7 = rf.OBSTACLE_CLEAR_S + 0.2
check("7. then out of range: running and wheels driven within OBSTACLE_CLEAR_S + 0.2 s",
      t_run is not None and t_drv is not None and t_run - T_SWITCH <= lim7 and t_drv - T_SWITCH <= lim7,
      (t_run, t_drv))

o = run(seconds=T_SWITCH + 4.0, hri=False, tof_script=lambda tt: 0.10 if tt < T_SWITCH else None)
t_run = next((tt for tt, s in o["states"] if tt >= T_SWITCH and s == "running"), None)
t_drv = next((w[0] for w in driven(o["wheels"], since=T_SWITCH)), None)
lim8 = me.TOF_MAX_AGE_S + rf.OBSTACLE_CLEAR_S + 0.2
check("8. obstacle at 0.10 m, then the sensor goes silent: running within TOF_MAX_AGE_S + OBSTACLE_CLEAR_S + 0.2 s",
      t_run is not None and t_drv is not None and t_run - T_SWITCH <= lim8 and t_drv - T_SWITCH <= lim8,
      (t_run, t_drv))

o = run(seconds=40.0, hri=False, tof="out")
check("9. out of range from the start: never waiting", all(s != "waiting" for _, s in o["states"]) and o["laps"] >= 1,
      (set(s for _, s in o["states"]), o["laps"]))


# ======================================================================================================
# Gate-level helpers (as tools/test_route_turns.py)
# ======================================================================================================
def face_at(d, ident=None, cx=0.5):
    h = me.size_of_dist(d)
    fc = {"x": cx - h * 0.4, "y": 0.3, "w": h * 0.8, "h": h}
    if ident:
        fc["id"] = ident
    return fc


class World:
    def __init__(self):
        self.t, self.faces, self.face_t, self.travel, self.tof = 0.0, [], None, 0.0, None


def manager(world, prefix, cfg=None, book=None, get_tof=None):
    me.RANGER.__init__()
    return en.EncounterManager(book or new_book(prefix),
                               get_faces=lambda: (world.faces, None if world.face_t is None else world.t - world.face_t),
                               get_tof=get_tof or (lambda: world.tof), get_travel=lambda: world.travel,
                               clock=lambda: world.t, config=robot_cfg() if cfg is None else cfg)


def good_book(prefix):
    book = new_book(prefix)
    for _ in range(3):
        book.record("P", yp.SCORE_CLEAR)
    return book


def tick(w, m, until, face_fn=None, det=0.25, turning=False, tof_fn=None):
    """Gate every 0.05 s up to `until`; face_fn(t) -> faces list (a new detection every `det` s)."""
    acts = []
    nxt = w.t
    while w.t < until - 1e-9:
        if face_fn is not None and w.t >= nxt - 1e-9:
            nxt += det
            w.faces, w.face_t = face_fn(w.t), w.t
        if tof_fn is not None:
            tof_fn(w.t)
        acts.append(m.gate(now=w.t, turning=turning)[0])
        w.t = round(w.t + 0.05, 6)
    return acts


# ======================================================================================================
# 10. Encounter + ToF: a good person in yield_good leaves -> finishes in time (no stale ToF)
# ======================================================================================================
def yield_good_leave(stale):
    w = World()
    front = me.FrontTof(clock=lambda: w.t)
    m = manager(w, "pstop-good-", book=good_book("pstop-good-"), cfg=robot_cfg(observe_after_label=False),
                get_tof=(lambda: 0.40) if stale else front.get)
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    tick(w, m, 3.0, lambda tt: [face_at(0.7, "P")], tof_fn=lambda tt: front.update(0.40, 0.05, 1.2))
    if m.state != "yield_good":
        return None, m.state
    t_leave = w.t
    done = None
    while w.t < t_leave + 6.0:
        if abs((w.t - t_leave) / 0.25 - round((w.t - t_leave) / 0.25)) < 1e-6:
            w.faces, w.face_t = [], w.t
        front.update(8.19, 0.05, 1.2)
        m.gate(now=w.t)
        if m.state == "idle":
            done = w.t - t_leave
            break
        w.t = round(w.t + 0.05, 6)
    return done, "yield_good"


done, st = yield_good_leave(stale=False)
done_stale, _ = yield_good_leave(stale=True)
check("10. good person yields (yield_good, ToF 0.40), then leaves: the encounter finishes within CLEAR_S + 0.5 s",
      st == "yield_good" and done is not None and done <= en.CLEAR_S + 0.5, (st, done))
check("10b. ... (with the raw stale 0.40 it did not: waited for good_yield_wait_s)",
      done_stale is None or done_stale > en.CLEAR_S + 0.5, done_stale)


# ======================================================================================================
# 11-20. Leg extension (follower + manager wired with leg_hold)
# ======================================================================================================
o = run(2.4, seconds=80.0)
ds = [s["true_d"] for s in o["stops"]]
check("11. standing person at 2.4 m (past the 1.3 m turn point): >= 2 encounters in 80 s, each at 0.62-0.72 m",
      o["n"] >= 2 and ds and all(0.62 <= x <= 0.72 for x in ds), (o["n"], ds))
check("11b. ... the robot went past the turn point (max y >= 1.6) and not beyond L + 1.1",
      1.6 <= o["maxy"] <= 1.3 + 1.1, round(o["maxy"], 3))
check("11c. ... running at the end, never paused",
      o["state"] == "running" and all(s != "paused" for _, s in o["states"]), o["state"])
o11 = o

o = run(2.4, seconds=80.0, use_hold=False)
check("12. same without leg_hold: no encounter (the old behaviour: it turned at the turn point)",
      o["n"] == 0, (o["n"], round(o["maxy"], 2)))

o = run(1.8, seconds=80.0)
ds = [s["true_d"] for s in o["stops"]]
first = o["stops"][0]["t"] if o["stops"] else None
check("13. person at 1.8 m (before the turn point): encounters as before at ~0.7 m",
      o["n"] >= 2 and ds and all(0.62 <= x <= 0.72 for x in ds), (o["n"], ds))
check("13b. ... status extending never True before the stop",
      first is not None and not [tt for tt in o["ext_t"] if tt < first], (first, o["ext_t"][:3]))

offs = o11["offs"]
mean_off = sum(offs) / len(offs) if offs else None
check("14. way back after an extension: mid-leg offset from the drawn line, mean < 3 cm",
      mean_off is not None and mean_off < 0.03, mean_off)

far = robot_cfg(engage_m=2.5, identify_m=0.5)
o = run(3.6, seconds=60.0, cfg=far)
st0 = o["stops"][0] if o["stops"] else None
check("15. limit (engage 2.5, identify 0.5, person 3.6 m): max y in [L + 0.9, L + 1.1]",
      1.3 + 0.9 <= o["maxy"] <= 1.3 + 1.1, round(o["maxy"], 3))
check("15b. ... an encounter starts there with d0 > 1.0, then the robot returns (laps >= 1)",
      st0 is not None and st0["d0"] > 1.0 and o["laps"] >= 1, (st0, o["laps"]))
t_lim = st0["t"] if st0 else 15.0

o = run(3.6, seconds=60.0, cfg=far, leave_at=t_lim - 0.5)
t_ext = next((tt for tt, md in o["modes"] if md == "extwait"), None)
t_turn = next((tt for tt, tr in o["turning"] if t_ext is not None and tt > t_ext and tr), None)
# (12-20 night: once noticed, a person whose face is lost is still met, at the limit too: one faceless encounter
# without a score, then the robot turns back)
t_hold = next((tt for tt, a in o["acts"] if a == "hold"), None)
t_turn = next((tt for tt, tr in o["turning"] if t_hold is not None and tt > t_hold and tr), None)
e16 = (list(o["m"].log) or [{}])[0]
check("16. limit, the person gone while the robot comes up: one faceless encounter there without a score, turns back "
      "within 4 s of standing, run goes on",
      o["n"] == 1 and e16.get("encounter_score") is None and t_hold is not None and t_turn is not None
      and t_turn - t_hold <= 4.0 and o["laps"] >= 1 and o["state"] == "running",
      (o["n"], e16.get("encounter_score"), t_hold, t_turn, o["laps"], o["state"]))

o = run(2.6, seconds=60.0, leave_at=9.5)
e17 = (list(o["m"].log) or [{}])[0]
check("17. the person leaves the view during the extension (2.6 m, gone at 9.5 s): the robot still stops 0.62-0.75 m "
      "before their place (est), no score, max y < 2.05, laps >= 1",
      len(o["stops"]) == 1 and 0.62 <= o["stops"][0]["true_d"] <= 0.75 and o["stops"][0]["src"] == "est"
      and e17.get("encounter_score") is None and o["maxy"] < 2.05 and o["laps"] >= 1,
      (o["stops"], e17.get("encounter_score"), round(o["maxy"], 3), o["laps"]))

# 18. one single false face 1.0 m ahead (one detection at t = 2.0 s)
probe = run(None, seconds=2.0)
y2 = probe["pose"]["y"]
o = run(y2 + 1.0, seconds=30.0, appear_at=2.0, leave_at=2.2)
acts = set(a for _, a in o["acts"])
check("18. one single false face (one detection, 1.0 m ahead): never hold, never slow, never extending",
      "hold" not in acts and "slow" not in acts and not o["ext_t"] and o["n"] == 0, (acts, len(o["ext_t"]), o["n"]))

ok19, info19 = True, []
for seed in (1, 2, 3):
    o = run(2.4, seconds=150.0, drop=0.3, seed=seed)
    ds = [s["true_d"] for s in o["stops"]]
    ok = o["laps"] >= 1 and o["n"] >= o["laps"] and ds and all(0.6 <= x <= 0.72 for x in ds)
    ok19 = ok19 and ok
    info19.append((seed, o["n"], o["laps"], ds))
check("19. 30 % missed detections, person at 2.4 m, 3 seeds: an encounter every lap at 0.6-0.72 m", ok19, info19)

o = run(2.0, seconds=90.0, pts=[[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]])
st0 = o["stops"][0] if o["stops"] else None
check("20. saved square loop, person at (0, 2.0): encounter at ~0.7 m past the first corner, the route goes on",
      st0 is not None and 0.62 <= st0["true_d"] <= 0.75 and st0["y"] > 1.0 and o["laps"] >= 1
      and o["state"] == "running", (st0, o["laps"], o["state"]))


# ======================================================================================================
# 21-27. Stop distance and the approach
# ======================================================================================================
o = run(2.4, seconds=80.0, face_bias=0.2, tof="person")
ds = [s["true_d"] for s in o["stops"]]
check("21. face reads 0.2 m short, ToF on the person: true distance at the stop 0.66-0.74 m, d0_src tof",
      ds and all(0.66 <= x <= 0.74 for x in ds) and all(s["src"] == "tof" for s in o["stops"]),
      [(s["true_d"], s["src"]) for s in o["stops"]])

o = run(2.4, seconds=80.0, face_bias=0.2)
ds = [s["true_d"] for s in o["stops"]]
check("22. same without ToF: stops on the face (true ~0.9 m), d0_src face",
      ds and all(0.84 <= x <= 0.96 for x in ds) and all(s["src"] == "face" for s in o["stops"]),
      [(s["true_d"], s["src"]) for s in o["stops"]])

o = run(1.8, seconds=40.0, tof=1.1)
ds = [s["true_d"] for s in o["stops"]]
check("23. ToF constant 1.1 m (something behind) while the face comes to 0.7 m: still stops, true distance >= 0.30",
      ds and all(x >= 0.30 for x in ds), ds)


def approach_run(person_d0, walk_v=0.0, seconds=12.0):
    """As tools/test_route_turns.approach_run, robot settings: 0.3 m/s (0.25 'slow'), a person stands or walks in."""
    w = World()
    m = manager(w, "pstop-appr-")
    robot, person, started_at, nxt = 0.0, person_d0, None, 0.0
    while w.t < seconds:
        d = person - robot
        if w.t >= nxt:
            nxt += 0.25
            w.faces, w.face_t = [face_at(d)], w.t
        act = m.gate(now=w.t)[0]
        if m.state != "idle":
            started_at = d
            break
        v = {"drive": 0.30, "slow": 0.25, "hold": 0.0}[act]
        robot += v * 0.05
        w.travel += v * 0.05
        person -= walk_v * 0.05
        w.t = round(w.t + 0.05, 6)
    return started_at


walk_d = approach_run(3.2, walk_v=0.8)
stand_d = approach_run(2.6)
check("24. gate: a person walking in at 0.8 m/s from 3.2 m -> an encounter starts, the person then >= 0.85 m away",
      walk_d is not None and walk_d >= 0.85, walk_d)
check("24b. gate: a standing person -> the encounter starts at 0.60-0.72 m",
      stand_d is not None and 0.60 <= stand_d <= 0.72, stand_d)


def approaching_manager(prefix):
    """A manager approaching a face 1.3 m ahead (confirmed by two boxes, t = 0.0 and 0.25), gate up to 0.5 s."""
    w = World()
    m = manager(w, prefix)
    tick(w, m, 0.5, lambda tt: [face_at(1.3)])
    return w, m


w, m = approaching_manager("pstop-miss-")
appr_on = m.brief()["approach"]
w.faces, w.face_t, w.tof = [], w.t, 0.6
a_hold = m.gate(now=w.t)[0]
w.t = round(w.t + 0.05, 6)
w.tof = None
a_slow = m.gate(now=w.t)[0]
check("25. approaching, a box missed: ToF 0.6 m (<= identify) -> hold; ToF None -> slow",
      appr_on and a_hold == "hold" and a_slow == "slow", (appr_on, a_hold, a_slow))

w, m = approaching_manager("pstop-one-")
appr_on = m.brief()["approach"]
tick(w, m, 1.6, lambda tt: [])                       # missed for over STOP_DET_S: no box left in the window
appr_still = m.brief()["approach"]
w.faces, w.face_t = [face_at(0.65)], w.t             # one single box at the stopping distance
m.gate(now=w.t)
check("26. approach confirmed, then one single box at <= identify_m: the encounter starts on that step",
      appr_on and appr_still and m.state == "stop", (appr_on, appr_still, m.state))

w, m = approaching_manager("pstop-lost-")
t_gone = w.t
# nothing says the person left (no face in view at all) and the robot does not move: the approach goes on for
# the time the rest of the way may take, (1.3 - 0.7) / APPR_EST_V_MIN + APPR_EST_SLACK_S after the last box (0.25 s)
t_est = 0.25 + (1.3 - 0.7) / en.APPR_EST_V_MIN + en.APPR_EST_SLACK_S
acts = tick(w, m, t_est - 0.2, lambda tt: [])
a19, b19 = set(acts), m.brief()["approach"]
acts = tick(w, m, t_est + en.APPR_LOST_S + 0.3, lambda tt: [])
a21, b21 = acts[-1], m.brief()["approach"]
check("27. no face, the robot not moving: still approaching (slow) for (1.3 - 0.7) / APPR_EST_V_MIN + APPR_EST_SLACK_S "
      "= 8.5 s after the last box; APPR_LOST_S later: drive, approach over",
      abs(t_est - 8.75) < 1e-6 and a19 == {"slow"} and b19 and a21 == "drive" and not b21, (round(t_est, 2), a19, b19, a21, b21))
w, m = approaching_manager("pstop-lost2-")
acts = tick(w, m, w.t + en.APPR_LOST_S + 0.3, lambda tt: [face_at(1.3, cx=0.1)])
check("27b. the same face in view outside the band (stepped aside): drive after APPR_LOST_S, approach over",
      acts[-1] == "drive" and not m.brief()["approach"], (acts[-1], m.brief()["approach"]))


# ======================================================================================================
# 28-29. leg_hold
# ======================================================================================================
w = World()
m = manager(w, "pstop-hold-")
tick(w, m, 0.3, lambda tt: [])
idle_no = m.leg_hold(now=w.t) is False
tick(w, m, 0.8, lambda tt: [face_at(1.3)])
appr_yes = m.leg_hold(now=w.t) is True
states_ok = {}
for st in ("stop", "observe", "yield_good", "let_pass", "pass", "go"):
    m.state = st
    states_ok[st] = m.leg_hold(now=w.t)
m.state = "idle"
stale_yes = m.leg_hold(now=m.last_gate + en.STALE_S + 0.1) is True   # back after a pause: the gate looks again first
m.book.set_enabled(False)
off_no = m.leg_hold(now=w.t) is False
m.book.set_enabled(True)
check("28. leg_hold: False idle without approach, True approaching",
      idle_no and appr_yes, (idle_no, appr_yes))
check("28b. leg_hold: True in stop/observe/yield_good/let_pass, False in pass and go",
      states_ok == {"stop": True, "observe": True, "yield_good": True, "let_pass": True, "pass": False, "go": False},
      states_ok)
check("28c. leg_hold: still True when gate() was not called for > STALE_S while approaching (a pause), False with the book disabled",
      stale_yes and off_no, (stale_yes, off_no))

w, m = approaching_manager("pstop-limit-")
held = m.leg_hold(now=w.t, at_limit=True)
m.gate(now=w.t)
check("29. leg_hold(at_limit=True) while approaching at 1.3 m: the next gate() puts the manager in stop",
      held is True and m.state == "stop" and m.cur["d0"] > 1.0, (held, m.state, m.cur and m.cur["d0"]))


# ======================================================================================================
# 30. pass while turning
# ======================================================================================================
def to_pass(prefix):
    w = World()
    m = manager(w, prefix, book=good_book(prefix))
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    tick(w, m, 9.0, lambda tt: [face_at(0.7, "P")])   # stop -> yield_good -> waited good_yield_wait_s -> pass
    return w, m


def grown_face(scale):
    h = me.size_of_dist(0.7) * scale
    return {"x": 0.5 - h * 0.4, "y": 0.3, "w": h * 0.8, "h": h, "id": "P"}


def grow_for(w, m, turning):
    """1 s of gates, every box 40 % bigger than at the stop (the face sweeps past while the robot pivots)."""
    tick(w, m, w.t + 1.0, lambda tt: [grown_face(1.4)], turning=turning)


w, m = to_pass("pstop-pass-")
in_pass = m.state == "pass" and m.cur is not None and m.cur.get("score") == yp.SCORE_CLEAR
grow_for(w, m, turning=True)
c = m.cur
check("30. in pass (+1), 1 s of gate(turning=True) with boxes growing 40 %: still +1, no let_pass",
      in_pass and m.state != "let_pass" and (c is None or c.get("score") == yp.SCORE_CLEAR),
      (in_pass, m.state, c and c.get("score")))
w, m = to_pass("pstop-pass2-")
grow_for(w, m, turning=False)
check("30b. ... (control: the same boxes while not turning are 'walked as the robot went': let_pass)",
      m.state == "let_pass", m.state)


# ======================================================================================================
# 31. the page (static checks on the page text and ui_lang_en)
# ======================================================================================================
src = open(os.path.join(SERVER, "duckie_teleop_server.py"), encoding="utf-8").read()
a = src.index('HTML_PAGE = r"""')
b = src.index('"""', a + 20) + 3
page, py = src[a:b], src[:a] + src[b:]
en_texts = set(ui_lang_en.EXACT) | {tr for tr, _ in ui_lang_en.TEMPLATES}

slider = re.search(r'<input[^>]*id="mPlanStop"[^>]*>', page)
check("31. page: mPlanStop slider min 0.5 max 2.0 step 0.1",
      slider is not None and all(s in slider.group(0) for s in ('min="0.5"', 'max="2.0"', 'step="0.1"')),
      slider and slider.group(0))
sp = page[page.index("async function startPlan"):]
sp = sp[:sp.index("\n}\n")]
check("31b. page: the startPlan request body contains identify_m",
      re.search(r"missionPost\('/mission/config', \{[^}]*identify_m: I[^}]*\}", sp) is not None
      and "['identify_m', I]" in sp)
gone = ["Kişinin duracağı yer (yaklaşık)", "Dönüş noktası (başlangıçtan)"]
check("31c. old texts gone from the page and from ui_lang_en",
      not any(g in page for g in gone) and not any(g in en_texts for g in gone),
      [g for g in gone if g in page or g in en_texts])
new_exact = [
    "Gidiş mesafesi (dönüş noktası)", "Kişiye durma mesafesi (yaklaşık)", "Kişinin yeri (yalnızca plan çizimi)",
    "Robot durma mesafesine kadar yaklaşamıyor", "Gidiş mesafesini artırın ya da kişiyi yaklaştırın.",
    "ile robota yazılır ve hemen geçerli olur. Gidiş mesafesi, hız, kişiye durma mesafesi ve fark etme mesafesi Görev sekmesindeki plandan da ayarlanır.",
    "İleri-Geri'de robotun başlangıçtan gidip döndüğü mesafe. Yolunda fark ettiği bir kişi varsa dönmeden önce ona doğru en çok 1 m daha ilerler.",
    "Robot fark ettiği kişiye, tanısın ya da tanımasın, bu mesafeye kadar yavaşça yaklaşır, sonra durur. Kişi robota doğru yürüyorsa daha erken durur (kişi durana kadar yaklaşır). Ön mesafe sensörü kişiyi görüyorsa mesafe ondan ölçülür. Yüz tanıma bu kamerada yaklaşık 1.2 m'den yakında çalışır. Fark etme mesafesi her zaman bundan en az 0.5 m fazladır.",
]
new_tpl = [
    "Yaklaşık {#0} m gidince kişiyi fark eder, dönüş noktasını en çok {#1} m geçip kişiye yaklaşık {#2} m kala durur, sonra döner.",
    "Yaklaşık {#0} m gidince kişiyi fark eder, dönüş noktasını {#1} m geçip {2}; yol verip vermediğine bakar, sonra döner.",
    "ileri-geri {#0} m, hız {#1}, insan tespiti açık, durma {#2} m",
]
on_page = [s for s in new_exact if s not in page and s.replace("ile robota", "</b> ile robota") not in page]
check("31d. every new text of B5/B6 is on the page and has its English",
      not [s for s in new_exact if s not in ui_lang_en.EXACT] and not [s for s in new_tpl if s not in en_texts]
      and not on_page, ([s for s in new_exact + new_tpl if s not in en_texts], on_page))
check("31e. no tof_m attribute left in the Python part", re.search(r"\.tof_m\b", py) is None)


# ======================================================================================================
# 32-43. Review follow-up: the face missed near the person, one false far box, pause during an approach,
# go / pass while the robot turns away, and the same on the floor model
# ======================================================================================================
BLIND = en.APPR_BLIND_S

# ---- 32-36: the face missed while approaching (review finding 1) ----
w, m = approaching_manager("n-blind-")
w.tof = 0.6
a1 = tick(w, m, w.t + BLIND - 0.05, lambda tt: [])
idle_still = m.state == "idle"
a2 = tick(w, m, w.t + 0.15, lambda tt: [])
c = m.cur or {}
check("32. approaching, the face missed, ToF 0.60: hold for APPR_BLIND_S, then the encounter starts (d0 0.6, tof, blind)",
      set(a1) == {"hold"} and idle_still and m.state == "stop" and c.get("d0") == 0.6 and c.get("d0_src") == "tof"
      and c.get("blind") is True, (sorted(set(a1)), idle_still, m.state, c.get("d0"), c.get("d0_src"), c.get("blind")))
a3 = tick(w, m, w.t + 6.0, lambda tt: [])
last = (list(m.log) or [{}])[-1]
check("32b. ... no face ever comes back: finished without a score ('left the view'), 1 encounter in the log",
      m.state == "idle" and len(m.log) == 1 and last.get("encounter_score") is None and last.get("person_did") == "left the view",
      (m.state, len(m.log), last.get("encounter_score"), last.get("person_did")))

res = {}
for label, sc in (("good", yp.SCORE_CLEAR), ("bad", yp.SCORE_NONE), ("beside", None)):
    book = new_book("n-blind2-")
    for _ in range(3 if sc is not None else 0):
        book.record("P", sc)
    w = World(); m = manager(w, "n-blind2-", book=book)
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    w.tof = 0.6
    tick(w, m, w.t + 12.0, (lambda tt: [face_at(0.8, "P", cx=0.08)]) if label == "beside" else (lambda tt: []))
    e = (list(m.log) or [{}])[-1]
    res[label] = (len(m.log), e.get("class"), e.get("encounter_score"), len(book.summary("P").get("scores") or []) if isinstance(book.summary("P"), dict) else None)
check("32c. the same with a good person, a bad person, and a new one whose face stays in view outside the band: one encounter each, no score recorded",
      all(v[0] == 1 and v[2] is None for v in res.values()), res)

def lose_face(lost_d, tof_on, beside=False, seconds=10.0, d_start=1.4):
    """Robot drives at a standing person (0.30 m/s 'drive', 0.14 m/s 'slow' as on the floor); boxes stop below lost_d."""
    w = World(); m = manager(w, "n-lose-")
    d, nxt, acts, started = d_start, 0.0, [], None
    while w.t < seconds:
        if w.t >= nxt - 1e-9:
            nxt += 0.25
            w.faces = [face_at(d)] if d >= lost_d else ([face_at(d, cx=0.1)] if beside else [])
            w.face_t = w.t
        w.tof = d if (tof_on and d < 1.2) else None
        act = m.gate(now=w.t)[0]
        acts.append(act)
        if m.state != "idle" and started is None:
            started = (round(d, 3), m.cur.get("d0_src"))
            break
        v = {"drive": 0.17, "slow": 0.14, "hold": 0.0}[act]
        d -= v * 0.05; w.travel += v * 0.05
        w.t = round(w.t + 0.05, 6)
    return started, acts, d

st, acts, d = lose_face(1.15, True)
check("33. face lost at 1.15 m, ToF on the person: slow on the ToF (over APPR_LOST_S), stop at 0.62-0.72 m (tof), never drive after the approach began",
      st is not None and 0.62 <= st[0] <= 0.72 and st[1] == "tof" and "drive" not in acts[acts.index("slow"):], (st, sorted(set(acts))))
st, acts, d = lose_face(0.90, False)
check("34. face lost at 0.90 m, ToF silent: stop on the last box moved on by the travel at 0.62-0.72 m (est)",
      st is not None and 0.62 <= st[0] <= 0.72 and st[1] == "est", (st, sorted(set(acts))))
st, acts, d = lose_face(0.90, False, beside=True)
check("35. same, but the face is still in view outside the band (stepped aside): no encounter, drive again after APPR_LOST_S",
      st is None and acts[-1] == "drive", (st, acts[-1]))
st, acts, d = lose_face(1.15, False)
check("36. face lost at 1.15 m, ToF silent: slow on the last box (over APPR_LOST_S), stop at 0.62-0.72 m (est), never drive "
      "after the approach began",
      st is not None and 0.62 <= st[0] <= 0.72 and st[1] == "est" and "drive" not in acts[acts.index("slow"):], (st, sorted(set(acts))))

# ---- 37: one false far box (finding 4) ----
def far_box(n_far):
    w, m = approaching_manager("n-far-")
    tick(w, m, w.t + 1.25, lambda tt: [])                 # the person's face missed 1.25 s: no box left in the window
    acts = []
    for k in range(n_far):
        w.faces, w.face_t = [face_at(3.0)], w.t
        acts += tick(w, m, w.t + 0.25)
    return w, m, acts
w, m, acts = far_box(1)
ap1 = m.brief()["approach"]
w.faces, w.face_t = [face_at(1.2)], w.t
a_back = tick(w, m, w.t + 0.25)
check("37. approaching, face missed 1.25 s, ONE false box at 3.0 m: still slow and approaching; the real box at 1.2 m next: slow, distance 1.2",
      set(acts) == {"slow"} and ap1 and set(a_back) == {"slow"} and m.brief()["approach"] and abs((m.brief()["distance_m"] or 0) - 1.2) < 0.06,
      (sorted(set(acts)), ap1, sorted(set(a_back)), m.brief()["distance_m"]))
w, m, acts = far_box(2)
check("37b. ... two far boxes in a row: the approach is over (drive)", acts[-1] == "drive" and not m.brief()["approach"],
      (acts[-1], m.brief()["approach"]))

# ---- 38: leg_hold and the gate after a pause (finding 2) ----
w, m = approaching_manager("n-pause-")
w.t += 3.0
lh = m.leg_hold(now=w.t)
m.brief()                                               # (the OLED / page polls: the stale approach is dropped)
lh2 = m.leg_hold(now=w.t)
a = tick(w, m, w.t + 1.9, lambda tt: [])
ap = m.brief()["approach"]
lh3 = m.leg_hold(now=w.t)
b = tick(w, m, w.t + 0.25, lambda tt: [])
check("38. approaching, 3 s without gate(): leg_hold True (also after brief()); the gate: slow 1.9 s, then drive and leg_hold False",
      lh is True and lh2 is True and set(a) == {"slow"} and ap and lh3 is True and b[-1] == "drive" and m.leg_hold(now=w.t) is False,
      (lh, lh2, sorted(set(a)), ap, lh3, b[-1]))
w, m = approaching_manager("n-pause2-")
w.t += 3.0
w.faces, w.face_t = [face_at(0.65)], w.t
m.gate(now=w.t)
check("38b. ... one single box at 0.65 m on the first step after the pause: the encounter starts at once", m.state == "stop", m.state)
w = World(); m = manager(w, "n-pause3-")
tick(w, m, 0.5, lambda tt: [])
w.t += 3.0
idle_no = m.leg_hold(now=w.t)
a = tick(w, m, w.t + 0.2, lambda tt: [])
check("38c. idle (nobody approached), 3 s without gate(): leg_hold False, the gate drives", idle_no is False and set(a) == {"drive"}, (idle_no, set(a)))
w, m = approaching_manager("n-pause5-")
w.travel = 0.8
tick(w, m, w.t + 0.25, lambda tt: [face_at(1.2)])
w.t += 3.0
m.brief()
w.travel = 0.0                                          # STOP, then a new start: the odometry begins again from 0
a = tick(w, m, w.t + 0.2, lambda tt: [])
check("38e. approaching, the run stopped, a new one started (travel back at 0): the gate drives, nobody approached",
      set(a) == {"drive"} and not m.brief()["approach"], (set(a), m.brief()["approach"]))
states = {}
for stt in ("stop", "observe", "yield_good", "let_pass", "pass", "go"):
    w, m = approaching_manager("n-pause4-")
    m.state = stt
    m._appr_t = None
    states[stt] = m.leg_hold(now=w.t + 3.0)
check("38d. stale in stop/observe/yield_good/let_pass: leg_hold True; in pass/go: False",
      states == {"stop": True, "observe": True, "yield_good": True, "let_pass": True, "pass": False, "go": False}, states)

# ---- 39: go (bad person) while the robot turns away (finding 3) ----
def bad_go(turning):
    book = new_book("n-bad-")
    for _ in range(3):
        book.record("P", yp.SCORE_NONE)
    w = World(); m = manager(w, "n-bad-", book=book, cfg=robot_cfg(observe_after_label=False))
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    while m.state != "go" and w.t < 9.0:
        tick(w, m, w.t + 0.25, lambda tt: [face_at(0.7, "P")])
    in_go = m.state == "go"
    w.tof = 0.10                                         # the ToF sweeps a wall / the person's legs while pivoting
    tick(w, m, w.t + 1.0, lambda tt: [], turning=turning)
    w.tof = None
    w.travel += 0.4
    tick(w, m, w.t + 3.0, lambda tt: [], turning=False)
    return in_go, (list(m.log) or [{}])[-1]
in_go, e = bad_go(True)
check("39. go (bad), 1 s of gate(turning=True) with ToF 0.10: finished 'red flash pass' +1, no safety stop",
      in_go and e.get("encounter_score") == yp.SCORE_CLEAR and e.get("person_did") == "red flash pass" and e.get("safety_stop") is False,
      (in_go, e.get("encounter_score"), e.get("person_did"), e.get("safety_stop")))
in_go, e = bad_go(False)
check("39b. ... (control: the same ToF 0.10 while not turning: 'red flash pass (blocked)' 0)",
      in_go and e.get("encounter_score") == yp.SCORE_NONE and "blocked" in (e.get("person_did") or ""),
      (in_go, e.get("encounter_score"), e.get("person_did")))

# ---- 40: pass (+1) and the U-turn right after (the extension's usual end) ----
def observed_pass(prefix):
    w = World(); m = manager(w, prefix)
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    while m.state != "pass" and w.t < 15.0:
        tick(w, m, w.t + 0.25, lambda tt: [face_at(0.7, "P")])
    return w, m
def turn_after_pass(rate, t_turn):
    w, m = observed_pass("n-turn-")
    in_pass = m.state == "pass" and m.cur.get("score") == yp.SCORE_CLEAR and m.cur.get("decision") == "observe"
    t_a = w.t
    def sweeping(tt):                                    # the same face slides out of the image as the robot pivots
        cx = 0.5 + rate * (tt - t_a)
        return [face_at(0.7, "P", cx=cx)] if cx < 1.0 else []
    w.travel += 0.05
    tick(w, m, w.t + t_turn, sweeping, turning=True)
    w.travel += 0.10
    tick(w, m, w.t + 6.0, lambda tt: [], turning=False)
    return in_pass, m.state, (list(m.log) or [{}])[-1]
res = [turn_after_pass(rate, t_turn) for rate, t_turn in ((0.18, 3.0), (0.3, 3.0), (0.45, 2.5))]
check("40. observed +1 (pass), then the U-turn (the face slides out of the image at 3 speeds), then nobody: stays +1 'yielded'",
      all(ip and stt == "idle" and e.get("encounter_score") == yp.SCORE_CLEAR for ip, stt, e in res),
      [(ip, stt, e.get("encounter_score"), e.get("person_did")) for ip, stt, e in res])

# ---- 41-43: floor model ----
scores = []
for seed in (1, 2, 3):
    o = run(2.4, L=1.3, seconds=80.0, tof="person", seed=seed)
    scores += [e["encounter_score"] for e in o["m"].log]
check("41. standing person at 2.4 m past the 1.3 m turn point, 3 seeds x 80 s: every encounter scored +1 (no 0 from the U-turn)",
      len(scores) >= 6 and all(s == yp.SCORE_CLEAR for s in scores), scores)

o = run(2.4, L=1.3, seconds=30.0, tof="person")
t0 = o["ext_t"][0] + 0.3


def page_dead(tt):
    return not (t0 <= tt < t0 + 4.0)


o = run(2.4, L=1.3, seconds=30.0, tof="person", client=page_dead)
check("42. the page dead 4 s while the leg is being extended: after the resume the encounter still happens at 0.62-0.72 m, max y >= 1.6",
      len(o["stops"]) == 1 and 0.62 <= o["stops"][0]["true_d"] <= 0.72 and o["maxy"] >= 1.6, (o["stops"], o["maxy"]))
o = run(2.4, L=1.3, seconds=40.0, tof="person", leave_at=t0 + 1.0, client=page_dead)
t_turn = next((r[0] for r in o["trk"] if r[0] > t0 + 4.0 and r[3]), None)
check("42b. ... the person gone meanwhile: no encounter, turning back within APPR_LOST_S + 0.3 s of the resume, laps >= 1",
      not o["stops"] and t_turn is not None and t_turn - (t0 + 4.0) <= en.APPR_LOST_S + 0.3 and o["laps"] >= 1, (o["stops"], t_turn, o["laps"]))
out = []
for Lc, Pc, secs in ((3.0, 1.8, 14.0), (1.3, 2.4, 20.0)):
    o = run(Pc, L=Lc, seconds=secs, tof="person", face_on=lambda tt, dd: dd >= 0.95)
    t_s = o["stops"][0]["t"] if o["stops"] else 1e9
    out.append((len(o["stops"]), o["stops"][0]["true_d"] if o["stops"] else None, round(min(r[2] for r in o["trk"] if r[0] <= t_s), 3)))
check("43. no box below 0.95 m, ToF on the person (mid-leg 1.8 m on a 3.0 m leg; 2.4 m past the 1.3 m turn point): "
      "one encounter each at 0.62-0.72 m, never nearer than 0.62 m before it",
      all(n == 1 and 0.62 <= dd <= 0.72 and near >= 0.62 for n, dd, near in out), out)

# ======================================================================================================
# 44-51. Review round 3: the face lost far before the stopping distance, leaving slowly, a pause after
# the face was lost, which face makes a faceless encounter scorable, far faceless start, started at the feet
# ======================================================================================================
def first_slow_to_stop(o):
    """gate actions from the first 'slow' to the first stop (all of them when there is no stop)"""
    t_stop = o["stops"][0]["t"] if o["stops"] else 1e9
    t_slow = next((tt for tt, a in o["acts"] if a == "slow"), None)
    return [a for tt, a in o["acts"] if t_slow is not None and t_slow <= tt <= t_stop]


out = []
for px, cut, tofm, Lc, Pc in ((0.25, 1.0, "person", 3.0, 1.8), (0.0, 1.0, None, 3.0, 1.8), (0.0, 1.0, None, 1.3, 2.4),
                              (0.0, 1.15, None, 3.0, 1.8)):
    o = run(Pc, L=Lc, seconds=25.0, tof=tofm, person_x=px, face_on=lambda tt, dd, c=cut: dd >= c)
    st = o["stops"][0] if o["stops"] else None
    out.append((len(o["stops"]), st and st["true_d"], st and st["src"], "drive" in first_slow_to_stop(o)))
check("44. no box below 1.0 / 1.15 m and the ToF not on the person (0.25 m beside the line; ToF silent, mid-leg and past "
      "the turn point): an encounter each at 0.62-0.75 m (est), never 'drive' between noticing and the stop",
      all(n >= 1 and 0.62 <= dd <= 0.75 and s == "est" and not drv for n, dd, s, drv in out), out)

# 45: a pause after the face was already lost; then only the ToF has the person (0.11 m/s as on the floor)
def pause_then_tof(label):
    book = new_book("n-ptof-")
    for _ in range(0 if label == "new" else 3):
        book.record("P", yp.SCORE_CLEAR if label == "good" else yp.SCORE_NONE)
    w = World(); m = manager(w, "n-ptof-", book=book)
    d, nxt, acts, started = 1.4, 0.0, [], None
    paused = False
    while w.t < 30.0:
        if not paused and w.t >= 4.2:
            paused = True
            w.t = round(w.t + 3.0, 6)
            m.brief()
        if w.t >= nxt - 1e-9:
            nxt = w.t + 0.25
            w.faces, w.face_t = ([face_at(d, "P" if d < 1.2 else None)] if d > 0.95 else []), w.t
        w.tof = d if (paused and d < 1.2) else None
        act = m.gate(now=w.t)[0]
        if paused:
            acts.append(act)
        if m.state != "idle":
            started = (round(d, 3), m.cur.get("d0_src"), m.cur.get("blind"), m.cur.get("code"))
            break
        v = {"drive": 0.17, "slow": 0.11, "hold": 0.0}[act]
        d -= v * 0.05; w.travel += v * 0.05
        w.t = round(w.t + 0.05, 6)
    return started, sorted(set(acts))


res = {lab: pause_then_tof(lab) for lab in ("good", "bad", "new")}
check("45. approaching, the face lost at 0.95 m, then a 3 s pause, then only the ToF has the person: slow, stop at "
      "0.62-0.72 m (tof, no face, nobody's name), never drive",
      all(st is not None and 0.62 <= st[0] <= 0.72 and st[1] == "tof" and st[2] is True and st[3] is None
          and "drive" not in acts for st, acts in res.values()), res)

# 46: leaving after an encounter
def blind_then(tof_after, turn=False):
    """A faceless encounter at ToF 0.69 that ends 'left the view'; the gate actions in the AFTER_SLOW_S after it."""
    w, m = approaching_manager("n-leave-")
    w.tof = 0.69
    while not m.log and w.t < 20.0:
        tick(w, m, w.t + 0.05, lambda tt: [])
    t_end = w.t
    w.tof = tof_after
    if turn:
        tick(w, m, w.t + 1.0, lambda tt: [], turning=True)
    acts = tick(w, m, t_end + en.AFTER_SLOW_S - 0.2, lambda tt: [])
    later = tick(w, m, t_end + en.AFTER_SLOW_S + 0.5, lambda tt: [])
    return len(m.log), sorted(set(acts)), later[-1]


def seen_then(tof_after):
    """A normal encounter (face at 0.7 m, ToF 0.69) whose face is lost 2 s after the stop; the actions after it."""
    w = World(); m = manager(w, "n-leave2-")
    w.tof = 0.69
    tick(w, m, 0.5, lambda tt: [face_at(1.3)])
    tick(w, m, 2.5, lambda tt: [face_at(0.7)])
    w.tof = tof_after
    while not m.log and w.t < 25.0:
        tick(w, m, w.t + 0.05, lambda tt: [])
    t_end = w.t
    acts = tick(w, m, t_end + en.AFTER_SLOW_S - 0.2, lambda tt: [])
    return len(m.log), sorted(set(acts))


r_a, r_b, r_c = blind_then(0.69), blind_then(None), blind_then(0.69, turn=True)
check("46. after a faceless encounter (ToF 0.69 still there, or the ToF silent): only 'slow' for AFTER_SLOW_S, then 'drive' "
      "with the ToF silent; once the robot has turned: 'drive'",
      r_a[:2] == (1, ["slow"]) and r_b == (1, ["slow"], "drive") and r_c[0] == 1 and r_c[1] == ["drive"], (r_a, r_b, r_c))
r_d, r_e = seen_then(0.69), seen_then(None)
check("46b. after a normal encounter that ended with the face lost: ToF 0.69 still there -> only 'slow'; ToF clear -> 'drive'",
      r_d == (1, ["slow"]) and r_e == (1, ["drive"]), (r_d, r_e))

base = run(1.8, L=3.0, seconds=12.0, tof="person")
t_s = base["stops"][0]["t"]
out = []
for kw in (dict(face_on=lambda tt, dd: dd >= 0.95), dict(face_on=lambda tt, dd: tt < t_s + 1.0)):
    o = run(1.8, L=3.0, seconds=30.0, tof="person", **kw)
    t_end = o["stops"][0]["t"] + o["m"].log[0]["seconds"] if (o["stops"] and o["m"].log) else None
    win = [r for r in o["trk"] if t_end is not None and t_end + 0.11 <= r[0] <= t_end + en.AFTER_SLOW_S and not r[3]]
    out.append((len(o["stops"]), sum(1 for r in win if r[4] == "drive"), o["state"]))
check("46c. floor, mid-leg, the person stays with the head turned (no box below 0.95 m; no box from 1 s after the stop): "
      "one encounter, then no 'drive' step in AFTER_SLOW_S, the robot ends waiting at the safety distance",
      all(v == (1, 0, "waiting") for v in out), out)

# 47: which face makes a faceless encounter scorable
def blind_good(face_fn):
    book = good_book("n-faced-")
    w = World(); m = manager(w, "n-faced-", book=book)
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    w.tof = 0.6
    tick(w, m, w.t + en.APPR_BLIND_S + 0.1, lambda tt: [])
    t0 = w.t
    tick(w, m, t0 + 14.0, lambda tt: face_fn(tt - t0))
    e = (list(m.log) or [{}])[0]
    return e.get("encounter_score")


res = {
    "one box": blind_good(lambda dt: [face_at(0.65, "P")] if 0.5 <= dt < 0.75 else []),
    "far boxes": blind_good(lambda dt: [face_at(2.0)] if dt >= 0.5 else []),
    "someone else": blind_good(lambda dt: [face_at(0.65, "Q")] if dt >= 0.5 else []),
    "their face": blind_good(lambda dt: [face_at(0.65, "P")] if dt >= 0.5 else []),
}
check("47. a faceless encounter with a good person is scored only once their own face is back: one single box, boxes "
      "of a face 2.0 m away, somebody else's face -> no score; two boxes at about the stop's distance -> +1",
      res == {"one box": None, "far boxes": None, "someone else": None, "their face": yp.SCORE_CLEAR}, res)

# 48: a faceless start 1.0 m or more away (stopping distance 1.5 m) crashed in _scale_update
w = World(); m = manager(w, "n-farblind-", cfg=robot_cfg(identify_m=1.5, engage_m=2.3))
tick(w, m, 0.5, lambda tt: [face_at(2.0)])
w.tof = 1.1
err = None
try:
    tick(w, m, w.t + 12.0, lambda tt: [])
except Exception as exc:   # noqa: BLE001 (the check is that there is none)
    err = repr(exc)
e = (list(m.log) or [{}])[0]
check("48. stopping distance 1.5 m, the face missed, ToF 1.10: the faceless encounter (d0 1.1) runs to its end without an "
      "error, no score", err is None and len(m.log) == 1 and e.get("seen_at_m") == 1.1 and e.get("encounter_score") is None,
      (err, len(m.log), e.get("seen_at_m"), e.get("encounter_score")))
o = run(2.9, L=1.3, seconds=40.0, tof=None, cfg=robot_cfg(identify_m=1.5, engage_m=2.3), face_on=lambda tt, dd: dd >= 1.75)
check("48b. floor, stopping distance 1.5 m, no box below 1.75 m, ToF silent: an encounter at 1.4-1.55 m (est), the run goes on",
      len(o["stops"]) >= 1 and 1.4 <= o["stops"][0]["true_d"] <= 1.55 and o["stops"][0]["src"] == "est"
      and o["state"] == "running" and o["laps"] >= 1, (o["stops"][:1], o["state"], o["laps"]))

# 49: the robot already at the person's feet when the encounter starts (it drove there after the first one)
def at_feet(tof0, tof_later):
    w = World(); m = manager(w, "n-feet-")
    w.tof = tof0
    tick(w, m, 2.0, lambda tt: [face_at(0.2, "P")])
    w.tof = tof_later
    tick(w, m, 9.0, lambda tt: [face_at(0.2, "P")])
    w.tof = None                                         # then the person walks off
    tick(w, m, 20.0, lambda tt: [])
    e = (list(m.log) or [{}])[0]
    return e.get("person_did"), e.get("encounter_score")


r_feet, r_ctl = at_feet(0.14, 0.14), at_feet(0.5, 0.10)
check("49. an encounter that starts with the ToF at 0.14 m (inside the safety distance, the robot drove there): never "
      "'came into the safety distance', no score; control (starts at 0.5 m, then 0.10 m): 'came into the safety distance', 0",
      r_feet[0] != "came into the safety distance" and r_feet[1] is None
      and r_ctl == ("came into the safety distance", yp.SCORE_NONE), (r_feet, r_ctl))
o = run(1.8, L=3.0, seconds=45.0, tof="person")
scores = [e["encounter_score"] for e in o["m"].log]
check("49b. floor, mid-leg, the face always seen, the person never moves, 45 s: the first encounter +1, none scored 0 after it",
      scores[:1] == [yp.SCORE_CLEAR] and yp.SCORE_NONE not in scores, scores)

# 50: at the limit / during the extension the person leaves the view (see 16, 17): the robot's own track
o = run(2.6, seconds=60.0, leave_at=9.5)
check("50. the person (2.6 m) leaves the view at 9.5 s: never 'drive' between noticing and the stop at their last place",
      len(o["stops"]) == 1 and "drive" not in first_slow_to_stop(o), (o["stops"], sorted(set(first_slow_to_stop(o)))))

# 51: nothing changes for a face that is seen outside the band (stepped aside), or with nobody noticed
o = run(None, L=1.3, seconds=40.0, tof="person")
check("51. nobody there: no stop, no 'slow' or 'hold' at all, laps >= 1",
      not o["stops"] and {a for tt, a in o["acts"]} == {"drive"} and o["laps"] >= 1, ({a for tt, a in o["acts"]}, o["laps"]))

# ---- 52-56: 12-22 experiment act laps (lap >= detect_laps): label frozen, good = stop + blue, bad = red + go ----
def exp_meet(scores, lap, leave=True):
    book = new_book("n-exp-")
    for s in scores:
        book.record("P", s)
    w = World(); m = manager(w, "n-exp-", book=book, cfg=robot_cfg(bad_stop_s=4.0))
    m.lap_fn = lambda: lap
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    t_stop, led, st = None, set(), None
    while w.t < 9.0 and m.state not in ("go", "yield_good", "observe", "let_pass"):
        tick(w, m, w.t + 0.05, lambda tt: [face_at(0.7, "P")])
        if m.state == "stop" and t_stop is None:
            t_stop = w.t
        led.add(m._led_mode)
    st = m.state
    led.add(m._led_mode)
    took = None if t_stop is None else round(w.t - t_stop, 2)
    if leave:
        w.travel += 0.4
        tick(w, m, w.t + 8.0, lambda tt: [])
    return st, led, took, list(book.summary("P")["scores"])
st, led, took, after = exp_meet([yp.SCORE_NONE] * 3, lap=3)
check("52. act lap 4, bad person (0,0,0): no 4 s bad stop, red flash and go within 1.5 s of the stop; nothing scored",
      st == "go" and "red_flash" in led and took is not None and took <= 1.5 and after == [yp.SCORE_NONE] * 3,
      (st, led, took, after))
st, led, took, after = exp_meet([yp.SCORE_CLEAR] * 3, lap=4)
check("53. act lap 5, good person (1,1,1): stops in yield_good with the blue flash; nothing scored",
      st == "yield_good" and "blue_flash" in led and after == [yp.SCORE_CLEAR] * 3, (st, led, after))
r = [exp_meet(sc, lap=3) for sc in ([yp.SCORE_NONE, yp.SCORE_NONE], [yp.SCORE_CLEAR], [])]
check("54. act lap, fewer than 3 scores (no label yet): watched (observe, scorable), not acted on",
      all(x[0] == "observe" and "blue_flash" not in x[1] and "red_flash" not in x[1] for x in r),
      [(x[0], x[3]) for x in r])
def good_face_lost():   # 12-22 robot: blue flash, the face lost at once -> it drove on after 1.6 s
    book = good_book("n-exp2-")
    w = World(); m = manager(w, "n-exp2-", book=book, cfg=robot_cfg())
    m.lap_fn = lambda: 4
    tick(w, m, 0.5, lambda tt: [face_at(1.3, "P")])
    while w.t < 9.0 and m.state != "yield_good":
        tick(w, m, w.t + 0.05, lambda tt: [face_at(0.7, "P")])
    t_good = w.t
    acts = tick(w, m, w.t + 6.0, lambda tt: [])
    held = 0.05 * (acts.index("drive") if "drive" in acts else len(acts))
    return m.state, round(held, 2), m.act_done
st, held, n_act = good_face_lost()
check("57. act lap, good person, face lost right after the blue flash: still holds >= GOOD_YIELD_MIN_S (3 s); act_done 1",
      held >= en.GOOD_YIELD_MIN_S - 0.06 and n_act == 1, (st, held, n_act))
st, led, took, after = exp_meet([yp.SCORE_CLEAR] * 3, lap=2)
check("55. detect lap 3, good person: still watched (observe), not the blue shortcut",
      st == "observe" and "blue_flash" not in led, (st, led))
st, led, took, after = exp_meet([yp.SCORE_NONE] * 3, lap=None)
check("56. no experiment (lap None), observe_after_label on: watched as before",
      st == "observe", (st, led))

print()
print(f"{sum(RESULTS)} PASS / {len(RESULTS) - sum(RESULTS)} FAIL")
sys.exit(0 if all(RESULTS) else 1)
