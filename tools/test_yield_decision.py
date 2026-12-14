"""Yield / did-not-yield bench: does the encounter rule tell the two apart on noisy, realistic encounters?

EncounterManager.gate() runs at 10 Hz, as the route follower calls it. A simulated person walks, stops, steps
back or aside, or walks on; the camera sees their face at ~4 Hz with the box noise measured on the robot
(motion_est.SIGMA_SIZE, some missed detections), the front ToF sees them below 1 m when they are in its cone,
and the robot really moves while it passes (so the re-check during the pass is tested too).
Every scenario has a known answer: +1 yielded (let the robot go first) or 0 did not yield (went first).

The camera is NOT the robot's distance formula run backwards: close up a real face is bigger than the fit says
(below 0.8 m the true size follows a pinhole, size ~ 1/distance, so the fit would read 0.1 m at ~0.33 m),
every person's face is a different size (x0.85-1.15), each box has a few % pose jitter on top of the pixel
noise, and a face filling most of the image is not detected at all. The near_* scenarios are the desk test:
a face held in front of the robot (no ToF: the face is above its cone) that stays, leans in, creeps in, or
comes right up to the camera.

    python tools/test_yield_decision.py            # all scenarios, 12 seeds each, confusion table
    python tools/test_yield_decision.py --seeds 40 --show-wrong
    python tools/test_yield_decision.py --miss 0.25      # a worse face detector
Exit code 1 when any scenario is classified wrongly more often than --max-wrong (default 0).
"""

import argparse
import math
import os
import random
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "server"))

import encounter as en  # noqa: E402
import motion_est as me  # noqa: E402
import yield_policy as yp  # noqa: E402

DT = 0.05                 # gate rate (s): the route follower runs at 20 Hz
FACE_DT = 0.25            # face detections ~4 Hz
FOV = math.radians(110)   # camera field of view
DRIVE_V = 0.15            # robot speed on the route (m/s)
SLOW_V = 0.10             # robot speed while it passes in an encounter (m/s)
MISS = 0.10               # share of face detections missed
RATIO = 1.25              # face box height / width of the detector
TOF_HALF_W = 0.15         # the ToF cone sees a person this close to the robot's line (m)
SIM_MAX_S = 40.0
TRUE_NEAR_D = 0.8         # below this the true face size follows a pinhole (the robot's fit does not)
FACE_SCALE = (0.85, 1.15)  # people's faces differ in size
REL_JITTER = 0.03         # pose jitter of the box size (relative, per box)
DET_MAX_SIZE = 0.75       # a face taller than this share of the image is not detected


def true_size(d, face_k=1.0):
    """What the camera really sees: the fit far away, a pinhole close up (continuous at TRUE_NEAR_D)."""
    d = max(d, 0.03)
    if d >= TRUE_NEAR_D:
        s = me.FACE_A / (d - me.FACE_B)
    else:
        s = TRUE_NEAR_D * me.FACE_A / (TRUE_NEAR_D - me.FACE_B) / d
    return s * face_k


class Person:
    """Position relative to the robot's start: y along the route (robot drives +y), x across it."""

    def __init__(self, rng, y, x, plan):
        self.rng, self.y, self.x, self.plan = rng, y, x, plan
        self.t = 0.0
        self.phase = 0
        self.phase_t = 0.0
        self.sway_ph = rng.uniform(0, 2 * math.pi)
        self.sway_a = plan.get("sway", 0.03)
        self.lean_to = None

    def step(self, dt, robot_y, robot_mode, enc_t):
        """Advance one tick. enc_t: time since the robot stopped for this person (None before)."""
        self.t += dt
        p = self.plan
        kind = p["kind"]
        d = self.y - robot_y
        v = p.get("v", 0.8)

        def walk_past():   # walk towards the robot and past it, beside it
            self.y -= v * dt
            if self.y - robot_y < 0.9:          # step to the side to get past the robot
                self.x = min(self.x + 0.5 * dt, 0.45) if self.x >= 0 else max(self.x - 0.5 * dt, -0.45)

        if kind == "walk_on":
            walk_past()
        elif kind == "stop_go":            # walks up, stands pause s, then walks on past
            if self.phase == 0:
                self.y -= v * dt
                if d <= p["stop_at"]:
                    self.phase, self.phase_t = 1, self.t
            elif self.phase == 1:
                if self.t - self.phase_t >= p["pause"]:
                    self.phase = 2
            else:
                walk_past()
        elif kind == "go_when_robot_goes":  # stands until the robot moves again, then walks on past
            if self.phase == 0:
                self.y -= v * dt
                if d <= p["stop_at"]:
                    self.phase = 1
            elif self.phase == 1:
                if robot_mode == "slow":
                    self.phase, self.phase_t = 2, self.t
            elif self.t - self.phase_t >= p.get("delay", 0.4):
                walk_past()
        elif kind == "stand":              # stands (the robot drives up to them)
            pass
        elif kind == "lean":               # stands; start s after the robot stopped moves in at v, holds at
            if enc_t is not None and enc_t >= p["start"]:   # to_frac of the distance it had (or to_d)
                if self.lean_to is None:
                    self.lean_to = max(p.get("to_d", 0.0), d * p.get("to_frac", 0.0))
                if d > self.lean_to:
                    self.y -= v * dt
        elif kind == "creep":              # comes in slowly all the time, to to_d
            if enc_t is not None and d > p["to_d"]:
                self.y -= v * dt
        elif kind == "back_off":           # stands; start s after the stop backs off by `back` m
            if enc_t is not None and enc_t >= p["start"] and d < p["d_back"]:
                self.y += v * dt
        elif kind == "walk_then_stop":     # walking; keeps going react s after the robot stopped, then stands
            if enc_t is None or enc_t < p["react"]:
                slow = 1.0 if enc_t is None else max(0.0, 1.0 - 0.5 * enc_t / max(p["react"], 1e-3))
                self.y -= v * slow * dt
        elif kind == "step_back":          # walking; when the robot stops: stops, then backs off and stands
            if enc_t is None:
                self.y -= v * dt
            elif p["react"] <= enc_t < p["react"] + p["back"] / 0.4:
                self.y += 0.4 * dt
        elif kind == "step_aside":         # walking on the robot's line; when the robot stops: steps aside
            if enc_t is None:
                self.y -= v * dt
            elif enc_t >= p["react"] and abs(self.x) < p.get("to_x", 0.9):
                self.x += 0.5 * dt * (1 if p.get("to_x", 0.9) > 0 else -1)
        return self

    def sway(self):
        return self.sway_a * math.sin(2 * math.pi * 0.4 * self.t + self.sway_ph)


def run(plan, seed, show=False):
    rng = random.Random(seed)
    me.RANGER.__init__()   # the detector ratio is learned per run, as after a restart
    person = Person(rng, plan.get("y0", 3.0), plan.get("x0", 0.12) * rng.choice((-1, 1)), plan)
    face_k = rng.uniform(*FACE_SCALE)
    appear_d = plan.get("appear_d")       # hidden until this close (a face raised in front of the robot)
    use_tof = plan.get("tof", True)
    tmp = tempfile.mkdtemp(prefix="yieldbench-")
    book = yp.YieldBook(os.path.join(tmp, "y.json"))
    sim = {"t": 0.0, "faces": [], "face_t": None, "tof": None, "robot_y": 0.0, "travel": 0.0}
    mgr = en.EncounterManager(
        book,
        get_faces=lambda: (sim["faces"], None if sim["face_t"] is None else sim["t"] - sim["face_t"]),
        get_tof=lambda: sim["tof"],
        get_travel=lambda: sim["travel"],
        clock=lambda: sim["t"],
    )
    code = "P"
    seen_since = None
    next_face = rng.uniform(0, FACE_DT)
    mode = "drive"
    enc_t0 = None
    started = False
    trace = []
    while sim["t"] < SIM_MAX_S:
        t = sim["t"]
        # ---- sensors ----
        dy = person.y + person.sway() - sim["robot_y"]
        dx = person.x
        d = math.hypot(dy, dx)
        bearing = math.atan2(dx, dy) if dy > 0 else math.pi
        visible = dy > 0.04 and d < 4.0 and abs(bearing) < FOV / 2 and (appear_d is None or d <= appear_d)
        if appear_d is not None and d <= appear_d:
            appear_d = None                   # once raised, it stays
        if t >= next_face:   # one detection: a face, or none (both refresh the result's time, as on the robot)
            next_face += FACE_DT + rng.uniform(-0.03, 0.03)
            sim["faces"], sim["face_t"] = [], t
            st = true_size(d, face_k) if visible else 0.0
            if visible and st <= DET_MAX_SIZE and rng.random() > MISS:
                j = math.exp(rng.gauss(0, REL_JITTER))
                h = st * j + rng.gauss(0, me.SIGMA_SIZE)
                w = st * j / RATIO + rng.gauss(0, me.SIGMA_SIZE)
                cx = 0.5 + bearing / FOV
                f = {"x": cx - w / 2, "y": max(0.0, 0.45 - h / 2), "w": max(w, 0.005), "h": max(min(h, 1.0), 0.005)}
                if seen_since is None:
                    seen_since = t
                if t - seen_since >= 0.8:
                    f["id"] = code
                sim["faces"], sim["face_t"] = [f], t
            elif not visible:
                seen_since = None
        sim["tof"] = (dy + rng.gauss(0, 0.02)) if (use_tof and 0 < dy < 1.0 and abs(dx) < TOF_HALF_W) else None
        # ---- the gate ----
        r = mgr.gate(now=t)
        act = r[0]
        if mgr.state != "idle" and not started:
            started, enc_t0 = True, t
        if started and mgr.state == "idle":
            break
        mode = {"drive": "drive", "hold": "hold", "slow": "slow", "pause": "hold"}[act]
        v = {"drive": DRIVE_V, "hold": 0.0, "slow": SLOW_V}[mode]
        if act == "pause":
            break
        sim["robot_y"] += v * DT
        sim["travel"] += v * DT
        person.step(DT, sim["robot_y"], mode, None if enc_t0 is None else t - enc_t0)
        if show and abs(t * 10 - round(t * 10)) < 1e-6 and round(t * 10) % 3 == 0:
            trace.append(f"{t:5.1f} {mgr.state:10s} d={d:4.2f} x={dx:+.2f} {act}")
        sim["t"] = round(t + DT, 6)
    entry = mgr.log[-1] if mgr.log else None
    score = entry["encounter_score"] if entry else "none"
    return score, entry, trace


Y, N = yp.SCORE_CLEAR, yp.SCORE_NONE
SCENARIOS = []
for v in (0.3, 0.5, 0.8, 1.2):
    SCENARIOS.append((f"walk_on v={v}", {"kind": "walk_on", "v": v}, N))
for pause in (0.5, 1.0, 2.0, 3.0, 5.0):
    SCENARIOS.append((f"stop_go pause={pause}", {"kind": "stop_go", "v": 0.8, "stop_at": 1.5, "pause": pause}, N))
for delay in (0.2, 0.8):
    SCENARIOS.append((f"go_when_robot_goes delay={delay}",
                      {"kind": "go_when_robot_goes", "v": 0.8, "stop_at": 1.5, "delay": delay}, N))
for y0 in (1.6, 1.9):
    SCENARIOS.append((f"stand y0={y0}", {"kind": "stand", "y0": y0 + 0.3, "x0": 0.25}, Y))
SCENARIOS.append(("stand sway=0.08", {"kind": "stand", "y0": 2.0, "x0": 0.25, "sway": 0.08}, Y))
for react in (0.0, 0.3, 0.6, 1.0):
    SCENARIOS.append((f"walk_then_stop react={react}", {"kind": "walk_then_stop", "v": 0.8, "react": react,
                                                        "x0": 0.25}, Y))
SCENARIOS.append(("step_back", {"kind": "step_back", "v": 0.6, "react": 0.6, "back": 0.5, "x0": 0.2}, Y))
SCENARIOS.append(("step_aside", {"kind": "step_aside", "v": 0.6, "react": 0.5, "x0": 0.05, "to_x": 0.9}, Y))
# ---- desk test: a face in front of the robot, close up, no ToF (the face is above its cone)
NEAR = {"tof": False, "x0": 0.03, "sway": 0.01}
for d0 in (0.7, 0.45, 0.3):
    SCENARIOS.append((f"near_stand d={d0}", dict(NEAR, kind="stand", y0=1.2, appear_d=d0), Y))
for start in (0.5, 2.0, 4.0):
    SCENARIOS.append((f"near_lean start={start}", dict(NEAR, kind="lean", y0=1.2, appear_d=0.6, start=start, v=0.15,
                                                       to_d=0.4), N))
SCENARIOS.append(("near_lean_close", dict(NEAR, kind="lean", y0=1.2, appear_d=0.4, start=2.5, v=0.1, to_frac=0.65), N))
SCENARIOS.append(("near_creep v=0.05", dict(NEAR, kind="creep", y0=1.2, appear_d=0.9, v=0.05, to_d=0.3), N))
SCENARIOS.append(("near_to_camera", dict(NEAR, kind="lean", y0=1.2, appear_d=0.5, start=2.0, v=0.2, to_d=0.06), N))
SCENARIOS.append(("near_step_aside", dict(NEAR, kind="step_aside", y0=1.2, appear_d=0.5, react=2.0, x0=0.03, v=0.0,
                                          to_x=0.7), Y))
SCENARIOS.append(("near_back_off", dict(NEAR, kind="back_off", y0=1.2, appear_d=0.45, start=1.0, v=0.2,
                                        d_back=0.8), Y))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=12)
    ap.add_argument("--show-wrong", action="store_true")
    ap.add_argument("--max-wrong", type=int, default=0)
    ap.add_argument("--only", default="")
    ap.add_argument("--miss", type=float, default=MISS, help="share of face detections missed")
    ap.add_argument("--jitter", type=float, default=REL_JITTER, help="relative pose jitter of the box size")
    a = ap.parse_args()
    globals()["MISS"] = a.miss
    globals()["REL_JITTER"] = a.jitter
    total = {"ok": 0, "wrong": 0, "none": 0}
    bad = 0
    print(f"{'scenario':34s} {'want':>4s}  {'+1':>3s} {'0':>3s} {'-':>3s}   decided by")
    for name, plan, want in SCENARIOS:
        if a.only and a.only not in name:
            continue
        got = {Y: 0, N: 0, None: 0, "none": 0}
        whys = {}
        wrong_seed = None
        for seed in range(a.seeds):
            score, entry, _ = run(plan, 1000 + seed)
            got[score] = got.get(score, 0) + 1
            why = entry["person_did"] if entry else "no encounter"
            whys[why] = whys.get(why, 0) + 1
            if score != want and wrong_seed is None:
                wrong_seed = seed
        ok = got[want]
        wrong = got[N if want == Y else Y]
        unscored = got[None] + got["none"]
        total["ok"] += ok
        total["wrong"] += wrong
        total["none"] += unscored
        if wrong > a.max_wrong:
            bad += 1
        flag = "" if wrong == 0 and unscored == 0 else ("  <-- WRONG" if wrong else "  (unscored)")
        why_txt = ", ".join(f"{k} x{v}" for k, v in sorted(whys.items(), key=lambda kv: -kv[1]))
        print(f"{name:34s} {('+1' if want == Y else '0'):>4s}  {got[Y]:3d} {got[N]:3d} {unscored:3d}   {why_txt}{flag}")
        if a.show_wrong and wrong_seed is not None:
            _, entry, trace = run(plan, 1000 + wrong_seed, show=True)
            print("   seed", 1000 + wrong_seed, entry)
            for line in trace:
                print("     ", line)
    n = total["ok"] + total["wrong"] + total["none"]
    print(f"\n{n} encounters: {total['ok']} right, {total['wrong']} wrong, {total['none']} unscored")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
