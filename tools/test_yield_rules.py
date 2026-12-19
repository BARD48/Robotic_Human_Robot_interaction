"""Yield / did-not-yield rules without ROS: scoring, labels, settings, simulation and the motion test's replay.

    python tools/test_yield_rules.py
Prints PASS/FAIL per check; exit code 1 on any failure. (The noisy end-to-end bench is test_yield_decision.py.)
"""

import json
import math
import os
import random
import sys
import tempfile

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "server"))

import encounter as en  # noqa: E402
import mission_config as mc  # noqa: E402
import motion_est as me  # noqa: E402
import motion_probe as mp  # noqa: E402
import yield_policy as yp  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail and not ok else ""))


def tmpdir():
    return tempfile.mkdtemp(prefix="yieldrules-")


# ---- scores: only 1 and 0 ----
check("normalize 1 -> 1", yp.normalize_score(1) == 1.0)
check("normalize 0 -> 0", yp.normalize_score(0) == 0.0)
check("legacy +0.5 -> 0 (not a clear yield)", yp.normalize_score(0.5) == 0.0)
check("legacy 100 / 50 -> 1 / 0", yp.normalize_score(100) == 1.0 and yp.normalize_score(50) == 0.0)
for bad in (True, "x", float("nan"), -1, 11):
    try:
        yp.normalize_score(bad)
        check(f"normalize rejects {bad!r}", False)
    except ValueError:
        check(f"normalize rejects {bad!r}", True)

# ---- labels: two classes once there are enough encounters ----
check("no scores -> new", yp.classify([]) == ("new", None))
check("3 needed: 2 encounters -> new", yp.classify([1, 1])[0] == "new")
check("defaults since 12-19: label after 3, good from average 0.5", yp.MIN_ENCOUNTERS == 3 and yp.GOOD_MIN == 0.5)
check("2 of 3 yields (0.67) -> yielder", yp.classify([1, 0, 1])[0] == "yielder")
check("1 of 3 yields (0.33) -> non_yielder", yp.classify([0, 1, 0])[0] == "non_yielder")
check("2 of 4 yields (0.50) -> yielder (0.5 and above is good)", yp.classify([1, 0, 0, 1])[0] == "yielder")
check("old rule still possible: 5 needed, 4 -> new", yp.classify([1, 1, 1, 1], 5)[0] == "new")
check("3 of 5 yields -> yielder", yp.classify([1, 0, 1, 0, 1])[0] == "yielder")
check("2 of 5 yields -> non_yielder", yp.classify([1, 0, 1, 0, 0])[0] == "non_yielder")
check("0 of 5 -> non_yielder, 5 of 5 -> yielder",
      yp.classify([0] * 5)[0] == "non_yielder" and yp.classify([1] * 5)[0] == "yielder")
check("never 'mixed' for any 5 binary scores",
      all(yp.classify([(m >> i) & 1 for i in range(5)])[0] in ("yielder", "non_yielder") for m in range(32)))
check("good_min 0.8 -> 3 of 5 is non_yielder", yp.classify([1, 1, 1, 0, 0], 5, 0.8)[0] == "non_yielder")

# ---- the book: old files with +0.5 load as 0, summary counts yields ----
d = tmpdir()
path = os.path.join(d, "yield_history.json")
with open(path, "w", encoding="utf-8") as f:
    json.dump({"enabled": True, "people": {"P1": {"encounters": 5, "scores": [0.5, 0.0, 0.5, 1.0, 1.0]}}}, f)
book = yp.YieldBook(path)
s = book.summary("P1")
check("legacy file: 0.5 read as 0", s["scores"] == [0.0, 0.0, 0.0, 1.0, 1.0], s["scores"])
check("summary counts yields", s["yielded"] == 2 and s["not_yielded"] == 3, (s["yielded"], s["not_yielded"]))
check("2 of 5 -> bad", s["label"] == "bad" and s["class"] == "non_yielder", s["class"])
book.record("P1", 1)
book.record("P1", 1)
s = book.summary("P1")
check("two more yields -> 4 of 5 -> good", s["label"] == "good" and s["yielded"] == 4, s)
book.set_score("P1", 0, 0.5)
check("set_score 0.5 stored as 0", book.summary("P1")["scores"][0] == 0.0)

# ---- settings: hesitation keys are gone, old pages sending them are not refused ----
d = tmpdir()
cpath = os.path.join(d, "mission_config.json")
with open(cpath, "w", encoding="utf-8") as f:
    json.dump({"values": {"score_hesitate": 0.5, "hesitate_min_s": 0.9, "bad_max": 0.4, "close_m": 0.8,
                          "good_min": 0.8, "wait_detect_s": 2.5}}, f)
cfg = mc.MissionConfig(cpath)
check("old config file (no version) moves to the 12-19 rule once: 3 encounters, 0.5, scoring after label",
      cfg.get("min_encounters") == 3 and cfg.get("good_min") == 0.5 and cfg.get("update_score_after_label") is True,
      cfg.all())
check("... other stored settings kept (wait_detect_s)", cfg.get("wait_detect_s") == 2.5, cfg.all())
check("no hesitation keys in the settings",
      not any(k in cfg.all() for k in ("score_hesitate", "hesitate_min_s", "bad_max", "close_m", "score_yield")))
out = cfg.update({"score_hesitate": 0.5, "bad_max": 0.3, "good_min": 0.6})
check("update ignores retired keys", out["good_min"] == 0.6 and "score_hesitate" not in out)
with open(cpath, encoding="utf-8") as f:
    saved = json.load(f)
check("a save writes the config version", saved.get("version") == mc.VERSION, saved.get("version"))
check("a versioned file keeps its own good_min (no second migration)", mc.MissionConfig(cpath).get("good_min") == 0.6)
for stored, want in ((1.0, 1.8), (2.4, 2.4)):
    with open(cpath, "w", encoding="utf-8") as f:
        json.dump({"values": {"engage_m": stored, "good_min": 0.6}, "version": 2}, f)
    got = mc.MissionConfig(cpath)
    check(f"12-19 evening: a version-2 file noticing at {stored} m now notices at {want} m (good_min kept)",
          got.get("engage_m") == want and got.get("good_min") == 0.6, got.all())
with open(cpath, "w", encoding="utf-8") as f:
    json.dump({"values": {"engage_m": 1.6}, "version": mc.VERSION}, f)
check("a current file keeps its own noticing distance", mc.MissionConfig(cpath).get("engage_m") == 1.6)
check("noticing distance cannot be set under 1.5 m", mc.MissionConfig(cpath).update({"engage_m": 1.0})["engage_m"] == 1.5)
try:
    cfg.update({"no_such_key": 1})
    check("update still refuses unknown keys", False)
except ValueError:
    check("update still refuses unknown keys", True)


# ---- simulation buttons: yield / no_yield only ----
class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


d = tmpdir()
book = yp.YieldBook(os.path.join(d, "y.json"))
mgr = en.EncounterManager(book, lambda: ([], None), lambda: None, lambda: 0.0, clock=Clock())
for _ in range(3):
    mgr.simulate_encounter("S", "yield")
for _ in range(2):
    mgr.simulate_encounter("S", "no_yield")
s = book.summary("S")
check("simulate: 3 yields + 2 no -> good", s["label"] == "good" and s["scores"] == [1.0, 1.0, 1.0, 0.0, 0.0], s)
try:
    mgr.simulate_encounter("S", "hesitate")
    check("simulate refuses 'hesitate'", False)
except ValueError:
    check("simulate refuses 'hesitate'", True)
texts = " ".join(e["title"] + " " + e["text"] for e in mgr.events)
check("notifications say yol verdi / yol vermedi, never kararsız / belirsiz",
      "yol verdi" in texts and "yol vermedi" in texts
      and not any(w in texts.lower() for w in ("kararsız", "belirsiz", "tereddüt", "+0.5")), texts[:200])
check("verdict of a new person is 'unknown', no 'uncertain'",
      en.EncounterManager._verdict("new") == "unknown" and en.EncounterManager._verdict("mixed") == "unknown")


# ---- the motion test: the mission answer replays the real encounter rule ----
def recording(kind, seed, dur=6.0):
    """Faces (t, d, cx) at ~4 Hz with box noise, as the probe records them; the robot stands still."""
    rng = random.Random(seed)
    faces, t = [], 0.0
    while t <= dur:
        if kind == "approach":
            dist = 2.0 - 0.6 * t
        elif kind == "stop_go":
            dist = 1.8 if t < 1.5 else 1.8 - 0.6 * (t - 1.5)
        elif kind == "stop":
            dist = 1.6 + 0.03 * math.sin(2.5 * t)
        else:
            dist = 1.0 + 0.4 * t
        if dist > 0.55 and rng.random() > 0.1:      # closer than this the person is beside the robot, out of view
            h = me.FACE_A / (dist - me.FACE_B) + rng.gauss(0, me.SIGMA_SIZE)
            faces.append((round(t, 3), me.FACE_A / max(h, 1e-3) + me.FACE_B, 0.5 + rng.uniform(-0.03, 0.03)))
        t += 0.25 + rng.uniform(-0.02, 0.02)
    return faces


def cfg_default(key, default):
    return default


for kind in mp.KINDS:
    oks, outs = 0, []
    for seed in range(15):
        rec = recording(kind, seed, 6.0 if kind != "stop" else 7.0)
        rk, rscore, rt, rwhy = mp.mission_rule(rec, [], rec[0][0], rec[-1][0] + 0.25, cfg_default)
        oks += rk in mp.MISSION_OK[kind]
        outs.append(rk)
    check(f"motion test replay: {kind} -> {mp.MISSION_OK[kind][0]} (15 recordings)", oks == 15,
          f"{oks}/15 {outs}")
rk, rscore, rt, rwhy = mp.mission_rule([], [], 0, 6, cfg_default)
check("replay without faces -> none", rk == "none")


# ---- the probe end to end: start, record (one sample per detection), finish ----
class FakeWorld:
    def __init__(self):
        self.t = 0.0
        self.face = None
        self.face_t = None

    def faces(self):
        if self.face_t is None:
            return [], None
        return ([self.face] if self.face else []), self.t - self.face_t


w = FakeWorld()
probe = mp.MotionProbe(w.faces, lambda: None, clock=lambda: w.t)
probe.start("stop", duration=7.0)
rng = random.Random(3)
next_det = 0.0
while probe.status()["phase"] != "done" and w.t < 15:
    if w.t >= next_det:
        dist = 1.6
        h = me.FACE_A / (dist - me.FACE_B) + rng.gauss(0, me.SIGMA_SIZE)
        w.face, w.face_t = {"x": 0.47, "y": 0.3, "w": 0.06, "h": h}, w.t
        next_det += 0.25
    probe.tick()
    w.t = round(w.t + 0.1, 6)
st = probe.status()
r = st["result"] or {}
check("probe finishes and answers", st["phase"] == "done" and r.get("mission") in ("yield", "no_yield", "none"), st)
check("probe 'stop' -> mission yield", r.get("mission") == "yield" and r.get("mission_ok") is True, r)
check("probe records one sample per detection (~4 Hz, not 10 Hz)", 20 <= r.get("samples", 0) <= 32, r.get("samples"))


# ---- close up: the distance never saturates, and coming closer is seen by the face's growth ----
sizes = [0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6, 0.9]
dists = [me.dist_of_size(x) for x in sizes]
check("distance falls for every bigger face (no 0.10 m floor close up)",
      all(b < a for a, b in zip(dists, dists[1:])) and min(dists) > 0, [round(x, 3) for x in dists])
check("size_of_dist inverts dist_of_size", all(abs(me.size_of_dist(me.dist_of_size(x)) - x) < 1e-9 for x in sizes))


def desk_probe(kind, sizes_at, duration=8.0, seed=5):
    """The motion test with a face held in front of the camera: size(t) given, a few % pose jitter."""
    me.RANGER.__init__()
    world = FakeWorld()
    pr = mp.MotionProbe(world.faces, lambda: None, clock=lambda: world.t)
    pr.start(kind, duration=duration)
    rnd = random.Random(seed)
    nxt = 0.0
    while pr.status()["phase"] != "done" and world.t < duration + 10:
        if world.t >= nxt:
            h = sizes_at(max(0.0, world.t - 3.0)) * math.exp(rnd.gauss(0, 0.03))
            world.face, world.face_t = {"x": 0.5 - 0.4 * h, "y": 0.2, "w": 0.8 * h, "h": h}, world.t
            nxt += 0.25
        pr.tick()
        world.t = round(world.t + 0.1, 6)
    return pr.status()["result"] or {}


r = desk_probe("stop", lambda t: 0.26)
check("desk: a face held still at ~35 cm -> yield", r.get("mission") == "yield", r.get("mission_why"))
r = desk_probe("approach", lambda t: 0.20 if t < 2.0 else min(0.32, 0.20 + 0.06 * (t - 2.0)))
check("desk: a face leaning in (35 -> 22 cm, 60% bigger) -> no_yield", r.get("mission") == "no_yield",
      r.get("mission_why"))
r = desk_probe("approach", lambda t: 0.30 if t < 1.5 else min(0.75, 0.30 + 0.15 * (t - 1.5)))
check("desk: a face coming right up to the camera -> no_yield", r.get("mission") == "no_yield", r.get("mission_why"))

# ---- every real encounter leaves a trace that can be replayed ----
d = tmpdir()
clk = Clock()
world = {"faces": [], "t": None}
mgr = en.EncounterManager(yp.YieldBook(os.path.join(d, "y.json")),
                          lambda: (world["faces"], None if world["t"] is None else clk.t - world["t"]),
                          lambda: None, lambda: 0.0, clock=clk, log_path=os.path.join(d, "encounters.jsonl"))
t_end = clk.t + 30
nxt = clk.t
while clk.t < t_end:
    if clk.t >= nxt:
        world["faces"], world["t"] = [{"x": 0.45, "y": 0.2, "w": 0.1, "h": 0.12, "id": "T"}], clk.t
        nxt += 0.25
    mgr.gate(now=clk.t)
    if mgr.log:
        break
    clk.t = round(clk.t + 0.05, 6)
tr_path = os.path.join(d, "encounter_traces.jsonl")
ok = os.path.exists(tr_path)
rec = json.loads(open(tr_path, encoding="utf-8").read().splitlines()[-1]) if ok else {}
check("an encounter writes encounter_traces.jsonl (faces + events)",
      ok and len(rec.get("faces", [])) >= 10 and rec.get("events") and rec.get("score") == 1.0, rec.get("person_did"))

print(f"\n{sum(RESULTS)} PASS / {len(RESULTS) - sum(RESULTS)} FAIL")
sys.exit(0 if all(RESULTS) else 1)
