"""Replay real recordings from the robot through the CURRENT encounter rule, offline.

The robot keeps the raw data of each real encounter (/data/hri/encounter_traces.jsonl: face size, box centre,
distance, robot travel per detection, ToF, notifications) and of each motion test (/data/hri/probe_traces.jsonl).
Copy them here and run:

    python tools/replay_traces.py encounter_traces.jsonl        # every encounter: robot's answer vs replay now
    python tools/replay_traces.py probe_traces.jsonl --show 3   # and the face-size series of the 3rd record

For each record it prints what the robot decided then, what the current code decides on the same data, how much
the face grew (looming: +18% and more after the reaction time counts as "came closer"), and the notifications.
A change to the rule can be checked on real data before it is deployed.
"""

import argparse
import bisect
import json
import math
import os
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "server"))

import motion_probe as mp  # noqa: E402
from encounter import EncounterManager  # noqa: E402
from motion_est import size_of_dist  # noqa: E402


def cfg(key, default):
    return default


def replay_encounter(rec):
    """The encounter again, from its first detection, robot travel as recorded (the robot holds while it decides)."""
    faces = rec.get("faces") or []
    if not faces:
        return None, "no faces"
    ft = [f[0] for f in faces]
    tofs = rec.get("tof") or []
    tt = [x[0] for x in tofs]
    clock = {"now": 0.0}

    def get_faces():
        i = bisect.bisect_right(ft, clock["now"] + 1e-9) - 1
        if i < 0:
            return [], None
        t, size, cx = faces[i][0], faces[i][1], faces[i][2]
        return [{"x": cx, "y": 0.3, "w": 0.0, "h": size, "id": "replay"}], clock["now"] - t

    def get_tof():
        i = bisect.bisect_right(tt, clock["now"] + 1e-9) - 1
        return tofs[i][1] if i >= 0 and clock["now"] - tofs[i][0] <= 0.3 else None

    def get_travel():
        i = bisect.bisect_right(ft, clock["now"] + 1e-9) - 1
        return faces[max(i, 0)][4] if len(faces[0]) > 4 else 0.0

    mgr = EncounterManager(mp._ReplayBook(), get_faces, get_tof, get_travel, clock=lambda: clock["now"],
                           config=mp._ReplayConfig(cfg))
    now, t_end = 0.0, faces[-1][0] + 4.0
    while now <= t_end and not mgr.log:
        clock["now"] = now
        mgr.gate(now=now)
        now = round(now + 0.05, 6)
    if mgr.log:
        e = mgr.log[-1]
        return e["encounter_score"], e["person_did"]
    c = mgr.cur
    if c is not None and mgr.state == "let_pass":
        return 0.0, (c.get("why") or "came in") + " (still in front when the data ended)"
    if c is not None and mgr.state == "pass":
        return c.get("score"), "yielded (robot passing when the data ended)"
    return None, f"undecided ({mgr.state})"


def fmt(v):
    return "-" if v is None else ("+1" if v > 0 else "0")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--show", type=int, default=0, help="print the face-size series of record N (1-based)")
    a = ap.parse_args()
    recs = [json.loads(x) for x in open(a.path, encoding="utf-8") if x.strip()]
    probe = bool(recs) and "expected" in recs[0]
    same = 0
    for n, rec in enumerate(recs, 1):
        faces = rec.get("faces") or []
        sizes = [f[3] if probe else f[1] for f in faces]
        sizes = [s for s in sizes if s]
        grow = (100 * (max(sizes) / min(sizes[: max(1, len(sizes) // 4)]) - 100)) if sizes else 0
        if probe:
            f4 = [(f[0], f[1], f[2], f[3]) for f in faces]
            rk, _sc, at, why = mp.mission_rule(f4, [tuple(x) for x in rec.get("tof") or []], 0.0,
                                               (faces[-1][0] + 0.25) if faces else 0.0, cfg)
            then = rec.get("mission")
            same += rk == then
            print(f"#{n:2d} {rec.get('time')} expected={rec.get('expected'):8s} robot: {then:8s} replay now: {rk:8s}"
                  f" ok={'yes' if rk in mp.MISSION_OK.get(rec.get('expected'), ()) else 'NO'}"
                  f"  boxes={len(faces)} face grew max +{grow:.0f}%  | {why}")
        else:
            score, why = replay_encounter(rec)
            same += score == rec.get("score")
            print(f"#{n:2d} {rec.get('time')} {rec.get('person'):9s} robot: {fmt(rec.get('score')):2s} {rec.get('person_did'):22s}"
                  f" replay now: {fmt(score):2s} {why:30s} grew max +{rec.get('grow_max_pct', 0)}%  boxes={len(faces)}"
                  f" d0={rec.get('d0')}")
        if a.show == n:
            for f in faces:
                s = f[3] if probe else f[1]
                print(f"      t={f[0]:5.2f}  size={s if s is None else round(s, 4)}  x={f[2]:.2f}" +
                      ("" if probe else f"  d={f[3]:.2f} travel={f[4] if len(f) > 4 else 0:.2f}"))
            for ev in rec.get("events") or []:
                print("      event", ev)
    print(f"\n{len(recs)} records, current code agrees with the robot's answer on {same}")


if __name__ == "__main__":
    main()
