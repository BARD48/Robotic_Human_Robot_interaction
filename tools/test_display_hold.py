"""The robot's screen after an encounter: a good / bad person's animation goes on display_hold_s longer.

    python tools/test_display_hold.py
Prints PASS/FAIL per check; exit code 1 on any failure. Needs numpy and Pillow (as the server does).
"""
import os
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "server"))

import person_display as pd  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(ok)
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail and not ok else ""))


def shown_for(label, hold, enc_s=2.0, total=12.0, face_new=None):
    """Seconds the screen still shows something after the encounter ends (no face in view)."""
    t = [0.0]
    frames = []
    labels = {"P": label, "Q": "bad"}
    d = pd.PersonDisplay(lambda f: frames.append(t[0]), labels.get,
                         encounter=lambda: ("P", "you_go") if t[0] < enc_s else None,
                         clock=lambda: t[0], hold_after=lambda: hold)
    last = None
    while t[0] < total:
        if face_new and t[0] >= face_new:
            d.update([{"id": "Q", "x": 0.4, "y": 0.3, "w": 0.1, "h": 0.12}])
        if d.step() and t[0] >= enc_s:
            last = t[0]
        t[0] = round(t[0] + 0.25, 6)
    return 0.0 if last is None else round(last - enc_s + 0.25, 2), d


after, _ = shown_for("good", 5.0)
check("good person: animation goes on ~5 s after the encounter", 4.75 <= after <= 5.25, after)
after, _ = shown_for("bad", 2.0)
check("bad person: setting 2 s -> ~2 s", 1.75 <= after <= 2.25, after)
after, _ = shown_for("good", 0.0)
check("setting 0: stops with the encounter", after == 0.0, after)
after, _ = shown_for(None, 5.0)
check("no label (new / unknown): no extra time", after == 0.0, after)
after, d = shown_for("good", 5.0, face_new=3.0)
check("another known person in view takes the screen", d.current() is not None and d.current()[0] == "Q")

print()
print(f"{sum(RESULTS)} PASS / {len(RESULTS) - sum(RESULTS)} FAIL")
sys.exit(0 if all(RESULTS) else 1)
