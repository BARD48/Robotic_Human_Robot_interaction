"""Who yields to whom: per-person encounter record and running-average analysis for the Mission/HRI system.

Every encounter with a recognized person is one of two outcomes, nothing in between:
  +1  yielded       the person let the robot go first: stood still, stepped back or stepped aside
   0  did not yield the person went first: kept walking towards or past the robot, also after a pause,
                    or walked off just as the robot started to pass, or came into the safety distance
After at least MIN_ENCOUNTERS encounters (default 3), the average score over the last WINDOW encounters
(default 5; scoring goes on after the label) sets the person's label:
  share >= GOOD_MIN  "yielder"     -> label good (İyi İnsan): robot stops + blue flash + yields
  share <  GOOD_MIN  "non_yielder" -> label bad (Kötü İnsan): robot red flash + passes without yielding
  fewer than min_encounters: "new" -> the robot observes and scores the encounter on the spot
(default since 12-19: average >= 0.5 = good, below = bad; 2 of 3 or 2 of 4 yields is good). Old +0.5
("hesitated") scores read as 0: the person
did not clearly yield.
"""

import json
import math
import os
import tempfile
import threading
import time

WINDOW = 5
MIN_ENCOUNTERS = 3       # 12-19 (user): a label after 3 encounters, not 5
GOOD_MIN = 0.5           # average score needed for "good" (0.5 and above); below it is "bad"
YIELDER_MIN = GOOD_MIN

SCORE_CLEAR = 1.0        # yielded
SCORE_NONE = 0.0         # did not yield
SCORES = (SCORE_CLEAR, SCORE_NONE)
LABELS = {"yielder": "good", "non_yielder": "bad"}


def normalize_score(val):
    """One encounter score -> 1.0 (yielded) or 0.0 (did not yield).
    Legacy values: 100 -> 1, 50 / 0.5 ("hesitated") -> 0. Anything else below 0.75 is 0."""
    if isinstance(val, bool):
        raise ValueError("Score must be a number.")
    try:
        v = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError("Score must be numeric.") from exc
    if not math.isfinite(v):
        raise ValueError("Score must be finite.")
    if v in (100.0, 50.0):
        v = v / 100.0
    if not (0.0 <= v <= 10.0):
        raise ValueError("Score must be 1 (yielded) or 0 (did not yield).")
    return SCORE_CLEAR if v >= 0.75 else SCORE_NONE


def classify(scores, min_encounters=MIN_ENCOUNTERS, good_min=GOOD_MIN):
    """Return (class, share of yields or None) for a list of 0/1 encounter scores, oldest first."""
    if not scores:
        return "new", None
    mean = sum(scores) / len(scores)
    if len(scores) < min_encounters:
        return "new", mean
    return ("yielder" if mean >= good_min - 1e-9 else "non_yielder"), mean


class YieldBook:
    """{"enabled": bool, "people": {code: {"scores": [float, ...], "encounters": int}}} in JSON."""

    def __init__(self, path, config=None):
        self.path = path
        self.config = config
        self.lock = threading.Lock()
        self.people = {}
        self.enabled = True
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            self.enabled = bool(data.get("enabled", True))
            for code, p in (data.get("people") or {}).items():
                scores = []
                for raw in p.get("scores", []):
                    try:
                        scores.append(normalize_score(raw))
                    except ValueError:
                        pass
                scores = scores[-max(10, self._window()):]
                self.people[str(code)] = {
                    "scores": scores,
                    "encounters": int(p.get("encounters", len(scores))),
                }
        except (OSError, ValueError, AttributeError, TypeError):
            pass

    def _cfg(self, key, default):
        if self.config is None:
            return default
        return self.config.get(key, default)

    def _window(self):
        return max(1, int(self._cfg("window", WINDOW)))

    def _min_enc(self):
        return max(1, int(self._cfg("min_encounters", MIN_ENCOUNTERS)))

    def _good_min(self):
        return float(self._cfg("good_min", GOOD_MIN))

    # ---- reading ----
    def klass(self, code):
        with self.lock:
            p = self.people.get(code)
            w = self._window()
            scores = list(p["scores"][-w:]) if p else []
        return classify(scores, self._min_enc(), self._good_min())[0]

    def label(self, code):
        """Return 'good', 'bad', or None based on analyzed classification."""
        return LABELS.get(self.klass(code))

    def summary(self, code):
        w = self._window()
        min_enc = self._min_enc()
        good_min = self._good_min()
        with self.lock:
            p = self.people.get(code) or {"scores": [], "encounters": 0}
            scores = list(p["scores"][-w:])
            n = p["encounters"]
        k, mean = classify(scores, min_enc, good_min)
        yes = sum(1 for v in scores if v >= SCORE_CLEAR)
        return {
            "code": code,
            "scores": scores,
            "encounters": n,
            "window_count": len(scores),
            "min_encounters": min_enc,
            "window": w,
            "total": round(sum(scores), 2),
            "max_total": round(w * SCORE_CLEAR, 2),
            "yielded": yes,
            "not_yielded": len(scores) - yes,
            "good_min": good_min,
            "score": None if mean is None else round(mean, 2),
            "score_pct": None if mean is None else round(mean * 100),
            "analyzed": len(scores) >= min_enc,
            "needed": max(0, min_enc - len(scores)),
            "class": k,
            "label": LABELS.get(k),
        }

    def listing(self, codes=None):
        with self.lock:
            known = set(self.people)
        return [self.summary(c) for c in sorted(set(codes) if codes is not None else known)]

    # ---- writing ----
    def record(self, code, score):
        val = normalize_score(score)
        w = self._window()
        with self.lock:
            p = self.people.setdefault(code, {"scores": [], "encounters": 0})
            p["scores"] = (p["scores"] + [val])[-w:]
            p["encounters"] += 1
            self._save()

    def set_score(self, code, index, score):
        """Edit one encounter score (index 0 = oldest). index == len adds one; score None removes it."""
        val = None if score is None else normalize_score(score)
        w = self._window()
        with self.lock:
            p = self.people.setdefault(code, {"scores": [], "encounters": 0})
            s = p["scores"]
            if not 0 <= index <= len(s) or (index == len(s) and val is None):
                raise ValueError("No such encounter.")
            if index == len(s):
                if len(s) >= w:
                    s.pop(0)
                s.append(val)
                p["encounters"] += 1
            elif val is None:
                del s[index]
            else:
                s[index] = val
            self._save()

    def set_enabled(self, on):
        with self.lock:
            self.enabled = bool(on)
            self._save()

    def remove(self, code):
        with self.lock:
            if self.people.pop(code, None) is not None:
                self._save()

    def reset(self, code=None):
        with self.lock:
            if code is None:
                self.people = {}
            else:
                self.people.pop(code, None)
            self._save()

    def _save(self):
        d = os.path.dirname(self.path) or "."
        os.makedirs(d, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".yield-")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(
                {"enabled": self.enabled, "people": self.people, "saved": time.strftime("%Y-%m-%dT%H:%M:%S")},
                f,
                indent=1,
                sort_keys=True,
            )
        os.replace(tmp, self.path)


def default_book_path(gallery_path):
    return os.path.join(os.path.dirname(gallery_path) or ".", "yield_history.json")
