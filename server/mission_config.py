"""Editable mission parameters stored atomically as JSON on the robot."""

import json
import math
import os
import tempfile
import threading
import time

# (default, type, min_val, max_val) -- min/max are None for booleans.
SPECS = {
    # Movement
    "walk_distance_m": (1.5, float, 0.3, 5.0),
    "walk_speed": (0.30, float, 0.15, 0.50),
    "walk_loop": (False, bool, None, None),
    "encounter_speed": (0.25, float, 0.15, 0.40),
    "safety_m": (0.15, float, 0.10, 0.40),
    # Detection & stop
    "engage_m": (2.0, float, 1.5, 3.0),     # 12-19 evening: at least 1.5 (was 0.5), see encounter.ENGAGE_OVER_ID_M
    "identify_m": (1.0, float, 0.5, 2.0),   # stopping distance (12-20: for everyone): approach slowly up to this close
    "min_stop_s": (1.5, float, 0.3, 4.0),
    "id_wait_s": (2.0, float, 1.0, 8.0),
    "enroll_wait_s": (3.5, float, 2.0, 10.0),
    "auto_enroll": (True, bool, None, None),
    "cooldown_s": (6.0, float, 2.0, 15.0),
    # Did the person yield? (+1 yielded / 0 did not yield, nothing in between)
    "wait_detect_s": (3.0, float, 0.6, 6.0),
    "observe_max_s": (6.0, float, 2.0, 12.0),
    "approach_m": (0.20, float, 0.10, 0.50),
    "still_m": (0.10, float, 0.03, 0.30),
    # Analysis & labels: share of yields over the last `window` encounters
    "min_encounters": (3, int, 1, 10),
    "window": (5, int, 1, 10),
    "good_min": (0.50, float, 0.10, 1.00),
    "update_score_after_label": (True, bool, None, None),
    "observe_after_label": (True, bool, None, None),
    # 12-20 experiment: back-and-forth laps; the first detect_laps only observe, then act on the label
    "experiment_laps": (5, int, 0, 20),      # 0: endless
    "detect_laps": (3, int, 0, 20),   # 12-20: a labeled person is observed like a new one (no blue/red shortcut)
    # Good/Bad actions & LEDs
    "good_yield_wait_s": (5.0, float, 1.0, 15.0),
    "good_pass_if_waits": (True, bool, None, None),
    "bad_stop_s": (4.0, float, 0.0, 8.0),   # 12-20: was 0.5 (max 2.5): the robot seemed to ignore a bad person
    "display_hold_s": (5.0, float, 0.0, 10.0),   # OLED: the good/bad animation goes on this long after an encounter
    "led_enabled": (True, bool, None, None),
    "red_flash_hz": (5.0, float, 1.0, 10.0),
    "blue_flash_hz": (3.0, float, 1.0, 10.0),
}

DEFAULTS = {k: v[0] for k, v in SPECS.items()}

# A stored file older than this version gets these values once (user request 12-19: label after 3
# encounters, good from an average of 0.5, scoring goes on after the label). The next save writes VERSION.
# A callable gets the values and returns the changes (12-19 evening: a noticing distance of 1.5 m or
# less (the plan had set 1.0; loading clamps it to the new 1.5 floor) goes up to 1.8 m, so a person is
# seen in time to approach and recognize).
VERSION = 3
MIGRATE = {
    2: {"min_encounters": 3, "good_min": 0.50, "update_score_after_label": True},
    3: lambda v: {"engage_m": 1.8} if float(v.get("engage_m", 2.0)) <= 1.5 else {},
}

# Settings of the old +1 / +0.5 / 0 scoring. A stored file or a page still open from before may send them:
# they are skipped, never an error.
RETIRED = frozenset(("score_yield", "score_hesitate", "score_no_yield", "hesitate_min_s", "close_m", "bad_max"))


def _coerce_value(key, val):
    if key not in SPECS:
        raise ValueError(f"Unknown mission setting: {key}")
    _, typ, lo, hi = SPECS[key]
    if typ is bool:
        if isinstance(val, bool):
            return val
        if isinstance(val, (int, float)) and not isinstance(val, bool) and val in (0, 1):
            return bool(val)
        if isinstance(val, str):
            low = val.strip().lower()
            if low in ("true", "1", "yes", "on"):
                return True
            if low in ("false", "0", "no", "off"):
                return False
        raise ValueError(f"{key} must be a boolean.")
    if isinstance(val, bool):
        raise ValueError(f"{key} must be a number.")
    try:
        num = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{key} must be numeric.") from exc
    if not math.isfinite(num):
        raise ValueError(f"{key} must be finite.")
    if typ is int:
        iv = int(round(num))
        return max(lo, min(hi, iv))
    return round(max(lo, min(hi, num)), 3)


def default_config_path(gallery_path):
    """Store mission_config.json next to the gallery/yield files."""
    return os.path.join(os.path.dirname(gallery_path) or ".", "mission_config.json")


class MissionConfig:
    """Thread-safe persistent configuration for the Mission tab and HRI state machine."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.values = dict(DEFAULTS)
        self.loaded_from_disk = False
        self._load()

    def _load(self):
        if not os.path.isfile(self.path):
            return
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                return
            raw = data.get("values", data)
            if not isinstance(raw, dict):
                return
            candidate = dict(DEFAULTS)
            for k, v in raw.items():
                if k in SPECS:
                    try:
                        candidate[k] = _coerce_value(k, v)
                    except ValueError:
                        pass
            version = data.get("version", 1) if isinstance(data.get("version", 1), int) else 1
            for v in sorted(MIGRATE):
                if version < v:
                    m = MIGRATE[v]
                    candidate.update(m(candidate) if callable(m) else m)
            self.values = candidate
            self.loaded_from_disk = True
        except (OSError, ValueError, TypeError):
            pass

    def get(self, key, fallback=None):
        with self.lock:
            if key in self.values:
                return self.values[key]
            return DEFAULTS.get(key, fallback)

    def all(self):
        with self.lock:
            return dict(self.values)

    def update(self, patch):
        if not isinstance(patch, dict):
            raise ValueError("Settings payload must be a JSON object.")
        with self.lock:
            candidate = dict(self.values)
            for k, v in patch.items():
                if k in RETIRED:
                    continue
                candidate[k] = _coerce_value(k, v)
            self.values = candidate
            self._save()
            return dict(self.values)

    def reset(self):
        with self.lock:
            self.values = dict(DEFAULTS)
            self._save()
            return dict(self.values)

    def _save(self):
        d = os.path.dirname(self.path) or "."
        os.makedirs(d, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".mission-cfg-")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(
                {"values": self.values, "version": VERSION, "saved": time.strftime("%Y-%m-%dT%H:%M:%S")},
                f,
                indent=2,
                sort_keys=True,
            )
        os.chmod(tmp, 0o644)
        os.replace(tmp, self.path)
