"""Power profiles for the Jetson Nano: CPU cores online, top CPU clock and the face detection rate.

Written through sysfs (the teleop container is privileged, its /sys is writable), the same files
nvpmodel uses. nvpmodel sets MAXN at boot; the saved profile is applied when the server starts.
The choice is kept in power_profile.json next to the mission settings.
"""
import json
import os
import threading

CPU_DIR = "/sys/devices/system/cpu"

# face_hz: detections per second while a face is in view; idle_hz: while nobody has been seen
# for FACE_IDLE_AFTER_S (the first detection then switches to face_hz at once).
PROFILES = {
    "performance": {"cores": 4, "max_khz": 1479000, "face_hz": 4.0, "idle_hz": 2.0},
    "balanced": {"cores": 4, "max_khz": 1224000, "face_hz": 4.0, "idle_hz": 2.0},
    "saver": {"cores": 2, "max_khz": 921600, "face_hz": 2.0, "idle_hz": 1.0},
}
DEFAULT = "balanced"
LOW_BATTERY_PCT = 20.0   # on battery at or below this: saver, until charging or 5 points higher (page: "Battery low" at 20%)
FACE_IDLE_AFTER_S = 4.0


class PowerManager:
    def __init__(self, path, cpu_dir=CPU_DIR, log=print):
        self.path = path
        self.cpu_dir = cpu_dir
        self._log = log
        self._lock = threading.Lock()
        self.chosen = DEFAULT
        self.auto_saver = True
        self.auto_active = False  # saver forced by a low battery
        self.error = None
        self._load()

    # -- settings -------------------------------------------------------------------------------
    def _load(self):
        try:
            with open(self.path) as f:
                d = json.load(f)
            if d.get("profile") in PROFILES:
                self.chosen = d["profile"]
            if isinstance(d.get("auto_saver"), bool):
                self.auto_saver = d["auto_saver"]
        except (OSError, ValueError, AttributeError):
            pass

    def _save(self):
        tmp = self.path + ".tmp"
        try:
            os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
            with open(tmp, "w") as f:
                json.dump({"profile": self.chosen, "auto_saver": self.auto_saver}, f)
            os.replace(tmp, self.path)
        except OSError as exc:
            self._log(f"power profile not saved: {exc}")

    @property
    def active(self):
        return "saver" if self.auto_active else self.chosen

    def settings(self):
        return PROFILES[self.active]

    def face_rates(self, cap_hz):
        """(face_hz, idle_hz) of the active profile, never above the configured FACE_HZ."""
        s = self.settings()
        hz = min(s["face_hz"], cap_hz)
        return hz, min(s["idle_hz"], hz)

    # -- sysfs ----------------------------------------------------------------------------------
    def _write(self, rel, value):
        with open(os.path.join(self.cpu_dir, rel), "w") as f:
            f.write(str(value))

    def _read(self, rel):
        try:
            with open(os.path.join(self.cpu_dir, rel)) as f:
                return f.read().strip()
        except OSError:
            return None

    def _cpu_count(self):
        n = 0
        while os.path.isdir(os.path.join(self.cpu_dir, f"cpu{n}")):
            n += 1
        return n

    def apply(self):
        """Write the active profile to the CPU. Returns None, or the error text."""
        s = self.settings()
        err = None
        with self._lock:
            try:
                n = self._cpu_count()
                for i in range(1, n):  # cpu0 cannot go offline; bring cores up before capping
                    want = "1" if i < s["cores"] else "0"
                    if self._read(f"cpu{i}/online") not in (None, want):
                        self._write(f"cpu{i}/online", want)
                avail = sorted(int(x) for x in (self._read("cpu0/cpufreq/scaling_available_frequencies") or "").split())
                top = max([f for f in avail if f <= s["max_khz"]] or avail or [s["max_khz"]])
                cur_min = int(self._read("cpu0/cpufreq/scaling_min_freq") or 0)
                if cur_min > top:
                    self._write("cpu0/cpufreq/scaling_min_freq", min(avail) if avail else top)
                self._write("cpu0/cpufreq/scaling_max_freq", top)
            except (OSError, ValueError) as exc:
                err = f"could not set the CPU: {exc}"
            self.error = err
        if err:
            self._log(f"power profile {self.active}: {err}")
        else:
            self._log(f"power profile {self.active} applied ({s['cores']} cores, up to {s['max_khz'] // 1000} MHz)")
        return err

    def set(self, profile=None, auto_saver=None):
        if profile is not None:
            if profile not in PROFILES:
                raise ValueError(f"unknown profile: {profile}")
            self.chosen = profile
        if auto_saver is not None:
            self.auto_saver = bool(auto_saver)
            if not self.auto_saver:
                self.auto_active = False
        self._save()
        return self.apply()

    def on_battery(self, pct, charging):
        """Called with each battery reading: switch to saver on a low battery and back when it recovers."""
        if pct is None or charging is None:
            return
        low = self.auto_saver and not charging and pct <= LOW_BATTERY_PCT
        recovered = charging or pct > LOW_BATTERY_PCT + 5
        if low and not self.auto_active:
            self.auto_active = True
            self._log(f"battery {pct:.0f}%: switching to the saver profile")
            self.apply()
        elif self.auto_active and recovered:
            self.auto_active = False
            self.apply()

    def state(self):
        online = 1
        n = self._cpu_count()
        for i in range(1, n):
            if self._read(f"cpu{i}/online") == "1":
                online += 1
        cur = self._read("cpu0/cpufreq/scaling_max_freq")
        return {
            "profile": self.chosen,
            "active": self.active,
            "auto_saver": self.auto_saver,
            "auto_active": self.auto_active,
            "cores_online": online if n else None,
            "max_mhz": int(cur) // 1000 if cur and cur.isdigit() else None,
            "error": self.error,
            "profiles": list(PROFILES),
            "levels": {k: {"cores": v["cores"], "max_mhz": v["max_khz"] // 1000} for k, v in PROFILES.items()},
        }
