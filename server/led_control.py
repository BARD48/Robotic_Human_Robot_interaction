"""Direct Duckiebot LED flasher / headlight controller (ROS-free core + ROS helper).

Publishes 5-LED patterns ([FL, RL, TOP, RR, FR]) to /{vehicle}/led_emitter_node/led_pattern
(subscribed by led_driver_node) while also exposing live flash state for the web UI preview.
"""

import threading
import time

NUM_LEDS = 5
MODES = ("off", "red_solid", "blue_solid", "red_flash", "blue_flash")

COLOR_SPEC = {
    "off": ((0.0, 0.0, 0.0, 0.0), "switchedoff"),
    "red": ((1.0, 0.0, 0.0, 1.0), "red"),
    "blue": ((0.0, 0.25, 1.0, 1.0), "blue"),
}

DEFAULT_HZ = {
    "red_flash": 5.0,
    "blue_flash": 3.0,
}


def _mode_color(mode):
    if mode.startswith("red"):
        return "red"
    if mode.startswith("blue"):
        return "blue"
    return "off"


def _is_flash(mode):
    return mode.endswith("_flash")


class LedController:
    """Manages solid and flashing red/blue LED states and calls publish_fn on transitions."""

    def __init__(self, publish_fn=None, get_subscribers=None, topic="", clock=time.monotonic,
                 config=None, init_error=None, start_thread=True):
        self._publish_fn = publish_fn
        self._get_subscribers = get_subscribers
        self.topic = topic or ""
        self._clock = clock
        self.config = config
        self.error = init_error

        self._cond = threading.Condition()
        self._running = True
        self.mode = "off"
        self.lit = False
        self.color = "off"
        self.hz = 0.0
        self.source = "mission"
        self.expires_at = None
        self._next_toggle = None

        self._thread = None
        if start_thread:
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()

    def _cfg(self, key, default):
        if self.config is None:
            return default
        return self.config.get(key, default)

    def _publish(self, color_key):
        if self._publish_fn is None:
            return
        rgba, name = COLOR_SPEC.get(color_key, COLOR_SPEC["off"])
        try:
            self._publish_fn([rgba] * NUM_LEDS, [name] * NUM_LEDS)
            self.error = None
        except Exception as exc:
            self.error = str(exc)

    def _apply_off_locked(self, publish_twice=False):
        was_lit = self.lit or self.mode != "off"
        self.mode = "off"
        self.lit = False
        self.color = "off"
        self.hz = 0.0
        self.expires_at = None
        self._next_toggle = None
        if was_lit or publish_twice:
            self._publish("off")
            if publish_twice:
                self._publish("off")

    def set_mode(self, mode, duration=None, hz=None, source="mission"):
        if mode not in MODES:
            raise ValueError(f"Invalid LED mode: {mode}")
        if duration is not None:
            duration = float(duration)
            if duration <= 0:
                raise ValueError("duration must be > 0")
        now = self._clock()
        with self._cond:
            if mode == "off":
                self._apply_off_locked(publish_twice=True)
                self._cond.notify_all()
                return self.status_locked(now)

            if source == "mission" and not bool(self._cfg("led_enabled", True)):
                # Skip physical publish when mission LEDs are disabled in settings; keep logical off.
                self.mode = "off"
                self.lit = False
                self.color = "off"
                self.hz = 0.0
                self.source = source
                self.expires_at = None
                self._next_toggle = None
                self._cond.notify_all()
                return self.status_locked(now)

            eff_hz = 0.0
            if _is_flash(mode):
                if hz is not None:
                    eff_hz = max(0.5, min(20.0, float(hz)))
                else:
                    cfg_key = "red_flash_hz" if mode == "red_flash" else "blue_flash_hz"
                    eff_hz = max(0.5, min(20.0, float(self._cfg(cfg_key, DEFAULT_HZ[mode]))))

            same_active = (
                self.mode == mode
                and self.source == source
                and source == "mission"
                and duration is None
                and self.expires_at is None
                and abs(self.hz - eff_hz) < 1e-6
            )
            if same_active:
                return self.status_locked(now)

            self.mode = mode
            self.source = source
            self.hz = eff_hz
            self.expires_at = (now + duration) if duration is not None else None
            self.lit = True
            self.color = _mode_color(mode)
            if _is_flash(mode):
                self._next_toggle = now + 0.5 / eff_hz
            else:
                self._next_toggle = None
            self._publish(self.color)
            self._cond.notify_all()
            return self.status_locked(now)

    def off(self):
        with self._cond:
            self._apply_off_locked(publish_twice=True)
            self._cond.notify_all()

    def step(self, now=None):
        """Advance flash/expiry timer once (useful for deterministic unit tests)."""
        now = self._clock() if now is None else now
        with self._cond:
            return self._step_locked(now)

    def _step_locked(self, now):
        if self.mode == "off":
            return None
        if self.expires_at is not None and now >= self.expires_at:
            self._apply_off_locked(publish_twice=True)
            return None
        if _is_flash(self.mode) and self._next_toggle is not None and now >= self._next_toggle:
            half = 0.5 / max(0.5, self.hz)
            # Advance cleanly past any missed cycles without catching up with rapid publishes.
            while self._next_toggle <= now:
                self.lit = not self.lit
                self._next_toggle += half
            self.color = _mode_color(self.mode) if self.lit else "off"
            self._publish(self.color)
        waits = []
        if self.expires_at is not None:
            waits.append(max(0.01, self.expires_at - now))
        if self._next_toggle is not None:
            waits.append(max(0.01, self._next_toggle - now))
        return min(waits) if waits else 0.5

    def _loop(self):
        with self._cond:
            while self._running:
                if self.mode == "off":
                    self._cond.wait(timeout=1.0)
                    continue
                wait_s = self._step_locked(self._clock())
                if wait_s is not None and self._running:
                    self._cond.wait(timeout=wait_s)

    def close(self):
        with self._cond:
            self._running = False
            self._apply_off_locked(publish_twice=True)
            self._cond.notify_all()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def status_locked(self, now=None):
        now = self._clock() if now is None else now
        subs = 0
        if self._get_subscribers is not None:
            try:
                subs = int(self._get_subscribers())
            except Exception:
                subs = 0
        exp = None
        if self.expires_at is not None:
            exp = round(max(0.0, self.expires_at - now), 2)
        return {
            "available": self._publish_fn is not None and self.error is None,
            "topic": self.topic,
            "subscribers": subs,
            "mode": self.mode,
            "color": self.color,
            "lit": bool(self.lit),
            "hz": round(self.hz, 2),
            "source": self.source,
            "expires_in": exp,
            "error": self.error,
        }

    def status(self):
        now = self._clock()
        with self._cond:
            self._step_locked(now)
            return self.status_locked(now)


def make_ros_led_publisher(vehicle):
    """Create a ROS LEDPattern publisher for /{vehicle}/led_emitter_node/led_pattern.

    Returns (publish_fn, get_subscribers_fn, topic, error_str).
    """
    topic = f"/{vehicle}/led_emitter_node/led_pattern"
    try:
        import rospy
        from duckietown_msgs.msg import LEDPattern
        from std_msgs.msg import ColorRGBA

        pub = rospy.Publisher(topic, LEDPattern, queue_size=1)

        def publish(rgb_tuples, color_names):
            msg = LEDPattern()
            msg.header.stamp = rospy.Time.now()
            msg.color_list = list(color_names)
            msg.rgb_vals = [
                ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
                for r, g, b, a in rgb_tuples
            ]
            msg.color_mask = [1] * len(rgb_tuples)
            msg.frequency = 0.0
            msg.frequency_mask = [0] * len(rgb_tuples)
            pub.publish(msg)

        return publish, pub.get_num_connections, topic, None
    except Exception as exc:
        return None, None, topic, str(exc)
