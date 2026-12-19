"""The robot's small OLED screen: who is in front of the camera, and an animation by their label.

Labels come from the yield score (yield_policy: >= 60 good, <= 40 bad):
  good -> an OK hand that bounces, with sparkles
  bad  -> a middle finger that goes up and down
  none -> a plain face; an unknown face -> a question mark
During an encounter (encounter.py) the text says what the robot does: WAIT (with a blinking stop
sign), YOU GO (it lets the person pass) or I GO (it drives on).

Frames are 128 x 44 mono images (0/255) for the body region of the Duckiebot display (the battery
header above and the page dots below stay as they are). This module has no ROS in it: the server
publishes the frames as DisplayFragment messages.
"""
import threading
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

LABELS = ("good", "bad")
W, H = 128, 44           # display body region
FPS = 4                  # the display driver refreshes at most 5 Hz
HOLD_S = 1.5             # keep showing a person this long after the last detection
TEXT_X = 48              # text column, right of the 44 px picture
NAME_MAX = 13            # characters that fit in the text column at 6 px each

# the classic PIL bitmap font: the same pixels on the robot (PIL 9) and anywhere else
_FONT = getattr(ImageFont, "load_default_imagefont", ImageFont.load_default)()


# ---------------------------------------------------------------- drawing

def _rrect(d, box, radius, **kw):
    """Rounded rectangle whose corners fit the box (PIL 9 on the robot fails on narrow ones)."""
    x0, y0, x1, y1 = box
    r = max(0, min(radius, (x1 - x0 - 2) // 2, (y1 - y0 - 2) // 2))
    if r:
        d.rounded_rectangle(box, radius=r, **kw)
    else:
        d.rectangle(box, **kw)

def _finger(d, x0, top, x1, bottom):
    """A finger: white, with a black edge so neighbours stay apart on a 1-bit screen."""
    _rrect(d, (x0, top, x1, bottom), 3, fill=255, outline=0)


def _middle_finger(d, lift):
    """Back of a fist; the middle finger raised by `lift` (0 = folded, 1 = all the way up)."""
    d.rectangle((14, 40, 32, 43), fill=255)                        # wrist
    _rrect(d, (8, 20, 37, 41), 6, fill=255)       # fist
    for x in (8, 15, 22, 29):                                      # folded fingers (knuckles)
        _rrect(d, (x, 15, x + 8, 25), 3, fill=255, outline=0)
    if lift > 0:
        top = int(round(15 - 14 * lift))
        _finger(d, 15, top, 23, 25)
    _rrect(d, (4, 27, 25, 33), 3, fill=255, outline=0)  # thumb across the front


def _ok_hand(d, dy):
    """Palm facing out: thumb and index make a ring, three fingers up. dy shifts it down."""
    d.rectangle((18, 40 + dy, 34, 43), fill=255)                   # wrist
    _rrect(d, (14, 21 + dy, 38, 41 + dy), 6, fill=255)   # palm
    _finger(d, 30, 9 + dy, 37, 26 + dy)                            # pinky
    _finger(d, 23, 4 + dy, 30, 26 + dy)                            # ring
    _finger(d, 16, 2 + dy, 23, 26 + dy)                            # middle
    d.ellipse((1, 17 + dy, 20, 36 + dy), outline=255, width=4)     # the "O": thumb + index


def _sparkle(d, x, y, r):
    d.line((x - r, y, x + r, y), fill=255)
    d.line((x, y - r, x, y + r), fill=255)


def _stop_sign(d, k):
    """A blinking octagon: filled, then outlined."""
    r, cx, cy = 18, 22, 21
    pts = [(cx + r * c, cy + r * s) for c, s in ((0.38, -0.92), (0.92, -0.38), (0.92, 0.38), (0.38, 0.92),
                                                   (-0.38, 0.92), (-0.92, 0.38), (-0.92, -0.38), (-0.38, -0.92))]
    if k % 2 == 0:
        d.polygon(pts, fill=255)
        d.rectangle((cx - 10, cy - 2, cx + 10, cy + 2), fill=0)   # a bar: "no entry"
    else:
        d.polygon(pts, outline=255)
        d.polygon([(x + (cx - x) * 0.12, y + (cy - y) * 0.12) for x, y in pts], outline=255)


def _label_picture(d, label, k):
    if label == "bad":
        _middle_finger(d, _BAD_LIFT[k % len(_BAD_LIFT)])
    elif label == "good":
        phase = k % 4
        _ok_hand(d, 2 if phase in (0, 3) else 0)
        if phase == 1:
            _sparkle(d, 41, 5, 3)
            _sparkle(d, 4, 4, 2)
        elif phase == 2:
            _sparkle(d, 42, 14, 2)
            _sparkle(d, 8, 9, 3)
    else:
        _plain_face(d)


def _plain_face(d):
    d.ellipse((4, 2, 40, 38), outline=255, width=2)
    d.rectangle((14, 14, 16, 17), fill=255)
    d.rectangle((28, 14, 30, 17), fill=255)
    d.line((15, 28, 29, 28), fill=255, width=2)


def _question(img, d, k):
    d.ellipse((4, 2, 40, 38), outline=255, width=2)
    _text(img, 17, 9 if k % 2 == 0 else 11, "?", scale=2)


def _text(img, x, y, s, scale=1):
    """Bitmap text; scale 2 doubles the pixels (no blur on a 1-bit screen)."""
    if scale == 1:
        ImageDraw.Draw(img).text((x, y), s, fill=255, font=_FONT)
        return
    box = ImageDraw.Draw(img).textbbox((0, 0), s, font=_FONT)
    tw, th = box[2], box[3]
    small = Image.new("L", (tw, th), 0)
    ImageDraw.Draw(small).text((0, 0), s, fill=255, font=_FONT)
    img.paste(255, (x, y), small.resize((tw * scale, th * scale), Image.NEAREST))


# middle finger: down, half, up, up, half  (5 frames at 4 Hz: ~1.25 s a cycle)
_BAD_LIFT = (0.0, 0.5, 1.0, 1.0, 0.5)


MODE_TEXT = {"wait": "WAIT", "you_go": "YOU GO", "i_go": "I GO"}


def render_frame(name, label, k, mode=None):
    """Frame k for this person (name None = an unknown face). mode: an encounter's "wait", "you_go"
    or "i_go", else None. 44 x 128, 0/255."""
    img = Image.new("L", (W, H), 0)
    d = ImageDraw.Draw(img)
    if mode in MODE_TEXT:
        if mode == "wait":
            _stop_sign(d, k)
        elif name is None:
            _question(img, d, k)
        else:
            _label_picture(d, label, k)
        shown = "Someone" if name is None else (name if len(name) <= NAME_MAX else name[:NAME_MAX - 1] + "~")
        _text(img, TEXT_X, 4, shown)
        _text(img, TEXT_X, 18, MODE_TEXT[mode], scale=2)
    elif name is None:
        _question(img, d, k)
        _text(img, TEXT_X, 4, "Someone")
        _text(img, TEXT_X, 22, "unknown")
    else:
        _label_picture(d, label, k)
        shown = name if len(name) <= NAME_MAX else name[:NAME_MAX - 1] + "~"
        _text(img, TEXT_X, 4, shown)
        if label == "good":
            _text(img, TEXT_X, 18, "GOOD", scale=2)
        elif label == "bad":
            _text(img, TEXT_X, 18, "BAD", scale=2)
        else:
            _text(img, TEXT_X, 22, "no label")
    return (np.asarray(img) > 127).astype(np.uint8) * 255


# ---------------------------------------------------------------- the screen loop

class PersonDisplay:
    """Fed with each detection's faces (largest first); publishes animation frames at FPS while
    someone is in view. publish(frame) gets a 44 x 128 uint8 array. A frame left unrefreshed
    expires on the display by itself (the fragment's TTL), so nothing has to be cleared."""

    def __init__(self, publish, label_of, encounter=None, clock=time.monotonic, hold_after=None):
        self.publish = publish
        self.label_of = label_of        # code -> "good" | "bad" | None
        self.encounter = encounter      # -> (code or None, mode) during an encounter, else None
        self.clock = clock
        self.hold_after = hold_after    # -> seconds the good/bad animation goes on after an encounter
        self._enc_name = None           # the person of the encounter being shown
        self._after = None              # (name, label, until): the animation still running after it
        self.lock = threading.Lock()
        self.person = None      # (name or None, ) of the face being shown
        self.seen = -1e9
        self._override = None
        self._override_until = -1e9
        self.k = 0
        self.running = True
        self.error = None

    def set_override(self, name, label, mode, duration_s=4.0):
        """Temporarily show a specific person/label/mode on the OLED for testing."""
        if mode is not None and mode not in MODE_TEXT:
            raise ValueError(f"Unknown display mode: {mode}")
        with self.lock:
            self._override = (name, label, mode)
            self._override_until = self.clock() + max(0.2, float(duration_s))
            self.k = 0

    def clear_override(self):
        with self.lock:
            self._override = None
            self._override_until = -1e9

    def update(self, faces):
        """faces: this detection's faces, largest first; a recognized face has an "id"."""
        if not faces:
            return
        named = [f for f in faces if f.get("id")]
        who = named[0]["id"] if named else None
        with self.lock:
            if self.person is None or self.person[0] != who:
                self.k = 0
            self.person = (who,)
            self.seen = self.clock()

    def current(self):
        """(name, label) being shown, or None when nobody is in view."""
        with self.lock:
            if self.person is None or self.clock() - self.seen > HOLD_S:
                return None
            name = self.person[0]
        return name, (self.label_of(name) if name else None)

    def step(self):
        with self.lock:
            if self._override is not None and self.clock() < self._override_until:
                ov = self._override
            else:
                self._override = None
                ov = None
        if ov is not None:
            name, label, mode = ov
        else:
            enc = self.encounter() if self.encounter else None
            now = self.clock()
            if enc is not None:
                name, mode = enc
                label = self.label_of(name) if name else None
                with self.lock:
                    self._enc_name, self._after = name, None
            else:
                with self.lock:
                    ended, self._enc_name = self._enc_name, None
                if ended:
                    # the encounter just ended: a good / bad person's animation goes on a while (the
                    # label may be new: decided by this encounter's score)
                    lbl = self.label_of(ended)
                    hold = float(self.hold_after()) if self.hold_after else 0.0
                    if lbl in LABELS and hold > 0:
                        with self.lock:
                            self._after = (ended, lbl, now + hold)
                cur = self.current()
                with self.lock:
                    after = self._after if self._after is not None and now < self._after[2] else None
                    if after is None:
                        self._after = None
                if after is not None and (cur is None or cur[0] in (None, after[0])):
                    name, label, mode = after[0], after[1], None
                elif cur is None:
                    return False
                else:
                    (name, label), mode = cur, None
        with self.lock:
            k = self.k
            self.k += 1
        self.publish(render_frame(name, label, k, mode))
        return True

    def loop(self):
        period = 1.0 / FPS
        while self.running:
            t0 = time.monotonic()
            try:
                self.step()
                self.error = None
            except Exception as exc:  # the display is optional: never take the server down
                self.error = str(exc)
            time.sleep(max(0.05, period - (time.monotonic() - t0)))
