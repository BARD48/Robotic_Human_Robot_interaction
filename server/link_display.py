"""A page on the robot's OLED with the web UI's address and a QR code for it.

The page is its own display page (the robot's button steps through the pages): the address is read
every couple of seconds (Wi-Fi first, then the cable), and when it changes the page is redrawn, so a
new hotspot or DHCP address shows up by itself. The QR code is the URL, drawn with qr_code.py.

Frames are 128 x 60: the header (16 rows, drawn above the battery and network icons on this page
only) and the body (44 rows). The 4-row footer with the page dots is left to the display driver.
This module has no ROS in it: the server publishes the frames as DisplayFragment messages.
"""
import subprocess
import threading
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import qr_code

W, H = 128, 60          # header + body
PERIOD_S = 2.0          # address check and republish (the fragments' TTL is longer)
COLS = 11               # characters that fit right of the code at 6 px each
TEXT_X = 61
IFACES = (("wlan0", "Wi-Fi"), ("eth0", "Kablo"))

_FONT = getattr(ImageFont, "load_default_imagefont", ImageFont.load_default)()


def iface_ipv4(iface):
    """The interface's first IPv4 address, or None."""
    try:
        import netifaces
        addrs = netifaces.ifaddresses(iface).get(netifaces.AF_INET) or []
        return addrs[0]["addr"] if addrs else None
    except ImportError:
        pass
    except ValueError:  # no such interface
        return None
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show", "dev", iface],
                             capture_output=True, text=True, timeout=2).stdout.split()
        return out[out.index("inet") + 1].split("/")[0] if "inet" in out else None
    except Exception:
        return None


def current_address():
    """(ip, label) of the first interface with an address, Wi-Fi first; (None, None) if none."""
    for iface, label in IFACES:
        ip = iface_ipv4(iface)
        if ip and not ip.startswith("127."):
            return ip, label
    return None, None


def _wrap(s, cols=COLS):
    """An address too long for one line, in two: broken after the dot nearest the middle
    (192.168.77.2 -> 192.168. / 77.2), else hard at cols."""
    if len(s) <= cols:
        return [s]
    dots = [i + 1 for i, c in enumerate(s) if c == "." and i + 1 <= cols and len(s) - i - 1 <= cols]
    cut = min(dots, key=lambda i: (abs(i - len(s) / 2), -i)) if dots else cols
    return [s[:cut]] + _wrap(s[cut:], cols)


def render_link(ip, port, label):
    """128 x 60 frame, 0/255: a lit square with the QR code on the left, the address on the right."""
    img = Image.new("L", (W, H), 0)
    d = ImageDraw.Draw(img)
    if not ip:
        d.text((4, 14), "Ag baglantisi yok", fill=255, font=_FONT)
        d.text((4, 30), "Wi-Fi ya da kablo", fill=255, font=_FONT)
        d.text((4, 42), "bekleniyor...", fill=255, font=_FONT)
        return np.asarray(img)
    url = f"http://{ip}:{port}"
    rows = qr_code.encode(url)
    n = len(rows)
    scale = 2 if n * 2 + 8 <= H - 2 else 1
    side = n * scale + 8              # the code and a lit quiet zone around it
    x0, y0 = 0, (H - side) // 2
    d.rectangle((x0, y0, x0 + side - 1, y0 + side - 1), fill=255)
    for y, row in enumerate(rows):
        for x, dark in enumerate(row):
            if dark:
                px, py = x0 + 4 + x * scale, y0 + 4 + y * scale
                d.rectangle((px, py, px + scale - 1, py + scale - 1), fill=0)
    lines = ["Arayuz:"] + _wrap(ip) + [f":{port}", label]
    y = 0 if len(lines) > 4 else 4
    for line in lines[:5]:
        d.text((TEXT_X, y), line, fill=255, font=_FONT)
        y += 12
    return np.asarray(img)


class LinkDisplay:
    """Publishes the link page every PERIOD_S; redraws it only when the address changes.
    publish(frame) gets a 60 x 128 uint8 array."""

    def __init__(self, publish, port, address=current_address):
        self.publish = publish
        self.port = port
        self.address = address
        self.lock = threading.Lock()
        self.shown = None
        self.frame = None
        self.running = True
        self.error = None

    def url(self):
        with self.lock:
            ip = self.shown[0] if self.shown else None
        return f"http://{ip}:{self.port}" if ip else None

    def step(self):
        ip, label = self.address()
        with self.lock:
            if (ip, label) != self.shown or self.frame is None:
                self.frame = render_link(ip, self.port, label)
                self.shown = (ip, label)
            frame = self.frame
        self.publish(frame)

    def loop(self):
        while self.running:
            try:
                self.step()
                self.error = None
            except Exception as exc:  # the screen is optional: never take the server down
                self.error = str(exc)
            time.sleep(PERIOD_S)
