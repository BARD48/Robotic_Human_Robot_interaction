"""DuckieBattery reader: the battery's own USB serial stream, read here instead of device-health.

device-health's battery driver spins on its serial port (about one full CPU core on the Nano) just
to report these numbers. This reader blocks on the port with a 1 s timeout instead: almost no CPU.

The battery sends one line per second, JSON with NUL padding and a space after the minus sign:
    {"SOC(%)": \\x00  100\\x00,"CellVoltage(mV)":\\x00 4182\\x00,"Current(mA)":\\x00-  53\\x00, ...}
Current is positive while charging, negative while the battery powers the robot.

While device-health still answers on its port, this reader leaves the serial port alone (two
readers on one port would each get half the lines), so it is safe with device-health on or off.
"""
import json
import os
import re
import stat
import termios
import threading
import time
import urllib.request

READY_ID = ("04d8", "ecb7")  # battery firmware running (device-health: BATTERY_PCB16_READY_*)
BOOT_ID = ("16d0", "0557")   # battery in its bootloader: no data until it is power-cycled/updated
USB_DIR = "/sys/bus/usb/devices"
HEALTH_URL = os.environ.get("HEALTH_URL", "http://127.0.0.1:8085/")
FRESH_S = 10.0          # data older than this is not shown
HEALTH_RECHECK_S = 30.0
_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _usb_devices(usb_dir=USB_DIR):
    try:
        names = os.listdir(usb_dir)
    except OSError:
        return
    for n in names:
        try:
            with open(os.path.join(usb_dir, n, "idVendor")) as f:
                vid = f.read().strip().lower()
            with open(os.path.join(usb_dir, n, "idProduct")) as f:
                pid = f.read().strip().lower()
        except OSError:
            continue
        yield os.path.join(usb_dir, n), (vid, pid)


def usb_mode(usb_dir=USB_DIR):
    """'ready' / 'boot' from the battery board's USB id, None when it is not on USB."""
    for _, ids in _usb_devices(usb_dir):
        if ids == READY_ID:
            return "ready"
        if ids == BOOT_ID:
            return "boot"
    return None


def find_tty(usb_dir=USB_DIR):
    """(name, 'major:minor') of the ready battery's tty, e.g. ('ttyACM0', '166:0'), or None."""
    for path, ids in _usb_devices(usb_dir):
        if ids != READY_ID:
            continue
        try:
            for sub in sorted(os.listdir(path)):
                tdir = os.path.join(path, sub, "tty")
                if os.path.isdir(tdir):
                    for name in sorted(os.listdir(tdir)):
                        with open(os.path.join(tdir, name, "dev")) as f:
                            return name, f.read().strip()
        except OSError:
            continue
    return None


def _node_for(name, majmin):
    """Path of a device node for the tty. A container's /dev is fixed at its start: a battery that
    came back as another ttyACM after that has no node there, so make one (privileged container)."""
    path = "/dev/" + name
    if os.path.exists(path):
        return path
    major, minor = (int(x) for x in majmin.split(":"))
    try:
        os.mknod(path, stat.S_IFCHR | 0o660, os.makedev(major, minor))
        return path
    except OSError:
        return None


_NUM = re.compile(r"-\s+")


def parse_line(raw):
    """One battery line -> dict of the fields the page shows, or None for anything else."""
    text = raw.replace(b"\x00", b"").decode("utf-8", "ignore").strip()
    if "SOC(%)" not in text or not text.startswith("{"):
        return None
    try:
        d = json.loads(_NUM.sub("-", text))
        return {
            "percentage": float(d["SOC(%)"]),
            "temperature": round(float(d["CellTemp(degK)"]) - 273.15, 2),
            "cell_voltage": round(float(d["CellVoltage(mV)"]) / 1000, 2),
            "input_voltage": round(float(d["ChargerVoltage(mV)"]) / 1000, 2),
            "current": round(float(d["Current(mA)"]) / 1000, 3),
            "cycle_count": int(d["CycleCount"]),
            "time_to_empty": int(float(d["TimeToEmpty(min)"]) * 60),
        }
    except (ValueError, KeyError, TypeError):
        return None


def _health_up():
    try:
        with _opener.open(HEALTH_URL, timeout=0.5):
            return True
    except Exception:
        return False


class BatteryReader:
    def __init__(self, log=print):
        self._log = log
        self._lock = threading.Lock()
        self._data = None
        self._t = 0.0
        self.owns_port = False
        self.state = "starting"  # starting | device-health | no-battery | reading | error
        self._stop = False
        threading.Thread(target=self._run, name="battery", daemon=True).start()

    def stop(self):
        self._stop = True

    def snapshot(self):
        """Latest battery numbers (device-health's field names), or None if none are fresh."""
        with self._lock:
            if self._data is None or time.monotonic() - self._t > FRESH_S:
                return None
            d = dict(self._data)
        d["present"] = True
        d["charging"] = d["input_voltage"] >= 2.5  # same rule as device-health
        return d

    def _set_state(self, s):
        if s != self.state:
            self.state = s
            self._log(f"battery reader: {s}")

    def _run(self):
        while not self._stop:
            if _health_up():
                self._set_state("device-health")  # it owns the port; /system asks it instead
                time.sleep(HEALTH_RECHECK_S)
                continue
            found = find_tty()
            if found is None:
                self._set_state("no-battery")  # not on USB, or in boot mode
                time.sleep(5.0)
                continue
            path = _node_for(*found)
            if path is None:
                self._set_state("error")
                time.sleep(10.0)
                continue
            try:
                self._read_port(path)
            except OSError as exc:
                self._log(f"battery reader: port closed ({exc})")
            finally:
                self.owns_port = False
            # never reopen at once: the battery's board was seen to reset when its port closed, and a quick
            # close/open pair might look like a double reset (its bootloader). Keep the port open.
            time.sleep(5.0)

    def _read_port(self, path):
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        try:
            a = termios.tcgetattr(fd)
            a[0] = 0
            a[1] = 0
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[3] = 0
            a[4] = a[5] = termios.B9600
            a[6][termios.VMIN] = 0
            a[6][termios.VTIME] = 10  # read() returns after 1 s without data: no busy loop
            termios.tcsetattr(fd, termios.TCSANOW, a)
            self.owns_port = True
            buf = b""
            last_data = time.monotonic()
            next_health = time.monotonic() + HEALTH_RECHECK_S
            while not self._stop:
                t_read = time.monotonic()
                chunk = os.read(fd, 1024)
                now = time.monotonic()
                if not chunk and now - t_read < 0.5:
                    # an empty read before the 1 s timeout: the device hung up (unplugged / re-enumerated)
                    if find_tty() is None:
                        return
                    time.sleep(0.5)
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        d = parse_line(line)
                        if d is not None:
                            with self._lock:
                                self._data, self._t = d, now
                            last_data = now
                            self._set_state("reading")
                    buf = buf[-4096:]
                if now - last_data > 15.0:
                    self._set_state("error")
                    return  # the battery stopped talking: reopen (it may have re-enumerated)
                if now > next_health:
                    next_health = now + HEALTH_RECHECK_S
                    if _health_up():
                        return  # device-health was started again: hand the port back
        finally:
            os.close(fd)
