"""Drive command path test, on a laptop (no ROS, no robot): the real TeleopHandler and
TeleopState.drive_cmd with stubbed ROS modules. Checks keep-alive, the seq check (a late
command never undoes a newer one), ordering under concurrency, and the error paths.
usage: python tools/test_drive_cmd.py [server dir]"""
import http.client
import json
import random
import socket
import sys
import threading
import time
import os
import types

SERVER_DIR = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "server")


def stub(name, **attrs):
    m = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


class Msg:
    def __init__(self, *a, **k):
        pass


stub("rospy", is_shutdown=lambda: False, Time=types.SimpleNamespace(now=lambda: 0))
stub("duckietown_msgs"); stub("duckietown_msgs.msg", WheelsCmdStamped=Msg, WheelEncoderStamped=Msg)
stub("sensor_msgs"); stub("sensor_msgs.msg", CompressedImage=Msg, Range=Msg, Imu=Msg)
stub("std_msgs"); stub("std_msgs.msg", String=Msg)
sys.path.insert(0, SERVER_DIR)
import duckie_teleop_server as srv  # noqa: E402


class FakeState:
    drive_cmd = srv.TeleopState.drive_cmd
    _dlog = srv.TeleopState._dlog

    def __init__(self):
        self.drive_log = srv.collections.deque(maxlen=1500)
        self.cmd_lock = threading.Lock()
        self.cmd_seq = {}
        self.route = None
        self.led = None
        self.operator = None
        self.applied = []  # (left, right)
        self.running = True
        self.last_poll = self.last_view = 0

    def set_wheels(self, left, right):
        time.sleep(random.uniform(0, 0.002))  # a publish takes a moment: lets threads interleave
        self.applied.append((left, right))

    def save_gyro_sign(self):
        pass

    def get_status_all(self):
        return {"ok": True}


srv.STATE = FakeState()
server = srv.ThreadedHTTPServer(("127.0.0.1", 0), srv.TeleopHandler)
port = server.server_address[1]
threading.Thread(target=server.serve_forever, daemon=True).start()
fails = 0


def check(name, cond, extra=""):
    global fails
    fails += 0 if cond else 1
    print(("PASS " if cond else "FAIL ") + name + (" " + extra if extra else ""))


def post(c, body):
    c.request("POST", "/cmd", json.dumps(body), {"Content-Type": "application/json"})
    r = c.getresponse()
    return r, json.loads(r.read())


# keep-alive on one connection
c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
socks = set()
for i in range(1, 21):
    r, d = post(c, {"left": 0.1, "right": 0.1, "cid": "a", "seq": i})
    socks.add(c.sock.fileno() if c.sock else None)
check("20 commands on one kept-alive connection", len(socks) == 1 and r.getheader("Connection") is None, str(socks))

# seq check
r, d = post(c, {"left": 0.0, "right": 0.0, "cid": "a", "seq": 25})
check("newer seq accepted", d["stale"] is False)
n = len(srv.STATE.applied)
r, d = post(c, {"left": 0.5, "right": 0.5, "cid": "a", "seq": 24})
check("older seq dropped, not applied", d["stale"] is True and len(srv.STATE.applied) == n and srv.STATE.applied[-1] == (0.0, 0.0))
r, d = post(c, {"left": 0.2, "right": 0.2, "cid": "b", "seq": 1})
check("another page has its own numbering", d["stale"] is False)
r, d = post(c, {"left": 0.0, "right": 0.0})
check("command without seq (old page) accepted", d["stale"] is False)
r, d = post(c, {"left": float("nan"), "right": 0.3})
check("NaN becomes 0", srv.STATE.applied[-1] == (0.0, 0.3), str(srv.STATE.applied[-1]))

# ordering under concurrency: 40 threads on their own connections, random order
srv.STATE.applied.clear()
seqs = list(range(100, 140))
random.shuffle(seqs)
results = {}


def send(s):
    cc = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    r, d = post(cc, {"left": s / 1000.0, "right": 0.0, "cid": "c", "seq": s})
    results[s] = d["stale"]


ts = [threading.Thread(target=send, args=(s,)) for s in seqs]
for t in ts:
    t.start()
for t in ts:
    t.join()
applied = [a[0] for a in srv.STATE.applied]
check("concurrent: applied commands strictly increase", all(x < y for x, y in zip(applied, applied[1:])), str(applied[:8]))
check("concurrent: the newest command is the one in force", applied[-1] == 0.139, str(applied[-1]))

# diagnosis log: commands with their reason, stale ones marked
c8 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
post(c8, {"left": 0.0, "right": 0.0, "cid": "logt", "seq": 5, "why": "ku", "ct": 1234})
post(c8, {"left": 0.0, "right": 0.0, "cid": "logt", "seq": 4, "why": "hb", "ct": 1200})
c8.request("GET", "/drive/log"); r = c8.getresponse(); lg = json.loads(r.read())["log"]
mine = [e for e in lg if e.get("c") == "logt" and e["k"] == "cmd"]
pg = [e for e in lg if e.get("c") == "logt" and e["k"] == "page"]
check("drive log: a page's first command records its address", len(pg) == 1 and pg[0]["ip"] == "127.0.0.1", str(pg))
check("drive log: reason, page time and stale flag recorded", [(e["s"], e["w"], e["ct"], e["ok"]) for e in mine] == [(5, "ku", 1234, 1), (4, "hb", 1200, 0)], str(mine))

# bad body: 400 and the connection closes
c3 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
c3.request("POST", "/cmd", "not json", {"Content-Type": "application/json"})
r = c3.getresponse(); r.read()
check("bad body -> 400 + Connection: close", r.status == 400 and r.getheader("Connection") == "close")

# other paths close, status keeps alive
c4 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
c4.request("GET", "/status"); r = c4.getresponse(); r.read(); h1 = r.getheader("Connection")
c4.request("GET", "/status?hidden=1"); r = c4.getresponse(); r.read()
check("status: kept alive twice", h1 is None and r.status == 200)
c5 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
c5.request("GET", "/"); r = c5.getresponse(); page = r.read()
check("page: 200, Connection: close, has new drive code", r.status == 200 and r.getheader("Connection") == "close" and b"CMD_PAGE" in page)
c6 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
c6.request("GET", "/nope"); r = c6.getresponse(); r.read()
check("unknown path: 404 + close", r.status == 404 and r.getheader("Connection") == "close")
c7 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
c7.request("POST", "/nope", "x" * 50); r = c7.getresponse(); r.read()
check("unknown POST with unread body: 404 + close", r.status == 404 and r.getheader("Connection") == "close")

# HTTP/1.0 client still served and closed
s = socket.create_connection(("127.0.0.1", port), timeout=5)
s.sendall(b'POST /cmd HTTP/1.0\r\nContent-Type: application/json\r\nContent-Length: 23\r\n\r\n{"left": 0, "right": 0}')
buf = b""
while True:
    chunk = s.recv(4096)
    if not chunk:
        break
    buf += chunk
s.close()
check("HTTP/1.0 client: answered, then closed by the server", b" 200 " in buf.split(b"\r\n", 1)[0], buf.split(b"\r\n", 1)[0].decode())

# latency on one kept-alive connection vs new connections
def bench(keep):
    lat = []
    cc = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    for i in range(200):
        if not keep:
            cc = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        t0 = time.perf_counter()
        post(cc, {"left": 0, "right": 0, "cid": "k%s" % keep, "seq": i + 1})
        lat.append((time.perf_counter() - t0) * 1000)
        if not keep:
            cc.close()
    lat.sort()
    return lat[100], lat[190]


# stop guard: the zero is sent again after a stop, and when an encoder says a wheel turns
class GuardState:
    set_wheels = srv.TeleopState.set_wheels
    _mark_stopped_locked = srv.TeleopState._mark_stopped_locked
    _guard_step = srv.TeleopState._guard_step
    _on_enc = srv.TeleopState._on_enc
    _dlog = srv.TeleopState._dlog

    def __init__(self):
        self.lock = threading.Lock()
        self.drive_log = srv.collections.deque(maxlen=100)
        self.cmd_left = self.cmd_right = 0.0
        self.last_cmd_time = time.monotonic()
        self.zero_since = None
        self._reassert_i = 0
        self.enc_seen = {"left": None, "right": None}
        self.wheel_guard = {"count": 0, "last": None, "side": None}
        self._guard_last = 0.0
        self.sent = []
        self.odom = types.SimpleNamespace(on_ticks=lambda *a: None)

    def _publish_raw(self, l, r):
        self.sent.append((l, r))


g = GuardState()
g.set_wheels(0.35, 0.35)
check("guard: quiet while driving", g._guard_step(time.monotonic() + 5) is None)
g.set_wheels(0.0, 0.0)
zs = g.zero_since
steps = [(dt, g._guard_step(zs + dt)) for dt in (0.05, 0.16, 0.2, 0.41, 0.81, 1.51, 3.01, 3.5, 5.0)]
check("guard: zero sent again at 0.15/0.4/0.8/1.5/3 s after a stop", [d for d, r in steps if r == "reassert"] == [0.16, 0.41, 0.81, 1.51, 3.01], str(steps))
g.set_wheels(0.0, 0.0)  # another zero (heartbeat, retry): no new schedule
check("guard: repeated zeros do not restart the schedule", g._guard_step(zs + 5.1) is None)
msg = lambda n: types.SimpleNamespace(data=n, resolution=135)
g._on_enc("left", msg(100))  # first message: not a movement
check("guard: the first encoder message is not a movement", g._guard_step(zs + 5.2) is None)
g._on_enc("left", msg(104))  # the left wheel turns by itself
now = time.monotonic()
g.zero_since = now - 2.0; g._reassert_i = len(srv.STOP_REASSERT_S)
r1 = g._guard_step(now + 0.01); r2 = g._guard_step(now + 0.1); r3 = g._guard_step(now + 0.22)
check("guard: a turning wheel gets the zero at once, at most every 0.2 s", (r1, r2, r3) == ("guard", None, "guard") and g.wheel_guard["side"] == "left", str((r1, r2, r3, g.wheel_guard)))
check("guard: once the ticks stop, it stays quiet", g._guard_step(now + 1.0) is None)
g._on_enc("left", msg(110))
g.set_wheels(0.35, 0.0)
check("guard: never while a drive command is in force", g._guard_step(time.monotonic() + 0.05) is None)



class FakeRoute:
    """The parts of route_follow.RouteFollower that drive_cmd uses."""

    def __init__(self, state):
        self.state = state
        self.calls = []

    def active(self):
        return self.state in ("running", "paused", "waiting")

    def state_now(self):
        return self.state

    def pause(self, message="Paused.", stop_wheels=True):
        self.calls.append(("pause", stop_wheels))
        self.state = "paused"

    def stop(self, message=""):
        self.calls.append(("stop",))
        self.state = "stopped"


def takeover(state, left, right, why=None):
    t = FakeState()
    t.route = FakeRoute(state)
    t.drive_cmd(left, right, why=why)
    return t.route, t.applied


rt, ap = takeover("running", 0.3, 0.3)
check("takeover: a drive key while the route drives pauses it, and the key drives",
      rt.state == "paused" and rt.calls == [("pause", False)] and ap == [(0.3, 0.3)], str((rt.calls, ap)))
rt, ap = takeover("waiting", 0.0, 0.3)
check("takeover: a drive key while it waits for a person pauses it too", rt.state == "paused", str(rt.calls))
rt, ap = takeover("paused", 0.3, -0.3)
check("takeover: while paused the keys just drive, the plan stays", rt.calls == [] and ap == [(0.3, -0.3)], str(rt.calls))
rt, ap = takeover("paused", 0.0, 0.0)
check("takeover: a key released while paused keeps the plan", rt.calls == [] and rt.state == "paused", str(rt.calls))
rt, ap = takeover("paused", 0.0, 0.0, why="st")
check("takeover: STOP while paused ends the route", rt.state == "stopped", str(rt.calls))
rt, ap = takeover("running", 0.0, 0.0, why="st")
check("takeover: STOP while it drives ends the route and stops the wheels",
      rt.state == "stopped" and ap == [(0.0, 0.0)], str((rt.calls, ap)))
rt, ap = takeover("running", 0.0, 0.0)
check("takeover: a stop while it drives ends the route", rt.state == "stopped", str(rt.calls))
rt, ap = takeover("done", 0.3, 0.3)
check("takeover: no route running, nothing to pause", rt.calls == [] and ap == [(0.3, 0.3)], str(rt.calls))

print("local latency med/p95 ms: kept-alive %.2f/%.2f, new connection each %.2f/%.2f" % (bench(True) + bench(False)))
print("FAILS:", fails)
server.shutdown()
sys.exit(1 if fails else 0)
