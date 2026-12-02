#!/usr/bin/env python3
"""Self-contained Duckiebot Web Teleop Server (keyboard + camera + ToF + watchdog)."""

import http.server
import json
import os
import signal
import socket
import socketserver
import threading
import time

import rospy
from duckietown_msgs.msg import WheelsCmdStamped
from sensor_msgs.msg import CompressedImage, Range

PORT = int(os.environ.get("TELEOP_PORT", "8888"))
WATCHDOG_TIMEOUT = 0.45

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Duckiebot Teleop</title>
<style>
  :root {
    --bg: #0f172a;
    --card: #1e293b;
    --border: #334155;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --accent-active: #0284c7;
    --danger: #ef4444;
    --danger-active: #b91c1c;
    --ok: #22c55e;
  }
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; }
  body {
    margin: 0;
    padding: 20px;
    font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    display: flex;
    flex-direction: column;
    align-items: center;
    min-height: 100vh;
  }
  .container {
    width: 100%;
    max-width: 780px;
    display: flex;
    flex-direction: column;
    gap: 16px;
  }
  header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 12px 18px;
  }
  header h1 { margin: 0; font-size: 1.2rem; }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    font-size: 0.85rem;
    padding: 4px 10px;
    border-radius: 999px;
    background: #0b1220;
    border: 1px solid var(--border);
  }
  .dot {
    width: 9px;
    height: 9px;
    border-radius: 50%;
    background: var(--muted);
  }
  .dot.ok { background: var(--ok); }
  .dot.err { background: var(--danger); }

  .camera-box {
    position: relative;
    background: #020617;
    border: 1px solid var(--border);
    border-radius: 12px;
    overflow: hidden;
    aspect-ratio: 16 / 10;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .camera-box img {
    width: 100%;
    height: 100%;
    object-fit: contain;
    display: block;
  }
  .camera-placeholder {
    position: absolute;
    color: var(--muted);
    font-size: 0.95rem;
    pointer-events: none;
  }

  .hud {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 12px;
  }
  .stat {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 14px;
    text-align: center;
  }
  .stat .label { font-size: 0.75rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }
  .stat .value { font-size: 1.15rem; font-weight: 600; margin-top: 4px; font-variant-numeric: tabular-nums; }

  .controls-card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 18px;
    display: flex;
    flex-wrap: wrap;
    gap: 24px;
    align-items: center;
    justify-content: space-around;
  }
  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 72px);
    grid-template-rows: repeat(2, 64px);
    gap: 10px;
  }
  .btn {
    background: #0f172a;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 10px;
    font-size: 1rem;
    font-weight: 600;
    cursor: pointer;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    transition: background 0.08s, border-color 0.08s, transform 0.05s;
    touch-action: none;
  }
  .btn small { font-size: 0.68rem; color: var(--muted); font-weight: 500; }
  .btn.active, .btn:active {
    background: var(--accent-active);
    border-color: var(--accent);
    transform: scale(0.97);
  }
  .btn.active small { color: #e0f2fe; }
  .btn-stop {
    background: var(--danger);
    border-color: #f87171;
    color: #fff;
    padding: 16px 28px;
    font-size: 1.05rem;
    border-radius: 10px;
    width: 100%;
  }
  .btn-stop:active, .btn-stop.active { background: var(--danger-active); }

  .side-panel {
    flex: 1;
    min-width: 220px;
    display: flex;
    flex-direction: column;
    gap: 14px;
  }
  .slider-row {
    display: flex;
    flex-direction: column;
    gap: 6px;
  }
  .slider-row label {
    display: flex;
    justify-content: space-between;
    font-size: 0.9rem;
  }
  input[type=range] { width: 100%; accent-color: var(--accent); cursor: pointer; }
  .hints {
    font-size: 0.82rem;
    color: var(--muted);
    line-height: 1.5;
  }
  kbd {
    background: #0f172a;
    border: 1px solid var(--border);
    border-radius: 4px;
    padding: 1px 5px;
    font-size: 0.78rem;
    color: var(--text);
  }
</style>
</head>
<body>
<div class="container">
  <header>
    <h1>Duckiebot Teleop <span id="vehicle" style="color:var(--accent);font-weight:500;"></span></h1>
    <div class="badge"><span id="connDot" class="dot"></span><span id="connText">Connecting...</span></div>
  </header>

  <div class="camera-box">
    <div id="camPlaceholder" class="camera-placeholder">Waiting for camera stream...</div>
    <img id="camImg" src="/stream" alt="Duckiebot Camera" style="display:none;">
  </div>

  <div class="hud">
    <div class="stat">
      <div class="label">Left Wheel</div>
      <div class="value" id="execL">0.00</div>
    </div>
    <div class="stat">
      <div class="label">Right Wheel</div>
      <div class="value" id="execR">0.00</div>
    </div>
    <div class="stat">
      <div class="label">Front ToF</div>
      <div class="value" id="tofVal">--</div>
    </div>
  </div>

  <div class="controls-card">
    <div class="dpad">
      <div></div>
      <button class="btn" id="btn-w" data-dir="w">▲<small>W / ↑</small></button>
      <div></div>
      <button class="btn" id="btn-a" data-dir="a">◀<small>A / ←</small></button>
      <button class="btn" id="btn-s" data-dir="s">▼<small>S / ↓</small></button>
      <button class="btn" id="btn-d" data-dir="d">▶<small>D / →</small></button>
    </div>

    <div class="side-panel">
      <div class="slider-row">
        <label><span>Speed</span><strong id="speedLabel">0.35</strong></label>
        <input type="range" id="speedSlider" min="0.15" max="0.80" step="0.05" value="0.35">
      </div>
      <button class="btn btn-stop" id="btn-stop">STOP (Space)</button>
      <div class="hints">
        Hold <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> or Arrow keys to drive (combine e.g. <kbd>W</kbd>+<kbd>A</kbd> to curve).
        Release to stop immediately. <kbd>-</kbd>/<kbd>+</kbd> or <kbd>Q</kbd>/<kbd>E</kbd> adjusts speed.
        Auto-stops after 0.45s if disconnected or unfocused.
      </div>
    </div>
  </div>
</div>

<script>
const activeDirs = new Set();
let speed = 0.35;
let lastSent = { left: 0, right: 0 };

const keyMap = {
  KeyW: 'w', ArrowUp: 'w',
  KeyS: 's', ArrowDown: 's',
  KeyA: 'a', ArrowLeft: 'a',
  KeyD: 'd', ArrowRight: 'd',
};

const slider = document.getElementById('speedSlider');
const speedLabel = document.getElementById('speedLabel');
const camImg = document.getElementById('camImg');
const camPlaceholder = document.getElementById('camPlaceholder');

camImg.onload = () => {
  camImg.style.display = 'block';
  camPlaceholder.style.display = 'none';
};

function setSpeed(val) {
  speed = Math.max(0.15, Math.min(0.80, Math.round(val * 20) / 20));
  slider.value = speed.toFixed(2);
  speedLabel.textContent = speed.toFixed(2);
}
slider.addEventListener('input', () => setSpeed(parseFloat(slider.value)));

function computeWheels() {
  const fwd = (activeDirs.has('w') ? 1 : 0) - (activeDirs.has('s') ? 1 : 0);
  const turn = (activeDirs.has('d') ? 1 : 0) - (activeDirs.has('a') ? 1 : 0);
  if (fwd === 0 && turn === 0) return { left: 0, right: 0 };
  if (fwd === 0) {
    const spin = speed * 0.75;
    return { left: turn * spin, right: -turn * spin };
  }
  const base = fwd * speed;
  if (turn === 0) return { left: base, right: base };
  const inner = base * 0.25;
  return turn > 0 ? { left: base, right: inner } : { left: inner, right: base };
}

function updateButtons() {
  for (const d of ['w', 'a', 's', 'd']) {
    document.getElementById('btn-' + d).classList.toggle('active', activeDirs.has(d));
  }
}

async function sendCmd(left, right) {
  lastSent = { left, right };
  try {
    await fetch('/cmd', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ left, right }),
    });
  } catch (_) {}
}

function stopNow() {
  activeDirs.clear();
  updateButtons();
  sendCmd(0, 0);
}

function syncDrive() {
  const w = computeWheels();
  sendCmd(w.left, w.right);
}

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') {
    e.preventDefault();
    stopNow();
    return;
  }
  if (e.code === 'Equal' || e.code === 'NumpadAdd' || e.code === 'KeyE') {
    e.preventDefault();
    setSpeed(speed + 0.05);
    return;
  }
  if (e.code === 'Minus' || e.code === 'NumpadSubtract' || e.code === 'KeyQ') {
    e.preventDefault();
    setSpeed(speed - 0.05);
    return;
  }
  const dir = keyMap[e.code];
  if (dir) {
    e.preventDefault();
    if (!activeDirs.has(dir)) {
      activeDirs.add(dir);
      updateButtons();
      syncDrive();
    }
  }
});

window.addEventListener('keyup', (e) => {
  const dir = keyMap[e.code];
  if (dir && activeDirs.has(dir)) {
    e.preventDefault();
    activeDirs.delete(dir);
    updateButtons();
    syncDrive();
  }
});

window.addEventListener('blur', stopNow);
document.addEventListener('visibilitychange', () => {
  if (document.hidden) stopNow();
});

for (const d of ['w', 'a', 's', 'd']) {
  const el = document.getElementById('btn-' + d);
  const start = (e) => { e.preventDefault(); activeDirs.add(d); updateButtons(); syncDrive(); };
  const end = (e) => { e.preventDefault(); if (activeDirs.delete(d)) { updateButtons(); syncDrive(); } };
  el.addEventListener('pointerdown', start);
  el.addEventListener('pointerup', end);
  el.addEventListener('pointerleave', end);
  el.addEventListener('pointercancel', end);
}
document.getElementById('btn-stop').addEventListener('click', stopNow);

// Heartbeat every 120ms while moving to keep watchdog alive
setInterval(() => {
  if (activeDirs.size > 0) {
    syncDrive();
  } else if (lastSent.left !== 0 || lastSent.right !== 0) {
    sendCmd(0, 0);
  }
}, 120);

// Poll status every 400ms
async function pollStatus() {
  const dot = document.getElementById('connDot');
  const text = document.getElementById('connText');
  try {
    const r = await fetch('/status');
    const s = await r.json();
    dot.className = 'dot ok';
    text.textContent = 'Connected';
    document.getElementById('vehicle').textContent = '(' + s.vehicle + ')';
    document.getElementById('execL').textContent = Number(s.exec_left).toFixed(2);
    document.getElementById('execR').textContent = Number(s.exec_right).toFixed(2);
    document.getElementById('tofVal').textContent =
      s.tof_m !== null && s.tof_m !== undefined ? (s.tof_m * 100).toFixed(1) + ' cm' : '--';
  } catch (_) {
    dot.className = 'dot err';
    text.textContent = 'Disconnected';
  }
}
pollStatus();
setInterval(pollStatus, 400);
</script>
</body>
</html>
"""


class TeleopState:
    def __init__(self):
        self.vehicle = os.environ.get("VEHICLE_NAME") or socket.gethostname()
        self.lock = threading.Lock()
        self.cmd_left = 0.0
        self.cmd_right = 0.0
        self.exec_left = 0.0
        self.exec_right = 0.0
        self.tof_m = None
        self.last_cmd_time = time.monotonic()

        self.frame_cond = threading.Condition()
        self.latest_jpeg = None
        self.frame_seq = 0

        rospy.init_node("web_teleop_server", anonymous=True, disable_signals=True)
        self.pub = rospy.Publisher(
            f"/{self.vehicle}/wheels_driver_node/wheels_cmd",
            WheelsCmdStamped,
            queue_size=1,
        )
        rospy.Subscriber(
            f"/{self.vehicle}/wheels_driver_node/wheels_cmd_executed",
            WheelsCmdStamped,
            self._on_exec,
            queue_size=1,
        )
        try:
            rospy.Subscriber(
                f"/{self.vehicle}/camera_node/image/compressed",
                CompressedImage,
                self._on_camera,
                queue_size=1,
                buff_size=2**20,
            )
        except Exception as exc:
            print(f"Camera subscriber skipped: {exc}", flush=True)
        try:
            rospy.Subscriber(
                f"/{self.vehicle}/front_center_tof_driver_node/range",
                Range,
                self._on_tof,
                queue_size=1,
            )
        except Exception as exc:
            print(f"ToF subscriber skipped: {exc}", flush=True)

        self.running = True
        self.watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
        self.watchdog.start()

    def _on_exec(self, msg):
        with self.lock:
            self.exec_left = float(msg.vel_left)
            self.exec_right = float(msg.vel_right)

    def _on_camera(self, msg):
        with self.frame_cond:
            self.latest_jpeg = bytes(msg.data)
            self.frame_seq += 1
            self.frame_cond.notify_all()

    def _on_tof(self, msg):
        val = float(msg.range)
        if 0.0 < val < 5.0:
            with self.lock:
                self.tof_m = val

    def _publish_raw(self, left, right):
        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left = left
        msg.vel_right = right
        self.pub.publish(msg)

    def set_wheels(self, left, right):
        left = max(-1.0, min(1.0, float(left)))
        right = max(-1.0, min(1.0, float(right)))
        with self.lock:
            self.cmd_left = left
            self.cmd_right = right
            self.last_cmd_time = time.monotonic()
        self._publish_raw(left, right)

    def stop(self):
        with self.lock:
            self.cmd_left = 0.0
            self.cmd_right = 0.0
            self.last_cmd_time = time.monotonic()
        for _ in range(3):
            self._publish_raw(0.0, 0.0)
            time.sleep(0.03)

    def _watchdog_loop(self):
        while self.running and not rospy.is_shutdown():
            time.sleep(0.05)
            should_stop = False
            with self.lock:
                if (self.cmd_left != 0.0 or self.cmd_right != 0.0) and (
                    time.monotonic() - self.last_cmd_time > WATCHDOG_TIMEOUT
                ):
                    self.cmd_left = 0.0
                    self.cmd_right = 0.0
                    should_stop = True
            if should_stop:
                self._publish_raw(0.0, 0.0)

    def get_status(self):
        with self.lock:
            return {
                "vehicle": self.vehicle,
                "cmd_left": self.cmd_left,
                "cmd_right": self.cmd_right,
                "exec_left": self.exec_left,
                "exec_right": self.exec_right,
                "tof_m": self.tof_m,
                "has_camera": self.latest_jpeg is not None,
            }


STATE = None


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class TeleopHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def _send_json(self, code, payload):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/?"):
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/status":
            self._send_json(200, STATE.get_status())
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_seq = -1
            try:
                while STATE.running and not rospy.is_shutdown():
                    with STATE.frame_cond:
                        if STATE.frame_seq == last_seq:
                            STATE.frame_cond.wait(timeout=1.0)
                        frame = STATE.latest_jpeg
                        seq = STATE.frame_seq
                    if frame is None or seq == last_seq:
                        continue
                    last_seq = seq
                    header = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: " + str(len(frame)).encode("ascii") + b"\r\n\r\n"
                    )
                    self.wfile.write(header + frame + b"\r\n")
                    self.wfile.flush()
                    time.sleep(0.065)  # ~15 FPS cap
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path == "/cmd":
            try:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                data = json.loads(raw.decode("utf-8"))
                left = float(data.get("left", 0.0))
                right = float(data.get("right", 0.0))
                STATE.set_wheels(left, right)
                self._send_json(200, {"ok": True, "left": left, "right": right})
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
        else:
            self.send_error(404)


def main():
    global STATE
    STATE = TeleopState()
    server = ThreadedHTTPServer(("0.0.0.0", PORT), TeleopHandler)

    def shutdown_handler(signum, frame):
        STATE.running = False
        STATE.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)

    print(
        f"Duckiebot teleop server listening on http://0.0.0.0:{PORT} (vehicle={STATE.vehicle})",
        flush=True,
    )
    try:
        server.serve_forever()
    finally:
        STATE.running = False
        STATE.stop()
        server.server_close()


if __name__ == "__main__":
    main()
