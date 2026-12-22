#!/usr/bin/env python3
"""Self-contained Duckiebot Web Teleop Server (keyboard + camera + ToF + watchdog)."""

import collections
import csv
import gzip
import http.server
import io
import json
import math
import os
import shutil
import signal
import socket
import socketserver
import threading
import time
import urllib.request

try:
    import numpy as np  # face recognition only; the teleop itself works without it
except Exception:  # pragma: no cover
    np = None

import sys

import rospy
from duckietown_msgs.msg import WheelsCmdStamped
from sensor_msgs.msg import CompressedImage, Range

try:  # odometry inputs (absent in the laptop test stubs)
    from duckietown_msgs.msg import WheelEncoderStamped
    from sensor_msgs.msg import Imu
except ImportError:  # pragma: no cover
    WheelEncoderStamped = Imu = None
from std_msgs.msg import String

PORT = int(os.environ.get("TELEOP_PORT", "8888"))
BIND = os.environ.get("TELEOP_BIND", "0.0.0.0")  # e.g. the Ethernet IP only
WATCHDOG_TIMEOUT = 0.45
# Stop guard. The motors get their speed over I2C (PWM chip 0x40), and on this robot a write to it
# sometimes times out; the wheel driver does not notice. A lost "stop" leaves the left wheel
# running (its direction pins are on the PWM chip too; the right one brakes through GPIO). So after
# every stop the zero is sent again a few times, and while stopped a wheel the encoders see turning
# gets the zero again at once.
STOP_REASSERT_S = (0.15, 0.4, 0.8, 1.5, 3.0)  # after a stop: send the zero again at these times
GUARD_AFTER_S = 0.5    # after a stop the wheels may coast this long
GUARD_WINDOW_S = 0.3   # an encoder tick this recent means the wheel is turning
GUARD_EVERY_S = 0.2    # at most this often while it keeps turning

HERE = os.path.dirname(os.path.abspath(__file__))
FACE_ENABLED = os.environ.get("FACE_DETECT", "1") == "1"
FACE_MODEL_DIR = os.environ.get("FACE_MODEL_DIR", os.path.join(HERE, "models"))
# Measured on the Jetson Nano (OpenCV 4.2, CPU only, 2 threads): detection ~300 ms/frame (300x300
# is the only input size this cv2 accepts), one SFace embedding ~215 ms. Hence: 2 Hz, 2 threads,
# run only when someone needs faces, and embed at most one face per cycle (tracked faces reuse ids).
FACE_HZ = float(os.environ.get("FACE_HZ", "4"))  # YuNet: ~85 ms per frame on the Nano
FACE_THREADS = int(os.environ.get("FACE_THREADS", "2"))  # leave the other cores to ROS/camera/wheels
FACE_ON_DEMAND = os.environ.get("FACE_ON_DEMAND", "1") == "1"  # detect only while the page is open or
VIEWER_TIMEOUT_S = 3.0                                          # a ROS node subscribes to the faces topic
FACE_STALE_S = max(1.0, 3.0 / max(0.5, FACE_HZ))  # a cycle can take ~0.8 s at 2 Hz
TRACK_IOU = 0.3       # same face in the next detection if boxes overlap this much
TRACK_KEEP_S = 1.5    # keep an unmatched track (and its id) this long, e.g. through one missed detection
# One-shot face recognition (separate switch; ethics approval obtained 2026-12). FACE_ID=0 turns it off.
FACE_ID_ENABLED = os.environ.get("FACE_ID", "1") == "1"
FACE_ID_THRESHOLD = os.environ.get("FACE_ID_THRESHOLD")  # default: face_identity.DEFAULT_THRESHOLD
FACE_ID_REFRESH_S = float(os.environ.get("FACE_ID_REFRESH_S", "4"))  # re-check a recognized face
FACE_ID_RETRY_S = 1.5  # re-try a face that matched nobody (it may turn toward the camera)
FACE_ID_MAX_YAW = 0.45  # do not embed faces turned further away than this (profile: unreliable)
TRACK_EMB_DECAY = 0.5   # a track's identity uses its recent embeddings: acc = acc * decay + new
ENROLL_SAMPLES = 5      # enrollment takes this many good frames (LFW bench: 99.8 % vs 96.5 % with 1)
ENROLL_MIN_SAMPLES = 3
ENROLL_DOMINANCE = 2.5  # with people in the background, enroll the closest face if it is this much larger
ENROLL_TIMEOUT_S = 8.0
# Automatic enrollment: a face nobody matches, seen close, frontal and sharp, is saved by itself as
# Person-N (no button, no name) once AUTO_SAMPLES consistent samples were collected, while the
# gallery has room (max 5). Off with FACE_AUTO_ENROLL=0 (then only the Enroll button adds people).
FACE_AUTO_ENROLL = os.environ.get("FACE_AUTO_ENROLL", "1") == "1"
AUTO_SAMPLES = 5          # 5 samples: clearly steadier than fewer (LFW bench), ~2.5 s
AUTO_SAMPLE_S = 0.5        # an unknown face is sampled this often while collecting
AUTO_CONSISTENCY = 0.45    # each sample vs. the mean of the others (same person, no track swap)
AUTO_PREFIX = "Person-"
AUTO_MERGE_SIM = 0.40     # robot camera: same person at another distance ~0.45, different people <= 0.34
TOPUP_SIM = 0.5            # a participant with < 5 samples gets a new good sample when matched this well
FACE_GALLERY = os.environ.get("FACE_GALLERY")  # default: /data/hri/face_gallery.json on the robot
# The robot's OLED screen shows the person in view, with an animation by the label set in the browser
# (person_display.py). While it is on, faces are detected even with no page open. FACE_DISPLAY=0: off.
FACE_DISPLAY = os.environ.get("FACE_DISPLAY", "1") == "1"
DISPLAY_Z = 200     # above the display's own home-page text
DISPLAY_TTL_S = 2   # the screen drops our frame by itself this long after the last one
# A page of its own on the OLED with the web UI's address and a QR code for it (link_display.py),
# redrawn when the address changes. The robot's button steps to it. LINK_DISPLAY=0: off.
LINK_DISPLAY = os.environ.get("LINK_DISPLAY", "1") == "1"
LINK_PAGE = 5       # after the driver's home (0), robot info (1) and ToF (2) pages
LINK_Z = 250        # above the header icons (Z_SYSTEM 200), on this page only
LINK_TTL_S = 8      # republished every 2 s: the page goes away by itself if the server stops
CORRIDOR_MIN_M, CORRIDOR_MAX_M = 0.5, 3.0  # corridor mode: there and back over this length
# Battery + system info come from Duckietown's device-health container (host network, port 8085).
HEALTH_URL = os.environ.get("HEALTH_URL", "http://127.0.0.1:8085/")
SYSTEM_CACHE_S = 2.0

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#0b0d10">
<meta name="color-scheme" content="dark">
<title>Duckiebot Teleop</title>
<script>try { if (localStorage.getItem('uiLang') === 'en') { document.documentElement.classList.add('i18n-wait'); setTimeout(function () { document.documentElement.classList.remove('i18n-wait'); }, 3000); } } catch (e) {}</script>
<style>
  .i18n-wait body { visibility: hidden; }
  /* ===== Design tokens: dark robotics console. Every colour, size and radius the page and its canvases use.
     The canvases read --muted, --border, --border-strong, --text, --accent, --ok, --danger, --bg,
     --screen-text and --on-bright from here (getComputedStyle). Fonts: system stack only, the robot's
     own hotspot has no internet. */
  :root {
    color-scheme: dark;
    /* surfaces */
    --bg: #0b0d10;
    --sidebar: #0e1115;
    --card: #13171c;
    --inset: #191e24;
    --raised: #20262e;
    --border: #232a32;
    --border-strong: #343d48;
    /* text */
    --text: #e7ebf0;
    --muted: #8d98a6;
    --on-accent: #ffffff;
    --on-bright: #0b0d10;          /* text on the bright person colours (camera labels) */
    /* accent: lines and text on dark / solid fills with white text */
    --accent: #5b9dff;
    --accent-fill: #2563eb;
    --accent-active: #1d4ed8;
    --accent-soft: rgba(91, 157, 255, 0.12);
    --accent-line: rgba(91, 157, 255, 0.5);
    /* status: text on dark / solid fill with white text (>= 4.5:1) / tint */
    --ok: #3ecf8e;
    --ok-fill: #15803d;
    --ok-soft: rgba(62, 207, 142, 0.12);
    --warn: #f5b342;
    --warn-fill: #b45309;
    --warn-soft: rgba(245, 179, 66, 0.12);
    --danger: #f87171;
    --danger-fill: #dc2626;
    --danger-active: #b91c1c;
    --danger-soft: rgba(248, 113, 113, 0.12);
    --ok-line: rgba(62, 207, 142, 0.4);       /* borders of good / bad / mixed items */
    --danger-line: rgba(248, 113, 113, 0.45);
    --warn-line: rgba(245, 179, 66, 0.4);
    --danger-glow: rgba(220, 38, 38, 0.22);   /* the ring around the status-bar STOP */
    --border-hover: #3f4955;
    --stop-kbd-bg: rgba(0, 0, 0, 0.22);       /* keycap on the red STOP */
    --stop-kbd-border: rgba(255, 255, 255, 0.35);
    --placeholder: var(--muted);
    --topbar-bg: rgba(11, 13, 16, 0.9);       /* --bg, see-through under the blur */
    --appbar-bg: rgba(14, 17, 21, 0.96);      /* --sidebar, the phone app bar */
    --brand: #ffc531;
    --on-brand: #1a1400;
    /* LED preview: off, red, blue */
    --led-off: #252c35;
    --led-off-border: #3a4450;
    --led-red: #ef4444;
    --led-red-glow: rgba(239, 68, 68, 0.85);
    --led-blue: #3b82f6;
    --led-blue-glow: rgba(59, 130, 246, 0.85);
    /* camera and operator screen */
    --screen: #050607;
    --screen-text: #cbd5e1;
    --screen-raised: #161b21;
    --screen-border: #2a323c;
    --screen-ok: #86efac;
    --screen-danger: #fca5a5;
    --screen-accent: #93c5fd;
    /* type */
    --font: "Fira Sans", "Inter", "Segoe UI Variable Text", "Segoe UI", system-ui, -apple-system, Roboto, "Helvetica Neue", Arial, sans-serif;
    --mono: "Fira Code", "JetBrains Mono", "Cascadia Mono", ui-monospace, "SF Mono", Menlo, Consolas, monospace;
    --fs-2xs: 0.6875rem;  /* 11: compact labels only (phone app bar, keycaps, operator steps) */
    --fs-xs: 0.75rem;     /* 12 */
    --fs-sm: 0.8125rem;   /* 13 */
    --fs-md: 0.875rem;    /* 14 */
    --fs-base: 1rem;      /* 16: inputs, so phones do not zoom */
    --fs-lg: 1.125rem;    /* 18 */
    /* spacing: 4 px base */
    --s1: 4px; --s2: 8px; --s3: 12px; --s4: 16px; --s5: 20px; --s6: 24px; --s8: 32px;
    --radius: 10px;
    --radius-sm: 6px;
    --radius-xs: 4px;
    --tap: 40px;
    --shadow: 0 12px 32px rgba(0, 0, 0, 0.45);
    --sidebar-w: 224px;
    --nav-h: 64px;
    --ease: cubic-bezier(0.2, 0, 0, 1);
  }
  @media (pointer: coarse) { :root { --tap: 44px; } }

  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; -webkit-tap-highlight-color: transparent; }
  html { -webkit-text-size-adjust: 100%; }
  body {
    margin: 0;
    font-family: var(--font);
    font-size: var(--fs-md);
    line-height: 1.5;
    background: var(--bg);
    color: var(--text);
    min-height: 100vh;
    -webkit-font-smoothing: antialiased;
  }
  h1, h2, h3 { margin: 0; }
  .ico { width: 18px; height: 18px; flex: none; fill: none; stroke: currentColor; stroke-width: 2; stroke-linecap: round; stroke-linejoin: round; }
  [hidden] { display: none !important; }  /* the script hides rows with the attribute; no class may override it */
  .sr-only { position: absolute; width: 1px; height: 1px; padding: 0; margin: -1px; overflow: hidden; clip: rect(0 0 0 0); white-space: nowrap; border: 0; }

  /* ===== App shell: sidebar navigation, sticky status bar, content. */
  .app { display: grid; grid-template-columns: var(--sidebar-w) minmax(0, 1fr); min-height: 100vh; }
  .sidebar {
    position: sticky;
    top: 0;
    height: 100vh;
    display: flex;
    flex-direction: column;
    gap: var(--s6);
    padding: var(--s5) var(--s3);
    background: var(--sidebar);
    border-right: 1px solid var(--border);
    z-index: 30;
  }
  .brand { display: flex; align-items: center; gap: var(--s3); padding: 0 var(--s2); min-width: 0; }
  .brand-mark {
    width: 36px;
    height: 36px;
    flex: none;
    border-radius: var(--radius);
    background: var(--brand);
    color: var(--on-brand);
    display: grid;
    place-items: center;
  }
  .brand-mark svg { width: 22px; height: 22px; }
  .brand-text { min-width: 0; }
  .brand-name { display: block; font-size: var(--fs-md); font-weight: 600; line-height: 1.25; }
  .brand-sub { display: block; font-size: var(--fs-xs); color: var(--muted); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .nav-label { padding: 0 var(--s3); font-size: var(--fs-xs); font-weight: 500; color: var(--muted); letter-spacing: 0.06em; text-transform: uppercase; }
  .tabs { display: flex; flex-direction: column; gap: var(--s1); margin-top: calc(-1 * var(--s4)); }
  .tab {
    position: relative;
    display: flex;
    align-items: center;
    gap: var(--s3);
    min-height: var(--tap);
    padding: 0 var(--s3);
    background: transparent;
    color: var(--muted);
    border: 0;
    border-radius: var(--radius-sm);
    font: inherit;
    font-weight: 500;
    text-align: left;
    cursor: pointer;
    transition: background 0.15s var(--ease), color 0.15s var(--ease);
  }
  .tab svg { width: 18px; height: 18px; flex: none; }
  .tab:hover { background: var(--inset); color: var(--text); }
  .tab[aria-selected="true"] { background: var(--accent-soft); color: var(--text); }
  .tab[aria-selected="true"] svg { color: var(--accent); }
  .tab[aria-selected="true"]::before {
    content: "";
    position: absolute;
    left: calc(-1 * var(--s3));
    top: 9px;
    bottom: 9px;
    width: 3px;
    border-radius: 0 3px 3px 0;
    background: var(--accent);
  }
  .sidebar-foot {
    margin-top: auto;
    padding: var(--s3);
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    display: flex;
    flex-direction: column;
    gap: var(--s2);
    font-size: var(--fs-xs);
    color: var(--muted);
  }
  .foot-title { display: flex; align-items: center; gap: var(--s2); font-weight: 600; color: var(--text); }
  .foot-title .ico { width: 16px; height: 16px; color: var(--muted); }
  .keys { display: grid; grid-template-columns: 92px 1fr; gap: var(--s2); margin: 0; align-items: center; }
  .keys dt { display: flex; gap: 2px; }
  .keys dd { margin: 0; }

  .main { min-width: 0; display: flex; flex-direction: column; }
  .topbar {
    position: sticky;
    top: 0;
    z-index: 20;
    display: flex;
    align-items: center;
    gap: var(--s4);
    min-height: 64px;
    padding: var(--s3) var(--s6);
    background: var(--topbar-bg);
    -webkit-backdrop-filter: blur(10px);
    backdrop-filter: blur(10px);
    border-bottom: 1px solid var(--border);
  }
  .page-title { min-width: 0; }
  .page-title h1 { font-size: var(--fs-lg); font-weight: 600; line-height: 1.25; }
  .page-title p { margin: 0; font-size: var(--fs-xs); color: var(--muted); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .status-strip { display: flex; align-items: center; gap: var(--s2); margin-left: auto; flex-wrap: wrap; justify-content: flex-end; }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: var(--s2);
    min-height: 32px;
    padding: 0 var(--s3);
    font-size: var(--fs-sm);
    font-weight: 500;
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
    white-space: nowrap;
  }
  .dot { width: 8px; height: 8px; flex: none; border-radius: 50%; background: var(--muted); }
  .dot.ok { background: var(--ok); box-shadow: 0 0 0 3px var(--ok-soft); }
  .dot.err { background: var(--danger); box-shadow: 0 0 0 3px var(--danger-soft); }
  .dot.warn { background: var(--warn); box-shadow: 0 0 0 3px var(--warn-soft); }
  .dot.info { background: var(--accent); box-shadow: 0 0 0 3px var(--accent-soft); }

  .content { width: 100%; max-width: 1480px; padding: var(--s6); display: flex; flex-direction: column; gap: var(--s5); }
  .offline-banner {
    display: flex;
    align-items: center;
    gap: var(--s3);
    padding: var(--s3) var(--s4);
    background: var(--danger-soft);
    border: 1px solid var(--danger-line);
    border-radius: var(--radius);
    font-size: var(--fs-md);
  }
  .offline-banner[hidden] { display: none; }
  .offline-banner .ico { color: var(--danger); }
  .offline-banner strong { display: block; }
  .offline-banner span { color: var(--muted); }
  .voice-banner { background: var(--accent-soft); border-color: var(--accent-line); flex-wrap: wrap; }
  .voice-banner .ico { color: var(--accent); }
  .voice-banner > div { flex: 1 1 240px; min-width: 0; }

  /* ===== Layout inside a section. The camera moves into the .cam-slot of the section that shows it. */
  .tab-panel { display: flex; flex-direction: column; gap: var(--s5); }
  .tab-panel[hidden] { display: none; }
  .split { display: grid; grid-template-columns: minmax(0, 1.6fr) minmax(340px, 1fr); gap: var(--s5); align-items: start; }
  .grid-2 { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: var(--s5); align-items: start; }
  .col { display: flex; flex-direction: column; gap: var(--s5); min-width: 0; }
  .cam-slot:empty { display: none; }

  /* ===== Camera. */
  .camera-box {
    position: relative;
    background: var(--screen);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    overflow: hidden;
    aspect-ratio: 16 / 10;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .camera-box img { width: 100%; height: 100%; object-fit: contain; display: block; }
  .camera-placeholder {
    position: absolute;
    display: flex;
    flex-direction: column;
    align-items: center;
    gap: var(--s2);
    color: var(--screen-text);
    font-size: var(--fs-md);
    pointer-events: none;
  }
  .camera-placeholder .ico { width: 28px; height: 28px; color: var(--muted); }
  .camera-overlay { position: absolute; inset: 0; width: 100%; height: 100%; pointer-events: none; }

  /* ===== Cards. */
  .controls-card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    padding: var(--s5);
    display: flex;
    flex-direction: column;
    gap: var(--s4);
    min-width: 0;
  }
  .card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: var(--s3);
    padding-bottom: var(--s3);
    margin-bottom: calc(-1 * var(--s1));
    border-bottom: 1px solid var(--border);
  }
  .card-title { display: flex; align-items: center; gap: var(--s2); font-size: var(--fs-base); font-weight: 600; line-height: 1.3; min-width: 0; }
  .card-title .ico { color: var(--muted); }
  .pill {
    flex: none;
    max-width: 60%;
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    font-family: var(--mono);
    font-size: var(--fs-xs);
    font-weight: 500;
    color: var(--muted);
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-xs);
    padding: 2px var(--s2);
  }

  /* Stat boxes: label, value (mono), an optional meter along the bottom from real values (data-meter). */
  .hud { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: var(--s3); }
  .stat {
    position: relative;
    overflow: hidden;
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
    padding: var(--s3) var(--s4);
    min-width: 0;
  }
  .controls-card .stat { background: var(--inset); }
  .controls-card { container-type: inline-size; }
  @container (max-width: 560px) { .hud { grid-template-columns: repeat(2, minmax(0, 1fr)); } }
  .stat .label { font-size: var(--fs-xs); font-weight: 500; color: var(--muted); letter-spacing: 0.04em; text-transform: uppercase; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .stat .value { font-family: var(--mono); font-size: var(--fs-lg); font-weight: 500; margin-top: 2px; font-variant-numeric: tabular-nums; overflow-wrap: anywhere; line-height: 1.35; }
  .stat .value.ok { color: var(--ok); }
  .stat .value.err { color: var(--danger); }
  .stat[data-meter]::after {
    content: "";
    position: absolute;
    left: 0;
    bottom: 0;
    height: 3px;
    width: calc(var(--pct, 0) * 1%);
    background: var(--accent);
    transition: width 0.3s var(--ease);
  }
  .stat[data-meter].is-err::after { background: var(--danger); }

  /* ===== Buttons. .active = selected / on (toggles, segmented choices); pressed drive keys fill solid. */
  .btn {
    min-height: var(--tap);
    padding: 0 var(--s4);
    background: var(--inset);
    color: var(--text);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-sm);
    font: inherit;
    font-size: var(--fs-md);
    font-weight: 500;
    line-height: 1.25;
    text-align: center;
    cursor: pointer;
    display: inline-flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 2px;
    transition: background 0.15s var(--ease), border-color 0.15s var(--ease), color 0.15s var(--ease), transform 0.08s;
    touch-action: none;
  }
  .btn:hover { background: var(--raised); border-color: var(--border-hover); }
  a.btn { text-decoration: none; }
  .btn small { font-size: var(--fs-xs); color: var(--muted); font-weight: 400; }
  .btn.active { background: var(--accent-soft); border-color: var(--accent-line); color: var(--text); }
  .btn.active small { color: var(--accent); }
  .btn:active, .dpad .btn.active, .op-pad .btn.active {
    background: var(--accent-fill);
    border-color: var(--accent-fill);
    color: var(--on-accent);
    transform: scale(0.98);
  }
  .btn:active small, .dpad .btn.active small, .op-pad .btn.active small { color: var(--on-accent); }
  .btn-primary { background: var(--accent-fill); border-color: var(--accent-fill); color: var(--on-accent); }
  .btn-primary:hover { background: var(--accent-active); border-color: var(--accent-active); }
  .btn-stop {
    flex-direction: row;
    gap: var(--s2);
    background: var(--danger-fill);
    border-color: var(--danger-fill);
    color: var(--on-accent);
    font-weight: 700;
    letter-spacing: 0.06em;
  }
  .btn-stop:hover, .btn-stop:active, .btn-stop.active { background: var(--danger-active); border-color: var(--danger-active); color: var(--on-accent); }
  .btn-stop kbd { background: var(--stop-kbd-bg); border-color: var(--stop-kbd-border); color: var(--on-accent); }
  .btn-stop small { color: var(--on-accent); }
  .btn:disabled, .faceid-row input:disabled { opacity: 0.45; cursor: not-allowed; }
  .btn:disabled:hover { background: var(--inset); border-color: var(--border-strong); }
  .btn-primary:disabled:hover { background: var(--accent-fill); border-color: var(--accent-fill); }
  .btn:focus-visible, .tab:focus-visible, input:focus-visible, select:focus-visible, .m-toast:focus-visible { outline: 2px solid var(--accent); outline-offset: 2px; }
  .btn-row { display: flex; gap: var(--s2); flex-wrap: wrap; }
  .btn-row .spacer { flex: 1; }
  .btn-row.center { align-items: center; }
  .inline-label { font-size: var(--fs-sm); font-weight: 500; color: var(--muted); }
  /* The emergency stop in the status bar: the one red control that is there on every section. */
  .estop { min-height: 44px; padding: 0 var(--s5); font-size: var(--fs-md); box-shadow: 0 0 0 3px var(--danger-glow); }
  .estop .ico { width: 20px; height: 20px; }
  .stop-wide { width: 100%; min-height: 48px; font-size: var(--fs-base); }

  /* ===== Manual drive. */
  .dpad { display: grid; grid-template-columns: repeat(3, 76px); grid-template-rows: repeat(2, 68px); gap: var(--s2); justify-content: center; }
  .dpad .btn, .op-pad .btn { border-radius: var(--radius); }
  .dpad .btn .ico, .op-pad .btn .ico { width: 24px; height: 24px; }
  .slider-row { display: flex; flex-direction: column; gap: var(--s2); }
  .slider-row label, .slider-row .row-title { display: flex; justify-content: space-between; align-items: baseline; font-size: var(--fs-md); color: var(--muted); }
  .slider-row label strong, .slider-row .row-title strong { font-family: var(--mono); font-weight: 500; color: var(--text); }
  .slider-pair { display: grid; grid-template-columns: 1fr 1fr; gap: var(--s4); }
  input[type=range] { width: 100%; height: 28px; margin: 0; accent-color: var(--accent-fill); cursor: pointer; }
  .hints { font-size: var(--fs-sm); color: var(--muted); line-height: 1.6; }
  .hints.err { color: var(--danger); }
  .hints b { color: var(--text); font-weight: 600; }
  kbd {
    display: inline-block;
    min-width: 20px;
    background: var(--inset);
    border: 1px solid var(--border-strong);
    border-bottom-width: 2px;
    border-radius: var(--radius-xs);
    padding: 0 var(--s1);
    font-family: var(--mono);
    font-size: var(--fs-2xs);
    font-weight: 500;
    line-height: 1.6;
    text-align: center;
    color: var(--text);
  }

  /* ===== Fields. */
  .field { display: flex; flex-direction: column; gap: var(--s2); }
  .field-label { font-size: var(--fs-sm); font-weight: 500; color: var(--muted); }
  .faceid-row { display: flex; gap: var(--s2); }
  .faceid-row input[type=text] {
    flex: 1;
    min-width: 0;
    min-height: var(--tap);
    background: var(--bg);
    color: var(--text);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-sm);
    padding: 0 var(--s3);
    font: inherit;
    font-size: var(--fs-base);
    user-select: text;
    -webkit-user-select: text;
    transition: border-color 0.15s var(--ease), box-shadow 0.15s var(--ease);
  }
  .faceid-row input[type=text]::placeholder { color: var(--placeholder); }
  .faceid-row input[type=text]:focus { border-color: var(--accent); box-shadow: 0 0 0 3px var(--accent-soft); }
  /* Chip lists (enrolled faces, saved routes): built by the script as .badge > .dot, text, .btn */
  .faceid-list { display: flex; flex-wrap: wrap; gap: var(--s2); }
  .faceid-list .badge { background: var(--inset); padding-right: var(--s1); min-height: 36px; }
  .faceid-list .btn { min-width: 28px; min-height: 28px; padding: 0 var(--s2); font-size: var(--fs-sm); background: var(--card); }
  .faceid-list .btn .ico { width: 16px; height: 16px; }
  .tag-good { color: var(--ok); font-weight: 600; }
  .tag-bad { color: var(--danger); font-weight: 600; }
  .tag-mixed { color: var(--warn); font-weight: 600; }
  .tag-new { color: var(--muted); font-weight: 600; }

  /* Who goes first: one row per participant, their last 5 encounter scores as buttons. */
  .hri-people { display: flex; flex-direction: column; gap: var(--s2); }
  .hri-person {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: var(--s2) var(--s3);
    padding: var(--s3);
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .hri-person .badge { background: var(--card); }
  .hri-person .hri-score { margin-left: auto; font-family: var(--mono); font-size: var(--fs-sm); font-weight: 500; color: var(--muted); font-variant-numeric: tabular-nums; }
  .hri-person .hri-score.tag-good { color: var(--ok); }
  .hri-person .hri-score.tag-bad { color: var(--danger); }
  .hri-slots { display: flex; gap: var(--s2); flex-basis: 100%; }
  .hri-slots .btn { min-width: 44px; min-height: 36px; padding: 0 var(--s2); font-family: var(--mono); font-size: var(--fs-sm); font-variant-numeric: tabular-nums; background: var(--card); }
  .hri-slots .btn.empty { color: var(--muted); border-style: dashed; }
  .hri-slots .btn.tag-good { border-color: var(--ok-line); }
  .hri-slots .btn.tag-bad { border-color: var(--danger-line); }
  .hri-log { margin: 0; padding-left: var(--s5); }

  /* ===== Mission: LED preview, groups, config grid. */
  .led-bar {
    display: flex;
    align-items: center;
    gap: var(--s3) var(--s4);
    flex-wrap: wrap;
    padding: var(--s3) var(--s4);
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .led-bar .hints { margin-left: auto; font-family: var(--mono); font-size: var(--fs-xs); }
  .led-dots { display: flex; align-items: center; gap: var(--s2); }
  .led-dot {
    width: 16px;
    height: 16px;
    border-radius: 50%;
    background: var(--led-off);
    border: 2px solid var(--led-off-border);
    transition: background 0.08s, box-shadow 0.08s;
  }
  .led-dot.red { background: var(--led-red); border-color: var(--screen-danger); box-shadow: 0 0 12px var(--led-red-glow); }
  .led-dot.blue { background: var(--led-blue); border-color: var(--screen-accent); box-shadow: 0 0 12px var(--led-blue-glow); }
  .mission-group { display: flex; flex-direction: column; gap: var(--s2); padding-top: var(--s3); border-top: 1px solid var(--border); }
  .mission-group-title { font-size: var(--fs-xs); font-weight: 600; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }
  .cfg-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(200px, 1fr)); gap: var(--s3); }
  .cfg-field {
    display: flex;
    flex-direction: column;
    gap: var(--s2);
    padding: var(--s3);
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .cfg-field label { font-size: var(--fs-xs); font-weight: 500; color: var(--muted); line-height: 1.4; }
  .cfg-field input[type=number], .cfg-field select, .mission-select {
    width: 100%;
    min-height: var(--tap);
    background: var(--bg);
    color: var(--text);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-sm);
    padding: 0 var(--s3);
    font-family: var(--mono);
    font-size: var(--fs-md);
    user-select: text;
    -webkit-user-select: text;
  }
  .cfg-field input[type=number]:focus, .cfg-field select:focus, .mission-select:focus { border-color: var(--accent); box-shadow: 0 0 0 3px var(--accent-soft); }
  .cfg-check { display: flex; flex-direction: row; align-items: center; justify-content: space-between; gap: var(--s2); }
  .cfg-check input[type=checkbox] { width: 20px; height: 20px; accent-color: var(--accent-fill); cursor: pointer; }
  .mission-select { width: auto; min-width: 140px; min-height: var(--tap); font-family: var(--font); }
  .cfg-field.changed { border-color: var(--warn-line); }
  .cfg-name { display: flex; justify-content: space-between; align-items: baseline; gap: var(--s2); }
  .cfg-name span { font-family: var(--mono); font-size: var(--fs-xs); color: var(--muted); white-space: nowrap; }
  .cfg-field label.cfg-name { font-size: var(--fs-sm); }
  .cfg-help { font-size: var(--fs-xs); color: var(--muted); line-height: 1.5; }
  .cfg-groups { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(440px, 100%), 1fr)); gap: var(--s5); align-items: start; }
  .cfg-actions { position: sticky; bottom: var(--s4); z-index: 5; box-shadow: var(--shadow); }

  /* Mission plan: route, where the robot stops, human detection; a to-scale sketch of the run. */
  .plan { display: flex; flex-direction: column; gap: var(--s3); }
  .plan-select { width: 100%; }
  .plan-map { background: var(--bg); border: 1px solid var(--border); border-radius: var(--radius-sm); overflow: hidden; }
  .plan-map svg { display: block; width: 100%; }
  .plan-fix { margin-top: var(--s2); }
  .pm-axis { stroke: var(--border-strong); stroke-width: 2; }
  .pm-tick { fill: var(--muted); font-family: var(--mono); font-size: var(--fs-xs); }
  .pm-msg { fill: var(--muted); font-size: var(--fs-sm); }
  .pm-zone { fill: var(--accent-soft); stroke: var(--accent-line); }
  .pm-zone-label { fill: var(--accent); font-size: var(--fs-xs); }
  .pm-robot { fill: var(--accent); }
  .pm-stop { stroke: var(--ok); fill: var(--ok); stroke-width: 2; }
  .pm-end { fill: none; stroke: var(--ok); stroke-width: 2; }
  .pm-stop-label { fill: var(--ok); font-size: var(--fs-xs); font-weight: 600; }
  .pm-person { fill: var(--warn); stroke: var(--warn); stroke-width: 2; }
  .pm-person-label { fill: var(--warn); font-size: var(--fs-xs); font-weight: 600; }
  .pm-route { fill: none; stroke: var(--accent); stroke-width: 2; stroke-linejoin: round; }
  .pm-back { fill: none; stroke: var(--muted); stroke-width: 1.5; stroke-dasharray: 4 4; }

  /* Mission live flow: "now" banner, 7-step encounter tracker, notification feed and toasts.
     Tones: good/ok = --ok, bad = --danger, mixed/warn = --warn, info = --accent. */
  .m-now {
    padding: var(--s3) var(--s4);
    background: var(--inset);
    border: 1px solid var(--border);
    border-left: 3px solid var(--border-strong);
    border-radius: var(--radius-sm);
  }
  .m-now-title { font-size: var(--fs-base); font-weight: 600; }
  .m-now-text { font-size: var(--fs-sm); color: var(--muted); margin-top: 2px; line-height: 1.6; }
  .m-now[data-level="warn"], .m-now[data-level="mixed"] { border-left-color: var(--warn); background: var(--warn-soft); }
  .m-now[data-level="bad"] { border-left-color: var(--danger); background: var(--danger-soft); }
  .m-now[data-level="good"], .m-now[data-level="ok"] { border-left-color: var(--ok); background: var(--ok-soft); }
  .m-now[data-level="info"] { border-left-color: var(--accent); background: var(--accent-soft); }
  .m-progress-wrap { display: flex; flex-direction: column; gap: var(--s2); }
  .m-progress-row { display: flex; justify-content: space-between; align-items: baseline; gap: var(--s3); font-size: var(--fs-sm); }
  .m-progress-text { font-weight: 500; }
  .m-progress-count { font-family: var(--mono); color: var(--muted); font-variant-numeric: tabular-nums; }
  .m-progress { height: 6px; background: var(--inset); border-radius: 999px; overflow: hidden; }
  .m-progress span { display: block; height: 100%; width: 0; background: var(--accent); border-radius: 999px; transition: width 0.3s var(--ease); }
  .m-progress.complete span { background: var(--ok); }
  .m-steps { list-style: none; margin: 0; padding: 0; display: grid; gap: var(--s2); }
  .m-step {
    position: relative;
    display: grid;
    grid-template-columns: 28px 1fr auto;
    gap: 2px var(--s3);
    align-items: start;
    padding: var(--s3);
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .m-step:not(:last-child)::after {  /* the line that joins one step to the next */
    content: "";
    position: absolute;
    left: calc(var(--s3) + 13px);
    top: 100%;
    width: 2px;
    height: calc(var(--s2) + 2px);
    background: var(--border-strong);
  }
  .m-step.done:not(:last-child)::after { background: var(--ok-fill); }
  .m-step-ico {
    grid-row: span 2;
    width: 28px;
    height: 28px;
    border-radius: 50%;
    display: grid;
    place-items: center;
    font-family: var(--mono);
    font-size: var(--fs-xs);
    font-weight: 600;
    background: var(--card);
    border: 2px solid var(--border-strong);
    color: var(--muted);
  }
  .m-step-ico .ico { width: 14px; height: 14px; stroke-width: 3; }
  .m-step-title { font-size: var(--fs-md); font-weight: 600; line-height: 1.75; }
  .m-step-time { font-family: var(--mono); font-size: var(--fs-xs); color: var(--muted); font-variant-numeric: tabular-nums; white-space: nowrap; line-height: 2; }
  .m-step-detail { grid-column: 2 / 4; font-size: var(--fs-sm); color: var(--muted); line-height: 1.6; display: flex; flex-wrap: wrap; align-items: center; gap: var(--s1) var(--s2); }
  /* not reached yet: muted words, never faded (faded muted text loses its contrast) */
  .m-step.todo .m-step-title, .m-step.skip .m-step-title { color: var(--muted); font-weight: 500; }
  .m-step.skip { border-style: dashed; }
  .m-step.active { background: var(--accent-soft); border-color: var(--accent-line); }
  .m-step.active .m-step-ico { border-color: var(--accent); color: var(--accent); animation: m-pulse 1.2s ease-in-out infinite; }
  .m-step.active .m-step-detail { color: var(--text); }
  .m-step.done .m-step-ico { background: var(--ok-fill); border-color: var(--ok-fill); color: var(--on-accent); }
  .m-step.done.tone-bad .m-step-ico { background: var(--danger-fill); border-color: var(--danger-fill); }
  .m-step.done.tone-mixed .m-step-ico { background: var(--warn-fill); border-color: var(--warn-fill); }
  .m-step.done.tone-bad { border-color: var(--danger-line); }
  .m-step.done.tone-good { border-color: var(--ok-line); }
  .m-step.done.tone-mixed { border-color: var(--warn-line); }
  .m-verdict { font-size: var(--fs-sm); font-weight: 600; padding: 1px var(--s2); border-radius: var(--radius-xs); background: var(--card); border: 1px solid currentColor; }
  .m-mini { display: inline-flex; gap: var(--s1); }
  .m-mini span {
    min-width: 40px;
    min-height: 32px;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    padding: 0 var(--s2);
    font-family: var(--mono);
    font-size: var(--fs-sm);
    font-variant-numeric: tabular-nums;
    background: var(--card);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-xs);
  }
  .m-mini span.empty { color: var(--muted); border-style: dashed; }
  @keyframes m-pulse { 0%, 100% { box-shadow: 0 0 0 0 var(--accent-line); } 50% { box-shadow: 0 0 0 6px transparent; } }
  .m-feed { list-style: none; margin: 0; padding: 0; display: flex; flex-direction: column; gap: var(--s2); max-height: 360px; overflow-y: auto; }
  .m-feed:empty { display: none; }
  .m-feed li, .m-toast {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 2px var(--s3);
    padding: var(--s2) var(--s3);
    background: var(--inset);
    border: 1px solid var(--border);
    border-left: 3px solid var(--accent);
    border-radius: var(--radius-sm);
    font-size: var(--fs-sm);
  }
  .m-feed strong, .m-toast strong { font-size: var(--fs-md); font-weight: 600; }
  .m-feed time, .m-toast time { font-family: var(--mono); color: var(--muted); font-size: var(--fs-xs); font-variant-numeric: tabular-nums; }
  .m-feed .m-ev-text, .m-toast .m-ev-text { grid-column: 1 / -1; color: var(--muted); line-height: 1.55; }
  .m-feed li.lvl-warn, .m-feed li.lvl-mixed, .m-toast.lvl-warn, .m-toast.lvl-mixed { border-left-color: var(--warn); }
  .m-feed li.lvl-bad, .m-toast.lvl-bad { border-left-color: var(--danger); }
  .m-feed li.lvl-good, .m-feed li.lvl-ok, .m-toast.lvl-good, .m-toast.lvl-ok { border-left-color: var(--ok); }
  .m-toasts {
    position: fixed;
    right: var(--s4);
    bottom: var(--s4);
    z-index: 60;  /* above the operator screen */
    width: min(380px, calc(100vw - var(--s8)));
    display: flex;
    flex-direction: column;
    gap: var(--s2);
    pointer-events: none;
  }
  .m-toast { pointer-events: auto; cursor: pointer; color: var(--text); background: var(--raised); border-color: var(--border-strong); box-shadow: var(--shadow); padding: var(--s3) var(--s4); animation: m-in 0.2s var(--ease); }
  @keyframes m-in { from { transform: translateY(8px); opacity: 0; } to { transform: none; opacity: 1; } }
  /* Segmented choice: mission mode, the motion test's expected motion, the energy profile. */
  .btn-row.m-mode {
    display: grid;
    grid-auto-flow: column;
    grid-auto-columns: minmax(0, 1fr);
    gap: var(--s1);
    padding: var(--s1);
    background: var(--bg);
    border: 1px solid var(--border);
    border-radius: var(--radius);
  }
  .btn-row.m-mode .btn { min-height: 52px; min-width: 0; padding: var(--s2) var(--s3); background: transparent; border-color: transparent; }
  .btn-row.m-mode .btn:hover { background: var(--inset); }
  .btn-row.m-mode .btn.active { background: var(--raised); border-color: var(--accent-line); box-shadow: inset 0 -2px 0 var(--accent); }
  .btn-row.m-mode .btn:active { background: var(--accent-fill); }

  /* Motion understanding test: live distance chart and the verdict rows. */
  .p-chart { position: relative; height: 200px; background: var(--bg); border: 1px solid var(--border); border-radius: var(--radius-sm); overflow: hidden; }
  .p-chart canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; }
  .p-result { display: grid; gap: var(--s2); }
  .p-result[hidden] { display: none; }
  .p-row {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 2px var(--s3);
    padding: var(--s2) var(--s3);
    background: var(--inset);
    border: 1px solid var(--border);
    border-left: 3px solid var(--border-strong);
    border-radius: var(--radius-sm);
    font-size: var(--fs-sm);
  }
  .p-row.ok { border-left-color: var(--ok); }
  .p-row.no { border-left-color: var(--danger); }
  .p-row strong { font-size: var(--fs-md); }
  .p-row .p-mark { font-size: var(--fs-md); font-weight: 600; }
  .p-row.ok .p-mark { color: var(--ok); }
  .p-row.no .p-mark { color: var(--danger); }
  .p-row .m-ev-text { grid-column: 1 / -1; color: var(--muted); line-height: 1.55; }

  /* ===== Operator mode: the camera full screen, the command on top, the controls at the bottom. */
  .op-overlay {
    position: fixed;
    inset: 0;
    z-index: 50;
    display: flex;
    flex-direction: column;
    gap: var(--s2);
    padding: var(--s3);
    background: var(--screen);
    color: var(--screen-text);
  }
  .op-overlay[hidden] { display: none; }
  .op-top { display: flex; flex-wrap: wrap; gap: var(--s2); align-items: stretch; }
  .op-cmd {
    flex: 1 1 420px;
    display: flex;
    align-items: center;
    gap: var(--s4);
    padding: var(--s3) var(--s4);
    border-radius: var(--radius);
    background: var(--ok-fill);
    color: var(--on-accent);
  }
  .op-cmd[data-cmd="stop"] { background: var(--danger-fill); }
  .op-cmd[data-cmd="slow"] { background: var(--warn-fill); }
  .op-cmd[data-cmd="off"] { background: var(--screen-border); }
  .op-cmd[data-cmd="yield"] { background: var(--accent-fill); }
  .op-cmd-word { font-size: clamp(1.8rem, 5vw, 3rem); font-weight: 700; letter-spacing: 0.04em; line-height: 1; white-space: nowrap; }
  .op-cmd-body { display: flex; flex-direction: column; gap: 2px; min-width: 0; }
  .op-cmd-body strong { font-size: var(--fs-lg); }
  .op-cmd-body span { font-size: var(--fs-md); }
  .op-led {
    flex: 0 1 300px;
    display: flex;
    align-items: center;
    padding: var(--s3) var(--s4);
    border-radius: var(--radius);
    border: 2px solid currentColor;
    font-weight: 600;
  }
  .op-led[hidden] { display: none; }
  .op-led.need-red { color: var(--screen-danger); }
  .op-led.need-blue { color: var(--screen-accent); }
  .op-led.done { color: var(--screen-ok); }
  .op-cam { flex: 1 1 auto; min-height: 0; display: flex; }
  .op-cam .camera-box { flex: 1; height: 100%; aspect-ratio: auto; border-color: var(--screen-border); }
  .op-steps { list-style: none; margin: 0; padding: 0; display: grid; grid-template-columns: repeat(7, 1fr); gap: var(--s2); }
  .op-steps li {
    padding: var(--s2);
    border-radius: var(--radius-sm);
    background: var(--screen-raised);
    border: 1px solid var(--screen-border);
    font-size: var(--fs-xs);
    font-weight: 600;
    text-align: center;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .op-steps li.done { background: var(--ok-fill); border-color: var(--ok-fill); color: var(--on-accent); }
  .op-steps li.done.tone-bad { background: var(--danger-fill); border-color: var(--danger-fill); }
  .op-steps li.done.tone-mixed { background: var(--warn-fill); border-color: var(--warn-fill); }
  .op-steps li.active { border-color: var(--screen-accent); color: var(--text); box-shadow: 0 0 0 2px var(--accent-line); }
  .op-bottom { display: flex; flex-direction: column; gap: var(--s2); }
  .op-info { display: flex; flex-wrap: wrap; gap: var(--s2) var(--s4); font-family: var(--mono); font-size: var(--fs-sm); font-variant-numeric: tabular-nums; }
  .op-blocked { color: var(--screen-danger); font-weight: 700; }
  .op-controls { display: flex; flex-wrap: wrap; gap: var(--s3); align-items: center; justify-content: space-between; }
  .op-pad { display: grid; grid-template-columns: repeat(3, 72px); grid-template-rows: repeat(2, 52px); gap: var(--s2); }  /* the Drive pad's cross */
  .op-pad .op-up { grid-column: 2; grid-row: 1; }
  .op-pad .op-left { grid-column: 1; grid-row: 2; }
  .op-pad .op-down { grid-column: 2; grid-row: 2; }
  .op-pad .op-right { grid-column: 3; grid-row: 2; }
  .op-pad .btn, .op-actions .btn { min-height: 52px; }
  .op-overlay .btn:not(.btn-stop):not(.active) { background: var(--screen-raised); border-color: var(--screen-border); }
  .op-actions { display: flex; flex-wrap: wrap; gap: var(--s2); }
  .op-actions .btn { padding: var(--s1) var(--s4); }
  .op-actions .btn-stop { padding: var(--s1) var(--s6); flex-direction: column; }
  .op-overlay .btn.op-red { border-color: var(--danger-fill); color: var(--screen-danger); }
  .op-overlay .btn.op-blue { border-color: var(--accent-fill); color: var(--screen-accent); }
  .op-overlay .m-step-ico { display: none; }
  /* operator mode: notifications go to the top right of the camera, never over STOP and the drive keys */
  body.op-open .m-toasts { top: 100px; bottom: auto; width: min(340px, calc(100vw - var(--s8))); }
  body.op-open { overflow: hidden; }  /* the page under the full-screen overlay does not scroll */
  /* Autonomous screen: the operator screen's parts, plus the run's progress. */
  .au-overlay .m-progress { background: var(--screen-raised); }
  .au-overlay .m-progress-count { color: var(--screen-text); }
  .au-overlay .op-actions .btn.btn-primary:not(:disabled) { background: var(--accent-fill); border-color: var(--accent-fill); color: var(--on-accent); }
  .au-overlay .op-actions .btn.btn-primary:not(:disabled):hover { background: var(--accent-active); border-color: var(--accent-active); }
  .au-overlay .au-msg.err { color: var(--screen-danger); font-weight: 700; }

  /* ===== Route: the floor map. */
  .map-box {
    position: relative;
    width: 100%;
    background: var(--bg);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
    aspect-ratio: 4 / 3;
    overflow: hidden;
  }
  .map-box canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; touch-action: none; }
  .map-box canvas.editable { cursor: crosshair; }

  @media (prefers-reduced-motion: reduce) {
    *, *::before, *::after { transition-duration: 0.01ms !important; }
    .m-step.active .m-step-ico, .m-toast { animation: none; }
  }

  /* ===== Below 1200 px: the sidebar folds to an icon rail. */
  @media (max-width: 1200px) {
    :root { --sidebar-w: 84px; }
    .sidebar { padding: var(--s4) var(--s2); align-items: stretch; }
    .brand { justify-content: center; padding: 0; }
    .brand-text, .nav-label, .sidebar-foot { display: none; }
    .tabs { margin-top: 0; gap: var(--s1); }
    .tab { flex-direction: column; justify-content: center; gap: var(--s1); min-height: 56px; padding: var(--s2) 2px; font-size: var(--fs-xs); text-align: center; }
    .tab svg { width: 20px; height: 20px; }
    .tab[aria-selected="true"]::before { left: calc(-1 * var(--s2)); }
    .split { grid-template-columns: minmax(0, 1.35fr) minmax(320px, 1fr); }
  }
  /* Below 1000 px: one column. */
  @media (max-width: 1000px) {
    .split, .grid-2 { grid-template-columns: minmax(0, 1fr); }
    #tab-drive .split > .col { display: contents; }   /* one column: camera, then the drive keys, then telemetry */
    #tab-drive .tele-card { order: 1; }
    #tab-drive .split { gap: var(--s4); }  /* the gap of one column, as in the other sections */
    .topbar { flex-wrap: wrap; gap: var(--s2) var(--s3); padding: var(--s3) var(--s4); }
    .page-title { flex: 1; }
    .estop { order: 2; }
    .status-strip { order: 3; width: 100%; margin-left: 0; justify-content: flex-start; }
    .content { padding: var(--s4); gap: var(--s4); }
    .tab-panel, .col { gap: var(--s4); }
  }
  /* Phones: navigation is an app bar at the bottom, the status bar wraps under the title, 2-column stats. */
  @media (max-width: 640px) {
    .app { display: block; }
    .sidebar {
      position: fixed;
      top: auto;
      left: 0;
      right: 0;
      bottom: 0;
      height: auto;
      flex-direction: row;
      padding: var(--s2) var(--s2) calc(var(--s2) + env(safe-area-inset-bottom));
      border-right: 0;
      border-top: 1px solid var(--border);
      background: var(--appbar-bg);
    }
    .brand { display: none; }
    .tabs { flex-direction: row; width: 100%; gap: 2px; }
    .tab { flex: 1 1 0; min-height: 52px; font-size: var(--fs-2xs); }
    .tab:hover { background: transparent; }
    .tab[aria-selected="true"]::before { left: 30%; right: 30%; top: -7px; bottom: auto; width: auto; height: 2px; border-radius: 0 0 2px 2px; }
    .topbar { gap: var(--s2); padding: var(--s2) var(--s3); min-height: 0; }
    .page-title p { display: none; }
    .estop { padding: 0 var(--s4); }
    .estop kbd { display: none; }
    .status-strip { gap: var(--s2); }
    .badge { min-height: 28px; padding: 0 var(--s2); font-size: var(--fs-xs); }
    .content { padding: var(--s3) var(--s3) calc(var(--nav-h) + var(--s6) + env(safe-area-inset-bottom)); gap: var(--s3); }
    .tab-panel, .col, #tab-drive .split { gap: var(--s3); }
    .controls-card { padding: var(--s4); gap: var(--s3); }
    .hud { grid-template-columns: repeat(2, minmax(0, 1fr)); gap: var(--s2); }
    .stat { padding: var(--s2) var(--s3); }
    .dpad { width: 100%; grid-template-columns: repeat(3, minmax(0, 96px)); grid-template-rows: repeat(2, 76px); }
    .slider-pair { grid-template-columns: 1fr; }
    .faceid-list .btn { min-width: var(--tap); min-height: var(--tap); }
    .faceid-list .badge { flex-wrap: wrap; white-space: normal; }  /* a long code: the buttons drop a line */
    .hri-slots .btn { min-height: var(--tap); flex: 1 1 0; }
    input[type=range] { height: var(--tap); }
    .cfg-field input[type=number] { font-size: var(--fs-base); }
    .btn-row .spacer { flex-basis: 100%; height: 0; margin-top: calc(-1 * var(--s2)); }  /* a line break, without a second row gap */
    .btn-row .btn { flex: 1 1 auto; }
    .btn-row.m-mode.m-four { grid-auto-flow: row; grid-template-columns: repeat(2, minmax(0, 1fr)); }
    .led-bar .hints { margin-left: 0; }
    .m-toasts { left: var(--s3); right: var(--s3); width: auto; bottom: calc(var(--nav-h) + var(--s3) + env(safe-area-inset-bottom)); }
    .cfg-actions { bottom: calc(var(--nav-h) + var(--s3) + env(safe-area-inset-bottom)); }
    .op-overlay { padding: var(--s2); gap: var(--s2); }
    .op-cmd { padding: var(--s2) var(--s3); gap: var(--s3); }
    .op-steps { grid-template-columns: repeat(7, minmax(0, 1fr)); gap: var(--s1); }
    .op-steps li { padding: var(--s1) 2px; font-size: var(--fs-2xs); }
    .op-controls { flex-direction: column; align-items: stretch; }
    .op-pad { grid-template-columns: repeat(3, 1fr); justify-content: center; }
    .op-actions .btn { flex: 1 1 auto; }
    body.op-open .m-toasts { top: 192px; bottom: auto; left: var(--s3); right: var(--s3); width: auto; }  /* below the command and the selector box */
  }
</style>
</head>
<body>
<svg width="0" height="0" style="position:absolute" aria-hidden="true" focusable="false">
  <symbol id="i-up" viewBox="0 0 24 24"><path d="M12 19V5M5 12l7-7 7 7"/></symbol>
  <symbol id="i-down" viewBox="0 0 24 24"><path d="M12 5v14M19 12l-7 7-7-7"/></symbol>
  <symbol id="i-left" viewBox="0 0 24 24"><path d="M19 12H5M12 19l-7-7 7-7"/></symbol>
  <symbol id="i-right" viewBox="0 0 24 24"><path d="M5 12h14M12 5l7 7-7 7"/></symbol>
  <symbol id="i-octagon" viewBox="0 0 24 24"><path d="M7.86 2h8.28L22 7.86v8.28L16.14 22H7.86L2 16.14V7.86z"/><path d="M9 9h6v6H9z"/></symbol>
  <symbol id="i-camera" viewBox="0 0 24 24"><path d="M14.5 4h-5L7 7H4a2 2 0 0 0-2 2v9a2 2 0 0 0 2 2h16a2 2 0 0 0 2-2V9a2 2 0 0 0-2-2h-3z"/><circle cx="12" cy="13" r="3"/></symbol>
  <symbol id="i-alert" viewBox="0 0 24 24"><path d="M10.3 3.9 1.8 18a2 2 0 0 0 1.7 3h17a2 2 0 0 0 1.7-3L13.7 3.9a2 2 0 0 0-3.4 0z"/><path d="M12 9v4M12 17h.01"/></symbol>
  <symbol id="i-keyboard" viewBox="0 0 24 24"><rect x="2" y="6" width="20" height="12" rx="2"/><path d="M6 10h.01M10 10h.01M14 10h.01M18 10h.01M7 14h10"/></symbol>
  <symbol id="i-gamepad" viewBox="0 0 24 24"><rect x="2" y="6" width="20" height="12" rx="3"/><path d="M6 12h4M8 10v4M15 13h.01M18 11h.01"/></symbol>
  <symbol id="i-bell" viewBox="0 0 24 24"><path d="M6 8a6 6 0 0 1 12 0c0 7 3 9 3 9H3s3-2 3-9"/><path d="M10.3 21a1.94 1.94 0 0 0 3.4 0"/></symbol>
  <symbol id="i-users" viewBox="0 0 24 24"><path d="M16 21v-2a4 4 0 0 0-4-4H6a4 4 0 0 0-4 4v2"/><circle cx="9" cy="7" r="4"/><path d="M22 21v-2a4 4 0 0 0-3-3.87M16 3.13a4 4 0 0 1 0 7.75"/></symbol>
  <symbol id="i-flask" viewBox="0 0 24 24"><path d="M9 3h6M10 3v6L4.5 18.5A2 2 0 0 0 6.2 21h11.6a2 2 0 0 0 1.7-2.5L14 9V3"/><path d="M7 15h10"/></symbol>
  <symbol id="i-wave" viewBox="0 0 24 24"><path d="M22 12h-4l-3 9L9 3l-3 9H2"/></symbol>
  <symbol id="i-sliders" viewBox="0 0 24 24"><path d="M4 21v-7M4 10V3M12 21v-9M12 8V3M20 21v-5M20 12V3M1 14h6M9 8h6M17 16h6"/></symbol>
  <symbol id="i-map" viewBox="0 0 24 24"><path d="M9 3 3 6v15l6-3 6 3 6-3V3l-6 3z"/><path d="M9 3v15M15 6v15"/></symbol>
  <symbol id="i-path" viewBox="0 0 24 24"><circle cx="6" cy="19" r="2.5"/><circle cx="18" cy="5" r="2.5"/><path d="M8.5 19H16a3.5 3.5 0 0 0 0-7H8a3.5 3.5 0 0 1 0-7h7.5"/></symbol>
  <symbol id="i-save" viewBox="0 0 24 24"><path d="M19 21H5a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2h11l5 5v11a2 2 0 0 1-2 2z"/><path d="M17 21v-8H7v8M7 3v5h8"/></symbol>
  <symbol id="i-scan" viewBox="0 0 24 24"><path d="M3 7V5a2 2 0 0 1 2-2h2M17 3h2a2 2 0 0 1 2 2v2M21 17v2a2 2 0 0 1-2 2h-2M7 21H5a2 2 0 0 1-2-2v-2"/><circle cx="12" cy="10" r="3"/><path d="M7 18a5 5 0 0 1 10 0"/></symbol>
  <symbol id="i-cpu" viewBox="0 0 24 24"><rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 9h6v6H9zM9 1v4M15 1v4M9 19v4M15 19v4M1 9h4M1 15h4M19 9h4M19 15h4"/></symbol>
  <symbol id="i-steps" viewBox="0 0 24 24"><path d="M11 6h10M11 12h10M11 18h10"/><path d="m3 6 1.5 1.5L7 5M3 12l1.5 1.5L7 11M3 18l1.5 1.5L7 17"/></symbol>
  <symbol id="i-gauge" viewBox="0 0 24 24"><path d="m12 14 4-4"/><path d="M3.3 19a10 10 0 1 1 17.4 0"/></symbol>
  <symbol id="i-x" viewBox="0 0 24 24"><path d="M18 6 6 18M6 6l12 12"/></symbol>
  <symbol id="i-check" viewBox="0 0 24 24"><path d="M20 6 9 17l-5-5"/></symbol>
  <symbol id="i-bang" viewBox="0 0 24 24"><path d="M12 5v9M12 19h.01"/></symbol>
  <symbol id="i-nav-drive" viewBox="0 0 24 24"><path d="M12 3l7 18-7-4-7 4z"/></symbol>
  <symbol id="i-nav-mission" viewBox="0 0 24 24"><circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="4"/><circle cx="12" cy="12" r="1" fill="currentColor"/></symbol>
  <symbol id="i-nav-route" viewBox="0 0 24 24"><circle cx="6" cy="19" r="2.5"/><circle cx="18" cy="5" r="2.5"/><path d="M8.5 19H16a3.5 3.5 0 0 0 0-7H8a3.5 3.5 0 0 1 0-7h7.5"/></symbol>
  <symbol id="i-flag" viewBox="0 0 24 24"><path d="M5 22V3"/><path d="M5 4h12l-2.5 4L17 12H5"/></symbol>
  <symbol id="i-bulb" viewBox="0 0 24 24"><path d="M9 18h6M10 22h4"/><path d="M12 2a7 7 0 0 0-4 12.7c.6.5 1 1.3 1 2.3h6c0-1 .4-1.8 1-2.3A7 7 0 0 0 12 2z"/></symbol>
  <symbol id="i-nav-test" viewBox="0 0 24 24"><path d="M9 3h6M10 3v6L4.5 18.5A2 2 0 0 0 6.2 21h11.6a2 2 0 0 0 1.7-2.5L14 9V3"/><path d="M7 15h10"/></symbol>
  <symbol id="i-nav-settings" viewBox="0 0 24 24"><path d="M4 21v-7M4 10V3M12 21v-9M12 8V3M20 21v-5M20 12V3M1 14h6M9 8h6M17 16h6"/></symbol>
  <symbol id="i-nav-faces" viewBox="0 0 24 24"><circle cx="12" cy="8" r="4"/><path d="M4 21c0-4 4-6 8-6s8 2 8 6"/></symbol>
  <symbol id="i-nav-system" viewBox="0 0 24 24"><rect x="3" y="7" width="16" height="10" rx="2"/><path d="M21 11v2M7 10v4M11 10v4"/></symbol>
  <symbol id="i-robot" viewBox="0 0 24 24"><rect x="4" y="8" width="16" height="11" rx="3"/><path d="M12 8V5"/><circle cx="12" cy="4" r="1"/><circle cx="9" cy="13.5" r="1" fill="currentColor"/><circle cx="15" cy="13.5" r="1" fill="currentColor"/></symbol>
  <symbol id="i-volume" viewBox="0 0 24 24"><path d="M11 5 6 9H2v6h4l5 4V5z"/><path d="M15.5 8.5a5 5 0 0 1 0 7M19 5a10 10 0 0 1 0 14"/></symbol>
  <symbol id="i-headset" viewBox="0 0 24 24"><path d="M3 14v-2a9 9 0 0 1 18 0v2"/><rect x="2" y="14" width="5" height="7" rx="1.5"/><rect x="17" y="14" width="5" height="7" rx="1.5"/></symbol>
  <symbol id="i-bolt" viewBox="0 0 24 24"><path d="M13 2 3 14h9l-1 8 10-12h-9z"/></symbol>
  <symbol id="i-globe" viewBox="0 0 24 24"><circle cx="12" cy="12" r="10"/><path d="M12 2a14.5 14.5 0 0 0 0 20 14.5 14.5 0 0 0 0-20M2 12h20"/></symbol>
</svg>

<div class="app">
  <aside class="sidebar">
    <div class="brand">
      <div class="brand-mark" aria-hidden="true"><svg class="ico"><use href="#i-robot"/></svg></div>
      <div class="brand-text"><span class="brand-name">Duckiebot Teleop</span><span class="brand-sub" id="vehicle">Robot kontrolü</span></div>
    </div>
    <div class="nav-label" aria-hidden="true">Bölümler</div>
    <nav class="tabs" role="tablist" aria-label="Bölümler">
      <button class="tab" role="tab" id="tabbtn-drive" data-tab="drive" aria-controls="tab-drive" aria-selected="true"><svg class="ico" aria-hidden="true"><use href="#i-nav-drive"/></svg><span>Sürüş</span></button>
      <button class="tab" role="tab" id="tabbtn-mission" data-tab="mission" aria-controls="tab-mission" aria-selected="false"><svg class="ico" aria-hidden="true"><use href="#i-nav-mission"/></svg><span>Görev</span></button>
      <button class="tab" role="tab" id="tabbtn-faces" data-tab="faces" aria-controls="tab-faces" aria-selected="false"><svg class="ico" aria-hidden="true"><use href="#i-nav-faces"/></svg><span>Kişiler</span></button>
      <button class="tab" role="tab" id="tabbtn-route" data-tab="route" aria-controls="tab-route" aria-selected="false"><svg class="ico" aria-hidden="true"><use href="#i-nav-route"/></svg><span>Rota</span></button>
      <button class="tab" role="tab" id="tabbtn-test" data-tab="test" aria-controls="tab-test" aria-selected="false"><svg class="ico" aria-hidden="true"><use href="#i-nav-test"/></svg><span>Test</span></button>
      <button class="tab" role="tab" id="tabbtn-system" data-tab="system" aria-controls="tab-system" aria-selected="false"><svg class="ico" aria-hidden="true"><use href="#i-nav-system"/></svg><span>Sistem</span></button>
      <button class="tab" role="tab" id="tabbtn-settings" data-tab="settings" aria-controls="tab-settings" aria-selected="false"><svg class="ico" aria-hidden="true"><use href="#i-nav-settings"/></svg><span>Ayarlar</span></button>
    </nav>
    <div class="sidebar-foot">
      <div class="foot-title"><svg class="ico" aria-hidden="true"><use href="#i-keyboard"/></svg>Klavye (her bölümde)</div>
      <dl class="keys">
        <dt><kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd></dt><dd>Sür (basılı tut)</dd>
        <dt><kbd>Boşluk</kbd></dt><dd>Dur</dd>
        <dt><kbd>Q</kbd><kbd>E</kbd><kbd>-</kbd><kbd>+</kbd></dt><dd>Hız azalt / artır</dd>
      </dl>
    </div>
  </aside>

  <div class="main">
    <header class="topbar">
      <div class="page-title">
        <h1 id="pageTitle">Sürüş</h1>
        <p id="pageSub">Elle sürüş ve kamera</p>
      </div>
      <div class="status-strip" role="group" aria-label="Robot durumu">
        <div class="badge" title="Robot bağlantısı"><span id="connDot" class="dot"></span><span id="connText">Bağlanıyor...</span></div>
        <div class="badge" title="Robot şu an ne yapıyor"><span id="actDot" class="dot"></span><span id="actText">Durum --</span></div>
        <div class="badge" title="Batarya"><span id="batDot" class="dot"></span><span id="batChip">Batarya --</span></div>
      </div>
      <button class="btn btn-stop estop" id="btn-stop-top" aria-label="STOP: robotu hemen durdur (Boşluk)"><svg class="ico" aria-hidden="true"><use href="#i-octagon"/></svg><span>STOP</span><kbd>Boşluk</kbd></button>
    </header>

    <main class="content">
      <div class="offline-banner" id="offlineBanner" role="status" hidden>
        <svg class="ico" aria-hidden="true"><use href="#i-alert"/></svg>
        <div><strong>Robota bağlantı yok</strong><span>Komutlar ulaşmıyor. Sayfa cevap vermeyince robot kendiliğinden durur. Yeniden bağlanılıyor...</span></div>
      </div>
      <div class="offline-banner voice-banner" id="voiceBanner" role="status" hidden>
        <svg class="ico" aria-hidden="true"><use href="#i-volume"/></svg>
        <div><strong>Telefon sesi için izin gerekiyor</strong><span>Robot yol verirken ve geçerken telefondan konuşsun diye Sesi Aç'a dokunun; kısa bir sinyal duyulur.</span></div>
        <button class="btn btn-primary" id="btn-voice-allow">Sesi Aç</button>
        <button class="btn" id="btn-voice-later">Şimdi Değil</button>
      </div>

      <section class="tab-panel" id="tab-drive" role="tabpanel" aria-labelledby="tabbtn-drive">
        <div class="split">
          <div class="col">
            <div class="cam-slot">
              <div class="camera-box">
                <div id="camPlaceholder" class="camera-placeholder"><svg class="ico" aria-hidden="true"><use href="#i-camera"/></svg>Kamera görüntüsü bekleniyor...</div>
                <img id="camImg" src="/stream" alt="Duckiebot kamerası" style="display:none;">
                <canvas id="faceOverlay" class="camera-overlay"></canvas>
              </div>
            </div>
            <div class="controls-card tele-card">
            <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-gauge"/></svg>Telemetri</h2></div>
            <div class="hud">
              <div class="stat">
                <div class="label">Sol Teker</div>
                <div class="value" id="execL">0.00</div>
              </div>
              <div class="stat">
                <div class="label">Sağ Teker</div>
                <div class="value" id="execR">0.00</div>
              </div>
              <div class="stat">
                <div class="label">Ön ToF</div>
                <div class="value" id="tofVal">--</div>
              </div>
              <div class="stat">
                <div class="label">Yüz</div>
                <div class="value" id="faceVal">--</div>
              </div>
            </div>
            </div>
          </div>

          <div class="col">
            <div class="controls-card">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-gamepad"/></svg>Elle Sürüş</h2></div>
              <div class="dpad">
                <div></div>
                <button class="btn" id="btn-w" data-dir="w" aria-label="İleri (W)"><svg class="ico" aria-hidden="true"><use href="#i-up"/></svg><small>W / ↑</small></button>
                <div></div>
                <button class="btn" id="btn-a" data-dir="a" aria-label="Sol (A)"><svg class="ico" aria-hidden="true"><use href="#i-left"/></svg><small>A / ←</small></button>
                <button class="btn" id="btn-s" data-dir="s" aria-label="Geri (S)"><svg class="ico" aria-hidden="true"><use href="#i-down"/></svg><small>S / ↓</small></button>
                <button class="btn" id="btn-d" data-dir="d" aria-label="Sağ (D)"><svg class="ico" aria-hidden="true"><use href="#i-right"/></svg><small>D / →</small></button>
              </div>
              <div class="slider-row">
                <label for="speedSlider"><span>Hız</span><strong id="speedLabel">0.35</strong></label>
                <input type="range" id="speedSlider" min="0.15" max="0.80" step="0.05" value="0.35">
              </div>
              <button class="btn btn-stop stop-wide" id="btn-stop" aria-label="STOP: robotu hemen durdur (Boşluk)"><svg class="ico" aria-hidden="true"><use href="#i-octagon"/></svg>STOP<kbd>Boşluk</kbd></button>
              <div class="hints">
                <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> ya da oklarla basılı tutarak sür (<kbd>W</kbd>+<kbd>A</kbd> ile kavis); bırakınca durur.
                <kbd>Q</kbd>/<kbd>E</kbd> ya da <kbd>-</kbd>/<kbd>+</kbd> hızı değiştirir. Bağlantı koparsa robot 0.45 s içinde kendiliğinden durur.
              </div>
            </div>
          </div>
        </div>
      </section>

      <section class="tab-panel" id="tab-mission" role="tabpanel" aria-labelledby="tabbtn-mission" hidden>
        <div class="split">
          <div class="col">
            <div class="controls-card" id="missionControlCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-flag"/></svg>Otonom Sürüş</h2><span class="pill" id="mPhase">HAZIR</span></div>
              <div class="plan" id="mAutoRow">
                <div class="mission-group">
                  <div class="mission-group-title">1 · Rota</div>
                  <div class="btn-row m-mode" id="mPlanRoute" role="group" aria-label="Rota">
                    <button class="btn active" data-plan="corridor" aria-pressed="true">İleri-Geri<small>STOP'a kadar gidip gelir</small></button>
                    <button class="btn" data-plan="saved" aria-pressed="false">Kayıtlı Rota<small>STOP'a kadar tekrar izler</small></button>
                  </div>
                  <div class="field" id="mPlanSavedRow" hidden>
                    <label for="mPlanSaved" class="field-label">Kayıtlı rota</label>
                    <select id="mPlanSaved" class="mission-select plan-select"></select>
                    <div class="hints" id="mPlanSavedInfo">Rotalar Rota sekmesinde çizilip kaydedilir.</div>
                  </div>
                </div>
                <div class="mission-group">
                  <div class="mission-group-title" id="mPlanStopTitle">2 · Robot nerede dönsün</div>
                  <div class="slider-pair">
                    <div class="slider-row" id="mPlanDistRow">
                      <label for="mPlanDist"><span id="mPlanDistName">Gidiş mesafesi (dönüş noktası)</span><strong id="mPlanDistLabel">1.5 m</strong></label>
                      <input type="range" id="mPlanDist" min="0.3" max="5.0" step="0.1" value="1.5">
                    </div>
                    <div class="slider-row">
                      <label for="mPlanSpeed"><span>Gidiş hızı</span><strong id="mPlanSpeedLabel">0.30</strong></label>
                      <input type="range" id="mPlanSpeed" min="0.15" max="0.50" step="0.05" value="0.30">
                    </div>
                  </div>
                </div>
                <div class="mission-group">
                  <div class="mission-group-title">3 · İnsan tespiti</div>
                  <div class="btn-row">
                    <button class="btn" id="btn-m-hri" aria-pressed="false">İnsan Tespiti</button>
                  </div>
                  <div class="slider-pair">
                    <div class="slider-row" id="mPlanStopRow">
                      <label for="mPlanStop"><span>Kişiye durma mesafesi (yaklaşık)</span><strong id="mPlanStopLabel">1.0 m</strong></label>
                      <input type="range" id="mPlanStop" min="0.5" max="2.0" step="0.1" value="1.0">
                    </div>
                    <div class="slider-row">
                      <label for="mPlanEngage"><span>Kişiyi fark etme mesafesi</span><strong id="mPlanEngageLabel">2.0 m</strong></label>
                      <input type="range" id="mPlanEngage" min="1.5" max="3.0" step="0.1" value="2.0">
                    </div>
                  </div>
                  <div class="slider-pair">
                    <div class="slider-row" id="mPlanPersonRow">
                      <label for="mPlanPerson"><span>Kişinin yeri (yalnızca plan çizimi)</span><strong id="mPlanPersonLabel">1.5 m</strong></label>
                      <input type="range" id="mPlanPerson" min="0.5" max="6.0" step="0.1" value="1.5">
                    </div>
                  </div>
                  <div class="hints" id="mPlanPersonHint">Kişinin yeri yalnızca plan içindir: robot kişiyi kamerayla bulur.</div>
                </div>
                <div class="plan-map"><svg id="mPlanSvg" height="132" role="img" aria-label="Görev planı: başlangıç, kişinin yeri, fark etme alanı ve dönüş noktası"></svg></div>
                <div class="m-now" id="mPlanNote" data-level="info">
                  <div class="m-now-title" id="mPlanNoteTitle">Plan</div>
                  <div class="m-now-text" id="mPlanNoteText">--</div>
                  <button class="btn plan-fix" id="btn-m-plan-fix" hidden>Dönüş noktasını ayarla</button>
                </div>
                <div class="btn-row">
                  <button class="btn btn-primary" id="btn-m-plan-start">Otonom Sürüşü Başlat</button>
                  <button class="btn" id="btn-m-au-open">Tam Ekran</button>
                  <button class="btn" id="btn-m-pause" disabled>Elle Devral</button>
                  <button class="btn btn-stop" id="btn-m-stop"><svg class="ico" aria-hidden="true"><use href="#i-octagon"/></svg>STOP</button>
                </div>
              </div>
              <div class="hints" id="mMsg">Robot planı kendisi sürer. Yön tuşuna basınca otonom duraklar ve sen sürersin; Otonoma Al ile kaldığı yerden devam eder. STOP görevi bitirir.</div>
            </div>

            <div class="controls-card" id="missionOpCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-headset"/></svg>Operatör Modu</h2></div>
              <div class="btn-row">
                <button class="btn btn-primary" id="btn-m-op-start">Operatör Modunu Başlat</button>
                <button class="btn active" id="btn-m-op-lock" aria-pressed="true">DUR'da İleri Kilidi</button>
              </div>
              <div class="hints" id="mOpHint">Robotu sen sürersin; sistem tam ekranda ne yapacağını yazar: İLERLE, DUR, YAVAŞ İLERLE. Selektörü sen atarsın (R kırmızı, B mavi).</div>
            </div>
          </div>

          <div class="col">
            <div class="cam-slot"></div>
            <div class="controls-card" id="missionFlowCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-steps"/></svg>Canlı Görev Akışı</h2></div>
              <div class="m-now" id="mNow" data-level="idle">
                <div class="m-now-title" id="mNowTitle">Robot hazır</div>
                <div class="m-now-text" id="mNowText">Görevi başlatın. Önüne biri çıkınca adımlar aşağıda tek tek ilerler.</div>
              </div>
              <div class="m-progress-wrap">
                <div class="m-progress-row">
                  <span class="m-progress-text" id="mProgText">Henüz karşılaşma yok</span>
                  <span class="m-progress-count" id="mProgCount">0/7</span>
                </div>
                <div class="m-progress" aria-hidden="true"><span id="mProgFill"></span></div>
              </div>
              <ol class="m-steps" id="mSteps" aria-label="Karşılaşma adımları"></ol>
              <div class="led-bar" id="mLedBar">
                <div class="led-dots" id="mLedDots" role="img" aria-label="LED selektör önizlemesi">
                  <span class="led-dot"></span><span class="led-dot"></span><span class="led-dot"></span><span class="led-dot"></span><span class="led-dot"></span>
                </div>
                <strong id="mLedText">LED Kapalı</strong>
                <span class="hints" id="mLedTopic">ROS abone: --</span>
              </div>
              <div class="hud">
                <div class="stat">
                  <div class="label">Öndeki Kişi</div>
                  <div class="value" id="mPerson">--</div>
                </div>
                <div class="stat">
                  <div class="label">Mesafe (Yüz/ToF)</div>
                  <div class="value" id="mDist">--</div>
                </div>
                <div class="stat">
                  <div class="label">Analiz / Puan</div>
                  <div class="value" id="mScore">--</div>
                </div>
                <div class="stat">
                  <div class="label">Gidilen Mesafe</div>
                  <div class="value" id="mTravel">--</div>
                </div>
              </div>
            </div>

            <div class="controls-card" id="missionFeedCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-bell"/></svg>Bildirimler</h2><span class="pill" id="mFeedCount">0 bildirim</span></div>
              <ol class="m-feed" id="mFeed"></ol>
              <div class="hints" id="mFeedEmpty">Henüz bildirim yok. Kişi görülünce, karar verilince ve robot yola devam edince burada görünür.</div>
              <div class="btn-row">
                <button class="btn" id="btn-m-feed-clear">Listeyi Temizle</button>
                <button class="btn active" id="btn-m-toast" aria-pressed="true">Açılır Bildirim</button>
                <button class="btn active" id="btn-m-voice" aria-pressed="true"><span class="voice-label">Telefon Sesi</span></button>
              </div>
            </div>
          </div>
        </div>
      </section>

      <section class="tab-panel" id="tab-test" role="tabpanel" aria-labelledby="tabbtn-test" hidden>
        <div class="split">
          <div class="col">
            <div class="cam-slot"></div>
            <div class="controls-card" id="missionProbeCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-wave"/></svg>Hareket Anlama Testi</h2><span class="pill" id="pPhase">Hazır</span></div>
              <div class="btn-row m-mode m-four" id="pExpRow" role="group" aria-label="Beklenen hareket">
                <button class="btn active" data-exp="approach" aria-pressed="true">İlerliyor<small>durmadan yürür</small></button>
                <button class="btn" data-exp="stop_go" aria-pressed="false">Durup İlerliyor<small>1-2 s durur, sonra yürür</small></button>
                <button class="btn" data-exp="stop" aria-pressed="false">Duruyor<small>yerinde bekler</small></button>
                <button class="btn" data-exp="retreat" aria-pressed="false">Uzaklaşıyor<small>robottan geri gider</small></button>
              </div>
              <div class="btn-row center">
                <label for="pDur" class="inline-label">Kayıt süresi</label>
                <select id="pDur" class="mission-select">
                  <option value="4">Kayıt 4 s</option>
                  <option value="6" selected>Kayıt 6 s</option>
                  <option value="8">Kayıt 8 s</option>
                  <option value="10">Kayıt 10 s</option>
                </select>
                <button class="btn btn-primary" id="btn-p-start">Testi Başlat</button>
                <button class="btn" id="btn-p-cancel" disabled>İptal</button>
              </div>
              <div class="m-now" id="pDo" data-level="idle">
                <div class="m-now-title" id="pDoTitle">Test hazır</div>
                <div class="m-now-text" id="pDoText">Robot yerinde durur. Kişi robotun 1.5-2 m önünde, yüzü kameraya dönük durur. Beklenen hareketi seçip Testi Başlat'a basın: 3 s geri sayımdan sonra hareket kaydedilir ve sistem ne anladığını söyler.</div>
              </div>
              <div class="hud">
                <div class="stat"><div class="label">Mesafe</div><div class="value" id="pDist">--</div></div>
                <div class="stat"><div class="label">Hız (yaklaşma)</div><div class="value" id="pSpeed">--</div></div>
                <div class="stat"><div class="label">Şu An Algılanan</div><div class="value" id="pLive">--</div></div>
                <div class="stat"><div class="label">Kalan</div><div class="value" id="pLeft">--</div></div>
              </div>
              <div class="p-chart"><canvas id="pChart" role="img" aria-label="Kişinin robota uzaklığı, zamana göre"></canvas></div>
              <div class="p-result" id="pResult" hidden></div>
              <div class="mission-group">
                <div class="mission-group-title">Deneme Geçmişi · <span id="pAcc">0 deneme</span></div>
                <ol class="m-feed" id="pHist"></ol>
              </div>
              <div class="btn-row">
                <button class="btn" id="btn-p-reset">Geçmişi Temizle</button>
              </div>
              <div class="hints" id="pMsg">İki cevap verilir. <b>Hareket analizi</b>: kaydın tamamına bakar (örn. "durdu 1.2 s → yaklaştı 0.80 m"). <b>Görev kararı</b>: gerçek karşılaşmadaki kuralı (durma, gözlem, robot kalkarken yeniden kontrol) aynı kodla ve ayarlarla çalıştırır: +1 yol verdi = Duruyor ya da Uzaklaşıyor; 0 yol vermedi = İlerliyor ya da Durup İlerliyor (önce o geçer). Görev en erken "En kısa duruş" + "Bekleme sayılacak süre" toplamında (varsayılan 4.5 s) karar verir: Duruyor testi için 6 s ya da daha uzun kayıt seçin. Robot hareket etmez.</div>
            </div>
          </div>
          <div class="col">
            <div class="controls-card" id="missionTestCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-flask"/></svg>Adım Adım Test Paneli</h2><span class="pill" id="mTestState">Test Hazır</span></div>
              <div class="mission-group">
                <div class="mission-group-title">1. Canlı Akış ve Bildirim Testi (Hareketsiz · Puan Kaydetmez)</div>
                <div class="btn-row" id="mWalkRow">
                  <button class="btn" data-walk="new">Yeni Kişi (Gözlem +1)</button>
                  <button class="btn" data-walk="good">İyi İnsan (Mavi)</button>
                  <button class="btn" data-walk="bad">Kötü İnsan (Kırmızı)</button>
                </div>
              </div>
              <div class="mission-group">
                <div class="mission-group-title">2. LED Selektör Testi (Hareketsiz)</div>
                <div class="btn-row" id="mLedTestRow">
                  <button class="btn" data-led="red_flash">Kırmızı Selektör (3s)</button>
                  <button class="btn" data-led="blue_flash">Mavi Selektör (3s)</button>
                  <button class="btn" data-led="red_solid">Sabit Kırmızı</button>
                  <button class="btn" data-led="blue_solid">Sabit Mavi</button>
                  <button class="btn" data-led="off">LED Kapat</button>
                </div>
              </div>
              <div class="mission-group">
                <div class="mission-group-title">3. OLED Ekran Testi (Hareketsiz)</div>
                <div class="btn-row" id="mDispTestRow">
                  <button class="btn" data-disp="wait">WAIT</button>
                  <button class="btn" data-disp="you_go">YOU GO (İyi)</button>
                  <button class="btn" data-disp="i_go">I GO (Kötü)</button>
                  <button class="btn" data-disp="clear">Normal</button>
                </div>
              </div>
              <div class="mission-group">
                <div class="mission-group-title">4. Düz Yürüme Testi (Hareketli · Robot Yerde)</div>
                <div class="btn-row">
                  <button class="btn" id="btn-m-test-walk-nohri">0.5 m Düz (İnsan Tespiti Kapalı)</button>
                  <button class="btn" id="btn-m-test-walk-hri">1.0 m Düz (İnsan Tespiti Açık)</button>
                  <button class="btn" id="btn-m-reset-trim">Düz Trim Sıfırla</button>
                </div>
              </div>
              <div class="mission-group">
                <div class="mission-group-title">5. Karşılaşma &amp; 5-Tur Analiz Simülasyonu (Hareketsiz)</div>
                <div class="btn-row center">
                  <label for="mSimCode" class="inline-label">Kişi</label>
                  <select id="mSimCode" class="mission-select"><option value="Sim-1">Sim-1</option></select>
                  <button class="btn" data-sim="yield">+1 Yol Verdi</button>
                  <button class="btn" data-sim="no_yield">0 Yol Vermedi</button>
                </div>
                <div class="btn-row" id="mSimDemoRow">
                  <button class="btn" data-sim="good_demo">5× İyi İnsan + Mavi Selektör</button>
                  <button class="btn" data-sim="bad_demo">5× Kötü İnsan + Kırmızı Selektör</button>
                </div>
              </div>
              <div class="mission-group">
                <div class="mission-group-title">6. Telefon Sesi (Hareketsiz)</div>
                <div class="btn-row" id="mVoiceTestRow">
                  <button class="btn" data-voice="you_go">Lütfen, siz geçin</button>
                  <button class="btn" data-voice="i_go">Bekleyin, ben geçeceğim</button>
                  <button class="btn" data-voice="thanks">Teşekkürler, yol verdiğiniz için</button>
                </div>
              </div>
              <div class="hints" id="mTestMsg">Her adımı buradan tek tek deneyin. 4. adım dışındakiler tekerleri hareket ettirmez.</div>
            </div>
          </div>
        </div>
      </section>

      <section class="tab-panel" id="tab-settings" role="tabpanel" aria-labelledby="tabbtn-settings" hidden>
        <div class="controls-card" id="langCard">
          <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-globe"/></svg>Dil · Language</h2><span class="pill" id="langState" translate="no">Türkçe</span></div>
          <div class="btn-row m-mode" id="langRow" role="group" aria-label="Arayüz dili">
            <button class="btn" data-lang="tr" lang="tr" translate="no" aria-pressed="false">Türkçe<small>Turkish</small></button>
            <button class="btn" data-lang="en" lang="en" translate="no" aria-pressed="false">English<small>İngilizce</small></button>
          </div>
          <div class="hints" id="langMsg">Sayfanın dili bu tarayıcıda hemen değişir; robottaki görev ayarlarını etkilemez. Telefon sesi de seçilen dilde konuşur.</div>
        </div>
        <div class="controls-card" id="mSettingsCard">
          <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-sliders"/></svg>Görev Ayarları</h2><span class="pill" id="mCfgState">Yükleniyor</span></div>
          <div class="hints">Robotun görevde ve karşılaşmada nasıl davrandığı. Değişen kutular sarı çerçevelenir; <b>Ayarları Kaydet</b> ile robota yazılır ve hemen geçerli olur. Gidiş mesafesi, hız, kişiye durma mesafesi ve fark etme mesafesi Görev sekmesindeki plandan da ayarlanır.</div>
        </div>
        <div class="cfg-groups" id="mCfgForm"></div>
        <div class="controls-card cfg-actions">
          <div class="btn-row">
            <button class="btn btn-primary" id="btn-m-cfg-save" disabled>Ayarları Kaydet</button>
            <button class="btn" id="btn-m-cfg-reset">Varsayılana Dön</button>
          </div>
          <div class="hints" id="mCfgMsg">Değişiklikler robottaki /data/hri/mission_config.json dosyasına kaydedilir ve anında geçerli olur.</div>
        </div>
      </section>

      <section class="tab-panel" id="tab-route" role="tabpanel" aria-labelledby="tabbtn-route" hidden>
        <div class="split">
          <div class="col">
            <div class="controls-card">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-map"/></svg>Harita</h2><span class="pill" id="odomState">--</span></div>
              <div class="map-box"><canvas id="mapCanvas" role="img" aria-label="Robotun konumu, izi ve rotası; rota noktası eklemek için tıklayın"></canvas></div>
              <div class="hud">
                <div class="stat">
                  <div class="label">X</div>
                  <div class="value" id="odomX">--</div>
                </div>
                <div class="stat">
                  <div class="label">Y</div>
                  <div class="value" id="odomY">--</div>
                </div>
                <div class="stat">
                  <div class="label">Yön</div>
                  <div class="value" id="odomHeading">--</div>
                </div>
                <div class="stat">
                  <div class="label">Mesafe</div>
                  <div class="value" id="odomDist">--</div>
                </div>
              </div>
              <div class="btn-row">
                <button class="btn" id="btn-odom-reset">Konumu Sıfırla</button>
                <button class="btn" id="btn-trail-clear">İzi Temizle</button>
              </div>
              <div class="hints" id="odomMsg">Kesikli çizgi: rota. Mavi çizgi: robotun gerçekten gittiği yol. Yeşil nokta son sıfırlamadaki başlangıç (yukarı bakar); sola dönüş yönü artırır. <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> her bölümde sürer.</div>
            </div>
          </div>

          <div class="col">
            <div class="controls-card">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-path"/></svg>Rota</h2><span class="pill" id="routeState">boş</span></div>
              <div class="btn-row">
                <button class="btn btn-primary" id="btn-route-start">Rotayı Başlat</button>
                <button class="btn" id="btn-route-pause" disabled>Duraklat</button>
              </div>
              <div class="btn-row">
                <button class="btn active" id="btn-mode-points" aria-pressed="true">Nokta Ekle</button>
                <button class="btn" id="btn-mode-draw" aria-pressed="false">Çiz</button>
                <span class="spacer"></span>
                <button class="btn" id="btn-route-undo">Geri Al</button>
                <button class="btn" id="btn-route-clear">Rotayı Temizle</button>
              </div>
              <div class="mission-group">
                <div class="mission-group-title">Şekiller</div>
                <div class="btn-row" id="shapeRow">
                  <button class="btn" data-shape="square">Kare</button>
                  <button class="btn" data-shape="triangle">Üçgen</button>
                  <button class="btn" data-shape="circle">Daire</button>
                  <button class="btn" data-shape="outback">Git-Dön</button>
                  <button class="btn" data-shape="figure8">Sekiz</button>
                </div>
              </div>
              <div class="slider-pair">
                <div class="slider-row">
                  <label for="routeSize"><span>Şekil boyutu</span><strong id="routeSizeLabel">0.50 m</strong></label>
                  <input type="range" id="routeSize" min="0.3" max="2.0" step="0.1" value="0.5">
                </div>
                <div class="slider-row">
                  <label for="routeSpeed"><span>Rota hızı</span><strong id="routeSpeedLabel">0.30</strong></label>
                  <input type="range" id="routeSpeed" min="0.15" max="0.50" step="0.05" value="0.30">
                </div>
              </div>
              <div class="hints" id="routeMsg">Bir şekil seçin, haritaya tıklayıp nokta ekleyin (sürükle: taşı, çift tık: sil) ya da Çiz ile çizgi çekin. Robot rotayı durduğu yerden, baktığı yöne (haritada yukarı) doğru sürer. STOP ya da <kbd>Boşluk</kbd> her an durdurur.</div>
            </div>

            <div class="controls-card">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-save"/></svg>Kayıtlı Rotalar</h2><span class="pill" id="routeSavedState">--</span></div>
              <div class="field">
                <label for="routeName" class="field-label">Rota adı</label>
                <div class="faceid-row">
                  <input type="text" id="routeName" maxlength="24" placeholder="örn. Lab karesi" autocomplete="off" spellcheck="false">
                  <button class="btn btn-primary" id="btn-route-save">Kaydet</button>
                </div>
              </div>
              <div class="faceid-list" id="routeList" style="display:none"></div>
              <div class="hints" id="routeSavedMsg">Rotayı robota kaydedin; Görev sekmesinde Kayıtlı Rota olarak seçilir. Yüklemek için bir rotaya dokunun.</div>
            </div>
          </div>
        </div>
      </section>

      <section class="tab-panel" id="tab-faces" role="tabpanel" aria-labelledby="tabbtn-faces" hidden>
        <div class="split">
          <div class="col">
            <div class="cam-slot"></div>
          </div>
          <div class="col">
            <div class="controls-card" id="missionPeopleCard">
              <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-users"/></svg>Kişiler ve Puanlar</h2><span class="pill" id="faceIdState">--</span></div>
              <div class="field">
                <label for="faceCode" class="field-label">Katılımcı kodu</label>
                <div class="faceid-row">
                  <input type="text" id="faceCode" maxlength="16" placeholder="örn. P07" autocomplete="off" spellcheck="false">
                  <button class="btn btn-primary" id="btn-enroll">Kameradan Kaydet</button>
                </div>
              </div>
              <div class="hints" id="faceIdMsg">Yeni yüzler kendiliğinden, otomatik bir kodla (Person-1…5) kaydedilir ve geri geldiğinde tanınır. Yalnızca yüz vektörü saklanır, fotoğraf saklanmaz.</div>
              <div class="mission-group">
                <div class="mission-group-title">Son karşılaşmalar · <span id="mPeopleCount">--</span></div>
                <div class="hri-people" id="mPeople"></div>
              </div>
              <ol class="hri-log hints" id="mLog" style="display:none"></ol>
              <div class="btn-row">
                <a class="btn" id="btn-m-csv" href="/hri/log.csv" download>CSV İndir</a>
                <button class="btn" id="btn-m-reset-all">Tüm Puanları Sıfırla</button>
                <button class="btn" id="btn-m-auto" aria-pressed="false">Otomatik Yüz Kaydı</button>
              </div>
              <div class="hints" id="mPeopleMsg">Kutulara dokunarak puanı değiştirin: +1 yol verdi → 0 yol vermedi → sil. 3 karşılaşmadan sonra son karşılaşmaların ortalaması 0.5 ve üstüyse İyi, altıysa Kötü; puanlama etiketten sonra da sürer.</div>
            </div>
          </div>
        </div>
      </section>

      <section class="tab-panel" id="tab-system" role="tabpanel" aria-labelledby="tabbtn-system" hidden>
        <div class="grid-2">
          <div class="controls-card">
            <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-bolt"/></svg>Batarya ve Sistem</h2><span class="pill" id="sysState">--</span></div>
            <div class="hud">
              <div class="stat" data-meter>
                <div class="label">Batarya</div>
                <div class="value" id="batPct">--</div>
              </div>
              <div class="stat">
                <div class="label">Güç</div>
                <div class="value" id="batCharging">--</div>
              </div>
              <div class="stat">
                <div class="label">Kalan Süre</div>
                <div class="value" id="batTime">--</div>
              </div>
              <div class="stat">
                <div class="label">Batarya Sıcaklığı</div>
                <div class="value" id="batTemp">--</div>
              </div>
            </div>
            <div class="mission-group">
            <div class="mission-group-title">Bilgisayar</div>
            <div class="hud">
              <div class="stat" data-meter>
                <div class="label">CPU</div>
                <div class="value" id="sysCpu">--</div>
              </div>
              <div class="stat">
                <div class="label">CPU Sıcaklığı</div>
                <div class="value" id="sysTemp">--</div>
              </div>
              <div class="stat" data-meter>
                <div class="label">RAM</div>
                <div class="value" id="sysRam">--</div>
              </div>
              <div class="stat" data-meter>
                <div class="label">Disk</div>
                <div class="value" id="sysDisk">--</div>
              </div>
            </div>
            </div>
            <div class="hints" id="sysMsg">Batarya ve sistem bilgisi okunuyor...</div>
          </div>

          <div class="controls-card" id="powerCard">
            <div class="card-head"><h2 class="card-title"><svg class="ico" aria-hidden="true"><use href="#i-cpu"/></svg>Enerji Profili</h2><span class="pill" id="pwrState">--</span></div>
            <div class="btn-row m-mode" id="pwrRow" role="group" aria-label="Enerji profili">
              <button class="btn" data-pwr="performance" aria-pressed="false">Performans<small>4 çekirdek · 1479 MHz</small></button>
              <button class="btn" data-pwr="balanced" aria-pressed="false">Dengeli<small>4 çekirdek · 1224 MHz</small></button>
              <button class="btn" data-pwr="saver" aria-pressed="false">Tasarruf<small>2 çekirdek · 921 MHz</small></button>
            </div>
            <div class="btn-row">
              <button class="btn" id="btn-pwr-auto" aria-pressed="false">Batarya azalınca Tasarruf</button>
            </div>
            <div class="hints" id="pwrMsg">Görevler için Dengeli yeterli. Tasarruf bataryayı en uzun yaşatır; yüzler o zaman saniyede iki kez kontrol edilir.</div>
          </div>
        </div>
      </section>
    </main>
  </div>
</div>
<div class="m-toasts" id="mToasts" aria-live="polite"></div>
<div class="op-overlay" id="opOverlay" hidden role="dialog" aria-modal="true" aria-label="Operatör modu">
  <div class="op-top">
    <div class="op-cmd" id="opCmd" data-cmd="go" aria-live="polite">
      <div class="op-cmd-word" id="opCmdWord">İLERLE</div>
      <div class="op-cmd-body">
        <strong id="opCmdTitle">Yol boş</strong>
        <span id="opCmdText">İlerle. Önüne biri çıkınca ne yapacağın burada yazacak.</span>
      </div>
    </div>
    <div class="op-led" id="opLed" hidden></div>
  </div>
  <div class="op-cam" id="opCam"></div>
  <ol class="op-steps" id="opSteps" aria-label="Karşılaşma adımları"></ol>
  <div class="op-bottom">
    <div class="op-info">
      <span id="opPerson">Kişi: --</span>
      <span id="opDist">Mesafe: --</span>
      <span id="opSpeed">Hız: 0.35</span>
      <span id="opLock">Kilit: açık</span>
      <span id="opBlocked" class="op-blocked"></span>
    </div>
    <div class="op-controls">
      <div class="op-pad" role="group" aria-label="Elle sürüş">
        <button class="btn op-up" data-opdir="w" aria-label="İleri (W)"><svg class="ico" aria-hidden="true"><use href="#i-up"/></svg><small>W</small></button>
        <button class="btn op-left" data-opdir="a" aria-label="Sol (A)"><svg class="ico" aria-hidden="true"><use href="#i-left"/></svg><small>A</small></button>
        <button class="btn op-down" data-opdir="s" aria-label="Geri (S)"><svg class="ico" aria-hidden="true"><use href="#i-down"/></svg><small>S</small></button>
        <button class="btn op-right" data-opdir="d" aria-label="Sağ (D)"><svg class="ico" aria-hidden="true"><use href="#i-right"/></svg><small>D</small></button>
      </div>
      <div class="op-actions">
        <button class="btn op-red" id="btn-op-red">Kırmızı Selektör<small>R</small></button>
        <button class="btn op-blue" id="btn-op-blue">Mavi Selektör<small>B</small></button>
        <button class="btn" id="btn-op-led-off">LED Kapat<small>L</small></button>
        <button class="btn btn-stop" id="btn-op-stop"><svg class="ico" aria-hidden="true"><use href="#i-octagon"/></svg>STOP<small>Boşluk</small></button>
        <button class="btn" id="btn-op-exit">Modu Kapat<small>Esc</small></button>
      </div>
    </div>
  </div>
</div>
<div class="op-overlay au-overlay" id="auOverlay" hidden role="dialog" aria-modal="true" aria-label="Otonom sürüş">
  <div class="op-top">
    <div class="op-cmd" id="auCmd" data-cmd="off" aria-live="polite">
      <div class="op-cmd-word" id="auWord">HAZIR</div>
      <div class="op-cmd-body">
        <strong id="auTitle">Otonom sürüş</strong>
        <span id="auText">Otonoma Al ile plan başlar.</span>
      </div>
    </div>
  </div>
  <div class="op-cam" id="auCam"></div>
  <div class="m-progress-wrap">
    <div class="m-progress-row">
      <span class="m-progress-text" id="auProgText">--</span>
      <span class="m-progress-count" id="auProgCount"></span>
    </div>
    <div class="m-progress" aria-hidden="true"><span id="auProgFill"></span></div>
  </div>
  <ol class="op-steps" id="auSteps" aria-label="Karşılaşma adımları"></ol>
  <div class="op-bottom">
    <div class="op-info">
      <span id="auPerson">Kişi: --</span>
      <span id="auDist">Mesafe: --</span>
      <span id="auSpeed">Hız: 0.35</span>
      <span id="auMsg" class="au-msg"></span>
    </div>
    <div class="op-controls">
      <div class="op-pad" role="group" aria-label="Elle sürüş: basınca otonom duraklar">
        <button class="btn op-up" data-opdir="w" aria-label="İleri (W)"><svg class="ico" aria-hidden="true"><use href="#i-up"/></svg><small>W</small></button>
        <button class="btn op-left" data-opdir="a" aria-label="Sol (A)"><svg class="ico" aria-hidden="true"><use href="#i-left"/></svg><small>A</small></button>
        <button class="btn op-down" data-opdir="s" aria-label="Geri (S)"><svg class="ico" aria-hidden="true"><use href="#i-down"/></svg><small>S</small></button>
        <button class="btn op-right" data-opdir="d" aria-label="Sağ (D)"><svg class="ico" aria-hidden="true"><use href="#i-right"/></svg><small>D</small></button>
      </div>
      <div class="op-actions">
        <button class="btn btn-primary" id="btn-au-go">Otonoma Al<small>O</small></button>
        <button class="btn" id="btn-au-hand">Elle Devral<small>H</small></button>
        <button class="btn active" id="btn-au-voice" aria-pressed="true"><span class="voice-label">Telefon Sesi</span><small>V</small></button>
        <button class="btn" id="btn-au-try">Sesi Dene<small>T</small></button>
        <button class="btn btn-stop" id="btn-au-stop"><svg class="ico" aria-hidden="true"><use href="#i-octagon"/></svg>STOP<small>Boşluk</small></button>
        <button class="btn" id="btn-au-exit">Ekranı Kapat<small>Esc</small></button>
      </div>
    </div>
  </div>
</div>

<script>
// ---- Interface language (Ayarlar -> Dil). The page is written in Turkish. With English chosen, every visible
// Turkish text (the page's own, the texts built below and the robot's messages) is swapped for the English in
// server/ui_lang_en.py, as it appears: whole text, then templates, then piece by piece. T() is for text that
// never reaches the page as text (confirm boxes, canvas). Changing the language reloads the page.
const UI_EN = /*__UI_LANG_EN__*/null;
let LANG = 'tr';
try { if (UI_EN && localStorage.getItem('uiLang') === 'en') LANG = 'en'; } catch (_) {}
document.documentElement.lang = LANG;
const I18N_ATTRS = ['title', 'aria-label', 'placeholder', 'alt'];
const I18N_SKIP = new Set(['SCRIPT', 'STYLE', 'TEXTAREA', 'script', 'style']);
const I18N_WORD = /[A-Za-zÇĞİÖŞÜçğıöşüÂâÎîÛû]+/g;
const i18nKeep = new Set(UI_EN ? UI_EN.keep : []);
const i18nMiss = new Set();        // Turkish texts with no English (read by the QA run)
const i18nCache = new Map();
const i18nDone = new WeakMap();    // text node -> the English written into it
const i18nAttrDone = new WeakMap(); // element -> {attribute: the English written into it}
const I18N_TR = /[çğıöşüÇĞİÖŞÜ]/;
// Templates: {0} text that must be Turkish we know (or not Turkish at all), {@0} a name (a code, a route name:
// English if we know it, else as it is; short, with no sentence in it), {#0} a number. Most literal text first,
// so the most specific wins.
const i18nTpl = (UI_EN ? UI_EN.tpl : []).map(([tr, en]) => {
  const parts = tr.split(/\{([#@]?\d)\}/);
  let rx = '^', lit = '', litLen = 0;
  const slots = [];
  parts.forEach((p, i) => {
    if (i % 2) {
      slots.push({ k: Number(p.replace(/[#@]/, '')), name: p[0] === '@' });
      rx += p[0] === '#' ? '([-+]?\\d+(?:[.,]\\d+)?)' : p[0] === '@' ? '((?:(?!\\. )[^:;!?]){1,48}?)' : '(.+?)';
      return;
    }
    rx += p.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
    litLen += p.length;
    if (p.trim().length > lit.length) lit = p.trim();
  });
  return { rx: new RegExp(rx + '$', 's'), slots, en, lit, litLen };
}).sort((a, b) => b.litLen - a.litLen);
// Words only the Turkish side has: a text with one of them (or a Turkish letter) and no English is a miss.
const i18nTrWords = new Set();
if (UI_EN && LANG === 'en') {
  const enWords = new Set();
  for (const e of Object.values(UI_EN.exact).concat(UI_EN.tpl.map((t) => t[1]))) for (const w of e.match(I18N_WORD) || []) enWords.add(w);
  for (const t of Object.keys(UI_EN.exact).concat(UI_EN.tpl.map((t) => t[0]))) for (const w of t.match(I18N_WORD) || []) if (w.length > 2 && !enWords.has(w)) i18nTrWords.add(w);
}
function i18nIsTr(s) { return I18N_TR.test(s) || (s.match(I18N_WORD) || []).some((w) => i18nTrWords.has(w)); }
// "A. B · C → D" -> ['A.', ' ', 'B', ' · ', 'C', ' → ', 'D']: pieces at even places, separators between.
// "2. noktaya" is an ordinal, not a sentence end.
function i18nPieces(s) {
  const out = [], re = /([.!?])((?:\s+[→·—])?\s+)|(\s+[·—→]\s+)/g;
  let last = 0, m;
  while ((m = re.exec(s))) {
    if (m[3]) { out.push(s.slice(last, m.index), m[3]); last = m.index + m[3].length; continue; }
    if (m[1] === '.' && /(^|\s)\d{1,2}$/.test(s.slice(last, m.index))) continue;
    out.push(s.slice(last, m.index + 1), m[2]);
    last = m.index + 1 + m[2].length;
  }
  out.push(s.slice(last));
  return out;
}
// English for one Turkish text, or null. whole: do not cut it up. Only the top level (depth 0) may give a
// part-English answer; deeper down a text is English all through or null.
function i18nOne(s, depth, whole) {
  if (Object.prototype.hasOwnProperty.call(UI_EN.exact, s)) return UI_EN.exact[s];
  const words = s.match(I18N_WORD);
  if (!words || words.every((w) => i18nKeep.has(w))) return s;
  if (depth > 5) return null;
  const num = /^(\d+\.?\s+)(\S[\s\S]*)$/.exec(s);            // "3 Kimlik", "1. İnsan tespit edildi"
  if (num) { const e = i18nOne(num[2], depth + 1, whole); if (e !== null) return num[1] + e; }
  for (const t of i18nTpl) {
    if (t.lit && !s.includes(t.lit)) continue;
    const m = t.rx.exec(s);
    if (!m) continue;
    const args = [];
    let ok = true;
    t.slots.forEach(({ k, name }, i) => {
      const g = m[i + 1], e = i18nOne(g, depth + 1, false);
      if (e !== null) args[k] = e;
      else if (name || !i18nIsTr(g)) args[k] = g;
      else ok = false;
    });
    if (ok) return t.en.replace(/\{[#@]?(\d)\}/g, (_, k) => args[Number(k)]);
  }
  if (s.length > 1 && s.endsWith('.') && !s.endsWith('..')) {
    const e = i18nOne(s.slice(0, -1), depth + 1, true);
    if (e !== null && e !== s.slice(0, -1)) return e + '.';
  }
  if (whole) return null;
  for (let c = s.indexOf(': '); c > 0; c = s.indexOf(': ', c + 1)) {   // "Title: detail"
    const a = i18nOne(s.slice(0, c), depth + 1, true);
    if (a === null) continue;
    const b = i18nOne(s.slice(c + 2), depth + 1, false);
    if (b !== null) return a + ': ' + b;
  }
  const bits = i18nPieces(s);
  if (bits.length < 3) return null;
  let hit = false;
  const lost = [];
  const out = bits.map((b, i) => {
    if (i % 2 || !b) return b;
    const e = i18nOne(b, depth + 1, false);
    if (e === null) { if (i18nIsTr(b)) lost.push(b); return b; }
    hit = true;
    return e;
  });
  if (lost.length && depth > 0) return null;
  for (const b of lost) i18nMiss.add(b);
  return hit ? out.join('') : null;
}
function i18nText(s) {             // English for a text as it stands (outer spaces kept), or null to leave it
  if (typeof s !== 'string' || !/[A-Za-zÇĞİÖŞÜçğıöşü]{2}/.test(s)) return null;
  const core = s.replace(/\s+/g, ' ').trim();
  let en = i18nCache.get(core);
  if (en === undefined) {
    en = i18nOne(core, 0, false);
    if (en === null && i18nIsTr(core)) i18nMiss.add(core);
    if (i18nCache.size > 3000) i18nCache.clear();
    i18nCache.set(core, en);
  }
  if (en === null || en === core) return null;
  return (/^\s/.test(s) ? ' ' : '') + en + (/\s$/.test(s) ? ' ' : '');
}
function T(s) {                    // for text that is not put on the page as text
  if (LANG !== 'en') return s;
  const e = i18nText(s);
  return e === null ? s : e;
}
function i18nAttr(el, a) {
  const v = el.getAttribute(a);
  const done = i18nAttrDone.get(el) || {};
  if (v === null || done[a] === v || (el.closest && el.closest('[translate="no"]'))) return;
  const e = i18nText(v);
  if (e !== null) { done[a] = e; i18nAttrDone.set(el, done); el.setAttribute(a, e); }
}
function i18nNode(n) {
  if (n.nodeType === 3) {
    const p = n.parentNode;
    if (!p || I18N_SKIP.has(p.nodeName) || i18nDone.get(n) === n.data) return;
    if (p.closest && p.closest('[translate="no"]')) return;
    const e = i18nText(n.data);
    if (e !== null) { n.data = e; i18nDone.set(n, e); }
  } else if (n.nodeType === 1) {
    if (I18N_SKIP.has(n.nodeName) || n.getAttribute('translate') === 'no') return;
    for (const a of I18N_ATTRS) if (n.hasAttribute(a)) i18nAttr(n, a);
    for (let c = n.firstChild; c; c = c.nextSibling) i18nNode(c);
  }
}
if (LANG === 'en') {
  i18nNode(document.body);
  document.title = T(document.title);
  new MutationObserver((recs) => {
    for (const r of recs) {
      if (r.type === 'characterData') i18nNode(r.target);
      else if (r.type === 'attributes') { if (!(r.target.closest && r.target.closest('[translate="no"]'))) i18nAttr(r.target, r.attributeName); }
      else for (const n of r.addedNodes) i18nNode(n);
    }
  }).observe(document.body, { subtree: true, childList: true, characterData: true, attributes: true, attributeFilter: I18N_ATTRS });
  window.__i18nMiss = i18nMiss;
}
document.documentElement.classList.remove('i18n-wait');

const activeDirs = new Set();  // directions driven now: the held keys and on-screen buttons together
const heldKeys = new Set();    // drive keys held down (e.code), so W and ArrowUp are released one by one
const heldPads = new Set();    // directions held on the on-screen buttons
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

// The stream does not survive a server restart: reopen it when it errors or the server is back.
let camRetry = null;
function openStream() {
  clearTimeout(camRetry);
  camImg.src = '/stream?t=' + Date.now();
}
function showCamWaiting() {
  camImg.style.display = 'none';
  camPlaceholder.style.display = '';
}
camImg.onerror = () => {
  if (!cameraWanted()) return;  // closed on purpose: hidden browser tab, or a section without the camera
  showCamWaiting();
  clearTimeout(camRetry);
  camRetry = setTimeout(openStream, 2000);
};

// Tabs: one section at a time, kept in the address (#route) across reloads. The camera box
// moves to the section that shows it; elsewhere the stream is closed and the status polls
// say hidden=1, so the robot pauses face detection.
const TABS = ['drive', 'mission', 'faces', 'route', 'test', 'system', 'settings'];
const CAMERA_TABS = ['drive', 'mission', 'test', 'faces'];  // test: the motion probe needs face detection
const MISSION_TABS = ['mission', 'faces', 'test', 'settings'];  // they read /mission/status
const camBox = document.querySelector('.camera-box');
let currentTab = 'drive';
var overlayOn = false;  // a full-screen mode (operator or autonomous) shows the camera
function cameraWanted() { return !document.hidden && (overlayOn || CAMERA_TABS.includes(currentTab)); }

// The camera's place in a section: its .cam-slot (the section itself if it has none).
function camSlot(name) {
  return document.querySelector('#tab-' + name + ' .cam-slot') || document.getElementById('tab-' + name);
}
const TAB_SUBTITLES = {
  drive: 'Elle sürüş ve kamera',
  mission: 'Otonom sürüş planı, operatör modu ve canlı akış',
  test: 'Hareket anlama, LED, ekran, yürüme ve ses testleri',
  route: 'Harita ve rotalar',
  faces: 'Yüz kaydı ve karşılaşma puanları',
  system: 'Batarya, bilgisayar ve enerji profili',
  settings: 'Görev ayarları, açıklamalarıyla',
};

function showTab(name) {
  if (!TABS.includes(name)) name = 'drive';
  const hadCamera = CAMERA_TABS.includes(currentTab);
  currentTab = name;
  for (const t of TABS) {
    document.getElementById('tab-' + t).hidden = t !== name;
    document.getElementById('tabbtn-' + t).setAttribute('aria-selected', t === name ? 'true' : 'false');
  }
  document.getElementById('pageTitle').textContent = document.querySelector('#tabbtn-' + name + ' span').textContent;
  document.getElementById('pageSub').textContent = TAB_SUBTITLES[name] || '';
  if (CAMERA_TABS.includes(name)) {
    camSlot(name).prepend(camBox);
    if (!hadCamera && !document.hidden) openStream();
  } else if (hadCamera) {
    camImg.src = '';
    showCamWaiting();
  }
  if (location.hash !== '#' + name) history.replaceState(null, '', '#' + name);
  if (name === 'route') drawMap();
  if (MISSION_TABS.includes(name) && typeof loadMission === 'function' && !missionLoaded) loadMission();
  if (name === 'mission' && typeof drawPlan === 'function') drawPlan();
}
for (const t of TABS) {
  document.getElementById('tabbtn-' + t).addEventListener('click', () => showTab(t));
}
window.addEventListener('hashchange', () => showTab(location.hash.slice(1)));

function setSpeed(val) {
  speed = Math.max(0.15, Math.min(0.80, Math.round(val * 20) / 20));
  slider.value = speed.toFixed(2);
  speedLabel.textContent = speed.toFixed(2);
  if (activeDirs.size) syncDrive('sp');  // driving: the new speed applies at once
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
  for (const b of document.querySelectorAll('[data-opdir]')) b.classList.toggle('active', activeDirs.has(b.dataset.opdir));
  if (!serverDown) renderActivity(lastStatus);  // the status bar follows a key at once, not at the next poll
}

function refreshDirs() {
  activeDirs.clear();
  for (const c of heldKeys) activeDirs.add(keyMap[c]);
  for (const d of heldPads) activeDirs.add(d);
  updateButtons();
}

// Drive commands. Each is numbered (CMD_PAGE + seq) and the robot drops one that arrives after
// a newer one, so on a slow Wi-Fi a late "forward" can never undo the "stop" of a released key.
// A change (key down or up, STOP) goes out at once. While driving, a heartbeat keeps the robot's
// watchdog fed (it stops by itself after 0.45 s without a command); it waits for the previous
// heartbeat's answer, unless that one is stuck, so requests never pile up. A stop the robot has
// not confirmed within 100 ms goes again on another connection, whatever is still waiting.
const CMD_PAGE = Math.random().toString(36).slice(2, 10) + Date.now().toString(36);
const CMD_HEARTBEAT_MS = 50;   // how often the timer looks; a heartbeat goes every 100 ms at most
const CMD_BEAT_MS = 100;
const CMD_TIMEOUT_MS = 1000;   // a command unanswered by then is given up
const CMD_STALL_MS = 200;      // a command unanswered by then: the heartbeat no longer waits for it
const CMD_MAX_IN_FLIGHT = 3;
const STOP_RETRY_MS = 100, STOP_RETRY_FOR_MS = 3000;
let cmdSeq = 0, cmdInFlight = 0, cmdLastStart = 0;
let stopUnacked = 0, stopSince = 0;  // seq of a stop the robot has not confirmed yet

async function sendCmd(left, right, why) {
  lastSent = { left, right };
  const seq = ++cmdSeq;
  const now = performance.now();
  if (left === 0 && right === 0) {
    if (!stopUnacked) stopSince = now;
    stopUnacked = seq;
  } else {
    stopUnacked = 0;
  }
  cmdInFlight++;
  cmdLastStart = now;
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), CMD_TIMEOUT_MS);
  try {
    const res = await fetch('/cmd', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ left, right, cid: CMD_PAGE, seq, why: why || '', ct: Math.round(now) }),
      signal: ctl.signal,
    });
    const j = await res.json();
    if (res.ok && stopUnacked && seq >= stopUnacked) stopUnacked = 0;  // the robot has this or a newer command
    if (opOpen && j && j.blocked && !j.stale) onCmdBlocked(j.blocked);  // operator mode: its lock held the command back
  } catch (_) {
  } finally {
    clearTimeout(timer);
    cmdInFlight--;
  }
}

function stopNow() {
  heldKeys.clear();
  heldPads.clear();
  refreshDirs();
  sendCmd(0, 0, 'st');
}

// A route or mission is about to drive: forget the held keys without sending a stop,
// which would end the run.
function driveQuiet() {
  heldKeys.clear();
  heldPads.clear();
  refreshDirs();
  lastSent = { left: 0, right: 0 };
  stopUnacked = 0;
}

function syncDrive(why) {
  const w = computeWheels();
  sendCmd(w.left, w.right, why);
}

const faceCode = document.getElementById('faceCode');
// Typing into any text/number/select field must never drive the robot; focusing also stops it.
function isTyping(e) {
  const t = e.target;
  if (!t) return false;
  const tag = t.tagName;
  if (tag === 'TEXTAREA' || tag === 'SELECT') return true;
  if (tag === 'INPUT') {
    const ty = (t.type || 'text').toLowerCase();
    return ty !== 'range' && ty !== 'checkbox' && ty !== 'radio' && ty !== 'button' && ty !== 'submit';
  }
  return !!t.isContentEditable;
}
// Focusing a field releases held drive keys, without ending a route run that is driving.
// It is not a STOP: a run the person took over by hand stays paused, ready for Otonoma Al.
function releaseKeys() {
  if (!activeDirs.size && !lastSent.left && !lastSent.right) return;
  heldKeys.clear();
  heldPads.clear();
  refreshDirs();
  sendCmd(0, 0, 'rk');
}
faceCode.addEventListener('focus', releaseKeys);

window.addEventListener('keydown', (e) => {
  if (isTyping(e)) return;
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
  if (keyMap[e.code]) {
    e.preventDefault();
    if (!heldKeys.has(e.code)) {  // key repeat changes nothing: the heartbeat keeps the robot going
      heldKeys.add(e.code);
      refreshDirs();
      syncDrive('kd');
    }
  }
});

// A release is always honoured, even when a text field took the focus meanwhile:
// it can only slow the robot down.
window.addEventListener('keyup', (e) => {
  if (e.key === 'Meta' && heldKeys.size) {  // macOS sends no key-up for keys held with Cmd
    stopNow();
    return;
  }
  if (heldKeys.delete(e.code)) {
    if (!isTyping(e)) e.preventDefault();
    refreshDirs();
    syncDrive('ku');
  }
});

// Leaving the window releases what the keys drive. It does not end an autonomous run the person is
// watching (a click in the address bar); a hidden page still does, below.
window.addEventListener('blur', releaseKeys);
// A hidden tab closes the camera stream and marks its status polls hidden, so the robot
// pauses face detection (FACE_ON_DEMAND) instead of running it for a background tab.
document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    stopNow();
    camImg.src = '';
  } else if (cameraWanted()) {
    openStream();
  }
});

for (const d of ['w', 'a', 's', 'd']) {
  const el = document.getElementById('btn-' + d);
  const start = (e) => { e.preventDefault(); heldPads.add(d); refreshDirs(); syncDrive('pd'); };
  const end = (e) => { e.preventDefault(); if (heldPads.delete(d)) { refreshDirs(); syncDrive('pu'); } };
  el.addEventListener('pointerdown', start);
  el.addEventListener('pointerup', end);
  el.addEventListener('pointerleave', end);
  el.addEventListener('pointercancel', end);
}
document.getElementById('btn-stop').addEventListener('click', stopNow);
document.getElementById('btn-stop-top').addEventListener('click', stopNow);

setInterval(() => {
  const now = performance.now();
  if (stopUnacked && !activeDirs.size && now - cmdLastStart > STOP_RETRY_MS
      && now - stopSince < STOP_RETRY_FOR_MS && cmdInFlight <= CMD_MAX_IN_FLIGHT) {
    sendCmd(0, 0, 'sr');  // the stop is not confirmed yet: send it again
    return;
  }
  const free = cmdInFlight === 0 || (now - cmdLastStart > CMD_STALL_MS && cmdInFlight < CMD_MAX_IN_FLIGHT);
  if (!free || now - cmdLastStart < CMD_BEAT_MS) return;
  if (activeDirs.size > 0) {
    syncDrive('hb');
  } else if (lastSent.left !== 0 || lastSent.right !== 0) {
    sendCmd(0, 0, 'z');
  }
}, CMD_HEARTBEAT_MS);

// Poll status: every 400 ms, 200 ms on the Route tab so the robot moves smoothly on the map.
// The next poll starts only after this one ends, so slow answers never pile up.
const STATUS_MS = 400;
const STATUS_ROUTE_MS = 200;
const STATUS_TIMEOUT_MS = 3000;  // no answer by then: shown as disconnected
let serverDown = false;
async function pollStatus() {
  const dot = document.getElementById('connDot');
  const text = document.getElementById('connText');
  try {
    const ctl = new AbortController();  // works on older tablets too (no AbortSignal.timeout)
    const timer = setTimeout(() => ctl.abort(), STATUS_TIMEOUT_MS);
    let s;
    try {
      const r = await fetch(cameraWanted() ? '/status' : '/status?hidden=1', { signal: ctl.signal });
      s = await r.json();
    } finally {
      clearTimeout(timer);
    }
    if (serverDown && cameraWanted()) openStream();  // the server restarted: its stream is gone
    serverDown = false;
    dot.className = 'dot ok';
    text.textContent = 'Bağlı';
    setOffline(false);
    renderActivity(s);
    document.getElementById('vehicle').textContent = 'Robot: ' + s.vehicle;
    document.getElementById('execL').textContent = Number(s.exec_left).toFixed(2);
    document.getElementById('execR').textContent = Number(s.exec_right).toFixed(2);
    document.getElementById('tofVal').textContent =
      s.tof_m !== null && s.tof_m !== undefined ? (s.tof_m * 100).toFixed(1) + ' cm' : '--';
    const face = s.face || {};
    const faceVal = document.getElementById('faceVal');
    const faceLive = face.enabled && face.fresh;
    faceVal.textContent = faceLive ? String((face.faces || []).length) : '--';
    drawFaces(faceLive ? face.faces || [] : []);
    updateFaceIdFromStatus(face);
    renderOdom(s.odom);
    renderRun(s.route);
    if (typeof renderMissionFromStatus === 'function') renderMissionFromStatus(s);
    if (!routesLoaded) loadRoutes();
  } catch (_) {
    serverDown = true;
    showCamWaiting();
    dot.className = 'dot err';
    text.textContent = 'Bağlantı yok';
    setOffline(true);
    renderActivity(null);
    drawFaces([]);
    clearOdom();
    if (typeof renderMissionDisconnected === 'function') renderMissionDisconnected();
    if (runStatus) {
      renderRun(null);
      showRouteMsg('Bağlantı yok: sayfa cevap vermeyince robot çalışan rotayı kendiliğinden duraklatır.', true);
    }
  }
}
// Status bar: the connection banner and what the robot is doing, from the same /status answer.
function setOffline(down) {
  document.getElementById('offlineBanner').hidden = !down;
}
var lastStatus = null;  // var: updateButtons may run before this line
function renderActivity(s) {
  lastStatus = s;
  const dot = document.getElementById('actDot');
  const text = document.getElementById('actText');
  let label = 'Durum --', tone = '';
  if (s) {
    const st = s.route ? s.route.state : 'idle';
    const moving = Math.abs(Number(s.exec_left) || 0) > 0.005 || Math.abs(Number(s.exec_right) || 0) > 0.005;
    if (st === 'running') { label = 'Otonom: ilerliyor'; tone = 'ok'; }
    else if (st === 'paused') { label = 'Otonom: duraklatıldı'; tone = 'warn'; }
    else if (st === 'waiting') { label = 'Otonom: engel bekliyor'; tone = 'warn'; }
    else if (st === 'error') { label = 'Rota hatası'; tone = 'err'; }
    else if (activeDirs.size || moving) { label = 'Elle sürüş'; tone = 'info'; }
    else { label = 'Boşta'; }
  }
  dot.className = 'dot' + (tone ? ' ' + tone : '');
  text.textContent = label;
}
async function statusLoop() {
  await pollStatus();
  setTimeout(statusLoop, (currentTab === 'route' || currentTab === 'mission' || currentTab === 'test') ? STATUS_ROUTE_MS : STATUS_MS);
}

// Draw normalized face boxes over the camera image (img uses object-fit: contain).
const faceCanvas = document.getElementById('faceOverlay');
function drawFaces(faces) {
  const box = faceCanvas.parentElement;
  const bw = box.clientWidth, bh = box.clientHeight;
  if (faceCanvas.width !== bw || faceCanvas.height !== bh) {
    faceCanvas.width = bw;
    faceCanvas.height = bh;
  }
  const ctx = faceCanvas.getContext('2d');
  ctx.clearRect(0, 0, bw, bh);
  const iw = camImg.naturalWidth, ih = camImg.naturalHeight;
  if (!faces.length || !iw || !ih || camImg.style.display === 'none') return;
  const scale = Math.min(bw / iw, bh / ih);
  const ox = (bw - iw * scale) / 2, oy = (bh - ih * scale) / 2;
  const css = getComputedStyle(document.documentElement);
  const colorUnknown = css.getPropertyValue('--screen-text').trim();  // light on the dark camera image
  const labelText = css.getPropertyValue('--on-bright').trim();  // dark text on the bright person colours
  ctx.font = '600 0.75rem ' + getComputedStyle(document.body).fontFamily;
  ctx.textBaseline = 'middle';
  for (const f of faces) {
    const x = ox + f.x * iw * scale, y = oy + f.y * ih * scale;
    const w = f.w * iw * scale, h = f.h * ih * scale;
    // Recognized participant: their colour (same as their chip below), code + similarity.
    const color = f.id ? personColor(f.id) : colorUnknown;
    ctx.lineWidth = f.id ? 3 : 2;
    ctx.strokeStyle = color;
    ctx.strokeRect(x, y, w, h);
    const label = f.id ? f.id + ' ' + Math.round(f.sim * 100) + '%' : T('Bilinmeyen');
    const tw = ctx.measureText(label).width + 10, th = 18;
    const ty = y - th >= 0 ? y - th : y + h;  // above the box, or below it at the top edge
    ctx.fillStyle = color;
    ctx.fillRect(x - (f.id ? 1.5 : 1), ty, tw, th);
    ctx.fillStyle = labelText;
    ctx.fillText(label, x + 4, ty + th / 2);
  }
}

// One colour per participant slot (max 5), the same on the camera labels and the chips.
const PERSON_COLORS = ['#f59e0b', '#f472b6', '#a78bfa', '#22d3ee', '#a3e635'];
let personSlot = {};
function personColor(code) {
  const slot = personSlot[code];
  return PERSON_COLORS[(Number.isInteger(slot) ? slot : 0) % PERSON_COLORS.length];
}

// Face ID: one-shot enrollment from the current frame; list and delete participants.
const btnEnroll = document.getElementById('btn-enroll');
const faceIdMsg = document.getElementById('faceIdMsg');
const faceIdState = document.getElementById('faceIdState');
const FACE_ID_HINT = faceIdMsg.textContent;

function showFaceIdMsg(text, isErr) {
  lastIdError = null;  // let a persisting recognition error be shown again on the next poll
  faceIdMsg.textContent = text;
  faceIdMsg.classList.toggle('err', !!isErr);
}

let galleryLoaded = false;
let galleryEnabled = false;
let lastIdError = null;

let lastOldKey = '';
function renderGallery(g) {
  galleryLoaded = true;
  personSlot = Object.fromEntries(g.people.map((p) => [p.code, p.slot]));
  galleryEnabled = g.enabled;
  faceIdState.textContent = g.enabled
    ? g.people.length + (g.max ? '/' + g.max : '') + ' kayıtlı' : 'kapalı';
  faceCode.disabled = btnEnroll.disabled = !g.enabled;
  if (!g.enabled && g.error) showFaceIdMsg('Yüz tanıma kapalı: ' + g.error, true);
  // faces enrolled with the old method are recognised poorly: say who, once
  const old = g.people.filter((p) => p.aligned === false).map((p) => p.code);
  if (old.join(',') !== lastOldKey) {
    lastOldKey = old.join(',');
    if (old.length) showFaceIdMsg('Eski yöntemle kayıtlı: ' + old.join(', ') + '. Doğru tanıma için yeniden kaydedin.', true);
  }
}

async function faceIdPost(path, code, extra) {
  const r = await fetch(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ code, ...extra }),
  });
  return r.json();
}

let galleryLoading = false;
async function loadGallery() {
  if (galleryLoading) return;  // no piling up while the robot is slow or unreachable
  galleryLoading = true;
  try { renderGallery(await (await fetch('/faces/gallery')).json()); } catch (_) {}
  finally { galleryLoading = false; }
}

// Called from pollStatus: retry a failed first load, surface runtime recognition errors.
function updateFaceIdFromStatus(face) {
  if (!galleryLoaded) { loadGallery(); return; }
  const err = galleryEnabled && face.identity === false ? face.identity_error : null;
  if (err === lastIdError) return;
  if (err) showFaceIdMsg('Yüz tanıma hatası: ' + err, true);
  else if (lastIdError) showFaceIdMsg(FACE_ID_HINT, false);
  lastIdError = err;
}

async function enrollFace() {
  const code = faceCode.value.trim();
  if (!code) { showFaceIdMsg('Önce bir katılımcı kodu yazın.', true); return; }
  if (btnEnroll.disabled) return;
  btnEnroll.disabled = true;  // the robot collects several frames: no double submit
  showFaceIdMsg(code + ' kaydediliyor: kameraya bakın ve kıpırdamayın...', false);
  try {
    const res = await faceIdPost('/faces/enroll', code);
    if (!res.ok) { showFaceIdMsg(res.error || 'Kayıt başarısız.', true); loadGallery(); return; }  // header may be stale
    showFaceIdMsg(res.code + ' kaydedildi (' + res.samples + ' örnek).', false);
    renderGallery(res);
    loadMission();  // the people rows below
  } catch (_) {
    showFaceIdMsg('Kayıt başarısız: bağlantı koptu.', true);
  } finally {
    btnEnroll.disabled = !galleryEnabled;
  }
}

btnEnroll.addEventListener('click', enrollFace);
faceCode.addEventListener('keydown', (e) => { if (e.key === 'Enter') enrollFace(); });

// Battery & system: own slower poll (2 s) so it never delays the drive/status loop.
const BAT_LOW_PCT = 20;
const CPU_HOT_C = 80;
const sysMsg = document.getElementById('sysMsg');

function fmtDuration(s) {
  if (s === null || s === undefined) return '--';
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  return h > 0 ? h + ' sa ' + String(m).padStart(2, '0') + ' dk' : m + ' dk';
}
function fmtNum(v, unit, digits) {
  const n = v === null || v === undefined || v === '' ? NaN : Number(v);
  return Number.isFinite(n) ? n.toFixed(digits || 0) + unit : '--';
}
function setStat(id, text, state) {
  const el = document.getElementById(id);
  el.textContent = text;
  el.classList.toggle('ok', state === 'ok');
  el.classList.toggle('err', state === 'err');
  const box = el.closest('.stat');
  if (box && 'meter' in box.dataset) {  // percentage boxes: the bar along the bottom follows the value
    const n = parseFloat(text);
    box.style.setProperty('--pct', Number.isFinite(n) ? Math.max(0, Math.min(100, n)) : 0);
    box.classList.toggle('is-err', state === 'err');
  }
}
function setSysMsg(text, isErr) {
  sysMsg.textContent = text;
  sysMsg.classList.toggle('err', !!isErr);
}

const SYS_STATS = ['batPct', 'batCharging', 'batTime', 'batTemp', 'sysCpu', 'sysTemp', 'sysRam', 'sysDisk'];
function has(v) { return v !== null && v !== undefined; }

function renderSystem(s) {
  const b = s.battery || {};
  const low = b.present && has(b.percentage) && b.percentage <= BAT_LOW_PCT;
  setStat('batPct', b.present ? fmtNum(b.percentage, '%') : '--', low ? 'err' : null);
  const power = b.present && b.charging === true ? 'Şarjda' : b.present && b.charging === false ? 'Bataryada' : '--';
  setStat('batCharging', power, power === 'Şarjda' ? 'ok' : null);
  setStat('batTime', power === 'Bataryada' ? fmtDuration(b.time_to_empty_s) : '--');
  setStat('batTemp', b.present ? fmtNum(b.temperature_c, ' °C', 1) : '--');
  setStat('sysCpu', fmtNum(s.cpu_pct, '%'));
  setStat('sysTemp', fmtNum(s.cpu_temp_c, ' °C', 1), has(s.cpu_temp_c) && s.cpu_temp_c >= CPU_HOT_C ? 'err' : null);
  setStat('sysRam', fmtNum(s.ram_pct, '%'));
  setStat('sysDisk', fmtNum(s.disk_pct, '%'));

  const pct = b.present ? fmtNum(b.percentage, '%') : '--';
  const bootMode = !b.present && b.usb_mode === 'boot';
  if (bootMode) {  // say why the battery boxes are empty, instead of leaving "--"
    setStat('batPct', 'Boot modu', 'err');
    setStat('batCharging', 'Bilinmiyor');
  }
  document.getElementById('sysState').textContent = bootMode ? 'Batarya okunamıyor'
    : pct + (pct !== '--' && power === 'Şarjda' ? ' · şarjda' : '');
  setBatChip(bootMode ? 'Batarya: boot modu' : 'Batarya ' + pct + (pct !== '--' && power === 'Şarjda' ? ' · şarjda' : ''),
             low || bootMode ? 'err' : b.present ? 'ok' : '');

  // Sentences first (problems in red, else a plain note), then the detail fragments joined by " · ".
  const alerts = [];
  let note = '';
  if (s.error) alerts.push(s.error);
  else if (bootMode) alerts.push('Batarya kartı boot modunda (USB 16d0:0557), yazılımı çalışmıyor: batarya okunamıyor ve robot büyük ihtimalle yalnızca şarj aletinden besleniyor. Şarj aletini çıkarmak robotu kapatabilir, tekerlere güç gitmeyebilir. Bataryayı kapatıp açın; boot modunda kalırsa batarya yazılımını güncelleyin.');
  else if (!b.present) note = 'Batarya bulunamadı.';
  if (low) alerts.push('Batarya az: yakında şarj edin.');
  if (has(s.health_status) && s.health_status !== 'ok') alerts.push('Cihaz sağlığı: ' + s.health_status + '.');
  if (has(s.cpu_temp_c) && s.cpu_temp_c >= CPU_HOT_C) alerts.push('CPU çok sıcak.');

  const details = [];
  if (has(b.power_w)) details.push('Çekiş ' + fmtNum(b.power_w, ' W', 1));
  if (b.present) {
    details.push('Hücre ' + fmtNum(b.cell_voltage, ' V', 2), 'Giriş ' + fmtNum(b.input_voltage, ' V', 2),
                 'Akım ' + fmtNum(b.current_a, ' A', 2), 'Döngü ' + fmtNum(b.cycle_count, ''));
  }
  if (has(s.gpu_pct)) details.push('GPU ' + fmtNum(s.gpu_pct, '%'));
  if (has(s.load1)) details.push('Yük ' + fmtNum(s.load1, '', 2));
  if (has(s.disk_free_gb)) details.push(fmtNum(s.disk_free_gb, ' GB', 1) + ' boş');
  details.push('Açık ' + fmtDuration(s.uptime_s));
  if (s.jetpack && s.jetpack !== 'ND') details.push('JetPack ' + s.jetpack);

  const lead = alerts.concat(note ? [note] : []);
  setSysMsg((lead.length ? lead.join(' ') + ' ' : '') + details.join(' · '), alerts.length > 0);
  renderPower(s.power);
}

// Energy profile: CPU cores / top clock and how often faces are checked (power_profile.py).
const PWR_NAMES = { performance: 'Performans', balanced: 'Dengeli', saver: 'Tasarruf' };
const pwrMsg = document.getElementById('pwrMsg');
const PWR_HINT = pwrMsg.textContent;
const btnPwrAuto = document.getElementById('btn-pwr-auto');
const pwrButtons = () => [...document.querySelectorAll('#pwrRow [data-pwr]'), btnPwrAuto];
let pwrData = null, pwrBusy = false, pwrMissing = false, pwrSrvErr = false;
function showPwrMsg(text, isErr) {
  pwrMsg.textContent = text;
  pwrMsg.classList.toggle('err', !!isErr);
}
function renderPower(p) {
  if (pwrBusy) return;
  if (!p || !p.profile) {  // the server has no energy profiles (old server or no power module)
    for (const b of pwrButtons()) b.disabled = true;
    document.getElementById('pwrState').textContent = 'kapalı';
    if (!pwrMissing) showPwrMsg('Enerji profilleri yok: robotun sunucusu CPU ayarı yapamıyor.', true);
    pwrMissing = true;
    return;
  }
  if (pwrMissing) { pwrMissing = false; showPwrMsg(PWR_HINT, false); }
  pwrData = p;
  for (const x of document.querySelectorAll('#pwrRow [data-pwr]')) {
    const on = x.dataset.pwr === p.profile;
    const lv = (p.levels || {})[x.dataset.pwr];  // the robot's own numbers for this profile
    if (lv) x.querySelector('small').textContent = lv.cores + ' çekirdek · ' + lv.max_mhz + ' MHz';
    x.disabled = false;
    x.classList.toggle('active', on);
    x.setAttribute('aria-pressed', on ? 'true' : 'false');
  }
  btnPwrAuto.disabled = false;
  btnPwrAuto.classList.toggle('active', !!p.auto_saver);
  btnPwrAuto.setAttribute('aria-pressed', p.auto_saver ? 'true' : 'false');
  const hw = has(p.cores_online) && has(p.max_mhz) ? ' · ' + p.cores_online + ' çekirdek · ' + p.max_mhz + ' MHz' : '';
  document.getElementById('pwrState').textContent = (PWR_NAMES[p.active] || '--') + (p.auto_active ? ' · batarya az' : '') + hw;
  if (p.error) { showPwrMsg(p.error, true); pwrSrvErr = true; }
  else if (pwrSrvErr) { showPwrMsg(PWR_HINT, false); pwrSrvErr = false; }  // the robot's problem cleared
}
async function setPower(body, failText, doneText) {
  if (pwrBusy) return;  // a double tap must not send two changes
  pwrBusy = true;
  for (const b of pwrButtons()) b.disabled = true;
  try {
    const res = await routePost('/power', body);
    pwrBusy = false;
    if (res.profile) renderPower(res);
    if (!res.ok) showPwrMsg(res.error || failText, true);
    else showPwrMsg(doneText, false);
  } catch (_) {
    showPwrMsg(failText + ': bağlantı koptu.', true);
  } finally {
    pwrBusy = false;
    if (pwrData) renderPower(pwrData); else for (const b of pwrButtons()) b.disabled = false;
  }
}
for (const b of document.querySelectorAll('#pwrRow [data-pwr]')) {
  b.addEventListener('click', () => setPower({ profile: b.dataset.pwr }, 'Profil değişmedi',
    PWR_NAMES[b.dataset.pwr] + ' profili açık.'));
}
btnPwrAuto.addEventListener('click', () => {
  if (!pwrData) return;
  const on = !pwrData.auto_saver;
  setPower({ auto_saver: on }, on ? 'Açılamadı' : 'Kapatılamadı',
    on ? 'Batarya azalınca Tasarruf: açık. Bataryada %' + BAT_LOW_PCT + ' ve altında robot Tasarruf\'a geçer, şarj olunca geri döner.'
       : 'Batarya azalınca Tasarruf: kapalı.');
});

function clearSystem() {  // never leave old numbers under a "disconnected" message
  for (const id of SYS_STATS) setStat(id, '--');
  document.getElementById('sysState').textContent = '--';
  document.getElementById('pwrState').textContent = '--';
  setBatChip('Batarya --', '');
}
function setBatChip(text, state) {
  document.getElementById('batChip').textContent = text;
  document.getElementById('batDot').className = 'dot' + (state ? ' ' + state : '');
}

let systemLoading = false;
async function pollSystem() {
  if (systemLoading) return;
  systemLoading = true;
  try {
    renderSystem(await (await fetch('/system')).json());
  } catch (_) {
    clearSystem();
    setSysMsg('Batarya ve sistem bilgisi yok: bağlantı koptu.', true);
  } finally {
    systemLoading = false;
  }
}

// Route: the robot's position from odometry on a top-down floor map, with its trail.
// World frame: start point (0, 0), facing +y (up on the map); theta is in radians.
const MAP_TRAIL_MAX = 5000;      // points kept (about 50 m at 1 cm)
const MAP_TRAIL_STEP_M = 0.01;   // a new trail point after this much movement
const MAP_MIN_SPAN_M = 1.5;      // the smallest floor area shown
const MAP_PAD_M = 0.3;           // room around the trail and the robot
const MAP_GRID_STEPS_M = [0.1, 0.25, 0.5, 1, 2, 5];
const MAP_GRID_MIN_PX = 44;      // grid lines at least this far apart
const MAP_LABEL_PX = 12;         // height of a grid label
const ROBOT_LEN_M = 0.18, ROBOT_WIDTH_M = 0.13, ROBOT_MIN_PX = 16;
const mapCanvas = document.getElementById('mapCanvas');
const odomMsg = document.getElementById('odomMsg');
const ODOM_HINT = odomMsg.innerHTML;
let pose = null;
const trail = [];
let lastOdomError = null;
let lastDistance = null;  // kept across disconnects, so a reset made meanwhile is still noticed

function showOdomMsg(text, isErr, isHtml) {  // isHtml only for the built-in hint (it has <kbd>)
  lastOdomError = null;
  if (isHtml) odomMsg.innerHTML = text; else odomMsg.textContent = text;
  odomMsg.classList.toggle('err', !!isErr);
}
function addTrail(p) {
  const last = trail[trail.length - 1];
  if (last && Math.hypot(p.x - last.x, p.y - last.y) < MAP_TRAIL_STEP_M) return;
  trail.push({ x: p.x, y: p.y });
  if (trail.length > MAP_TRAIL_MAX) trail.shift();
}
function headingDeg(theta) {  // 0 = the direction at reset, left turns positive, in (-180, 180]
  let d = (theta - Math.PI / 2) * 180 / Math.PI;
  d = ((d + 180) % 360 + 360) % 360 - 180;
  return d === -180 ? 180 : d;
}

function renderOdom(o) {
  const err = !o ? 'Odometri robotta çalışmıyor.'
    : !o.ok ? 'Teker enkoderinden veri yok: robot açık ve duckiebot-interface çalışıyor mu?' : null;
  if (err !== lastOdomError) {
    if (err) showOdomMsg(err, true);
    else if (lastOdomError) showOdomMsg(ODOM_HINT, false, true);
    lastOdomError = err;
  }
  document.getElementById('odomState').textContent =
    !o ? 'kapalı' : !o.ok ? 'veri yok' : o.source === 'gyro' ? 'enkoder + jiroskop' : 'yalnız enkoder';
  if (!o || !o.ok) { clearOdomStats(); pose = null; drawMap(); return; }
  if (lastDistance !== null && o.distance < lastDistance - 1e-6) trail.length = 0;  // reset from another page
  lastDistance = o.distance;
  pose = o;
  addTrail(o);
  setStat('odomX', fmtNum(o.x * 100, ' cm'));
  setStat('odomY', fmtNum(o.y * 100, ' cm'));
  setStat('odomHeading', fmtNum(headingDeg(o.theta), '°'));
  setStat('odomDist', fmtNum(o.distance, ' m', 2));
  drawMap();
}
function clearOdomStats() {
  for (const id of ['odomX', 'odomY', 'odomHeading', 'odomDist']) setStat(id, '--');
}
function clearOdom() {  // never leave the robot drawn under a "disconnected" message
  clearOdomStats();
  document.getElementById('odomState').textContent = '--';
  pose = null;
  drawMap();
  if (lastOdomError !== 'disconnected') {
    showOdomMsg('Konum yok: bağlantı koptu.', true);
    lastOdomError = 'disconnected';
  }
}

function fmtMetres(v) {
  const r = Math.round(v * 100) / 100;
  return (r === 0 ? 0 : r) + ' m';
}

function drawMap() {
  if (currentTab !== 'route') return;
  const cw = mapCanvas.clientWidth, ch = mapCanvas.clientHeight;
  if (!cw || !ch) return;
  const dpr = window.devicePixelRatio || 1;
  if (mapCanvas.width !== Math.round(cw * dpr) || mapCanvas.height !== Math.round(ch * dpr)) {
    mapCanvas.width = Math.round(cw * dpr);
    mapCanvas.height = Math.round(ch * dpr);
  }
  const ctx = mapCanvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, cw, ch);
  const css = getComputedStyle(document.documentElement);
  const color = (name) => css.getPropertyValue(name).trim();

  // View: the start point, the route, the trail and the robot, with some room around them.
  // It stays still while a point is dragged or a line drawn, so the map does not move under the pointer.
  const shown = shownRoute();
  if (!mapDrag || !mapView || mapView.cw !== cw || mapView.ch !== ch) {
    let minX = 0, maxX = 0, minY = 0, maxY = 0;
    for (const p of trail.concat(shown, pose ? [pose] : [])) {
      minX = Math.min(minX, p.x); maxX = Math.max(maxX, p.x);
      minY = Math.min(minY, p.y); maxY = Math.max(maxY, p.y);
    }
    const spanX = Math.max(MAP_MIN_SPAN_M, maxX - minX + 2 * MAP_PAD_M);
    const spanY = Math.max(MAP_MIN_SPAN_M, maxY - minY + 2 * MAP_PAD_M);
    mapView = { cx: (minX + maxX) / 2, cy: (minY + maxY) / 2, scale: Math.min(cw / spanX, ch / spanY), cw, ch };
  }
  const { cx, cy, scale } = mapView;  // scale: pixels per metre
  const sx = (x) => cw / 2 + (x - cx) * scale;
  const sy = (y) => ch / 2 - (y - cy) * scale;

  // Grid, labelled in metres; the lines through the start point a little stronger.
  const step = MAP_GRID_STEPS_M.find((g) => g * scale >= MAP_GRID_MIN_PX) || MAP_GRID_STEPS_M[MAP_GRID_STEPS_M.length - 1];
  const x0 = cx - cw / 2 / scale, x1 = cx + cw / 2 / scale;
  const y0 = cy - ch / 2 / scale, y1 = cy + ch / 2 / scale;
  ctx.lineWidth = 1;
  ctx.font = '0.75rem ' + getComputedStyle(document.body).fontFamily;
  ctx.fillStyle = color('--muted');
  for (let i = Math.ceil(x0 / step); i * step <= x1; i++) {
    const px = Math.round(sx(i * step)) + 0.5;
    ctx.strokeStyle = color(i === 0 ? '--muted' : '--border-strong');
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, ch); ctx.stroke();
    ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
    const label = fmtMetres(i * step);
    if (px + 3 + ctx.measureText(label).width < cw) ctx.fillText(label, px + 3, ch - 3);  // never cut off
  }
  for (let j = Math.ceil(y0 / step); j * step <= y1; j++) {
    const py = Math.round(sy(j * step)) + 0.5;
    ctx.strokeStyle = color(j === 0 ? '--muted' : '--border-strong');
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(cw, py); ctx.stroke();
    ctx.textAlign = 'left'; ctx.textBaseline = 'top';
    if (py + 2 + MAP_LABEL_PX * 2 < ch) ctx.fillText(fmtMetres(j * step), 3, py + 2);  // clear of the x labels
  }

  // Route: dashed from the start point through its points.
  if (shown.length) {
    ctx.strokeStyle = color('--muted');
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.setLineDash([7, 6]);
    ctx.beginPath();
    ctx.moveTo(sx(0), sy(0));
    for (const p of shown) ctx.lineTo(sx(p.x), sy(p.y));
    ctx.stroke();
    ctx.setLineDash([]);
  }
  if (mapDrag && mapDrag.kind === 'draw' && mapDrag.pts.length > 1) {  // the line being drawn
    ctx.strokeStyle = color('--text');
    ctx.lineWidth = 2;
    ctx.beginPath();
    mapDrag.pts.forEach((p, k) => (k ? ctx.lineTo(sx(p.x), sy(p.y)) : ctx.moveTo(sx(p.x), sy(p.y))));
    ctx.stroke();
  }

  // Trail.
  if (trail.length > 1) {
    ctx.strokeStyle = color('--accent');
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    trail.forEach((p, k) => (k ? ctx.lineTo(sx(p.x), sy(p.y)) : ctx.moveTo(sx(p.x), sy(p.y))));
    ctx.stroke();
  }

  // Route points: numbered; the one being driven to in the accent colour, the reached ones muted.
  const target = routeActive() ? runStatus.index : -1;
  const numbered = shown.length <= ROUTE_LABEL_MAX;
  ctx.font = '600 0.75rem ' + getComputedStyle(document.body).fontFamily;
  ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
  shown.forEach((p, k) => {
    const px = sx(p.x), py = sy(p.y);
    ctx.fillStyle = color(k === target ? '--accent' : k < target ? '--muted' : '--text');
    ctx.beginPath(); ctx.arc(px, py, k === target ? 7 : 5, 0, 2 * Math.PI); ctx.fill();
    if (numbered) { ctx.fillStyle = color('--muted'); ctx.fillText(String(k + 1), px + 8, py - 8); }
  });

  // Start point, over a route point that ends there (most shapes do).
  ctx.fillStyle = color('--ok');
  ctx.beginPath(); ctx.arc(sx(0), sy(0), 5, 0, 2 * Math.PI); ctx.fill();

  // Robot: a body with an arrow towards its heading (canvas y points down, so the angle flips).
  if (pose) {
    const len = Math.max(ROBOT_MIN_PX, ROBOT_LEN_M * scale);
    const wid = len * ROBOT_WIDTH_M / ROBOT_LEN_M;
    ctx.save();
    ctx.translate(sx(pose.x), sy(pose.y));
    ctx.rotate(-pose.theta);
    ctx.fillStyle = color('--text');
    ctx.strokeStyle = color('--bg');
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(len * 0.6, 0);
    ctx.lineTo(-len * 0.4, wid / 2);
    ctx.lineTo(-len * 0.25, 0);
    ctx.lineTo(-len * 0.4, -wid / 2);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
}
window.addEventListener('resize', drawMap);

const btnOdomReset = document.getElementById('btn-odom-reset');
async function resetOdom() {
  stopNow();
  if (btnOdomReset.disabled) return;
  btnOdomReset.disabled = true;  // no double submit
  try {
    const res = await (await fetch('/odom/reset', { method: 'POST' })).json();
    if (!res.ok) { showOdomMsg(res.error || 'Sıfırlanamadı.', true); return; }
    trail.length = 0;
    pose = null;
    lastDistance = null;
    renderOdom(res.odom);
    showOdomMsg('Konum sıfırlandı: burası yeni başlangıç, yukarı bakıyor.', false);
  } catch (_) {
    showOdomMsg('Sıfırlanamadı: bağlantı koptu.', true);
  } finally {
    btnOdomReset.disabled = false;
  }
}
btnOdomReset.addEventListener('click', resetOdom);
document.getElementById('btn-trail-clear').addEventListener('click', () => {
  trail.length = 0;
  if (pose) addTrail(pose);
  drawMap();
});

// Route editor: points in the map frame (start (0, 0), facing +y). The run itself is on the robot;
// while it is active the robot's copy of the route is shown and editing is locked.
const ROUTE_SNAP_M = 0.05;       // clicked and dragged points snap to this grid
const ROUTE_PICK_PX = 14;        // a click this close to a point picks it
const ROUTE_MAX_POINTS = 200;    // as the robot accepts
const ROUTE_LABEL_MAX = 40;      // number the points up to this many
const DRAW_STEP_M = 0.03;        // freehand: a sample every this much
const DRAW_SIMPLIFY_M = 0.02;    // freehand: straighten wobbles smaller than this
const DRAW_MIN_GAP_M = 0.05;     // freehand: points at least this far apart
const UNDO_MAX = 50;
const RUN_STATES = ['running', 'paused', 'waiting'];
const routeMsg = document.getElementById('routeMsg');
const ROUTE_HINT = routeMsg.innerHTML;
const btnRouteStart = document.getElementById('btn-route-start');
const btnRoutePause = document.getElementById('btn-route-pause');
const btnModePoints = document.getElementById('btn-mode-points');
const btnModeDraw = document.getElementById('btn-mode-draw');
const routeSize = document.getElementById('routeSize');
const routeSpeed = document.getElementById('routeSpeed');
let route = [];          // the edited route: [{x, y}]
let undoStack = [];
let mapMode = 'points';  // 'points' | 'draw'
let mapView = null;      // the last view {cx, cy, scale, cw, ch}
let mapDrag = null;      // {kind: 'move', index} | {kind: 'draw', pts}
let runStatus = null;    // the robot's route status
let lastShape = null;    // the size slider redraws this shape while the route is unchanged

function routeActive() { return !!runStatus && RUN_STATES.includes(runStatus.state); }
function shownRoute() {
  return routeActive() ? runStatus.points.map((p) => ({ x: p[0], y: p[1] })) : route;
}
function showRouteMsg(text, isErr, isHtml) {
  if (isHtml) routeMsg.innerHTML = text; else routeMsg.textContent = text;
  routeMsg.classList.toggle('err', !!isErr);
}
function routeLength(pts) {
  let len = 0, prev = { x: 0, y: 0 };
  for (const p of pts) { len += Math.hypot(p.x - prev.x, p.y - prev.y); prev = p; }
  return len;
}
function setRoute(pts, shape) {
  undoStack.push(JSON.stringify(route));
  if (undoStack.length > UNDO_MAX) undoStack.shift();
  route = pts.slice(0, ROUTE_MAX_POINTS);
  lastShape = shape || null;
  updateRouteUi();
  drawMap();
}

function updateRouteUi() {
  const active = routeActive();
  const st = runStatus ? runStatus.state : 'idle';
  const pts = shownRoute();
  document.getElementById('routeState').textContent =
    st === 'running' && runStatus.loop ? 'ileri-geri: tur ' + (runStatus.laps + 1)
    : st === 'running' ? 'sürüyor: nokta ' + Math.min(runStatus.index + 1, runStatus.total) + '/' + runStatus.total
    : st === 'paused' ? 'duraklatıldı: nokta ' + (runStatus.index + 1) + '/' + runStatus.total
    : st === 'waiting' ? 'engel: bekliyor'
    : pts.length ? pts.length + ' nokta · ' + fmtNum(routeLength(pts), ' m', 2)
    : 'boş';
  btnRouteStart.disabled = active;
  btnRoutePause.disabled = !active;
  btnRoutePause.textContent = st === 'paused' ? 'Devam' : 'Duraklat';
  for (const b of [btnModePoints, btnModeDraw, document.getElementById('btn-route-undo'),
                   document.getElementById('btn-route-clear'), ...document.querySelectorAll('#shapeRow .btn')]) {
    b.disabled = active;
  }
  document.getElementById('btn-route-undo').disabled = active || !undoStack.length;
  mapCanvas.classList.toggle('editable', !active);
}

// The robot's run: a message when its state changes, the route locked while it drives.
function renderRun(st) {
  const prev = runStatus;
  runStatus = st || null;
  if (st && prev && (prev.state !== st.state || prev.message !== st.message) && st.message) {
    showRouteMsg(st.message, st.state === 'error');
  }
  if (st && prev && prev.state !== 'done' && st.state === 'done' && st.experiment_done && voiceOn) voicePlay('end');
  if (prev && RUN_STATES.includes(prev.state) && !routeActive()) mapDrag = null;
  updateRouteUi();
}

function setMapMode(mode) {
  mapMode = mode;
  btnModePoints.classList.toggle('active', mode === 'points');
  btnModeDraw.classList.toggle('active', mode === 'draw');
  btnModePoints.setAttribute('aria-pressed', mode === 'points' ? 'true' : 'false');
  btnModeDraw.setAttribute('aria-pressed', mode === 'draw' ? 'true' : 'false');
}
btnModePoints.addEventListener('click', () => setMapMode('points'));
btnModeDraw.addEventListener('click', () => setMapMode('draw'));

function mapPoint(e) {  // pointer -> map metres, through the view last drawn
  const r = mapCanvas.getBoundingClientRect();
  const px = e.clientX - r.left, py = e.clientY - r.top;
  return { px, py, x: mapView.cx + (px - mapView.cw / 2) / mapView.scale, y: mapView.cy - (py - mapView.ch / 2) / mapView.scale };
}
function snap(v) { return Math.round(v / ROUTE_SNAP_M) * ROUTE_SNAP_M; }
function pickPoint(m) {
  let best = -1, bestD = ROUTE_PICK_PX;
  route.forEach((p, k) => {
    const d = Math.hypot((p.x - m.x) * mapView.scale, (p.y - m.y) * mapView.scale);
    if (d <= bestD) { best = k; bestD = d; }
  });
  return best;
}

mapCanvas.addEventListener('pointerdown', (e) => {
  if (!mapView || e.button > 0) return;
  if (routeActive()) { showRouteMsg('Robot rotayı sürüyor: düzenlemek için durdurun ya da bitmesini bekleyin.', false); return; }
  e.preventDefault();
  const m = mapPoint(e);
  if (mapMode === 'draw') {
    mapDrag = { kind: 'draw', pts: [{ x: m.x, y: m.y }] };
  } else {
    const k = pickPoint(m);
    if (k >= 0) {
      mapDrag = { kind: 'move', index: k, moved: false };  // an undo step only once it really moves
    } else if (route.length >= ROUTE_MAX_POINTS) {
      showRouteMsg('Rota dolu (' + ROUTE_MAX_POINTS + ' nokta).', true);
      return;
    } else {
      setRoute(route.concat([{ x: snap(m.x), y: snap(m.y) }]));
      mapDrag = { kind: 'move', index: route.length - 1, moved: true };
    }
  }
  mapCanvas.setPointerCapture(e.pointerId);
});
mapCanvas.addEventListener('pointermove', (e) => {
  if (!mapDrag) return;
  const m = mapPoint(e);
  if (mapDrag.kind === 'move') {
    const to = { x: snap(m.x), y: snap(m.y) }, from = route[mapDrag.index];
    if (to.x === from.x && to.y === from.y) return;
    if (!mapDrag.moved) {
      const k = mapDrag.index;
      setRoute(route.map((p) => ({ ...p })));
      mapDrag = { kind: 'move', index: k, moved: true };
    }
    route[mapDrag.index] = to;
    lastShape = null;
    updateRouteUi();
  } else {
    const last = mapDrag.pts[mapDrag.pts.length - 1];
    if (Math.hypot(m.x - last.x, m.y - last.y) >= DRAW_STEP_M) mapDrag.pts.push({ x: m.x, y: m.y });
  }
  drawMap();
});
function endMapDrag() {
  if (!mapDrag) return;
  const d = mapDrag;
  mapDrag = null;
  if (d.kind === 'draw') {
    const pts = thinPoints(simplifyLine(d.pts, DRAW_SIMPLIFY_M), DRAW_MIN_GAP_M)
      .map((p) => ({ x: Math.round(p.x * 1000) / 1000, y: Math.round(p.y * 1000) / 1000 }));
    if (pts.length && Math.hypot(pts[0].x, pts[0].y) < DRAW_MIN_GAP_M) pts.shift();  // it starts at the robot anyway
    if (pts.length) {
      setRoute(pts);
      showRouteMsg('Çizgi çizildi: ' + pts.length + ' nokta. Robot önce yeşil noktadan çizginin başına gider.', false);
    }
  }
  drawMap();
}
mapCanvas.addEventListener('pointerup', endMapDrag);
mapCanvas.addEventListener('pointercancel', endMapDrag);
mapCanvas.addEventListener('dblclick', (e) => {
  if (routeActive() || mapMode !== 'points' || !mapView) return;
  const k = pickPoint(mapPoint(e));
  if (k >= 0) setRoute(route.filter((_, i) => i !== k));
});

function simplifyLine(pts, eps) {  // Ramer-Douglas-Peucker
  if (pts.length < 3) return pts.slice();
  const a = pts[0], b = pts[pts.length - 1];
  const len = Math.hypot(b.x - a.x, b.y - a.y);
  let far = 0, idx = 0;
  for (let i = 1; i < pts.length - 1; i++) {
    const p = pts[i];
    const d = len < 1e-9 ? Math.hypot(p.x - a.x, p.y - a.y)
      : Math.abs((b.x - a.x) * (a.y - p.y) - (a.x - p.x) * (b.y - a.y)) / len;
    if (d > far) { far = d; idx = i; }
  }
  if (far <= eps) return [a, b];
  return simplifyLine(pts.slice(0, idx + 1), eps).slice(0, -1).concat(simplifyLine(pts.slice(idx), eps));
}
function thinPoints(pts, gap) {
  const out = [];
  for (const p of pts) {
    const last = out[out.length - 1];
    if (!last || Math.hypot(p.x - last.x, p.y - last.y) >= gap) out.push(p);
  }
  const end = pts[pts.length - 1];
  if (end && out[out.length - 1] !== end) out[out.length - 1] = end;  // keep the real end
  return out;
}

// Shapes start at the robot and go forward (up), turning left; size = side or loop diameter.
function shapePoints(name, s) {
  const r = s / 2, n = 16;
  const loop = (sign) => Array.from({ length: n }, (_, k) => {
    const a = 2 * Math.PI * (k + 1) / n;
    return { x: sign * (-r + r * Math.cos(a)), y: r * Math.sin(a) };
  });
  const pts = {
    square: [{ x: 0, y: s }, { x: -s, y: s }, { x: -s, y: 0 }, { x: 0, y: 0 }],
    triangle: [{ x: 0, y: s }, { x: -s * Math.sqrt(3) / 2, y: s / 2 }, { x: 0, y: 0 }],
    circle: loop(1),
    outback: [{ x: 0, y: s }, { x: 0, y: 0 }],
    figure8: loop(1).concat(loop(-1)),
  }[name];
  return pts.map((p) => ({ x: Math.round(p.x * 1000) / 1000, y: Math.round(p.y * 1000) / 1000 }));
}
const SHAPE_NAMES = { square: 'Kare', triangle: 'Üçgen', circle: 'Daire', outback: 'Git-Dön', figure8: 'Sekiz' };
for (const b of document.querySelectorAll('#shapeRow .btn')) {
  b.addEventListener('click', () => {
    setRoute(shapePoints(b.dataset.shape, Number(routeSize.value)), b.dataset.shape);
    showRouteMsg(SHAPE_NAMES[b.dataset.shape] + ', ' + Number(routeSize.value).toFixed(2) + ' m. Robotun çevresinde boş yer bırakıp Rotayı Başlat\'a basın.', false);
  });
}
routeSize.addEventListener('input', () => {
  document.getElementById('routeSizeLabel').textContent = Number(routeSize.value).toFixed(2) + ' m';
  if (lastShape && !routeActive()) {  // resize the shape just picked, as one undo step
    const shape = lastShape;
    route = shapePoints(shape, Number(routeSize.value));
    updateRouteUi();
    drawMap();
  }
});
routeSpeed.addEventListener('input', () => {
  document.getElementById('routeSpeedLabel').textContent = Number(routeSpeed.value).toFixed(2);
});
document.getElementById('btn-route-undo').addEventListener('click', () => {
  if (!undoStack.length || routeActive()) return;
  route = JSON.parse(undoStack.pop());
  lastShape = null;
  updateRouteUi();
  drawMap();
});
document.getElementById('btn-route-clear').addEventListener('click', () => {
  if (route.length) setRoute([]);
  showRouteMsg(ROUTE_HINT, false, true);
});

async function routePost(path, body) {
  const r = await fetch(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body || {}),
  });
  return r.json();
}

async function startRoute() {
  if (!route.length) { showRouteMsg('Önce bir rota yapın: şekil seçin, haritaya nokta ekleyin ya da çizin.', true); return; }
  if (btnRouteStart.disabled) return;
  btnRouteStart.disabled = true;  // no double submit
  driveQuiet();  // else the drive heartbeat sends a stop, which ends the run
  try {
    const res = await routePost('/route/start', { points: route.map((p) => [p.x, p.y]), speed: Number(routeSpeed.value) });
    if (!res.ok) { showRouteMsg(res.error || 'Başlatılamadı.', true); return; }
    trail.length = 0;
    pose = null;
    lastDistance = null;
    runStatus = res.route;
    showRouteMsg('Robot rotayı sürüyor. STOP ya da Boşluk her an durdurur; yön tuşu elle devralır.', false);
  } catch (_) {
    showRouteMsg('Başlatılamadı: bağlantı koptu.', true);
  } finally {
    updateRouteUi();
    drawMap();
  }
}
btnRouteStart.addEventListener('click', startRoute);

// Encounter scores (Kişiler tab): helpers shared by the people rows.
let missionCfg = null;
function nextHriScore(v) {  // tap cycle of one encounter: + (empty) -> +1 yielded -> 0 did not yield -> removed
  if (v === null) return 1;
  if (v > 0) return 0;
  return null;
}
function fmtHriVal(v) {
  if (v === null || v === undefined) return '+';
  const n = Number(v);
  return n > 0 ? '+' + (Number.isInteger(n) ? n : Number(n.toFixed(2))) : '0';
}
let hriData = null;
function renderHri(d) { hriData = d; }
btnRoutePause.addEventListener('click', async () => {
  const resume = runStatus && runStatus.state === 'paused';
  btnRoutePause.disabled = true;
  try {
    if (resume) driveQuiet();  // else a held key's heartbeat pauses it again at once
    const res = await routePost(resume ? '/route/resume' : '/route/pause');
    if (!res.ok) showRouteMsg(res.error || (resume ? 'Devam ettirilemedi.' : 'Duraklatılamadı.'), true);
    else renderRun(res.route);
  } catch (_) {
    showRouteMsg((resume ? 'Devam ettirilemedi' : 'Duraklatılamadı') + ': bağlantı koptu.', true);
  } finally {
    updateRouteUi();
  }
});

// Saved routes: kept on the robot, listed as chips like the Face ID participants.
const routeName = document.getElementById('routeName');
const routeList = document.getElementById('routeList');
const routeSavedMsg = document.getElementById('routeSavedMsg');
const btnRouteSave = document.getElementById('btn-route-save');
routeName.addEventListener('focus', releaseKeys);
function showSavedMsg(text, isErr) {
  routeSavedMsg.textContent = text;
  routeSavedMsg.classList.toggle('err', !!isErr);
}
function renderRoutes(list) {
  planRoutes = list;
  if (typeof renderPlanSaved === 'function') renderPlanSaved();
  document.getElementById('routeSavedState').textContent = list.length ? list.length + ' kayıtlı' : 'yok';
  routeList.style.display = list.length ? '' : 'none';
  routeList.replaceChildren(...list.map((r) => {
    const chip = document.createElement('span');
    chip.className = 'badge';
    const load = document.createElement('button');
    load.className = 'btn';
    load.textContent = r.name;
    load.title = r.name + ' rotasını yükle (' + r.points.length + ' nokta)';
    load.addEventListener('click', () => {
      if (routeActive()) { showSavedMsg('Robot bir rota sürüyor: önce durdurun.', true); return; }
      setRoute(r.points.map((p) => ({ x: p[0], y: p[1] })));
      routeName.value = r.name;
      showSavedMsg(r.name + ' yüklendi.', false);
    });
    const del = document.createElement('button');
    del.className = 'btn';
    del.innerHTML = '<svg class="ico" aria-hidden="true"><use href="#i-x"/></svg>';
    del.title = r.name + ' rotasını sil';
    del.setAttribute('aria-label', r.name + ' rotasını sil');
    del.addEventListener('click', () => deleteRoute(r.name));
    chip.append(load, del);
    return chip;
  }));
}
var planRoutes = [], planRoutesErr = '';  // the saved routes, for the mission plan
let routesLoading = false;
let routesLoaded = false;
function setSavedEnabled(on) { routeName.disabled = btnRouteSave.disabled = !on; }
async function loadRoutes() {
  if (routesLoading) return;
  routesLoading = true;
  try {
    const res = await (await fetch('/route/list')).json();
    routesLoaded = true;
    setSavedEnabled(res.ok);
    if (res.ok) { planRoutesErr = ''; renderRoutes(res.routes); }
    else { planRoutesErr = 'Kayıtlı rotalar okunamadı: robotta rota sürücü çalışmıyor.'; renderRoutes([]); document.getElementById('routeSavedState').textContent = 'kapalı'; showSavedMsg('Kayıtlı rotalar yok: robotta rota sürücü çalışmıyor.', true); }
  } catch (_) {
    planRoutesErr = 'Kayıtlı rotalar okunamadı: bağlantı yok.';
    renderRoutes([]);
    document.getElementById('routeSavedState').textContent = '--';
    showSavedMsg('Kayıtlı rotalar okunamadı: bağlantı koptu.', true);
  } finally {
    routesLoading = false;
  }
}
async function saveRoute() {
  const name = routeName.value.trim();
  if (!name) { showSavedMsg('Önce bir rota adı yazın.', true); return; }
  if (!route.length) { showSavedMsg('Kaydedilecek rota yok.', true); return; }
  if (btnRouteSave.disabled) return;
  btnRouteSave.disabled = true;
  try {
    const res = await routePost('/route/save', { name, points: route.map((p) => [p.x, p.y]) });
    if (!res.ok) { showSavedMsg(res.error || 'Kaydedilemedi.', true); return; }
    renderRoutes(res.routes);
    showSavedMsg(name + ' kaydedildi.', false);
  } catch (_) {
    showSavedMsg('Kaydedilemedi: bağlantı koptu.', true);
  } finally {
    btnRouteSave.disabled = false;
  }
}
async function deleteRoute(name) {
  releaseKeys();  // a drive key released while the dialog is open would never reach the page
  if (!confirm(T(name + ' kayıtlı rotası silinsin mi?'))) return;
  try {
    const res = await routePost('/route/delete', { name });
    if (!res.ok) { showSavedMsg(res.error || 'Silinemedi.', true); return; }
    renderRoutes(res.routes);
    showSavedMsg(name + ' silindi.', false);
  } catch (_) {
    showSavedMsg('Silinemedi: bağlantı koptu.', true);
  }
}
btnRouteSave.addEventListener('click', saveRoute);
routeName.addEventListener('keydown', (e) => { if (e.key === 'Enter') saveRoute(); });

// Mission tab: straight walk, 5-encounter analysis (+1 yielded / 0 did not), red/blue LED flashers, test lab, settings.
// [key, name, kind, min, max, step, unit, what it does]. walk_loop is not here: every start says loop itself.
const CFG_GROUPS = [
  ['Gidiş', 'i-path', 'Robotun görevde nasıl yürüdüğü.', [
    ['walk_distance_m', 'Gidiş mesafesi', 'number', 0.3, 5.0, 0.1, 'm', "İleri-Geri'de robotun başlangıçtan gidip döndüğü mesafe. Yolunda fark ettiği bir kişi varsa dönmeden önce ona doğru en çok 1 m daha ilerler."],
    ['walk_speed', 'Gidiş hızı', 'number', 0.15, 0.50, 0.05, '', 'Normal yürüyüş hızı. Yüksek hız, kişiyi tanımak için daha az zaman demek.'],
    ['encounter_speed', 'Karşılaşmada geçiş hızı', 'number', 0.15, 0.40, 0.05, '', 'Robot bir kişinin yanından geçerken kullandığı yavaş hız.'],
    ['safety_m', 'Engel durma mesafesi', 'number', 0.10, 0.40, 0.01, 'm', 'Öndeki mesafe sensörü (ToF) bundan yakın bir engel görürse robot hemen durur.'],
  ]],
  ['Kişiyi fark etme ve durma', 'i-scan', 'Robot yolunda bir yüz görünce yavaşlar, kişiye durma mesafesine kadar yaklaşıp durur; tanımadığı kişiyi gerekirse kaydeder.', [
    ['engage_m', 'Fark etme mesafesi', 'number', 1.5, 3.0, 0.1, 'm', 'Yolunda bundan yakın bir yüz görünce robot fark eder, yavaşlar ve durma mesafesine kadar yaklaşır. Her zaman durma mesafesinden en az 0.5 m fazladır.'],
    ['identify_m', 'Kişiye durma mesafesi', 'number', 0.5, 2.0, 0.1, 'm', "Robot fark ettiği kişiye, tanısın ya da tanımasın, bu mesafeye kadar yavaşça yaklaşır, sonra durur. Kişi robota doğru yürüyorsa daha erken durur (kişi durana kadar yaklaşır). Ön mesafe sensörü kişiyi görüyorsa mesafe ondan ölçülür. Yüz tanıma bu kamerada yaklaşık 1.2 m'den yakında çalışır. Fark etme mesafesi her zaman bundan en az 0.5 m fazladır."],
    ['min_stop_s', 'En kısa duruş', 'number', 0.3, 4.0, 0.1, 's', 'Karşılaşma başlayınca robot en az bu kadar durur.'],
    ['id_wait_s', 'Tanıma için bekleme', 'number', 1.0, 8.0, 0.5, 's', 'Kişiyi kayıtlı yüzlerle eşleştirmek için en fazla bu kadar bekler.'],
    ['auto_enroll', 'Tanınmayan kişiyi kaydet', 'bool', null, null, null, '', 'Açıksa, tanınmayan yüz yeni bir katılımcı olarak otomatik kaydedilir.'],
    ['enroll_wait_s', 'Otomatik kayıt için bekleme', 'number', 2.0, 10.0, 0.5, 's', 'Yeni bir yüzü kaydetmek için en fazla bu kadar örnek toplar.'],
    ['cooldown_s', 'Aynı kişiyi tekrar sayma arası', 'number', 2.0, 15.0, 0.5, 's', 'Bir karşılaşma bitince aynı kişi bu süre içinde yeni karşılaşma başlatmaz.'],
  ]],
  ['Yol verdi mi? (+1 / 0)', 'i-wave', 'Robot durunca kişi gözlenir: yerinde bekler ya da kenara çekilirse +1 (yol verdi), robottan önce geçer ya da yaklaşırsa 0 (yol vermedi).', [
    ['wait_detect_s', 'Bekleme sayılacak süre', 'number', 0.6, 6.0, 0.1, 's', 'Kişi bu kadar yerinde durursa yol verdi (+1) sayılır.'],
    ['observe_max_s', 'En uzun gözlem', 'number', 2.0, 12.0, 0.5, 's', 'Kişi bu süre boyunca robota yaklaşmazsa yol verdi (+1) sayılır.'],
    ['approach_m', 'Yaklaşma eşiği', 'number', 0.10, 0.50, 0.05, 'm', 'Kişi robota bu kadar yaklaşırsa yol vermedi (0) sayılır.'],
    ['still_m', 'Yerinde durma toleransı', 'number', 0.03, 0.30, 0.01, 'm', "Bu kadarlık kıpırdama hâlâ 'yerinde duruyor' sayılır."],
  ]],
  ['İyi / Kötü insan kararı', 'i-users', 'Her kişinin son karşılaşmalarına bakılarak İyi ya da Kötü etiketi verilir; o zamana kadar Yeni kalır.', [
    ['experiment_laps', 'Deney turu', 'int', 0, 20, 1, 'tur', 'İleri-geri görevi bu kadar tur atar, sonra "Deney bitti" der ve durur. 0: durmadan devam eder.'],
    ['detect_laps', 'Yalnız tespit turu', 'int', 0, 20, 1, 'tur', 'İlk bu kadar turda robot herkesi gözler ve puanlar; sonraki turlarda etikete göre davranır (İyi: mavi selektörle yol verir, Kötü: kırmızı selektörle geçer).'],
    ['min_encounters', 'Etiket için gereken karşılaşma', 'int', 1, 10, 1, 'adet', 'Kişi bu kadar karşılaşmadan önce Yeni kalır.'],
    ['window', 'Bakılan son karşılaşma', 'int', 1, 10, 1, 'adet', 'Ortalama bu kadar son karşılaşmadan alınır.'],
    ['good_min', 'İyi insan için ortalama puan', 'number', 0.10, 1.00, 0.05, '', "Ortalaması bu ve üstü olan İyi, altı Kötü sayılır. 0.50: 3 karşılaşmanın 2'si ya da 4'ün 2'si."],
    ['update_score_after_label', 'Etiketten sonra da puanla', 'bool', null, null, null, '', 'Açıksa kişi etiket aldıktan sonra da puanlanır; ortalama değişirse etiketi de değişir.'],
    ['observe_after_label', 'Etiketten sonra da gözle', 'bool', null, null, null, '', 'Açıksa etiketli kişide de robot durur ve yeni kişideki gibi yol verip vermediğini gözler. Kapalıysa İyi insana mavi selektörle yol verir, Kötü insanın yanından kırmızı selektörle geçer.'],
  ]],
  ['Tepki ve LED selektör', 'i-bulb', 'İyi insana mavi selektörle yol verilir, Kötü insanın yanından kırmızı selektörle geçilir; sonra robot ekranındaki animasyon bir süre daha sürer.', [
    ['good_yield_wait_s', 'İyi insana bekleme', 'number', 1.0, 15.0, 0.5, 's', 'Robot İyi insana yol verirken bu kadar bekler.'],
    ['good_pass_if_waits', 'İyi insan geçmezse robot geçsin', 'bool', null, null, null, '', 'Açıksa bekleme dolduğunda kişi hâlâ geçmediyse robot yavaşça geçer.'],
    ['bad_stop_s', 'Kötü insanda kısa duruş', 'number', 0.0, 8.0, 0.1, 's', 'Kötü insanın yanından geçmeden önce durur: en az "En kısa duruş" kadar, bu değer daha uzunsa bu kadar.'],
    ['led_enabled', 'Robottaki LED selektör', 'bool', null, null, null, '', "Kapalıysa robotun LED'leri yanmaz; yalnızca sayfadaki önizleme yanar."],
    ['red_flash_hz', 'Kırmızı yanıp sönme hızı', 'number', 1.0, 10.0, 0.5, 'Hz', 'Kırmızı selektörün saniyede yanıp sönme sayısı.'],
    ['blue_flash_hz', 'Mavi yanıp sönme hızı', 'number', 1.0, 10.0, 0.5, 'Hz', 'Mavi selektörün saniyede yanıp sönme sayısı.'],
    ['display_hold_s', 'Ekran animasyonu ek süresi', 'number', 0, 10, 0.5, 's', 'Kişi İyi ya da Kötü belirlendikten sonra robot ekranındaki animasyon, karşılaşma bitince bu kadar daha sürer.'],
  ]],
];

const mPhase = document.getElementById('mPhase');
const mLedDots = Array.from(document.querySelectorAll('#mLedDots .led-dot'));
const mLedText = document.getElementById('mLedText');
const mLedTopic = document.getElementById('mLedTopic');
const mMsg = document.getElementById('mMsg');
const mPeople = document.getElementById('mPeople');
const mLog = document.getElementById('mLog');
const mPeopleMsg = document.getElementById('mPeopleMsg');
const mTestMsg = document.getElementById('mTestMsg');
const mCfgMsg = document.getElementById('mCfgMsg');
const mCfgForm = document.getElementById('mCfgForm');
const mSimCode = document.getElementById('mSimCode');
const btnMPause = document.getElementById('btn-m-pause');
const btnMHri = document.getElementById('btn-m-hri');
const btnMAuto = document.getElementById('btn-m-auto');

let missionData = null, missionLoaded = false, missionLoading = false, missionSeenN = null, missionCfgDirty = false;
const LED_LABELS = {
  off: 'LED Kapalı',
  red_flash: 'KIRMIZI SELEKTÖR',
  blue_flash: 'MAVİ SELEKTÖR',
  red_solid: 'SABİT KIRMIZI',
  blue_solid: 'SABİT MAVİ',
};

// A value with as many decimals as its step: 0.30, 2.0, 5.
function cfgFmt(inp, v) {
  const st = String(inp.step || '1');
  const dec = st.includes('.') ? st.split('.')[1].length : 0;
  return Number(v).toFixed(dec);
}
function cfgChanged(box) {
  box.classList.add('changed');
  missionCfgDirty = true;
  document.getElementById('mCfgState').textContent = 'Kaydedilmedi';
}
function buildMissionConfigForm() {
  const frag = document.createDocumentFragment();
  for (const [title, icon, intro, fields] of CFG_GROUPS) {
    const card = document.createElement('div');
    card.className = 'controls-card';
    const head = document.createElement('div');
    head.className = 'card-head';
    const h = document.createElement('h2');
    h.className = 'card-title';
    h.innerHTML = '<svg class="ico" aria-hidden="true"><use href="#' + icon + '"/></svg>';
    h.append(title);
    head.appendChild(h);
    const p = document.createElement('div');
    p.className = 'hints';
    p.textContent = intro;
    const grid = document.createElement('div');
    grid.className = 'cfg-grid';
    for (const [key, label, kind, lo, hi, step, unit, help] of fields) {
      const box = document.createElement('div');
      box.className = 'cfg-field';
      const lbl = document.createElement('label');
      lbl.className = 'cfg-name';
      lbl.htmlFor = 'cfg-' + key;
      lbl.textContent = label;
      const inp = document.createElement('input');
      inp.id = 'cfg-' + key;
      inp.dataset.cfg = key;
      inp.dataset.kind = kind;
      const hint = document.createElement('div');
      hint.className = 'cfg-help';
      hint.id = 'cfg-help-' + key;
      hint.textContent = help;
      inp.setAttribute('aria-describedby', hint.id);
      if (kind === 'bool') {
        inp.type = 'checkbox';
        const top = document.createElement('div');
        top.className = 'cfg-check';
        top.append(lbl, inp);
        box.append(top, hint);
      } else {
        inp.type = 'number';
        inp.min = String(lo);
        inp.max = String(hi);
        inp.step = String(step);
        inp.inputMode = 'decimal';
        const range = document.createElement('span');
        range.textContent = lo + '–' + hi + (unit ? ' ' + unit : '');
        lbl.appendChild(range);
        box.append(lbl, inp, hint);
      }
      inp.addEventListener('input', () => cfgChanged(box));
      grid.appendChild(box);
    }
    card.append(head, p, grid);
    frag.appendChild(card);
  }
  mCfgForm.replaceChildren(frag);
}
buildMissionConfigForm();

function fillMissionConfigForm(cfg) {
  if (!cfg) return;
  missionCfg = cfg;
  for (const inp of mCfgForm.querySelectorAll('[data-cfg]')) {
    const k = inp.dataset.cfg;
    if (!(k in cfg)) continue;
    if (inp.dataset.kind === 'bool') inp.checked = !!cfg[k];
    else inp.value = cfgFmt(inp, cfg[k]);
  }
  const engIn = document.getElementById('cfg-engage_m');  // shows the distance the robot uses, never less
  if (engIn) {
    engIn.min = String(engageFloor());
    engIn.value = cfgFmt(engIn, engageUsed());
    const rng = engIn.closest('.cfg-field').querySelector('.cfg-name span');
    if (rng) rng.textContent = engageFloor() + '–' + engIn.max + ' m';
  }
  for (const box of mCfgForm.querySelectorAll('.cfg-field.changed')) box.classList.remove('changed');
  btnMAuto.classList.toggle('active', !!cfg.auto_enroll);
  btnMAuto.setAttribute('aria-pressed', cfg.auto_enroll ? 'true' : 'false');
  if (typeof fillPlanFromConfig === 'function') fillPlanFromConfig(cfg);
  missionCfgDirty = false;
  document.getElementById('mCfgState').textContent = 'Kayıtlı';
  document.getElementById('btn-m-cfg-save').disabled = false;  // never save an empty form
}

function readMissionConfigForm() {
  const out = {};
  for (const inp of mCfgForm.querySelectorAll('[data-cfg]')) {
    const k = inp.dataset.cfg;
    if (inp.dataset.kind === 'bool') out[k] = !!inp.checked;
    else if (inp.dataset.kind === 'int') out[k] = parseInt(inp.value, 10);
    else out[k] = parseFloat(inp.value);
  }
  return out;
}

function renderMissionLed(led) {
  if (!led) return;
  const cls = led.lit ? (led.color === 'red' ? 'red' : led.color === 'blue' ? 'blue' : '') : '';
  for (const d of mLedDots) d.className = 'led-dot' + (cls ? ' ' + cls : '');
  const base = LED_LABELS[led.mode] || led.mode;
  mLedText.textContent = led.hz ? base + ' (' + led.hz + ' Hz)' : base;
  mLedTopic.textContent = led.available
    ? 'ROS abone: ' + led.subscribers + (led.subscribers === 0 ? ' (önizleme)' : '')
    : 'Önizleme modu';
}

function missionPersonTag(p) {
  if (p.label === 'good') return ['İyi İnsan', 'tag-good'];
  if (p.label === 'bad') return ['Kötü İnsan', 'tag-bad'];
  return ['YENİ · veri az (' + (p.window_count || p.scores.length) + '/' + (p.min_encounters || 3) + ')', 'tag-new'];
}

function renderMissionPeople(d) {
  const hri = (d && d.hri) || {};
  const people = hri.people || [];
  document.getElementById('mPeopleCount').textContent = people.length + ' kişi';
  const prevSel = mSimCode.value || 'Sim-1';
  const codes = ['Sim-1'];
  for (const p of people) if (!codes.includes(p.code)) codes.push(p.code);
  mSimCode.replaceChildren(...codes.map((c) => {
    const o = document.createElement('option');
    o.value = c;
    o.textContent = c;
    return o;
  }));
  mSimCode.value = codes.includes(prevSel) ? prevSel : 'Sim-1';

  mPeople.replaceChildren(...people.map((p) => {
    const row = document.createElement('div');
    row.className = 'hri-person';
    const dot = document.createElement('span');
    dot.className = 'dot';
    dot.style.background = personColor(p.code);
    const name = document.createElement('strong');
    name.textContent = p.code;
    const [tagText, tagCls] = missionPersonTag(p);
    const tag = document.createElement('span');
    tag.className = 'badge ' + tagCls;
    tag.style.padding = '2px 8px';
    tag.textContent = tagText;
    const score = document.createElement('span');
    score.className = 'hri-score ' + tagCls;
    score.textContent = p.score === null
      ? 'Puan yok'
      : (p.yielded !== undefined ? p.yielded : Math.round(p.total)) + '/' + p.window_count + ' yol verdi · ort ' + Number(p.score).toFixed(2);
    const slots = document.createElement('span');
    slots.className = 'hri-slots';
    const win = p.window || 5;
    const shown = p.scores.length < win ? p.scores.concat([null]) : p.scores;
    shown.forEach((v, k) => {
      const b = document.createElement('button');
      b.className = 'btn' + (v === null ? ' empty' : v > 0 ? ' tag-good' : ' tag-bad');
      b.textContent = fmtHriVal(v);
      b.title = v === null ? 'Puan ekle' : 'Karşılaşma ' + (k + 1) + ': ' + (v > 0 ? 'yol verdi (+1)' : 'yol vermedi (0)');
      b.addEventListener('click', () => missionSetScore(p.code, k, nextHriScore(v)));
      slots.appendChild(b);
    });
    const rst = document.createElement('button');
    rst.className = 'btn';
    rst.style.minHeight = '34px';
    rst.style.padding = '0 10px';
    rst.textContent = 'Sıfırla';
    rst.addEventListener('click', () => missionResetPerson(p.code));
    const del = document.createElement('button');
    del.className = 'btn';
    del.style.minHeight = '34px';
    del.style.padding = '0 10px';
    del.textContent = 'Sil';
    del.addEventListener('click', () => missionDeletePerson(p.code));
    slots.append(rst, del);
    row.append(dot, name, tag, score, slots);
    return row;
  }));

  const log = hri.log || [];
  mLog.style.display = log.length ? '' : 'none';
  mLog.replaceChildren(...log.map((e) => {
    const li = document.createElement('li');
    const ledTxt = e.led_signal === 'red_flash' ? ' · Kırmızı Selektör'
      : e.led_signal === 'blue_flash' ? ' · Mavi Selektör' : '';
    const lblTxt = e.label_after === 'good' ? ' (İyi)' : e.label_after === 'bad' ? ' (Kötü)' : '';
    li.textContent = e.time.slice(11) + ' ' + e.person + ' · ' + e.person_did
      + (e.encounter_score === null || e.encounter_score === undefined ? '' : ' · ' + fmtHriVal(e.encounter_score))
      + (e.score_after === null || e.score_after === undefined ? '' : ' → ort ' + Number(e.score_after).toFixed(2) + lblTxt)
      + ledTxt;
    return li;
  }));
}

function renderMission(d) {
  if (!d) return;
  missionData = d;
  if (d.hri) missionSeenN = d.hri.n;
  if (d.config && !missionCfgDirty) fillMissionConfigForm(d.config);
  if (d.led) renderMissionLed(d.led);
  if (d.hri) renderHri(d.hri);
  renderMissionPeople(d);
}

async function loadMission() {
  if (missionLoading) return;
  missionLoading = true;
  try {
    const res = await (await fetch('/mission/status')).json();
    if (res.ok) {
      missionLoaded = true;
      renderMission(res);
    }
  } catch (_) {}
  finally { missionLoading = false; }
}

function renderMissionFromStatus(s) {
  const h = s.hri || {};
  const active = !!(s.route && RUN_STATES.includes(s.route.state));
  const st = s.route ? s.route.state : 'idle';
  planActive = active;
  updatePlanStart();
  btnMPause.disabled = !active;
  btnMPause.textContent = st === 'paused' ? 'Otonoma Al' : 'Elle Devral';
  btnMHri.disabled = !h || h.enabled === undefined;
  btnMHri.classList.toggle('active', !!h.enabled);
  btnMHri.setAttribute('aria-pressed', h.enabled ? 'true' : 'false');
  if (planHri !== !!h.enabled) { planHri = !!h.enabled; drawPlan(); }

  mPhase.textContent = !h.enabled ? 'İNSAN TESPİTİ KAPALI'
    : (h.phase_label || (s.route && s.route.state === 'running' ? 'DÜZ YÜRÜYOR' : 'HAZIR'));
  const en = s.enroll || {};
  let personTxt = h.person || '--';
  if (en.active && !h.person) personTxt = 'Kayıt (' + (en.samples || 0) + '/' + (en.needed || 5) + ')';
  document.getElementById('mPerson').textContent = personTxt;
  const distM = h.distance_m !== null && h.distance_m !== undefined ? Number(h.distance_m).toFixed(2) + ' m'
    : (s.tof_m !== null && s.tof_m !== undefined ? (s.tof_m * 100).toFixed(0) + ' cm' : '--');
  document.getElementById('mDist').textContent = distM;
  let scoreTxt = '--';
  if (h.person && missionData && missionData.hri && missionData.hri.people) {
    const found = missionData.hri.people.find((p) => p.code === h.person);
    if (found) {
      scoreTxt = (found.window_count || found.scores.length) + '/' + (found.min_encounters || 3)
        + (found.score !== null ? ' · ort ' + Number(found.score).toFixed(2) : '');
    }
  }
  document.getElementById('mScore').textContent = scoreTxt;
  document.getElementById('mTravel').textContent = s.odom && s.odom.ok ? Number(s.odom.distance).toFixed(2) + ' m' : '--';
  if (s.led) renderMissionLed(s.led);
  if (s.route && s.route.state === 'error' && s.route.message) { mMsg.textContent = s.route.message; mMsg.classList.add('err'); }
  if (h.encounter && h.encounter.demo) mPhase.textContent = 'TEST · ' + (h.encounter.person || 'AKIŞ');
  for (const f of [() => renderMissionFlow(s, h), () => handleMissionEvents(h), () => renderOperator(s), () => renderAuto(s),
                   () => handleVoice(h), () => renderProbe(s.probe)]) {
    try { f(); } catch (err) { console.error('mission render', err); }
  }
  if (MISSION_TABS.includes(currentTab) && (!missionLoaded || (h.n !== undefined && h.n !== missionSeenN))) loadMission();
}

function renderMissionDisconnected() {
  mPhase.textContent = 'BAĞLANTI YOK';
  mLedText.textContent = '--';
  mNow.dataset.level = 'bad';
  mNowTitle.textContent = 'Robota bağlantı yok';
  mNowText.textContent = 'Sayfa robottan cevap alamıyor. Kabloyu / Wi-Fi bağlantısını kontrol edin; çalışan görev kendiliğinden durur.';
  if (auOpen) {
    auCmd.dataset.cmd = 'stop';
    auWord.textContent = 'BAĞLANTI YOK';
    auTitle.textContent = 'Robota bağlantı yok';
    auText.textContent = 'Komutlar gitmiyor. Sayfa cevap vermeyince robot çalışan görevi kendiliğinden duraklatır.';
  }
  if (opOpen) {
    opCmd.dataset.cmd = 'stop';
    opCmdWord.textContent = 'DUR';
    opCmdTitle.textContent = 'Robota bağlantı yok';
    opCmdText.textContent = 'Komutlar gelmiyor: robotu durdur, kabloyu / Wi-Fi bağlantısını kontrol et.';
    opLed.hidden = true;
  }
}

// ---- Live flow: one encounter as 7 steps, plus notifications (feed + toasts) ----
const mNow = document.getElementById('mNow');
const mNowTitle = document.getElementById('mNowTitle');
const mNowText = document.getElementById('mNowText');
const mSteps = document.getElementById('mSteps');
const mProgText = document.getElementById('mProgText');
const mProgCount = document.getElementById('mProgCount');
const mProgFill = document.getElementById('mProgFill');
const mFeed = document.getElementById('mFeed');
const mFeedEmpty = document.getElementById('mFeedEmpty');
const mFeedCount = document.getElementById('mFeedCount');
const mToasts = document.getElementById('mToasts');
const btnMToast = document.getElementById('btn-m-toast');

const STEPS = [
  ['detected', 'İnsan tespit edildi'],
  ['stopped', 'Robot durdu'],
  ['identified', 'Kimlik'],
  ['analyzed', 'Analiz: İyi / Kötü'],
  ['decided', 'Karar'],
  ['continued', 'Robot yola devam ediyor'],
  ['done', 'Sonuç kaydı'],
];
const VERDICTS = {
  good: ['İYİ İNSAN', 'tag-good', 'good'],
  bad: ['KÖTÜ İNSAN', 'tag-bad', 'bad'],
  unknown: ['YENİ · veri az', 'tag-new', ''],
};
let missionEvSeen = null, missionFeedItems = [], missionToastsOn = true, missionFlowKey = '';
try { missionToastsOn = localStorage.getItem('missionToasts') !== 'off'; } catch (_) {}

function cfgNum(key, dflt) {
  return missionCfg && missionCfg[key] !== undefined ? Number(missionCfg[key]) : dflt;
}
// the robot notices a face at least 0.5 m beyond the identify distance (encounter.ENGAGE_OVER_ID_M)
function engageFloor() { return Math.max(1.5, cfgNum('identify_m', 1.0) + 0.5); }
function engageUsed() { return Math.max(cfgNum('engage_m', 2.0), engageFloor()); }
function scoreTone(v) {  // one encounter: +1 yielded = good, 0 did not yield = bad
  if (v === null || v === undefined) return '';
  return v > 0 ? 'good' : 'bad';
}
function miniSlots(scores, win) {
  const box = document.createElement('span');
  box.className = 'm-mini';
  const n = Math.max(win || 5, (scores || []).length);
  for (let k = 0; k < n; k++) {
    const v = scores && k < scores.length ? scores[k] : null;
    const sp = document.createElement('span');
    const t = scoreTone(v);
    sp.className = v === null ? 'empty' : (t === 'good' ? 'tag-good' : 'tag-bad');
    sp.textContent = v === null ? '·' : fmtHriVal(v);
    box.appendChild(sp);
  }
  return box;
}
function yieldCount(h) {
  if (h.yielded !== undefined && h.yielded !== null) return h.yielded;
  return (h.scores || []).filter((v) => v > 0).length;
}
function histText(hist) {
  if (!hist) return 'Geçmiş yok (kişi tanınmadı).';
  const yes = yieldCount(hist);
  return 'Son ' + hist.window_count + '/' + hist.min_encounters + ' karşılaşma · ' + yes + ' yol verdi, '
    + (hist.window_count - yes) + ' yol vermedi';
}

function missionStepModel(e, s) {
  const st = (e && e.stages) || {};
  const live = !!(e && !e.done);
  const en = (s && s.enroll) || {};
  const name = (e && e.person) || 'Kişi';
  const has = (k) => {
    if (!e || st[k] === undefined) return false;
    if (k === 'decided' && e.decision === 'observe') return st.result !== undefined || !!e.done;
    return true;
  };
  let activeGiven = false;
  return STEPS.map(([key, title]) => {
    let state = 'todo', tone = '', detail = '', extra = null;
    if (has(key)) state = 'done';
    else if (live && !activeGiven) { state = 'active'; activeGiven = true; }
    else if (e && e.done) state = 'skip';
    const time = st[key] !== undefined && state === 'done' ? '+' + Number(st[key]).toFixed(1) + ' s' : '';
    if (key === 'detected') {
      detail = e ? (e.person ? e.person + ' · ' : '') + 'ilk görüldüğünde ~' + Number(e.d0).toFixed(1) + ' m önde'
        : 'Kamera yolun üzerinde ' + engageUsed().toFixed(1) + ' m içinde bir yüz görünce başlar.';
    } else if (key === 'stopped') {
      detail = e ? 'Tekerlekler durduruldu; robot karar vermeden önce her zaman durur.' : 'Robot önce durur, sonra karar verir.';
    } else if (key === 'identified') {
      if (state === 'active') detail = en.active ? 'Yeni kişi kaydediliyor (' + (en.samples || 0) + '/' + (en.needed || 5) + ' örnek)...' : 'Yüz tanınıyor...';
      else if (state === 'done') detail = e.id_how === 'enrolled' ? name + ' · yeni kişi, otomatik kaydedildi'
        : e.id_how === 'unknown' ? 'Tanınamadı · bu karşılaşma puanlanmaz' : name + ' · kayıtlı kişi';
      else detail = 'Galerideki kişilerden biri mi, yoksa yeni biri mi?';
    } else if (key === 'analyzed') {
      if (state === 'done') {
        const v = VERDICTS[e.verdict] || VERDICTS.unknown;
        tone = v[2];
        extra = document.createElement('span');
        extra.className = 'm-verdict ' + v[1];
        extra.textContent = v[0];
        detail = histText(e.hist);
      } else {
        detail = 'Son karşılaşmaların ortalaması ' + cfgNum('good_min', 0.5).toFixed(2) + ' ve üstüyse İyi, altıysa Kötü. '
          + cfgNum('min_encounters', 3) + ' karşılaşma dolmadıysa YENİ · veri az: robot gözleyip puanlar.';
      }
    } else if (key === 'decided') {
      const dec = e && e.decision;
      if (dec === 'yield_blue') { tone = 'good'; detail = 'Yol veriyor · mavi selektör yanıyor, kişinin geçmesi bekleniyor.'; }
      else if (dec === 'go_red') { tone = 'bad'; detail = 'Yol vermiyor · kırmızı selektörle geçiyor (ön ToF güvenlik kilidi açık).'; }
      else if (dec === 'observe' && e.result_text) { tone = scoreTone(e.score); detail = 'Gözlem sonucu: ' + e.result_text; }
      else if (dec === 'observe' && e.pending_text) detail = e.pending_text;
      else if (dec === 'observe') detail = 'Gözleniyor: ' + name + ' yol verecek mi? (durup bekler / kenara çekilirse +1 · önce o geçerse 0)';
      else detail = 'İyi → yol ver (mavi) · Kötü → geç (kırmızı) · Yeni (veri az) → gözle ve puanla.';
    } else if (key === 'continued') {
      if (state === 'done') { tone = 'good'; detail = e.continue_text || 'Robot yoluna devam ediyor.'; }
      else if (state === 'active') detail = e.decision === 'yield_blue' || (e.result_text && e.decision === 'observe')
        ? 'Robot bekliyor: kişi geçince "Tamam, devam ediyorum" bildirimi gelir.' : 'Karar bekleniyor...';
      else detail = 'Yol açılınca robot "Tamam, devam ediyorum" bildirimi verir.';
    } else if (key === 'done') {
      if (state === 'done') {
        if (e.cancelled) detail = 'İptal edildi (görev durdu) · puanlanmadı.';
        else if (e.demo) detail = 'Canlı akış testi · puan kaydedilmedi.';
        else if (e.after && e.score !== null && e.score !== undefined) {
          const a = e.after;
          const lbl = a.label === 'good' ? 'İYİ' : a.label === 'bad' ? 'KÖTÜ' : 'YENİ · veri az';
          tone = a.label === 'good' ? 'good' : a.label === 'bad' ? 'bad' : '';
          const yes = yieldCount(a);
          detail = 'Bu karşılaşma ' + (e.score > 0 ? '+1 yol verdi' : '0 yol vermedi') + ' · son ' + a.window_count + '/'
            + a.min_encounters + ': ' + yes + ' yol verdi, ' + (a.window_count - yes) + ' yol vermedi → ' + lbl;
          extra = miniSlots(a.scores, a.min_encounters);
        } else if (e.verdict === 'good' || e.verdict === 'bad') detail = 'Etiket zaten belli; ayar gereği puan değişmedi.';
        else detail = 'Bu karşılaşma puanlanmadı.';
      } else detail = 'Karşılaşma bitince puan deftere yazılır.';
    }
    if (key === 'analyzed' && state === 'done' && e.hist && e.hist.window_count) {
      const box = document.createElement('span');
      box.append(miniSlots(e.hist.scores, e.hist.min_encounters));
      extra = [extra, box];
    }
    return { key, title, state, tone, detail, extra, time };
  });
}

function renderMissionFlow(s, h) {
  const live = h.encounter || null;
  const e = live || h.last_encounter || null;
  const model = missionStepModel(e, s);
  const key = JSON.stringify([e ? Object.assign({}, e, { elapsed: 0, distance_m: 0 }) : null,
    (s.enroll || {}).samples, (s.enroll || {}).active, missionCfg]);
  if (key !== missionFlowKey) {
    missionFlowKey = key;
    mSteps.replaceChildren(...model.map((m, i) => {
      const li = document.createElement('li');
      li.className = 'm-step ' + m.state + (m.tone ? ' tone-' + m.tone : '');
      if (m.state === 'active') li.setAttribute('aria-current', 'step');
      const ico = document.createElement('span');
      ico.className = 'm-step-ico';
      if (m.state === 'done') ico.innerHTML = '<svg class="ico" aria-hidden="true"><use href="#' + (m.tone === 'bad' ? 'i-bang' : 'i-check') + '"/></svg>';
      else ico.textContent = String(i + 1);
      const t = document.createElement('span');
      t.className = 'm-step-title';
      t.textContent = (i + 1) + '. ' + m.title;
      const tm = document.createElement('span');
      tm.className = 'm-step-time';
      tm.textContent = m.state === 'active' ? 'şimdi' : m.time;
      const d = document.createElement('span');
      d.className = 'm-step-detail';
      const dt = document.createElement('span');
      dt.textContent = m.detail;
      d.appendChild(dt);
      for (const x of [].concat(m.extra || [])) if (x) d.appendChild(x);
      li.append(ico, t, tm, d);
      return li;
    }));
  }
  const doneN = model.filter((m) => m.state === 'done').length;
  const total = STEPS.length;
  const pct = e ? (e.done ? 100 : Math.round(100 * doneN / total)) : 0;
  mProgFill.style.width = pct + '%';
  mProgFill.parentElement.classList.toggle('complete', !!(e && e.done));
  mProgCount.textContent = e ? (e.done ? 'bitti' : 'Adım ' + Math.min(doneN + 1, total) + '/' + total) : '0/' + total;
  mProgText.textContent = !e ? 'Henüz karşılaşma yok'
    : (live ? (e.demo ? 'TEST · ' : 'Şu anki karşılaşma: ') + (e.person || 'tanınıyor...')
      : 'Son karşılaşma: ' + (e.person || 'bilinmeyen') + (e.demo ? ' (test)' : '') + ' · bitti');

  // the banner: what the robot is doing right now, in one sentence
  const evs = h.events || [];
  const lastEv = evs.length ? evs[evs.length - 1] : null;
  const st = s.route ? s.route.state : 'idle';
  let level = 'idle', title, text;
  if (!h.enabled && !(live && live.demo)) {
    title = 'İnsan tespiti kapalı';
    text = 'İnsan tespiti kapalıyken robot insanlar için durmaz. Otonom Sürüş kartındaki "İnsan Tespiti" düğmesiyle açın.';
  } else if (live && lastEv) {
    level = lastEv.level; title = lastEv.title; text = lastEv.text;
  } else if (st === 'running' || st === 'waiting') {
    level = 'info';
    title = 'Robot yolda · önünü izliyor';
    text = 'Önüne biri çıkınca durur; adımlar aşağıda tek tek ilerler.';
  } else if (st === 'paused') {
    level = 'warn';
    title = 'Görev duraklatıldı';
    text = (s.route && s.route.message) || 'Otonoma Al ile kaldığı yerden devam eder.';
  } else {
    title = 'Robot hazır';
    text = 'Planı ayarlayıp Otonom Sürüşü Başlat\'a basın. Adımları robotu hareket ettirmeden denemek için: Test sekmesi, 1. adım.';
  }
  mNow.dataset.level = level;
  mNowTitle.textContent = title;
  mNowText.textContent = text || '';
}

function missionEventNode(ev, tag) {
  const el = document.createElement(tag);
  el.className = (tag === 'div' ? 'm-toast ' : '') + 'lvl-' + ev.level;
  const b = document.createElement('strong');
  b.textContent = ev.title;
  const tm = document.createElement('time');
  tm.textContent = ev.time || '';
  el.append(b, tm);
  if (ev.text) {
    const p = document.createElement('span');
    p.className = 'm-ev-text';
    p.textContent = ev.text;
    el.appendChild(p);
  }
  return el;
}
function renderMissionFeed() {
  mFeed.replaceChildren(...missionFeedItems.slice().reverse().map((ev) => missionEventNode(ev, 'li')));
  mFeedCount.textContent = missionFeedItems.length + ' bildirim';
  mFeedEmpty.style.display = missionFeedItems.length ? 'none' : '';
}
function showMissionToast(ev) {
  if (!missionToastsOn) return;
  const t = missionEventNode(ev, 'div');
  t.title = 'Kapatmak için dokunun';
  t.setAttribute('role', 'button');
  t.tabIndex = 0;
  t.addEventListener('click', () => t.remove());
  t.addEventListener('keydown', (k) => { if (k.key === 'Enter' || k.key === 'Escape') { k.preventDefault(); k.stopPropagation(); t.remove(); } });
  mToasts.appendChild(t);
  const maxToasts = window.matchMedia('(max-width: 640px)').matches ? 2 : (opOpen ? 3 : 4);
  while (mToasts.children.length > maxToasts) mToasts.firstElementChild.remove();
  setTimeout(() => t.remove(), (ev.kind === 'detect' || ev.kind === 'pause' || ev.kind === 'done') ? 9000 : 6000);
  if (ev.kind === 'detect' && navigator.vibrate) { try { navigator.vibrate(200); } catch (_) {} }
}
function handleMissionEvents(h) {
  const evs = h.events || [];
  const seq = h.ev_seq || 0;
  if (missionEvSeen === null || seq < missionEvSeen) {  // first status, or the server restarted: no replay as toasts
    missionEvSeen = seq;
    missionFeedItems = evs.slice();
    renderMissionFeed();
    return;
  }
  const fresh = evs.filter((ev) => ev.id > missionEvSeen);
  if (!fresh.length) return;
  for (const ev of fresh) { missionFeedItems.push(ev); showMissionToast(ev); }
  missionFeedItems = missionFeedItems.slice(-60);
  missionEvSeen = seq;
  renderMissionFeed();
}
function renderToastButton() {
  btnMToast.setAttribute('aria-pressed', missionToastsOn ? 'true' : 'false');
  btnMToast.classList.toggle('active', missionToastsOn);
}
btnMToast.addEventListener('click', () => {
  missionToastsOn = !missionToastsOn;
  try { localStorage.setItem('missionToasts', missionToastsOn ? 'on' : 'off'); } catch (_) {}
  if (!missionToastsOn) mToasts.replaceChildren();
  renderToastButton();
});
renderToastButton();
document.getElementById('btn-m-feed-clear').addEventListener('click', () => {
  missionFeedItems = [];
  renderMissionFeed();
});
for (const b of document.querySelectorAll('#mWalkRow [data-walk]')) {
  b.addEventListener('click', async () => {
    const res = await missionPost('/mission/walkthrough', { kind: b.dataset.walk }, mTestMsg, 'Test başlatılamadı');
    if (res) {
      mTestMsg.textContent = 'Canlı akış testi başladı (~8 s): adımları "Canlı Görev Akışı" kartında, bildirimleri köşede izleyin. Tekerlekler hareket etmez, puan kaydedilmez.';
      showTab('mission');
      document.getElementById('missionFlowCard').scrollIntoView({ behavior: 'smooth', block: 'start' });
    }
  });
}
renderMissionFlow({}, { enabled: true });
renderMissionFeed();

// ---- Operator mode card: the forward lock ----
const btnOpLock = document.getElementById('btn-m-op-lock');
let opLock = true;
try { opLock = localStorage.getItem('opLock') !== 'off'; } catch (_) {}
function renderOpLock() {
  btnOpLock.classList.toggle('active', opLock);
  btnOpLock.setAttribute('aria-pressed', opLock ? 'true' : 'false');
  document.getElementById('opLock').textContent = 'Kilit: ' + (opLock ? 'açık' : 'kapalı');
}
btnOpLock.addEventListener('click', async () => {
  const want = !opLock;
  if (opOpen && !(await missionPost('/mission/operator_lock', { lock_forward: want }, mMsg, 'Kilit değiştirilemedi'))) return;
  opLock = want;
  try { localStorage.setItem('opLock', opLock ? 'on' : 'off'); } catch (_) {}
  renderOpLock();
});
renderOpLock();

// ---- Operator overlay: camera full screen, the command on top, drive + selector controls below ----
const opOverlay = document.getElementById('opOverlay');
const opCam = document.getElementById('opCam');
const opCmd = document.getElementById('opCmd');
const opCmdWord = document.getElementById('opCmdWord');
const opCmdTitle = document.getElementById('opCmdTitle');
const opCmdText = document.getElementById('opCmdText');
const opLed = document.getElementById('opLed');
const opSteps = document.getElementById('opSteps');
const OP_STEP_SHORT = ['Tespit', 'Dur', 'Kimlik', 'Analiz', 'Karar', 'Devam', 'Kayıt'];
let opOpen = false, opSeenActive = false, opBlockedUntil = 0;

async function openOperator() {
  if (auOpen) return;
  voiceUnlock();
  const res = await missionPost('/mission/operator', { on: true, lock_forward: opLock }, mMsg, 'Operatör modu başlatılamadı');
  if (!res) return;
  opOpen = true;
  overlayOn = true;
  opSeenActive = false;
  opOverlay.hidden = false;
  document.body.classList.add('op-open');
  document.querySelector('.app').inert = true;  // aria-modal: Tab stays inside the overlay
  mToasts.replaceChildren();
  opOverlay.appendChild(mToasts);  // fullscreen shows only the overlay: the notifications go inside it
  opCam.appendChild(camBox);
  document.getElementById('btn-op-stop').focus();
  if (!camImg.src || !camImg.src.includes('/stream')) openStream();
  if (opOverlay.requestFullscreen) { try { await opOverlay.requestFullscreen(); } catch (_) {} }
  renderOpLock();
  mMsg.textContent = 'Operatör modu açık.';
  mMsg.classList.remove('err');
}
async function closeOperator(reason) {
  if (!opOpen) return;
  opOpen = false;
  overlayOn = false;
  stopNow();
  opOverlay.hidden = true;
  document.body.classList.remove('op-open');
  document.querySelector('.app').inert = false;
  opOverlay.after(mToasts);
  document.getElementById('btn-m-op-start').focus();
  if (CAMERA_TABS.includes(currentTab)) camSlot(currentTab).prepend(camBox);
  if (document.fullscreenElement && document.exitFullscreen) { try { await document.exitFullscreen(); } catch (_) {} }
  if (await missionPost('/mission/operator', { on: false }, mMsg, 'Operatör modu kapatılamadı')) {
    mMsg.textContent = reason || 'Operatör modu kapatıldı.';
  }
}
document.getElementById('btn-m-op-start').addEventListener('click', openOperator);
document.getElementById('btn-op-exit').addEventListener('click', () => closeOperator());
document.getElementById('btn-op-stop').addEventListener('click', stopNow);
document.addEventListener('fullscreenchange', () => {
  if (opOpen && !document.fullscreenElement) closeOperator('Tam ekrandan çıkıldı: operatör modu kapatıldı.');
});
async function opFlash(mode) {
  const box = document.createElement('div');
  const res = await missionPost('/mission/led', { mode, duration: mode === 'off' ? 0 : 5 }, box, 'Selektör komutu robota ulaşmadı');
  if (!res) onCmdBlocked(box.textContent || 'Selektör komutu robota ulaşmadı.');
}
document.getElementById('btn-op-red').addEventListener('click', () => opFlash('red_flash'));
document.getElementById('btn-op-blue').addEventListener('click', () => opFlash('blue_flash'));
document.getElementById('btn-op-led-off').addEventListener('click', () => opFlash('off'));
window.addEventListener('keydown', (e) => {
  if (!opOpen || isTyping(e) || e.repeat) return;
  if (e.code === 'KeyR') { e.preventDefault(); opFlash('red_flash'); }
  else if (e.code === 'KeyB') { e.preventDefault(); opFlash('blue_flash'); }
  else if (e.code === 'KeyL') { e.preventDefault(); opFlash('off'); }
  else if (e.code === 'Escape') { e.preventDefault(); closeOperator(); }
});
for (const b of document.querySelectorAll('[data-opdir]')) {
  const d = b.dataset.opdir;
  const start = (e) => { e.preventDefault(); heldPads.add(d); refreshDirs(); syncDrive('pd'); };
  const end = (e) => { e.preventDefault(); if (heldPads.delete(d)) { refreshDirs(); syncDrive('pu'); } };
  b.addEventListener('pointerdown', start);
  b.addEventListener('pointerup', end);
  b.addEventListener('pointerleave', end);
  b.addEventListener('pointercancel', end);
}
function onCmdBlocked(text) {
  opBlockedUntil = Date.now() + 1500;
  document.getElementById('opBlocked').textContent = text;
}

function renderOperator(s) {
  const o = s.operator;
  if (!opOpen) return;
  if (o && o.active) opSeenActive = true;
  if (o && !o.active && opSeenActive) { closeOperator(o.text || 'Operatör modu kapandı.'); return; }
  if (!o) return;
  const cmd = o.active ? o.cmd : 'off';
  opCmd.dataset.cmd = cmd;
  opCmdWord.textContent = o.active ? o.cmd_text : '...';
  opCmdTitle.textContent = o.title || '';
  opCmdText.textContent = o.text || '';
  const led = s.led || {};
  if (o.need_led) {
    const done = led.mode === o.need_led;
    const red = o.need_led === 'red_flash';
    opLed.hidden = false;
    opLed.className = 'op-led ' + (done ? 'done' : red ? 'need-red' : 'need-blue');
    opLed.textContent = done ? '✓ ' + (red ? 'Kırmızı' : 'Mavi') + ' selektör yanıyor'
      : (red ? 'Kırmızı selektör at → R' : 'Mavi selektör at → B');
  } else if (led.mode && led.mode !== 'off') {
    opLed.hidden = false;
    opLed.className = 'op-led done';
    opLed.textContent = 'LED: ' + (LED_LABELS[led.mode] || led.mode) + ' (L ile kapat)';
  } else {
    opLed.hidden = true;
  }
  const h = s.hri || {};
  const model = missionStepModel(h.encounter || null, s);
  opSteps.replaceChildren(...model.map((m, i) => {
    const li = document.createElement('li');
    li.className = m.state + (m.tone ? ' tone-' + m.tone : '');
    li.textContent = (i + 1) + ' ' + OP_STEP_SHORT[i];
    li.title = m.title + ': ' + m.detail;
    return li;
  }));
  document.getElementById('opPerson').textContent = 'Kişi: ' + ((h.encounter && h.encounter.person) || o.person || '--');
  const dm = h.encounter && h.encounter.distance_m;
  document.getElementById('opDist').textContent = 'Mesafe: ' + (dm !== null && dm !== undefined ? Number(dm).toFixed(2) + ' m'
    : (s.tof_m !== null && s.tof_m !== undefined ? (s.tof_m * 100).toFixed(0) + ' cm (ToF)' : '--'));
  document.getElementById('opSpeed').textContent = 'Hız: ' + speed.toFixed(2);
  if (Date.now() > opBlockedUntil) document.getElementById('opBlocked').textContent = '';
}

// ---- Motion understanding test ----
const P_LABELS = { approach: 'İLERLEDİ', stop_go: 'DURUP İLERLEDİ', stop: 'DURDU', retreat: 'UZAKLAŞTI', none: 'YÜZ GÖRÜLMEDİ' };
const P_MISSION = { yield: 'YOL VERDİ (+1)', no_yield: 'YOL VERMEDİ (0)', none: 'KARAR YOK' };
const P_EXPECT = { approach: 'İlerliyor', stop_go: 'Durup ilerliyor', stop: 'Duruyor', retreat: 'Uzaklaşıyor' };
const pPhase = document.getElementById('pPhase');
const pDo = document.getElementById('pDo');
const pDoTitle = document.getElementById('pDoTitle');
const pDoText = document.getElementById('pDoText');
const pResult = document.getElementById('pResult');
const pHist = document.getElementById('pHist');
const pChart = document.getElementById('pChart');
const btnPStart = document.getElementById('btn-p-start');
const btnPCancel = document.getElementById('btn-p-cancel');
let pExpected = 'approach', pLastKey = '';
for (const b of document.querySelectorAll('#pExpRow [data-exp]')) {
  b.addEventListener('click', () => {
    pExpected = b.dataset.exp;
    for (const x of document.querySelectorAll('#pExpRow [data-exp]')) {
      const on = x === b;
      x.classList.toggle('active', on);
      x.setAttribute('aria-pressed', on ? 'true' : 'false');
    }
  });
}
btnPStart.addEventListener('click', async () => {
  const res = await missionPost('/mission/probe', { action: 'start', expected: pExpected, duration: Number(document.getElementById('pDur').value) },
    document.getElementById('pMsg'), 'Test başlatılamadı');
  if (res && res.probe) renderProbe(res.probe);
});
btnPCancel.addEventListener('click', () => missionPost('/mission/probe', { action: 'cancel' }, document.getElementById('pMsg'), 'İptal edilemedi'));
document.getElementById('btn-p-reset').addEventListener('click', async () => {
  const res = await missionPost('/mission/probe', { action: 'reset' }, document.getElementById('pMsg'), 'Temizlenemedi');
  if (res && res.probe) { pLastKey = ''; renderProbe(res.probe); }
});

function probeInstruction(p) {
  const exp = p.expected;
  if (p.phase === 'countdown') {
    const n = Math.max(1, Math.ceil(p.left_s));
    const ready = exp === 'approach' ? 'Sayı 1 olunca robota doğru yürümeye başla.'
      : exp === 'stop_go' ? 'Yerinde dur; kayıt başlayınca 1-2 saniye dur, sonra robota doğru yürü.'
      : exp === 'retreat' ? 'Robota yakın başla (yaklaşık 1 m); sayı 1 olunca yüzün kameraya dönük, geri geri uzaklaş.'
      : 'Yerinde dur; kayıt boyunca robota yaklaşma.';
    return ['warn', 'Hazırlan · ' + n, ready];
  }
  if (p.phase === 'recording') {
    const t = p.duration - p.left_s;
    if (exp === 'approach') return ['info', 'ŞİMDİ: durmadan robota doğru yürü', 'Kayıt sürüyor (' + p.left_s.toFixed(1) + ' s).'];
    if (exp === 'stop_go') return t < 1.5 ? ['warn', 'DUR... (1-2 saniye)', 'Kayıt sürüyor.']
      : ['info', 'ŞİMDİ: robota doğru yürü', 'Kayıt sürüyor (' + p.left_s.toFixed(1) + ' s).'];
    if (exp === 'retreat') return ['info', 'ŞİMDİ: robottan uzaklaş', 'Yüzün kameraya dönük kalsın. Kayıt sürüyor (' + p.left_s.toFixed(1) + ' s).'];
    return ['info', 'Yerinde dur, yaklaşma', 'Kayıt sürüyor (' + p.left_s.toFixed(1) + ' s).'];
  }
  if (p.phase === 'done' && p.result) {
    const r = p.result;
    const ok = r.motion_ok && r.mission_ok;
    return [ok ? 'good' : (r.motion_ok || r.mission_ok ? 'mixed' : 'bad'),
      ok ? 'Doğru anladı ✓' : (r.motion_ok || r.mission_ok ? 'Kısmen doğru' : 'Yanlış anladı ✗'),
      'Beklenen: ' + P_EXPECT[r.expected] + '. Sonuç aşağıda.'];
  }
  return ['idle', 'Test hazır', "Robot yerinde durur. Kişi robotun 1.5-2 m önünde, yüzü kameraya dönük durur. Beklenen hareketi seçip Testi Başlat'a basın: 3 s geri sayımdan sonra hareket kaydedilir ve sistem ne anladığını söyler."];
}

function drawProbeChart(p) {
  const dpr = window.devicePixelRatio || 1;
  const w = pChart.clientWidth, hgt = pChart.clientHeight;
  if (!w || !hgt) return;
  pChart.width = Math.round(w * dpr);
  pChart.height = Math.round(hgt * dpr);
  const g = pChart.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, hgt);
  const css = getComputedStyle(document.documentElement);
  const cMuted = css.getPropertyValue('--muted').trim() || '#64748b';
  const cBorder = css.getPropertyValue('--border').trim() || '#e2e7ef';
  const cAccent = css.getPropertyValue('--accent').trim() || '#2f6fed';
  const pad = { l: 38, r: 10, t: 10, b: 20 };
  const T = Math.max(p.duration || 6, 1);
  const yMax = 3.0, yMin = 0.0;
  const X = (t) => pad.l + (w - pad.l - pad.r) * Math.max(0, Math.min(1, t / T));
  const Y = (d) => pad.t + (hgt - pad.t - pad.b) * (1 - (Math.min(yMax, Math.max(yMin, d)) - yMin) / (yMax - yMin));
  g.font = '0.75rem ' + getComputedStyle(document.body).fontFamily;
  g.fillStyle = cMuted;
  g.strokeStyle = cBorder;
  g.lineWidth = 1;
  for (const d of [0.5, 1, 1.5, 2, 2.5]) {
    g.beginPath(); g.moveTo(pad.l, Y(d)); g.lineTo(w - pad.r, Y(d)); g.stroke();
    g.fillText(d.toFixed(1) + ' m', 4, Y(d) + 4);
  }
  for (let t = 0; t <= T; t += 1) g.fillText(t + ' s', X(t) - 6, hgt - 5);
  const r = p.phase === 'done' ? p.result : null;
  if (r && r.runs) {
    const tone = { approach: css.getPropertyValue('--danger').trim(), still: css.getPropertyValue('--ok').trim(), retreat: cAccent };
    g.globalAlpha = 0.10;
    for (const run of r.runs) {
      g.fillStyle = tone[run.kind] || cAccent;
      g.fillRect(X(run.t0), pad.t, Math.max(2, X(run.t1) - X(run.t0)), hgt - pad.t - pad.b);
    }
    g.globalAlpha = 1;
  }
  if (r && r.mission_at_s !== null && r.mission_at_s !== undefined) {
    g.strokeStyle = cMuted;
    g.setLineDash([4, 4]);
    g.beginPath(); g.moveTo(X(r.mission_at_s), pad.t); g.lineTo(X(r.mission_at_s), hgt - pad.b); g.stroke();
    g.setLineDash([]);
    g.fillStyle = cMuted;
    g.fillText(T('görev kararı'), Math.min(X(r.mission_at_s) + 4, w - 80), pad.t + 10);
  }
  const pts = (p.series || []).filter((x) => x[0] >= 0);
  if (pts.length > 1) {
    g.strokeStyle = cAccent;
    g.lineWidth = 2;
    g.beginPath();
    pts.forEach((x, k) => { if (k) g.lineTo(X(x[0]), Y(x[1])); else g.moveTo(X(x[0]), Y(x[1])); });
    g.stroke();
  } else {
    g.fillStyle = cMuted;
    g.fillText(T(p.phase === 'idle' ? 'Test başlayınca kişinin uzaklığı burada çizilir.' : 'Yüz bekleniyor...'), pad.l + 8, hgt / 2);
  }
}

function probeRow(title, verdict, ok, text) {
  const row = document.createElement('div');
  row.className = 'p-row ' + (ok ? 'ok' : 'no');
  const t = document.createElement('strong');
  t.textContent = title + ': ' + verdict;
  const m = document.createElement('span');
  m.className = 'p-mark';
  m.textContent = ok ? '✓ doğru' : '✗ yanlış';
  const x = document.createElement('span');
  x.className = 'm-ev-text';
  x.textContent = text;
  row.append(t, m, x);
  return row;
}

function renderProbe(p) {
  if (!p) return;
  const busy = p.phase === 'countdown' || p.phase === 'recording';
  pPhase.textContent = p.phase === 'countdown' ? 'Geri sayım' : p.phase === 'recording' ? 'Kaydediliyor'
    : p.phase === 'done' ? 'Bitti' : 'Hazır';
  btnPStart.disabled = busy;
  btnPCancel.disabled = !busy;
  const [lvl, title, text] = probeInstruction(p);
  pDo.dataset.level = lvl;
  pDoTitle.textContent = title;
  pDoText.textContent = text;
  const lv = p.live || {};
  document.getElementById('pDist').textContent = lv.d !== null && lv.d !== undefined ? Number(lv.d).toFixed(2) + ' m' : '--';
  document.getElementById('pSpeed').textContent = lv.v !== null && lv.v !== undefined ? (lv.v > 0 ? '+' : '') + Number(lv.v).toFixed(2) + ' m/s' : '--';
  document.getElementById('pLive').textContent = lv.label || '--';
  document.getElementById('pLeft').textContent = busy ? Number(p.left_s).toFixed(1) + ' s' : '--';
  if (currentTab === 'mission') drawProbeChart(p);

  const key = JSON.stringify([p.result && p.result.trial, p.history.length]);
  if (key === pLastKey) return;
  pLastKey = key;
  const r = p.phase === 'done' ? p.result : null;
  pResult.hidden = !r;
  if (r) {
    const mNote = r.mission_at_s !== null && r.mission_at_s !== undefined ? r.mission_at_s.toFixed(1) + " s'de karar: " : '';
    const rows = [
      probeRow('Hareket analizi', P_LABELS[r.motion] || r.motion, r.motion_ok, r.motion_desc + ' · ' + r.samples + ' ölçüm'),
      probeRow('Görev kararı', P_MISSION[r.mission] || r.mission, r.mission_ok, mNote + r.mission_why),
    ];
    if (r.expected === 'stop_go' && r.mission === 'yield') {
      const note = document.createElement('div');
      note.className = 'hints';
      note.textContent = 'Not: Kişi "Bekleme sayılacak süre" ayarı (' + cfgNum('wait_detect_s', 3.0).toFixed(1)
        + ' s) boyunca durursa görev önce "yol verdi" der ve robot kalkar; kişi o sırada yürümeye başlarsa robot yeniden durur ve sonucu "yol vermedi (0)" yapar. Bu denemede yürüme kayıt bitene kadar görülmedi: kaydı uzatın ya da daha erken yürüyün.';
      rows.push(note);
    }
    pResult.replaceChildren(...rows);
  }
  const hist = p.history || [];
  const acc = p.accuracy || { n: 0 };
  document.getElementById('pAcc').textContent = acc.n
    ? acc.n + ' deneme · hareket ' + acc.motion_ok + '/' + acc.n + ' · görev ' + acc.mission_ok + '/' + acc.n + ' doğru'
    : '0 deneme';
  pHist.replaceChildren(...hist.map((x) => {
    const li = document.createElement('li');
    li.className = 'lvl-' + (x.motion_ok && x.mission_ok ? 'good' : x.motion_ok || x.mission_ok ? 'mixed' : 'bad');
    const b = document.createElement('strong');
    b.textContent = '#' + x.trial + ' Beklenen: ' + P_EXPECT[x.expected];
    const tm = document.createElement('time');
    tm.textContent = x.time;
    const t = document.createElement('span');
    t.className = 'm-ev-text';
    t.textContent = 'Hareket: ' + (P_LABELS[x.motion] || x.motion) + (x.motion_ok ? ' ✓' : ' ✗')
      + ' · Görev: ' + (P_MISSION[x.mission] || x.mission_score || '-') + (x.mission_ok ? ' ✓' : ' ✗') + ' · ' + x.motion_desc;
    li.append(b, tm, t);
    return li;
  }));
}

async function missionPost(path, body, msgEl, failText) {
  try {
    const res = await routePost(path, body);
    if (!res.ok) {
      if (msgEl) { msgEl.textContent = res.error || failText; msgEl.classList.add('err'); }
      return null;
    }
    if (res.config || res.hri || res.led) renderMission(res);
    if (res.gallery) renderGallery(res.gallery);
    if (msgEl) msgEl.classList.remove('err');
    return res;
  } catch (_) {
    if (msgEl) { msgEl.textContent = failText + ': bağlantı koptu.'; msgEl.classList.add('err'); }
    return null;
  }
}

async function startMissionWalk(mode, overrides, msgEl) {
  msgEl = msgEl || mMsg;
  driveQuiet();
  const payload = Object.assign({ mode }, overrides || {});
  const res = await missionPost('/mission/start', payload, msgEl, 'Görev başlatılamadı');
  if (res) {
    trail.length = 0;
    pose = null;
    lastDistance = null;
    runStatus = res.route;
    msgEl.textContent = (mode === 'corridor' ? 'İleri-geri görevi başladı.' : 'Düz git görevi başladı.') + ' STOP her an durdurur, yön tuşu elle devralır.';
  }
  return res;
}

// Mission plan. The robot's stop, speed and noticing distance are mission settings (saved on
// start); the person's place is only for planning and stays in this browser.
const mPlanDist = document.getElementById('mPlanDist');
const mPlanSpeed = document.getElementById('mPlanSpeed');
const mPlanEngage = document.getElementById('mPlanEngage');
const mPlanPerson = document.getElementById('mPlanPerson');
const mPlanStop = document.getElementById('mPlanStop');
const PLAN_EXTEND_M = 1.0;  // route_follow.EXTEND_MAX_M
const mPlanSaved = document.getElementById('mPlanSaved');
const mPlanSvg = document.getElementById('mPlanSvg');
const btnMPlanStart = document.getElementById('btn-m-plan-start');
const btnMPlanFix = document.getElementById('btn-m-plan-fix');
var planKind = 'corridor', planDirty = false, planActive = false, planStarting = false, planHri = false, planFixTo = null;
try {
  const k = localStorage.getItem('planKind');
  if (['corridor', 'saved'].includes(k)) planKind = k;   // an old 'straight' becomes İleri-Geri
  const pp = parseFloat(localStorage.getItem('planPerson'));
  if (pp >= 0.5 && pp <= 6) mPlanPerson.value = String(pp);
} catch (_) {}

function planNum(el) { return Number(el.value); }
function planEngageFloor() { return Math.max(1.5, Math.round((planNum(mPlanStop) + 0.5) * 10) / 10); }
function planSavedRoute() { return planRoutes.find((r) => r.name === mPlanSaved.value) || null; }
function pathLength(pts) {
  let d = Math.hypot(pts[0][0], pts[0][1]);  // the robot starts at the origin
  for (let i = 1; i < pts.length; i++) d += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  return d;
}
function fillPlanFromConfig(cfg) {
  if (planDirty || !cfg) { drawPlan(); return; }
  if (cfg.walk_distance_m !== undefined) mPlanDist.value = String(cfg.walk_distance_m);
  if (cfg.walk_speed !== undefined) mPlanSpeed.value = String(cfg.walk_speed);
  if (cfg.identify_m !== undefined) mPlanStop.value = String(cfg.identify_m);
  mPlanEngage.min = String(planEngageFloor());  // before the value: a range input clamps it to its old min
  if (cfg.engage_m !== undefined) mPlanEngage.value = String(cfg.engage_m);
  drawPlan();
}
function renderPlanSaved() {
  let prev = mPlanSaved.value;
  if (!prev) { try { prev = localStorage.getItem('planSaved'); } catch (_) {} }
  if (!planRoutes.length) {
    const o = document.createElement('option');
    o.value = '';
    o.textContent = planRoutesErr ? 'Rotalar okunamadı' : 'Kayıtlı rota yok';
    mPlanSaved.replaceChildren(o);
    mPlanSaved.disabled = true;
  } else {
    mPlanSaved.replaceChildren(...planRoutes.map((r) => {
      const o = document.createElement('option');
      o.value = r.name;
      o.textContent = r.name + ' · ' + r.points.length + ' nokta · ' + pathLength(r.points).toFixed(2) + ' m';
      return o;
    }));
    mPlanSaved.disabled = false;
    if (planRoutes.some((r) => r.name === prev)) mPlanSaved.value = prev;
  }
  drawPlan();
}
function setPlanKind(k) {
  planKind = k;
  try { localStorage.setItem('planKind', k); } catch (_) {}
  for (const b of document.querySelectorAll('#mPlanRoute [data-plan]')) {
    const on = b.dataset.plan === k;
    b.classList.toggle('active', on);
    b.setAttribute('aria-pressed', on ? 'true' : 'false');
  }
  document.getElementById('mPlanSavedRow').hidden = k !== 'saved';
  document.getElementById('mPlanDistRow').hidden = k === 'saved';
  document.getElementById('mPlanPersonRow').hidden = k === 'saved';
  document.getElementById('mPlanPersonHint').hidden = k === 'saved';
  document.getElementById('mPlanStopTitle').textContent = k === 'saved' ? "2 · Hız (robot rotayı STOP'a kadar tekrar izler)" : '2 · Robot nerede dönsün';
  drawPlan();
}
function updatePlanStart() {
  const noRoute = planKind === 'saved' && !planSavedRoute();
  btnMPlanStart.disabled = planActive || planStarting || noRoute;
}

const SVG_NS = 'http://www.w3.org/2000/svg';
function svgEl(tag, attrs, text) {
  const e = document.createElementNS(SVG_NS, tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (text !== undefined) e.textContent = text;
  return e;
}
// The plan, to scale: start, the noticing zone in front of the person, the person, the stop.
// The note under it says the same in words, and says when the plan cannot work.
function drawPlan() {
  if (!mPlanSvg) return;
  const floor = planEngageFloor();  // the noticing distance follows the plan's stop distance live
  mPlanEngage.min = String(floor);
  if (planNum(mPlanEngage) < floor) mPlanEngage.value = String(floor);
  const I = planNum(mPlanStop);
  document.getElementById('mPlanStopLabel').textContent = I.toFixed(1) + ' m';
  const W = planNum(mPlanDist), E = planNum(mPlanEngage), P = planNum(mPlanPerson), sp = planNum(mPlanSpeed);
  document.getElementById('mPlanDistLabel').textContent = W.toFixed(1) + ' m';
  document.getElementById('mPlanSpeedLabel').textContent = sp.toFixed(2);
  document.getElementById('mPlanEngageLabel').textContent = E.toFixed(1) + ' m';
  document.getElementById('mPlanPersonLabel').textContent = P.toFixed(1) + ' m';
  updatePlanStart();

  const w = Math.max(280, mPlanSvg.clientWidth || 560), hgt = 132, pad = 28, axisY = 78;
  mPlanSvg.setAttribute('viewBox', '0 0 ' + w + ' ' + hgt);
  const kids = [];
  const saved = planKind === 'saved' ? planSavedRoute() : null;
  let level = 'info', title = 'Plan', text = '';
  planFixTo = null;

  if (planKind === 'saved') {
    if (!saved) {
      kids.push(svgEl('text', { x: w / 2, y: hgt / 2, 'text-anchor': 'middle', class: 'pm-msg' },
        planRoutesErr || 'Rota sekmesinde bir rota çizip kaydedin.'));
      level = 'warn';
      title = 'Rota seçilmedi';
      text = planRoutesErr || 'Kayıtlı rota yok. Rota sekmesinde bir rota çizip adıyla kaydedin, sonra buradan seçin.';
    } else {
      const pts = [[0, 0]].concat(saved.points);
      const xs = pts.map((q) => q[0]), ys = pts.map((q) => q[1]);
      const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
      const sc = Math.min((w - 2 * pad) / Math.max(0.5, maxY - minY), (hgt - 36) / Math.max(0.5, maxX - minX));
      // the robot's forward (+y) runs to the right and its left (+x) up, a map seen from above
      const X = (q) => w / 2 + (q[1] - (minY + maxY) / 2) * sc, Y = (q) => hgt / 2 + ((maxX + minX) / 2 - q[0]) * sc;
      kids.push(svgEl('polyline', { class: 'pm-route', points: pts.map((q) => X(q).toFixed(1) + ',' + Y(q).toFixed(1)).join(' ') }));
      const end = pts[pts.length - 1];
      kids.push(svgEl('circle', { class: 'pm-end', cx: X(end), cy: Y(end), r: 9 }));  // a ring: a closed route ends on its start
      kids.push(svgEl('rect', { class: 'pm-robot', x: X(pts[0]) - 5, y: Y(pts[0]) - 5, width: 10, height: 10, rx: 2 }));
      const L = pathLength(saved.points);
      title = 'Kayıtlı rota';
      text = saved.name + ': ' + saved.points.length + ' nokta, yol ' + L.toFixed(2) + " m. Robot rotayı STOP'a basılana kadar tekrar tekrar izler (son noktadan ilk noktaya döner).";
      text += planHri ? ' Yolunda ' + E.toFixed(1) + ' m içinde bir yüz görünce ' + meetText() + ', karşılaşmayı tamamlar, sonra rotaya devam eder.'
        : ' İnsan tespiti kapalı: kimseyi beklemeden sürer.';
    }
  } else {
    const span = Math.max(W, P, 1) + 0.4;
    const X = (m) => pad + m * (w - 2 * pad) / span;
    kids.push(svgEl('line', { class: 'pm-axis', x1: X(0), y1: axisY, x2: X(span), y2: axisY }));
    if (planHri) {
      const z0 = Math.max(0, P - E);
      kids.push(svgEl('rect', { class: 'pm-zone', x: X(z0), y: 60, width: Math.max(1, X(P) - X(z0)), height: 36, rx: 4 }));
      kids.push(svgEl('text', { class: 'pm-zone-label', x: (X(z0) + X(P)) / 2, y: 92, 'text-anchor': 'middle' }, 'fark etme ' + E.toFixed(1) + ' m'));
    }
    const stepM = span > 4 ? 1 : 0.5;
    for (let m = 0; m <= span + 1e-6; m += stepM) {
      kids.push(svgEl('line', { class: 'pm-axis', x1: X(m), y1: axisY - 3, x2: X(m), y2: axisY + 3, 'stroke-width': 1 }));
      kids.push(svgEl('text', { class: 'pm-tick', x: X(m), y: 108, 'text-anchor': 'middle' }, String(Math.round(m * 10) / 10)));
    }
    if (planKind === 'corridor') {
      kids.push(svgEl('path', { class: 'pm-back', d: 'M' + X(W) + ' ' + (axisY - 10) + ' Q' + (X(W) + X(0)) / 2 + ' ' + (axisY - 34) + ' ' + X(0) + ' ' + (axisY - 10) }));
    }
    kids.push(svgEl('rect', { class: 'pm-robot', x: X(0) - 7, y: axisY - 7, width: 14, height: 14, rx: 3 }));
    kids.push(svgEl('line', { class: 'pm-stop', x1: X(W), y1: axisY, x2: X(W), y2: 30 }));
    kids.push(svgEl('path', { class: 'pm-stop', d: 'M' + X(W) + ' 30 l12 5 l-12 5 z' }));
    const stopTxt = 'dönüş ' + W.toFixed(1) + ' m';
    kids.push(svgEl('text', { class: 'pm-stop-label', x: X(W), y: 22, 'text-anchor': X(W) > w - 70 ? 'end' : 'middle' }, stopTxt));
    if (planHri) {
      kids.push(svgEl('circle', { class: 'pm-person', cx: X(P), cy: 48, r: 5 }));
      kids.push(svgEl('line', { class: 'pm-person', x1: X(P), y1: 55, x2: X(P), y2: axisY }));
      kids.push(svgEl('text', { class: 'pm-person-label', x: X(P), y: 126, 'text-anchor': X(P) > w - 50 ? 'end' : (X(P) < 50 ? 'start' : 'middle') }, 'kişi ' + P.toFixed(1) + ' m'));
    }
    if (planKind === 'corridor' && planHri && P - E <= W) {
      // where the robot stops for the person: past the turn point when needed, at most PLAN_EXTEND_M
      const stopAt = Math.min(P - I, W + PLAN_EXTEND_M);
      if (stopAt > 0) {
        if (stopAt > W + 0.05) kids.push(svgEl('line', { class: 'pm-back', x1: X(W), y1: axisY - 10, x2: X(stopAt), y2: axisY - 10 }));
        kids.push(svgEl('line', { class: 'pm-person', x1: X(stopAt), y1: axisY - 7, x2: X(stopAt), y2: axisY + 7 }));
      }
    }

    const expLaps = Math.round(cfgNum('experiment_laps', 5)), detLaps = Math.round(cfgNum('detect_laps', 3));
    const go = expLaps > 0
      ? 'Robot 0 ile ' + W.toFixed(1) + ' m arasında ' + expLaps + ' tur gidip gelir: ilk ' + detLaps
        + ' turda gözler, sonra etikete göre davranır; sonunda "Deney bitti" der.'
      : 'Robot 0 ile ' + W.toFixed(1) + " m arasında STOP'a basılana kadar gidip gelir.";
    if (!planHri) {
      title = 'İnsan tespiti kapalı';
      text = go + ' Kimseyi beklemez; yalnızca önünde ' + cfgNum('safety_m', 0.15).toFixed(2) + ' m içinde bir engel olursa durur.';
    } else if (P - E > W) {
      level = 'warn';
      title = 'Robot kişiye varmadan dönüyor';
      text = go + ' Kişiyi ancak ' + (P - E).toFixed(1) + " m'de fark edebilir, bu yüzden karşılaşma olmaz. Kişiyi yaklaştırın ya da dönüş noktasını kişinin yerine alın.";
      planFixTo = Math.min(5, Math.max(0.3, Math.round(P * 10) / 10));
    } else if (P - E <= 0) {
      level = 'warn';
      title = 'Kişi başlangıçta zaten fark etme alanında';
      text = 'Robot kalkar kalkmaz durup karşılaşmaya geçer. Normal bir karşılaşma için kişiyi ' + (E + 0.3).toFixed(1) + ' m ya da daha uzağa koyun.';
    } else if (W > P) {
      level = 'warn';
      title = 'Dönüş noktası kişinin ötesinde';
      text = go + ' Yaklaşık ' + (P - E).toFixed(1) + ' m gidince kişiyi fark eder, ' + meetText() + '. Karşılaşmadan sonra robot kişinin olduğu yerden geçer: kişi yoldan çekilmeli.';
    } else if (P - I > W + PLAN_EXTEND_M + 0.05) {
      const X2 = PLAN_EXTEND_M;
      level = 'warn';
      title = 'Robot durma mesafesine kadar yaklaşamıyor';
      text = go + ' Yaklaşık ' + (P - E).toFixed(1) + ' m gidince kişiyi fark eder, dönüş noktasını en çok ' + X2.toFixed(1) + ' m geçip kişiye yaklaşık ' + (P - W - X2).toFixed(1) + ' m kala durur, sonra döner. Gidiş mesafesini artırın ya da kişiyi yaklaştırın.';
      planFixTo = Math.min(5, Math.max(0.3, Math.round((P - I) * 10) / 10));
    } else if (P - I > W + 0.05) {
      level = 'good';
      title = 'Plan hazır';
      text = go + ' Yaklaşık ' + (P - E).toFixed(1) + ' m gidince kişiyi fark eder, dönüş noktasını ' + (P - I - W).toFixed(1) + ' m geçip ' + meetText() + '; yol verip vermediğine bakar, sonra döner.';
    } else {
      level = 'good';
      title = 'Plan hazır';
      text = go + ' Yaklaşık ' + (P - E).toFixed(1) + ' m gidince kişiyi fark eder, ' + meetText() + '; yol verip vermediğine bakar, sonra devam eder.';
    }
  }
  mPlanSvg.replaceChildren(...kids);
  mPlanSvg.setAttribute('aria-label', 'Görev planı. ' + text);
  const note = document.getElementById('mPlanNote');
  note.dataset.level = level;
  document.getElementById('mPlanNoteTitle').textContent = title;
  document.getElementById('mPlanNoteText').textContent = text;
  btnMPlanFix.hidden = planFixTo === null;
  if (planFixTo !== null) btnMPlanFix.textContent = 'Dönüş noktasını ' + planFixTo.toFixed(1) + ' m yap';
}
// what the robot does once it notices a face: comes up slowly to the stopping distance, recognized or not (12-20)
function meetText() {
  return 'kişiye ' + planNum(mPlanStop).toFixed(1) + " m'ye kadar yavaşça yaklaşıp durur";
}

for (const b of document.querySelectorAll('#mPlanRoute [data-plan]')) {
  b.addEventListener('click', () => setPlanKind(b.dataset.plan));
}
for (const el of [mPlanDist, mPlanSpeed, mPlanEngage, mPlanStop]) {
  el.addEventListener('input', () => { planDirty = true; drawPlan(); });
}
mPlanPerson.addEventListener('input', () => {
  try { localStorage.setItem('planPerson', mPlanPerson.value); } catch (_) {}
  drawPlan();
});
mPlanSaved.addEventListener('change', () => {
  try { localStorage.setItem('planSaved', mPlanSaved.value); } catch (_) {}
  drawPlan();
});
btnMPlanFix.addEventListener('click', () => {
  if (planFixTo === null) return;
  mPlanDist.value = String(planFixTo);
  planDirty = true;
  drawPlan();
});
window.addEventListener('resize', () => { if (currentTab === 'mission') drawPlan(); });

async function startPlan(msgEl) {
  msgEl = msgEl || mMsg;
  const W = planNum(mPlanDist), sp = planNum(mPlanSpeed), E = planNum(mPlanEngage), I = planNum(mPlanStop);
  const saved = planKind === 'saved' ? planSavedRoute() : null;
  if (planKind === 'saved' && !saved) { msgEl.textContent = 'Önce Görev sekmesinde kayıtlı bir rota seçin.'; msgEl.classList.add('err'); return; }
  if (btnMPlanStart.disabled) return;
  planStarting = true;
  updatePlanStart();
  try {
    // the plan's numbers become the mission settings, so the Ayarlar tab and the next run agree
    const cfg = await missionPost('/mission/config', { walk_distance_m: W, walk_speed: sp, engage_m: E, identify_m: I }, msgEl, 'Plan kaydedilemedi');
    if (!cfg) return;
    planDirty = false;
    for (const [k, v] of [['walk_distance_m', W], ['walk_speed', sp], ['engage_m', E], ['identify_m', I]]) {
      const inp = document.getElementById('cfg-' + k);
      if (inp) inp.value = cfgFmt(inp, v);
    }
    if (saved) {
      driveQuiet();
      const res = await missionPost('/route/start', { points: saved.points, speed: sp, loop: true }, msgEl, 'Rota başlatılamadı');
      if (res) {
        trail.length = 0;
        pose = null;
        lastDistance = null;
        runStatus = res.route;
        msgEl.textContent = saved.name + " rotası başladı: STOP'a kadar tekrar izler. Yön tuşu elle devralır.";
      }
    } else {
      await startMissionWalk('corridor', { length: W, speed: sp, loop: true }, msgEl);
    }
  } finally {
    planStarting = false;
    updatePlanStart();
  }
}
btnMPlanStart.addEventListener('click', () => openAuto(true));
document.getElementById('btn-m-au-open').addEventListener('click', () => openAuto(false));
setPlanKind(planKind);
btnMPause.addEventListener('click', () => (runStatus && runStatus.state === 'paused' ? autoGo(mMsg) : autoHand(mMsg)));
document.getElementById('btn-m-stop').addEventListener('click', () => autoStop(mMsg));
btnMHri.addEventListener('click', async () => {
  const on = !planHri;
  const res = await missionPost('/hri/enable', { enabled: on }, mMsg, 'İnsan tespiti değiştirilemedi');
  if (res) { await loadMission(); mMsg.textContent = on ? 'İnsan tespiti açıldı.' : 'İnsan tespiti kapatıldı.'; }
});
btnMAuto.addEventListener('click', async () => {
  const on = !(missionCfg && missionCfg.auto_enroll);
  const res = await missionPost('/mission/config', { auto_enroll: on }, mCfgMsg, 'Ayar kaydedilemedi');
  if (res) { fillMissionConfigForm(res.config); mMsg.textContent = on ? 'Otomatik yüz kaydı açıldı.' : 'Otomatik yüz kaydı kapatıldı.'; }
});
const btnMResetTrim = document.getElementById('btn-m-reset-trim');
if (btnMResetTrim) {
  btnMResetTrim.addEventListener('click', async () => {
    const res = await missionPost('/odom/reset_trim', {}, mMsg, 'Trim sıfırlanamadı');
    if (res) {
      const t = (res.route && typeof res.route.trim === 'number') ? res.route.trim : 0;
      mMsg.textContent = 'Trim: ' + (t >= 0 ? '+' : '') + t.toFixed(2) + ' (sıfırlandı).';
    }
  });
}

async function missionSetScore(code, index, score) {
  const res = await missionPost('/hri/score', { code, index, score }, mPeopleMsg, 'Puan güncellenemedi');
  if (res) { await loadMission(); mPeopleMsg.textContent = code + ' puanı güncellendi.'; }
}
async function missionResetPerson(code) {
  const res = await missionPost('/hri/reset', { code }, mPeopleMsg, 'Sıfırlanamadı');
  if (res) { await loadMission(); mPeopleMsg.textContent = code + ' puanları sıfırlandı.'; }
}
async function missionDeletePerson(code) {
  stopNow();
  if (!confirm(T(code + ' silinsin mi? Yüz ve puan geçmişi kaldırılır.'))) return;
  const res = await missionPost('/faces/delete', { code }, mPeopleMsg, 'Silinemedi');
  if (res) { await loadMission(); loadGallery(); mPeopleMsg.textContent = code + ' silindi.'; }
}
document.getElementById('btn-m-reset-all').addEventListener('click', async () => {
  stopNow();
  if (!confirm(T('Tüm kişilerin karşılaşma puanları sıfırlansın mı?'))) return;
  const res = await missionPost('/hri/reset', {}, mPeopleMsg, 'Sıfırlanamadı');
  if (res) { await loadMission(); mPeopleMsg.textContent = 'Tüm puanlar sıfırlandı.'; }
});

for (const b of document.querySelectorAll('#mVoiceTestRow [data-voice]')) {
  b.addEventListener('click', async () => {
    voiceUnlock();
    const ok = await voicePlay(b.dataset.voice);
    mTestMsg.textContent = ok ? 'Ses çalındı: "' + b.textContent + '". Duyulmadıysa telefonun medya ses düzeyine bakın.'
      : "Ses çalınamadı: tarayıcı izin vermedi. Bu düğmeye bir kez daha dokunun.";
    mTestMsg.classList.toggle('err', !ok);
  });
}
for (const b of document.querySelectorAll('#mLedTestRow [data-led]')) {
  b.addEventListener('click', async () => {
    const mode = b.dataset.led;
    const dur = mode.endsWith('_flash') ? 3.0 : null;
    const res = await missionPost('/mission/led', { mode, duration: dur }, mTestMsg, 'LED testi başarısız');
    if (res && res.led) {
      renderMissionLed(res.led);
      mTestMsg.textContent = 'LED: ' + (LED_LABELS[res.led.mode] || res.led.mode) + ' (abone: ' + res.led.subscribers + ')';
    }
  });
}
for (const b of document.querySelectorAll('#mDispTestRow [data-disp]')) {
  b.addEventListener('click', async () => {
    const mode = b.dataset.disp;
    const code = mSimCode.value || 'Person-1';
    const label = mode === 'you_go' ? 'good' : mode === 'i_go' ? 'bad' : null;
    const res = await missionPost('/mission/test_display', { mode, code, label, duration: 4.0 }, mTestMsg, 'OLED testi başarısız');
    if (res) mTestMsg.textContent = mode === 'clear' ? 'OLED normal akışa döndü.' : 'OLED test: ' + mode.toUpperCase() + ' (4s)';
  });
}
document.getElementById('btn-m-test-walk-nohri').addEventListener('click', async () => {
  await startMissionWalk('straight', { length: 0.5, hri_enabled: false, loop: false });
  mTestMsg.textContent = '0.5 m düz yürüme testi (insan tespiti kapalı) başlatıldı.';
});
document.getElementById('btn-m-test-walk-hri').addEventListener('click', async () => {
  await startMissionWalk('straight', { length: 1.0, hri_enabled: true, loop: false });
  mTestMsg.textContent = '1.0 m düz yürüme testi (insan tespiti açık) başlatıldı.';
});
for (const b of document.querySelectorAll('#missionTestCard [data-sim]')) {
  b.addEventListener('click', async () => {
    const action = b.dataset.sim;
    const code = mSimCode.value || 'Sim-1';
    const res = await missionPost('/mission/simulate', { action, code }, mTestMsg, 'Simülasyon başarısız');
    if (res && res.result) {
      const s = res.result.summary;
      const lbl = s.label === 'good' ? 'İyi İnsan (Mavi Selektör)' : s.label === 'bad' ? 'Kötü İnsan (Kırmızı Selektör)' : s.class;
      mTestMsg.textContent = 'Simülasyon (' + s.code + '): ' + s.window_count + '/' + s.min_encounters + ' karşılaşma · ort ' + (s.score !== null ? Number(s.score).toFixed(2) : '--') + ' → ' + lbl;
    }
  });
}

document.getElementById('btn-m-cfg-save').addEventListener('click', async () => {
  const payload = readMissionConfigForm();
  const res = await missionPost('/mission/config', payload, mCfgMsg, 'Ayarlar kaydedilemedi');
  if (res && res.config) {
    fillMissionConfigForm(res.config);
    mCfgMsg.textContent = 'Ayarlar kaydedildi ve aktif edildi.';
  }
});
document.getElementById('btn-m-cfg-reset').addEventListener('click', async () => {
  const res = await missionPost('/mission/config', { reset: true }, mCfgMsg, 'Varsayılana dönülemedi');
  if (res && res.config) {
    fillMissionConfigForm(res.config);
    mCfgMsg.textContent = 'Varsayılan görev ayarlarına dönüldü.';
  }
});

// ---- Phone voice: the page says what the robot does, through the phone's speaker ----
// Phones play sound only after a tap. The page asks for it (the "Sesi Aç" banner; any first tap counts
// too) and plays the clips as media elements: an iPhone's silent switch mutes Web Audio but not media,
// and audioSession 'playback' (iOS 17+) keeps Web Audio playing too. The clip plays once each time the
// robot starts to yield or to go. 'pass' is the robot going because the person stopped and let it (only ever
// an unlabelled or a good person; a bad one gets 'go'): then it thanks them (12-20, user's request).
const VOICE_FOR = { yield_good: 'you_go', let_pass: 'you_go', pass: 'thanks', go: 'i_go' };
const VOICE_NAMES = ['you_go', 'i_go', 'thanks', 'end'];
const voiceUrl = (n) => '/sound/' + n + (LANG === 'en' ? '_en' : '') + '.mp3';
let voiceOn = true, voiceLast = null, voiceSeen = false, voiceCtx = null, voiceSrc = null;
let voiceReady = false, voiceLater = false;   // a tap allowed sound on this page / banner put off
const voiceEl = {}, voiceBless = {}, voiceBuf = {};
try { voiceOn = localStorage.getItem('voiceOn') !== 'off'; } catch (_) {}
function voiceSession() {
  try { if (navigator.audioSession) navigator.audioSession.type = 'playback'; } catch (_) {}
}
// A short two-tone signal made here (no file): the answer to "Sesi Aç"
let voiceChimeUrl = null;
function voiceChime() {
  if (!voiceChimeUrl) {
    const rate = 16000, n = Math.round(rate * 0.32), buf = new ArrayBuffer(44 + n * 2), v = new DataView(buf);
    const str = (o, t) => { for (let i = 0; i < t.length; i++) v.setUint8(o + i, t.charCodeAt(i)); };
    str(0, 'RIFF'); v.setUint32(4, 36 + n * 2, true); str(8, 'WAVEfmt '); v.setUint32(16, 16, true);
    v.setUint16(20, 1, true); v.setUint16(22, 1, true); v.setUint32(24, rate, true); v.setUint32(28, rate * 2, true);
    v.setUint16(32, 2, true); v.setUint16(34, 16, true); str(36, 'data'); v.setUint32(40, n * 2, true);
    for (let i = 0; i < n; i++) {
      const t = i / rate, f = t < 0.15 ? 880 : 1320, env = Math.min(1, i / 160, (n - i) / 400);
      v.setInt16(44 + i * 2, Math.round(Math.sin(2 * Math.PI * f * t) * 0.45 * env * 32767), true);
    }
    voiceChimeUrl = URL.createObjectURL(new Blob([buf], { type: 'audio/wav' }));
  }
  const a = new Audio(voiceChimeUrl);
  return a.play().then(() => true, () => false);
}
function voiceUnlock(chime) {
  voiceSession();
  for (const n of VOICE_NAMES) {
    if (!voiceEl[n]) { const a = new Audio(voiceUrl(n)); a.preload = 'auto'; voiceEl[n] = a; }
    if (!voiceBless[n]) {
      // started and stopped inside the tap: the phone then lets this element play later on its own
      const a = voiceEl[n];
      let p = null;
      try { p = a.play(); a.pause(); } catch (_) { p = null; }
      voiceBless[n] = Promise.resolve(p).then(() => true, (err) => {
        if (err && err.name === 'NotAllowedError') { delete voiceBless[n]; return false; }
        return true;   // "interrupted by pause()": allowed
      }).then((ok) => { try { a.currentTime = 0; } catch (_) {} if (ok) { voiceReady = true; renderVoice(); } return ok; });
    }
  }
  const AC = window.AudioContext || window.webkitAudioContext;   // a second way, where media fails
  if (AC) {
    try {
      if (!voiceCtx) voiceCtx = new AC();
      if (voiceCtx.state === 'suspended') voiceCtx.resume().catch(() => {});
      const src = voiceCtx.createBufferSource();
      src.buffer = voiceCtx.createBuffer(1, 1, 22050);
      src.connect(voiceCtx.destination);
      src.start(0);
    } catch (_) {}
  }
  if (chime) return voiceChime().then((ok) => { if (ok) { voiceReady = true; renderVoice(); } return ok; });
  return Promise.resolve(true);
}
function voiceLoad(name) {
  if (!voiceCtx) return Promise.resolve(null);
  if (!voiceBuf[name]) {
    voiceBuf[name] = fetch(voiceUrl(name))
      .then((r) => { if (!r.ok) throw new Error('no clip'); return r.arrayBuffer(); })
      .then((ab) => new Promise((ok, no) => voiceCtx.decodeAudioData(ab, ok, no)))  // the callback form: older Safari
      .catch(() => { delete voiceBuf[name]; return null; });
  }
  return voiceBuf[name];
}
async function voicePlay(name) {
  voiceSession();
  for (const n of VOICE_NAMES) if (n !== name && voiceEl[n]) { try { voiceEl[n].pause(); } catch (_) {} }
  if (voiceSrc) { try { voiceSrc.stop(); } catch (_) {} voiceSrc = null; }
  const a = voiceEl[name] || new Audio(voiceUrl(name));
  voiceEl[name] = a;
  try { await voiceBless[name]; } catch (_) {}
  try {
    a.muted = false;
    try { a.currentTime = 0; } catch (_) {}
    await a.play();
    if (!voiceReady) { voiceReady = true; renderVoice(); }
    return true;
  } catch (err) {
    if (err && err.name === 'NotAllowedError' && voiceReady) { voiceReady = false; renderVoice(); }
  }
  const buf = await voiceLoad(name);   // media refused: Web Audio, if a tap opened it
  if (buf) {
    try {
      if (voiceCtx.state === 'suspended') await voiceCtx.resume();
      if (voiceCtx.state !== 'running') return false;
      voiceSrc = voiceCtx.createBufferSource();
      voiceSrc.buffer = buf;
      voiceSrc.connect(voiceCtx.destination);
      voiceSrc.start(0);
      return true;
    } catch (_) {}
  }
  return false;
}
function handleVoice(h) {
  const e = h.encounter;
  const st = e && e.demo ? e.state : (h.enabled ? h.state : 'idle');
  const clip = VOICE_FOR[st] || null;
  if (!voiceSeen) { voiceSeen = true; voiceLast = clip; return; }  // a page opened mid-encounter stays quiet
  if (clip === voiceLast) return;
  voiceLast = clip;
  if (clip && voiceOn) voicePlay(clip);
}
function renderVoice() {
  const ask = voiceOn && !voiceReady;
  for (const b of [document.getElementById('btn-m-voice'), document.getElementById('btn-au-voice')]) {
    const on = voiceOn && voiceReady;
    b.classList.toggle('active', on);
    b.setAttribute('aria-pressed', on ? 'true' : 'false');
    b.querySelector('.voice-label').textContent = ask ? 'Sesi Aç' : 'Telefon Sesi';
  }
  document.getElementById('voiceBanner').hidden = !ask || voiceLater;
}
// "Sesi Aç" while sound is not allowed yet; afterwards the button turns the voice on and off
async function toggleVoice() {
  if (voiceOn && !voiceReady) { await voiceAllow(); return; }
  voiceOn = !voiceOn;
  try { localStorage.setItem('voiceOn', voiceOn ? 'on' : 'off'); } catch (_) {}
  if (voiceOn) voiceUnlock(true);
  else {
    for (const n of VOICE_NAMES) if (voiceEl[n]) { try { voiceEl[n].pause(); } catch (_) {} }
    if (voiceSrc) { try { voiceSrc.stop(); } catch (_) {} }
  }
  renderVoice();
}
async function voiceAllow() {
  voiceOn = true;
  try { localStorage.setItem('voiceOn', 'on'); } catch (_) {}
  const ok = await voiceUnlock(true);
  const msg = ok ? 'Telefon sesi açık: sinyali duyduysanız robot yol verirken ve geçerken telefondan konuşur.'
    : 'Ses açılamadı: tarayıcı izin vermedi. Bir kez daha dokunun; telefonun ses düzeyine de bakın.';
  for (const el of [mMsg, auMsg]) { el.textContent = msg; el.classList.toggle('err', !ok); }
  renderVoice();
  return ok;
}
document.getElementById('btn-m-voice').addEventListener('click', toggleVoice);
document.getElementById('btn-au-voice').addEventListener('click', toggleVoice);
document.getElementById('btn-voice-allow').addEventListener('click', voiceAllow);
document.getElementById('btn-voice-later').addEventListener('click', () => { voiceLater = true; renderVoice(); });
// any first tap or key on the page opens the sound quietly as well
function voiceFirstTap() {
  if (voiceOn && !voiceReady) voiceUnlock(false);
  if (voiceReady) for (const ev of ['click', 'touchend', 'keydown']) document.removeEventListener(ev, voiceFirstTap, true);
}
for (const ev of ['click', 'touchend', 'keydown']) document.addEventListener(ev, voiceFirstTap, true);
renderVoice();

// ---- Autonomous screen: the camera full screen, what the robot does in one word, take over / hand back ----
const auOverlay = document.getElementById('auOverlay');
const auCmd = document.getElementById('auCmd');
const auWord = document.getElementById('auWord');
const auTitle = document.getElementById('auTitle');
const auText = document.getElementById('auText');
const auMsg = document.getElementById('auMsg');
const btnAuGo = document.getElementById('btn-au-go');
const btnAuHand = document.getElementById('btn-au-hand');
let auOpen = false;

function planSummary() {
  if (planKind === 'saved') { const r = planSavedRoute(); return r ? 'kayıtlı rota ' + r.name : 'rota seçilmedi'; }
  return 'ileri-geri ' + planNum(mPlanDist).toFixed(1) + ' m, hız ' + planNum(mPlanSpeed).toFixed(2)
    + (planHri ? ', insan tespiti açık, durma ' + planNum(mPlanStop).toFixed(1) + ' m' : ', insan tespiti kapalı');
}
// [colour, word, title, text] for what the robot does now
function autoView(s) {
  const r = s && s.route ? s.route : null;
  const st = r ? r.state : 'idle';
  const h = (s && s.hri) || {};
  const e = h.encounter || null;
  const hs = e && e.demo ? e.state : h.state;
  const msg = (r && r.message) || '';
  if (st === 'paused') {
    return /^Elle/.test(msg)
      ? ['slow', 'ELLE SÜRÜŞ', 'Otonom duraklatıldı', 'Yön tuşlarıyla sür. Otonoma Al ile kaldığı yerden devam eder.']
      : ['slow', 'DURAKLATILDI', 'Robot bekliyor', (msg ? msg + ' ' : '') + 'Otonoma Al ile devam eder.'];
  }
  if (st === 'waiting') return ['stop', 'ENGEL', 'Önünde engel var', 'Yol açılınca kendiliğinden devam eder.'];
  if (st === 'running') {
    if (hs === 'yield_good' || hs === 'let_pass') return ['yield', 'SİZ GEÇİN', 'Robot yol veriyor', msg];
    if (hs === 'pass' || hs === 'go') return ['go', 'BEN GEÇİYORUM', 'Robot geçiyor', msg];
    if (hs === 'stop') return ['stop', 'DURDU', 'Önünde biri var', msg || 'Kişiyi tanıyor.'];
    if (hs === 'observe') return ['slow', 'BEKLİYOR', 'Kişiyi gözlüyor', msg];
    if (h.approach) return ['slow', 'YAKLAŞIYOR', 'Tanımak için yaklaşıyor', msg];
    return ['go', 'İLERLİYOR', 'Robot planı sürüyor', 'Yön tuşuna basarsan otonom duraklar ve sen sürersin. STOP görevi bitirir.'];
  }
  if (st === 'done') return ['off', 'TAMAMLANDI', 'Plan bitti', 'Otonoma Al ile planı yeniden başlatır.'];
  if (st === 'error') return ['stop', 'HATA', 'Görev durdu', msg || 'Otonoma Al ile planı baştan başlatır.'];
  if (st === 'stopped') return ['off', 'DURDURULDU', 'Görev durduruldu', 'Otonoma Al ile planı baştan başlatır.'];
  return ['off', 'HAZIR', 'Plan: ' + planSummary(), 'Otonoma Al ile başlar. Yön tuşlarıyla istediğin an elle sürebilirsin.'];
}
// [text, count, percent or null] for how far the run got
function autoProgress(s) {
  const r = s && s.route ? s.route : null;
  const st = r ? r.state : 'idle';
  const d = s && s.odom && s.odom.ok ? Number(s.odom.distance) : null;
  if (!r || !(RUN_STATES.includes(st) || st === 'done')) return ['Başlamadı', '', 0];
  if (st === 'done') return ['Plan tamamlandı', d !== null ? d.toFixed(2) + ' m' : '', 100];
  if (r.loop) {
    const back = r.total === 2 && r.points[1][0] === 0 && r.points[1][1] === 0;
    return [(back ? 'İleri-geri' : 'Nokta ' + Math.min(r.index + 1, r.total) + '/' + r.total) + ' · tur ' + (r.laps + 1),
      d !== null ? d.toFixed(2) + ' m' : '', null];
  }
  if (r.total > 1) return ['Nokta ' + Math.min(r.index + 1, r.total) + '/' + r.total, d !== null ? d.toFixed(2) + ' m' : '', 100 * r.index / r.total];
  const end = r.points && r.points.length ? Math.hypot(r.points[0][0], r.points[0][1]) : 0;
  if (!end || d === null) return ['Düz gidiş', '', null];
  return ['Düz gidiş', d.toFixed(2) + ' / ' + end.toFixed(1) + ' m', Math.min(100, 100 * d / end)];
}
function renderAuto(s) {
  if (!auOpen) return;
  const st = s.route ? s.route.state : 'idle';
  const [cmd, word, title, text] = autoView(s);
  auCmd.dataset.cmd = cmd;
  auWord.textContent = word;
  auTitle.textContent = title;
  auText.textContent = text || '';
  const [ptext, pcount, pct] = autoProgress(s);
  document.getElementById('auProgText').textContent = ptext;
  document.getElementById('auProgCount').textContent = pcount;
  const fill = document.getElementById('auProgFill');
  fill.style.width = (pct === null ? 100 : pct) + '%';
  fill.parentElement.classList.toggle('complete', st === 'done');
  const h = s.hri || {};
  const model = missionStepModel(h.encounter || null, s);
  document.getElementById('auSteps').replaceChildren(...model.map((m, i) => {
    const li = document.createElement('li');
    li.className = m.state + (m.tone ? ' tone-' + m.tone : '');
    li.textContent = (i + 1) + ' ' + OP_STEP_SHORT[i];
    li.title = m.title + ': ' + m.detail;
    return li;
  }));
  const enc = h.encounter;
  document.getElementById('auPerson').textContent = 'Kişi: ' + ((enc && enc.person) || h.person || '--');
  const dm = enc && enc.distance_m;
  document.getElementById('auDist').textContent = 'Mesafe: ' + (dm !== null && dm !== undefined ? Number(dm).toFixed(2) + ' m'
    : (s.tof_m !== null && s.tof_m !== undefined ? (s.tof_m * 100).toFixed(0) + ' cm (ToF)' : '--'));
  document.getElementById('auSpeed').textContent = 'Hız: ' + speed.toFixed(2);
  btnAuGo.disabled = st === 'running' || st === 'waiting' || planStarting;
  btnAuHand.disabled = !(st === 'running' || st === 'waiting');
}
function openAuto(start) {
  if (opOpen) return;
  voiceUnlock();
  if (!auOpen) {
    auOpen = true;
    overlayOn = true;
    auOverlay.hidden = false;
    document.body.classList.add('op-open');
    document.querySelector('.app').inert = true;  // aria-modal: Tab stays inside the screen
    mToasts.replaceChildren();
    auOverlay.appendChild(mToasts);
    document.getElementById('auCam').appendChild(camBox);
    if (!camImg.src || !camImg.src.includes('/stream')) openStream();
    try { const p = auOverlay.requestFullscreen && auOverlay.requestFullscreen(); if (p && p.catch) p.catch(() => {}); } catch (_) {}
    auMsg.textContent = '';
    auMsg.classList.remove('err');
    if (lastStatus) renderAuto(lastStatus);
  }
  document.getElementById('btn-au-stop').focus();
  if (start) autoGo(auMsg);
}
function closeAuto() {
  if (!auOpen) return;
  auOpen = false;
  overlayOn = false;
  releaseKeys();  // what the keys drive stops; a running plan goes on (Görev tab: Elle Devral, STOP)
  auOverlay.hidden = true;
  document.body.classList.remove('op-open');
  document.querySelector('.app').inert = false;
  auOverlay.after(mToasts);
  if (CAMERA_TABS.includes(currentTab)) camSlot(currentTab).prepend(camBox);
  else { camImg.src = ''; showCamWaiting(); }
  try { const p = document.fullscreenElement && document.exitFullscreen && document.exitFullscreen(); if (p && p.catch) p.catch(() => {}); } catch (_) {}
  btnMPlanStart.focus();
}
// Otonoma Al: a paused run goes on from where the robot now is; otherwise the plan starts.
async function autoGo(msgEl) {
  voiceUnlock();
  const st = runStatus ? runStatus.state : 'idle';
  if (st === 'running' || st === 'waiting') return;
  if (st === 'paused') {
    driveQuiet();  // else a held key's heartbeat pauses it again at once
    const res = await missionPost('/route/resume', {}, msgEl, 'Devam ettirilemedi');
    if (res) { renderRun(res.route); msgEl.textContent = 'Otonom devam ediyor.'; }
    return;
  }
  await startPlan(msgEl);
}
// Elle Devral: the robot stops and waits; the drive keys and the pad then drive it.
async function autoHand(msgEl) {
  const st = runStatus ? runStatus.state : 'idle';
  if (st !== 'running' && st !== 'waiting') return;
  const res = await missionPost('/route/pause', { why: 'hand' }, msgEl, 'Duraklatılamadı');
  if (res) { renderRun(res.route); msgEl.textContent = 'Elle devralındı: yön tuşlarıyla sür.'; }
}
async function autoStop(msgEl) {
  stopNow();
  if (await missionPost('/mission/stop', {}, msgEl, 'Durdurulamadı')) msgEl.textContent = 'Durduruldu.';
}
btnAuGo.addEventListener('click', () => autoGo(auMsg));
btnAuHand.addEventListener('click', () => autoHand(auMsg));
document.getElementById('btn-au-stop').addEventListener('click', () => autoStop(auMsg));
document.getElementById('btn-au-exit').addEventListener('click', closeAuto);
document.getElementById('btn-au-try').addEventListener('click', async () => {
  voiceUnlock();
  const ok = await voicePlay(VOICE_NAMES.includes(voiceLast) ? voiceLast : 'you_go');
  auMsg.textContent = ok ? 'Ses çalındı. Duyulmadıysa telefonun medya ses düzeyine bakın.' : "Ses çalınamadı: tarayıcı izin vermedi. Bu düğmeye bir kez daha dokunun.";
  auMsg.classList.toggle('err', !ok);
});
document.addEventListener('fullscreenchange', () => {
  if (auOpen && !document.fullscreenElement) closeAuto();
});
window.addEventListener('keydown', (e) => {
  if (!auOpen || isTyping(e) || e.repeat) return;
  if (e.code === 'KeyO') { e.preventDefault(); autoGo(auMsg); }
  else if (e.code === 'KeyH') { e.preventDefault(); autoHand(auMsg); }
  else if (e.code === 'KeyV') { e.preventDefault(); toggleVoice(); }
  else if (e.code === 'KeyT') { e.preventDefault(); document.getElementById('btn-au-try').click(); }
  else if (e.code === 'Escape') { e.preventDefault(); closeAuto(); }
});

updateRouteUi();
loadRoutes();
showTab(location.hash.slice(1));
loadGallery();
statusLoop();
pollSystem();
setInterval(pollSystem, 2000);
// Ayarlar -> Dil: saved in this browser; the page reloads in the new language (on the same tab).
document.getElementById('langState').textContent = LANG === 'en' ? 'English' : 'Türkçe';
for (const b of document.querySelectorAll('#langRow [data-lang]')) {
  const on = b.dataset.lang === LANG;
  b.classList.toggle('active', on);
  b.setAttribute('aria-pressed', on ? 'true' : 'false');
  b.addEventListener('click', () => {
    if (b.dataset.lang === LANG) return;
    if (missionCfgDirty && !confirm(T('Kaydedilmemiş ayar değişiklikleri kaybolacak. Dil yine de değiştirilsin mi?'))) return;
    try { localStorage.setItem('uiLang', b.dataset.lang); } catch (_) {}
    location.reload();
  });
}
</script>
</body>
</html>
"""

# English for the page (Ayarlar -> Dil): the tables go into the page's script.
import ui_lang_en  # noqa: E402
HTML_PAGE = HTML_PAGE.replace("/*__UI_LANG_EN__*/null", ui_lang_en.page_json(), 1)

# The page is final here. A gzip copy is made once (~85 KB instead of ~309 KB per page load) and
# GET / sends it to browsers that accept gzip; any other client gets HTML_PAGE.encode() as before.
# GzipFile(mtime=0) rather than gzip.compress(mtime=), which needs Python 3.8.
_gz_buf = io.BytesIO()
with gzip.GzipFile(fileobj=_gz_buf, mode="wb", compresslevel=6, mtime=0) as _gz_file:
    _gz_file.write(HTML_PAGE.encode("utf-8"))
HTML_PAGE_GZ = _gz_buf.getvalue()
del _gz_buf, _gz_file


def _accepts_gzip(accept_encoding):
    """True if an Accept-Encoding header offers gzip with q > 0 ("identity", "gzip;q=0" -> False)."""
    for part in (accept_encoding or "").split(","):
        fields = part.split(";")
        if fields[0].strip().lower() != "gzip":
            continue
        for param in fields[1:]:
            name, _, value = param.partition("=")
            if name.strip().lower() == "q":
                try:
                    return float(value) > 0
                except ValueError:
                    return False
        return True
    return False


def _num(value, digits=1):
    try:
        return round(float(value), digits)
    except (TypeError, ValueError):
        return None


def _read_uptime_s():
    try:
        with open("/proc/uptime") as f:
            return int(float(f.read().split()[0]))
    except (OSError, ValueError, IndexError):
        return None


def _local_system():
    """Fallback when device-health is down: what /proc, /sys and statvfs can tell (no battery)."""
    out = {"cpu_pct": None, "cpu_temp_c": None, "ram_pct": None, "disk_pct": None, "disk_free_gb": None,
           "load1": None}
    try:
        mem = {}
        with open("/proc/meminfo") as f:
            for line in f:
                key, val = line.split(":", 1)
                mem[key] = int(val.split()[0])
        out["ram_pct"] = _num(100.0 * (1 - mem["MemAvailable"] / mem["MemTotal"]))
    except (OSError, KeyError, ValueError, ZeroDivisionError):
        pass
    try:
        usage = shutil.disk_usage("/")
        out["disk_pct"] = _num(100.0 * usage.used / usage.total)
        out["disk_free_gb"] = _num(usage.free / 1e9)
    except (OSError, ZeroDivisionError):
        pass
    try:
        with open("/proc/loadavg") as f:
            out["load1"] = _num(f.read().split()[0], 2)  # shown as load, never passed off as CPU %
    except (OSError, ValueError, IndexError):
        pass
    temps = {}  # zone type -> celsius
    for zone in range(16):
        base = f"/sys/class/thermal/thermal_zone{zone}"
        try:
            with open(base + "/temp") as f:
                milli = int(f.read().strip())
            with open(base + "/type") as f:
                kind = f.read().strip()
        except (OSError, ValueError):
            continue
        if 0 < milli < 150000:
            temps[kind] = milli / 1000.0
    cpu_zones = [t for k, t in temps.items() if "cpu" in k.lower()]  # Jetson Nano: CPU-therm
    out["cpu_temp_c"] = _num(cpu_zones[0]) if cpu_zones else None
    gpu_zones = [t for k, t in temps.items() if "gpu" in k.lower()]  # GPU-therm
    out["gpu_temp_c"] = _num(gpu_zones[0]) if gpu_zones else None
    out["cpu_pct"] = _cpu_pct()
    try:
        with open("/sys/devices/gpu.0/load") as f:  # per mille
            out["gpu_pct"] = _num(int(f.read().strip()) / 10.0)
    except (OSError, ValueError):
        out["gpu_pct"] = None
    return out


_cpu_prev = {"busy": None, "total": None}


def _cpu_pct(_first=True):
    """CPU use since the previous call (all online cores), from /proc/stat. The very first call
    takes a second sample 0.3 s later, so the page never starts with an empty CPU box."""
    try:
        with open("/proc/stat") as f:
            vals = [int(x) for x in f.readline().split()[1:]]
    except (OSError, ValueError):
        return None
    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
    total = sum(vals[:8])
    busy = total - idle
    pb, pt = _cpu_prev["busy"], _cpu_prev["total"]
    _cpu_prev["busy"], _cpu_prev["total"] = busy, total
    if pb is None and _first:
        time.sleep(0.3)
        return _cpu_pct(_first=False)
    if pb is None or total <= pt:
        return None
    return _num(100.0 * (busy - pb) / (total - pt))


def _battery_fields(bat):
    """Battery numbers (device-health's field names; battery_reader uses the same) -> page fields.
    power_w: what the battery delivers while it powers the robot (cell voltage x discharge current)."""
    bat = bat or {}
    present = bool(bat.get("present"))
    tte = bat.get("time_to_empty")  # seconds in battery_drivers (its docstring says minutes)
    cur = bat.get("current") if present and isinstance(bat.get("current"), (int, float)) else None
    volt = bat.get("cell_voltage") if present and isinstance(bat.get("cell_voltage"), (int, float)) else None
    charging = bat.get("charging") if present and isinstance(bat.get("charging"), bool) else None
    return {
        "present": present,
        "percentage": _num(bat.get("percentage"), 0) if present else None,
        "charging": charging,
        "time_to_empty_s": int(tte) if present and isinstance(tte, (int, float)) and tte > 0 else None,
        "cell_voltage": _num(volt, 2) if present else None,
        "input_voltage": _num(bat.get("input_voltage"), 2) if present else None,
        "current_a": _num(cur, 2) if present else None,
        "power_w": _num(volt * -cur, 1) if charging is False and cur is not None and volt is not None and cur < 0 else None,
        "temperature_c": _num(bat.get("temperature")) if present else None,
        "cycle_count": bat.get("cycle_count") if present else None,
    }


def _health_to_system(h):
    """Shape device-health's GET / answer into the fields the page shows."""
    cpu, mem, disk, gpu = (h.get(k) or {} for k in ("cpu", "memory", "disk", "gpu"))
    return {
        "battery": _battery_fields(h.get("battery")),
        "cpu_pct": _num(cpu.get("percentage")),
        "cpu_temp_c": _num(h.get("temperature")),
        "ram_pct": _num(mem.get("percentage")),
        "disk_pct": _num(disk.get("percentage")),
        "disk_free_gb": _num((disk.get("free") or 0) / 1e9) if disk.get("free") is not None else None,
        "gpu_pct": _num(gpu.get("percentage")),
        "gpu_temp_c": _num(gpu.get("temperature")),
        # device-health's own verdict: "ok" or a short word; anything else is not shown
        "health_status": h.get("status") if isinstance(h.get("status"), str) and len(h.get("status")) <= 40 else "ok",
        "jetpack": ((h.get("firmware") or {}).get("version")),
    }


_system_lock = threading.Lock()
_system_cache = {"t": 0.0, "data": None}
# device-health is on this host: never route it through an HTTP(S)_PROXY from the environment.
_health_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
BATTERY = None  # battery_reader.BatteryReader, started in main()


def get_system_info():
    """Battery + system snapshot, cached SYSTEM_CACHE_S so many open tabs cost one read.
    The battery comes from our own reader (battery_reader); device-health is asked only while it
    still runs and owns the battery's port (the reader then stands aside)."""
    import battery_reader
    with _system_lock:
        if _system_cache["data"] is not None and time.monotonic() - _system_cache["t"] < SYSTEM_CACHE_S:
            return _system_cache["data"]
        data = {"health_status": None, "jetpack": None, **_local_system()}
        data["source"], data["error"] = "robot", None
        bat = BATTERY.snapshot() if BATTERY is not None else None
        if bat is None and not (BATTERY is not None and BATTERY.owns_port):
            try:
                with _health_opener.open(HEALTH_URL, timeout=1.5) as r:
                    h = _health_to_system(json.loads(r.read().decode("utf-8")))
                data["battery"] = h["battery"]
                data["health_status"] = h.get("health_status")
                data["source"] = "device-health"
            except Exception:
                pass  # device-health is normally off now: our reader reads the battery
        if "battery" not in data:
            data["battery"] = _battery_fields(bat)
        data["uptime_s"] = _read_uptime_s()
        mode = battery_reader.usb_mode()
        data["battery"]["usb_mode"] = mode
        if not data["battery"]["present"] and mode == "ready" and BATTERY is not None and BATTERY.state == "error":
            data["error"] = "The battery is on USB but sends no data: unplug and replug the charger, or restart the robot."
        power = getattr(STATE, "power", None) if STATE is not None else None
        data["power"] = power.state() if power is not None else None
        _system_cache["t"], _system_cache["data"] = time.monotonic(), data
        return data


class TeleopState:
    def __init__(self):
        self.vehicle = os.environ.get("VEHICLE_NAME") or socket.gethostname()
        self.lock = threading.Lock()
        self.cmd_left = 0.0
        self.cmd_right = 0.0
        self.exec_left = 0.0
        self.exec_time = time.monotonic()   # last wheels_cmd_executed from the driver
        self.exec_right = 0.0
        sys.path.insert(0, HERE)
        from motion_est import FrontTof
        self.tof = FrontTof()  # front ToF: latest reading and its age (None: nothing in front)
        self.last_cmd_time = time.monotonic()
        self.cmd_lock = threading.Lock()  # drive commands from pages, applied one at a time in order
        self.zero_since = time.monotonic()  # when the wheels were last told to stop (None: moving)
        self._reassert_i = 0                # next STOP_REASSERT_S step (also at start-up)
        self.enc_seen = {"left": None, "right": None}  # side -> (ticks, when they last changed)
        self.wheel_guard = {"count": 0, "last": None, "side": None}
        self._guard_last = 0.0
        self.cmd_seq = {}  # page id -> (last applied seq, when)
        # Diagnosis (GET /drive/log): the last drive commands as received, watchdog stops and
        # what the wheel driver executed, with the robot's clock in ms.
        self.drive_log = collections.deque(maxlen=6000)  # ~10 min of driving
        self.exec_logged = None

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

        # Odometry: wheel encoders (distance) + IMU gyro (heading) -> pose on the floor
        sys.path.insert(0, HERE)
        from odometry import Odometry

        radius, baseline = read_kinematics(self.vehicle)
        # The gyro's sign depends on how the IMU is mounted: learned once, then kept on the robot.
        self._odom_file = os.path.join(os.path.dirname(route_file_path()), "odometry.json")
        sign = read_calibration(self._odom_file).get("gyro_sign")
        self.odom = Odometry(radius=radius, baseline=baseline, gyro_sign=sign)
        self._sign_saved = sign is not None
        try:
            for side in ("left", "right"):
                rospy.Subscriber(
                    f"/{self.vehicle}/{side}_wheel_encoder_node/tick",
                    WheelEncoderStamped,
                    lambda msg, side=side: self._on_enc(side, msg),
                    queue_size=10,
                )
            rospy.Subscriber(
                f"/{self.vehicle}/imu_node/data",
                Imu,
                lambda msg: self.odom.on_gyro(msg.angular_velocity.z, stamp=_stamp_s(msg)),
                queue_size=10,
            )
            print(f"Odometry on (wheel radius {radius} m, baseline {baseline} m, encoders + gyro)", flush=True)
        except Exception as exc:
            print(f"Odometry subscribers skipped: {exc}", flush=True)

        # Routes: drive a list of waypoints with the odometry; named routes kept on the robot
        from route_follow import RouteFollower, RouteStore, CLIENT_TIMEOUT_S
        from mission_config import MissionConfig, default_config_path
        from led_control import LedController, make_ros_led_publisher

        self.last_poll = 0.0  # a page polled /status: a route may keep driving
        self.book = None        # yield_policy.YieldBook: who yields, per person (set up with face recognition)
        self.encounters = None  # encounter.EncounterManager: the HRI yield behaviour
        cfg_anchor = FACE_GALLERY or (
            "/data/hri/face_gallery.json"
            if os.path.isdir("/data") and os.access("/data", os.W_OK)
            else route_file_path()
        )
        self.mission_config = MissionConfig(default_config_path(cfg_anchor))
        if not self.mission_config.loaded_from_disk and not FACE_AUTO_ENROLL:
            try:
                self.mission_config.update({"auto_enroll": False})
            except Exception:
                pass
        led_pub, led_subs, led_topic, led_err = make_ros_led_publisher(self.vehicle)
        self.led = LedController(
            publish_fn=led_pub,
            get_subscribers=led_subs,
            topic=led_topic,
            config=self.mission_config,
            init_error=led_err,
        )
        print(f"LED controller ready ({led_topic}, error={led_err})", flush=True)

        self.route = RouteFollower(
            get_pose=self.odom.state,
            reset_pose=self.odom.reset,
            set_wheels=self.set_wheels,
            stop_wheels=self.stop,
            get_tof=self.tof.get,
            client_alive=lambda: time.monotonic() - self.last_poll < CLIENT_TIMEOUT_S,
            trim=read_calibration(self._odom_file).get("trim", 0.0),
            on_trim=lambda t: save_calibration(self._odom_file, trim=t),
            gate=self._hri_gate,
            get_obstacle_m=lambda: self.mission_config.get("safety_m", 0.15),
            get_encounter_cap=lambda: self.mission_config.get("encounter_speed", 0.20),
            leg_hold=self._hri_leg_hold,
            driver_alive=lambda: time.monotonic() - self.exec_time < 1.0,
            max_laps=self._experiment_max_laps,
        )
        self.routes = RouteStore(route_file_path())
        print(f"Routes on: saved in {self.routes.path}", flush=True)

        self.running = True
        self.watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
        self.watchdog.start()

        # Power: CPU profile (saved next to the mission settings) + low-battery saver.
        from power_profile import PowerManager
        self.power = PowerManager(os.path.join(os.path.dirname(self.mission_config.path), "power_profile.json"),
                                  log=lambda m: print(m, flush=True))
        self.power.apply()
        threading.Thread(target=self._power_loop, daemon=True).start()

        # Optional face detection: never blocks driving; disabled cleanly if cv2/model missing.
        self.face_detector = None
        self.face_error = None if FACE_ENABLED else "disabled (FACE_DETECT=0)"
        self.faces = []
        self.face_latency_ms = None
        self.face_time = 0.0
        self.face_period_s = 1.0 / max(0.5, FACE_HZ)  # current detection period (power profile, idle)
        self.face_seen = 0.0       # monotonic time a face was last detected
        self.face_paused = False   # True while nobody needs faces (FACE_ON_DEMAND)
        self.last_view = 0.0       # monotonic time the page last polled /status or opened /stream
        self.tracks = []           # [{"face", "id", "sim", "t_id", "seen"}], guarded by self.lock
        self.last_analyzed = None  # (bgr image, faces, monotonic time) of the last detection
        self.person_display = None  # person_display.PersonDisplay: the robot's screen
        self.link_display = None    # link_display.LinkDisplay: the address + QR page on that screen
        self.enroll_progress = {"active": False, "samples": 0, "needed": AUTO_SAMPLES, "problem": None, "t": 0.0}
        if FACE_ENABLED:
            try:
                sys.path.insert(0, HERE)
                from face_detection import FaceDetector

                self.face_detector = FaceDetector(FACE_MODEL_DIR, threads=FACE_THREADS)
                self.face_pub = rospy.Publisher(
                    f"/{self.vehicle}/face_detector/faces", String, queue_size=1
                )
                threading.Thread(target=self._face_loop, daemon=True).start()
                print(f"Face detection on ({self.face_detector.backend}, OpenCV {self.face_detector.opencv_version}, {FACE_HZ:g} Hz, "
                      f"{FACE_THREADS} threads, on demand: {FACE_ON_DEMAND})", flush=True)
            except Exception as exc:
                self.face_error = str(exc)
                print(f"Face detection off: {exc}", flush=True)

        # Optional one-shot recognition on top of detection. The SFace model (~37 MB, ~215 ms per
        # face) is loaded only once someone is enrolled: an empty gallery costs no RAM and no CPU.
        self.embedder = None
        self._embedder_cls = None
        self.embed_lock = threading.Lock()  # one SFace forward at a time (face loop vs. enroll)
        self.gallery = None
        self.min_face_px = 40
        self.id_error = None if FACE_ID_ENABLED else "disabled (FACE_ID=0)"
        if FACE_ID_ENABLED and self.face_detector is not None:
            try:
                from face_identity import (
                    DEFAULT_THRESHOLD, MAX_SAMPLES, MIN_FACE_PX, FaceEmbedder, FaceGallery, default_gallery_path,
                    enroll_quality_problem, face_quality,
                )

                self._face_quality, self._enroll_problem = face_quality, enroll_quality_problem
                self._max_samples = MAX_SAMPLES
                self._embedder_cls = FaceEmbedder
                self.min_face_px = MIN_FACE_PX
                self.gallery = FaceGallery(
                    FACE_GALLERY or default_gallery_path(HERE),
                    threshold=float(FACE_ID_THRESHOLD or DEFAULT_THRESHOLD),
                )
                print(f"Face recognition on: gallery {self.gallery.path}, "
                      f"{self.gallery.count()}/{self.gallery.max_people} participant(s), "
                      f"threshold {self.gallery.threshold}, auto-enroll {self.mission_config.get('auto_enroll', FACE_AUTO_ENROLL)}", flush=True)
                if self.gallery.count() or self._collecting():  # warm up: first recognition not slow
                    threading.Thread(target=self._embed, args=(None, None), daemon=True).start()
            except Exception as exc:
                self.gallery = self._embedder_cls = None
                self.id_error = str(exc)
                print(f"Face recognition off: {exc}", flush=True)
        elif FACE_ID_ENABLED:
            self.id_error = "needs face detection"
        if self.gallery is not None:
            try:
                from yield_policy import YieldBook, default_book_path
                from encounter import EncounterManager

                self.book = YieldBook(default_book_path(self.gallery.path), config=self.mission_config)
                self.encounters = EncounterManager(
                    self.book, self._faces_now, self.tof.get, self._travel_now,
                    log_path=os.path.join(os.path.dirname(self.gallery.path) or ".", "encounters.jsonl"),
                    known=lambda code: code in self._participants(),
                    config=self.mission_config,
                    on_led=self._engine_led,
                    is_enrolling=self._is_enrolling)
                print(f"Yield behaviour {'on' if self.book.enabled else 'off'}: {len(self.book.listing())} "
                      f"person(s) in {self.book.path}", flush=True)
            except Exception as exc:
                self.book = self.encounters = None
                print(f"Yield behaviour off: {exc}", flush=True)
            if FACE_DISPLAY:
                try:
                    self._start_display()
                except Exception as exc:
                    self.person_display = None
                    print(f"Person display off: {exc}", flush=True)

        if LINK_DISPLAY:
            try:
                self._start_link_display()
            except Exception as exc:
                self.link_display = None
                print(f"Link page off: {exc}", flush=True)

        # Operator-driven mission (operator_mode.py) and the motion understanding test (motion_probe.py),
        # both ticked ~10x a second by one helper thread.
        from operator_mode import OperatorMission
        from motion_probe import MotionProbe
        self.operator = OperatorMission(
            lambda: self.encounters,
            client_alive=lambda: time.monotonic() - self.last_poll < CLIENT_TIMEOUT_S,
            get_slow_cap=lambda: self.mission_config.get("encounter_speed", 0.25),
        )
        self.probe = MotionProbe(self._faces_now, self.tof.get, config=self.mission_config,
                                 trace_path=(os.path.join(os.path.dirname(self.gallery.path) or ".", "probe_traces.jsonl")
                                             if self.gallery is not None else None))
        threading.Thread(target=self._mission_aux_loop, daemon=True).start()

    def _mission_aux_loop(self):
        while self.running:
            try:
                route = getattr(self, "route", None)
                if self.operator.active and route is not None and route.active():
                    self.operator.stop("Otonom görev başladı: operatör modu kapandı.")
                if self.probe.busy() and ((route is not None and route.active()) or self.operator.active):
                    self.probe.cancel()  # the robot moves: the person's motion can no longer be measured
                self.operator.tick()
                self.probe.tick()
            except Exception as exc:
                print(f"mission aux loop: {exc}", flush=True)
            time.sleep(0.1)

    # ---- HRI: who yields (encounter.py, yield_policy.py) ----
    EXP_EXTRA_LAPS = 3   # 12-22: at most this many laps more when the label (or the acting laps) came late

    def _experiment_max_laps(self):
        """experiment_laps, longer while the acting encounters (experiment_laps - detect_laps) are not all
        done yet: a lap without an encounter during the detect laps left the label short (12-22 robot log)."""
        try:
            exp = int(self.mission_config.get("experiment_laps", 5))
            det = int(self.mission_config.get("detect_laps", 3))
        except (TypeError, ValueError):
            return 0
        if exp <= 0:
            return 0
        r, enc = getattr(self, "route", None), self.encounters
        laps = r.laps if r is not None else 0
        need = max(0, exp - det)
        done = enc.act_done if enc is not None else need
        if done >= need or laps >= exp + self.EXP_EXTRA_LAPS:
            return min(max(exp, laps), exp + self.EXP_EXTRA_LAPS)
        return max(exp, laps + 1)

    def _experiment_lap(self):
        """Laps done in a back-and-forth experiment run (0, 1, ...), or None when no experiment runs."""
        r = self.route
        if not (r.loop and r.state in ("running", "waiting", "paused") and r._lap_limit() > 0):
            return None
        enc = self.encounters
        if enc is not None and getattr(self, "_exp_run", None) != r._run:
            self._exp_run = r._run        # a new run: count its acting encounters from 0
            enc.act_done = 0
        return r.laps

    def _hri_gate(self, now, turning):
        enc = self.encounters
        if enc is not None and enc.lap_fn is None:
            enc.lap_fn = self._experiment_lap
        return enc.gate(now, turning) if enc is not None else ("drive", None)

    def _hri_leg_hold(self, now, at_limit):
        enc = self.encounters
        return enc.leg_hold(now, at_limit) if enc is not None else False

    def _engine_led(self, mode, duration=None):
        """LEDs the encounter engine asks for. In operator mode the operator flashes them (R/B), so only "off" passes."""
        op = getattr(self, "operator", None)
        if op is not None and op.active and mode != "off":
            return
        self.led.set_mode(mode, duration=duration, source="mission")

    def _faces_now(self):
        with self.lock:
            return list(self.faces), time.monotonic() - self.face_time

    def _travel_now(self):
        odom = getattr(self, "odom", None)
        return float(odom.state().get("distance") or 0.0) if odom is not None else 0.0

    def _participants(self):
        return [p["code"] for p in self.gallery.listing()] if self.gallery is not None else []

    def _all_people_codes(self):
        codes = set(self._participants())
        if self.book is not None:
            with self.book.lock:
                codes |= set(self.book.people)
        return sorted(codes)

    def hri_status(self):
        if self.encounters is None:
            return {"enabled": False, "available": False, "error": self.id_error or "needs face recognition"}
        return {"available": True, **self.encounters.status(self._all_people_codes())}

    def hri_score(self, code, index, score):
        if self.book is None:
            raise RuntimeError("The yield behaviour is off.")
        if code not in self._all_people_codes():
            raise ValueError(f"No participant {code}.")
        self.book.set_score(code, int(index), None if score is None else float(score))

    def _is_enrolling(self):
        with self.lock:
            p = self.enroll_progress
            return (
                bool(p.get("active"))
                and int(p.get("samples") or 0) >= 1
                and p.get("problem") is None
                and (time.monotonic() - float(p.get("t") or 0.0) < 2.5)
            )

    def _enroll_status(self):
        with self.lock:
            p = dict(self.enroll_progress)
        if p.get("active") and (time.monotonic() - float(p.get("t") or 0.0) >= 2.5):
            p["active"] = False
        p.pop("t", None)
        return p

    def mission_status(self):
        from mission_config import DEFAULTS as MISSION_DEFAULTS
        return {
            "config": self.mission_config.all(),
            "defaults": MISSION_DEFAULTS,
            "led": self.led.status(),
            "hri": self.hri_status(),
            "gallery": self.gallery_status(),
            "route": self.route.status() if getattr(self, "route", None) else None,
            "odom": self.odom.state() if getattr(self, "odom", None) else None,
            "tof_m": self.tof.get(),
            "tof_state": self.tof.state(),
            "enroll": self._enroll_status(),
            "link_url": self.link_display.url() if self.link_display is not None else None,
        }

    def _start_display(self):
        """Frames from person_display go to the Duckiebot display driver as DisplayFragment messages,
        in the body region of the home page (the battery header and page dots stay)."""
        from duckietown_msgs.msg import DisplayFragment
        from sensor_msgs.msg import Image as ImageMsg, RegionOfInterest
        from person_display import PersonDisplay

        try:
            from display_renderer import PAGE_HOME
        except Exception:
            PAGE_HOME = 0
        pub = rospy.Publisher(f"/{self.vehicle}/display_driver_node/fragments", DisplayFragment, queue_size=1)
        try:  # the display driver decodes with this library: encode with it too
            from duckietown.utils.image.ros import mono8_to_imgmsg as to_imgmsg
        except Exception:
            def to_imgmsg(frame):  # its convention: step = width * bits per channel (not bytes)
                h, w = frame.shape
                return ImageMsg(height=h, width=w, encoding="mono8", step=w * 8, data=frame.tobytes())

        def publish(frame):
            h, w = frame.shape
            msg = DisplayFragment()
            msg.header.stamp = rospy.Time.now()
            msg.id = "hri_person"
            msg.region = DisplayFragment.REGION_BODY
            msg.page = PAGE_HOME
            msg.data = to_imgmsg(frame)
            msg.location = RegionOfInterest(x_offset=0, y_offset=0, width=w, height=h)
            msg.z = DISPLAY_Z
            msg.ttl = DISPLAY_TTL_S
            pub.publish(msg)

        book = self.book
        self.person_display = PersonDisplay(
            publish, lambda code: book.label(code) if book is not None else None,
            encounter=self.encounters.display_state if self.encounters is not None else None,
            hold_after=lambda: self.mission_config.get("display_hold_s", 5.0))
        threading.Thread(target=self.person_display.loop, daemon=True).start()
        print("Person display on (labels from the yield scores)", flush=True)

    def _start_link_display(self):
        """The web UI's address and its QR code on a display page of their own: header and body
        fragments (the page dots in the footer stay the driver's)."""
        from duckietown_msgs.msg import DisplayFragment
        from sensor_msgs.msg import Image as ImageMsg, RegionOfInterest
        from link_display import LinkDisplay

        pub = rospy.Publisher(f"/{self.vehicle}/display_driver_node/fragments", DisplayFragment, queue_size=2)
        try:
            from duckietown.utils.image.ros import mono8_to_imgmsg as to_imgmsg
        except Exception:
            def to_imgmsg(frame):
                h, w = frame.shape
                return ImageMsg(height=h, width=w, encoding="mono8", step=w * 8, data=frame.tobytes())

        def send(frag_id, region, part):
            h, w = part.shape
            msg = DisplayFragment()
            msg.header.stamp = rospy.Time.now()
            msg.id = frag_id
            msg.region = region
            msg.page = LINK_PAGE
            msg.data = to_imgmsg(part)  # row slices of a C-contiguous frame stay contiguous
            msg.location = RegionOfInterest(x_offset=0, y_offset=0, width=w, height=h)
            msg.z = LINK_Z
            msg.ttl = LINK_TTL_S
            pub.publish(msg)

        def publish(frame):  # 60 x 128: rows 0-15 header, 16-59 body
            send("hri_link_header", DisplayFragment.REGION_HEADER, frame[:16])
            send("hri_link_body", DisplayFragment.REGION_BODY, frame[16:60])

        self.link_display = LinkDisplay(publish, PORT)
        threading.Thread(target=self.link_display.loop, daemon=True).start()
        print(f"Link page on (display page {LINK_PAGE}: address and QR code)", flush=True)

    def _embed(self, img, face):
        """SFace embedding of one face (None if too small). Loads the model on first use.
        Called with img=None only to load the model."""
        with self.embed_lock:
            if self.embedder is None:
                if self._embedder_cls is None:
                    raise RuntimeError(self.id_error or "face recognition is off")
                try:
                    self.embedder = self._embedder_cls(FACE_MODEL_DIR)
                    print("Face recognition model loaded", flush=True)
                except Exception as exc:
                    self._embedder_cls = None
                    self.id_error = f"model load failed: {exc}"
                    print(f"Face recognition off: {exc}", flush=True)
                    raise RuntimeError(self.id_error)
            if img is None:
                return None
            return self.embedder.embed(img, face)

    def _reset_ids(self, code=None):
        """After the gallery changed: every tracked face is re-identified on the next cycles."""
        with self.lock:
            for t in self.tracks:
                t["t_id"] = 0.0
                t.pop("acc", None)
                if code is None or t["id"] == code:
                    t["id"], t["sim"] = None, None

    def enroll_face(self, code):
        """Enroll from the next ENROLL_SAMPLES good frames (~2-3 s). One face must be in view (or
        clearly the closest one), close enough, roughly frontal and sharp. Refuses a face already enrolled under
        another code, so one person cannot take two of the 5 places."""
        if self.gallery is None:
            raise RuntimeError(self.id_error or "face recognition is off")
        if not self.gallery.valid_code(code):
            raise ValueError("Use a participant code: 1-16 letters, digits, - or _ (no names).")
        if self.gallery.count() >= self.gallery.max_people and code not in {p["code"] for p in self.gallery.listing()}:
            raise ValueError(f"Full ({self.gallery.count()}/{self.gallery.max_people} enrolled): delete a participant first.")
        vecs, problem, seen, aligned = [], None, None, True
        deadline = time.monotonic() + ENROLL_TIMEOUT_S
        while len(vecs) < ENROLL_SAMPLES and time.monotonic() < deadline:
            self.last_view = time.monotonic()  # keep detection running while enrolling
            with self.lock:
                last = self.last_analyzed
            if last is None or last[2] == seen:
                time.sleep(0.05)
                continue
            img, faces, seen = last
            if time.monotonic() - seen > FACE_STALE_S:
                problem = "No recent camera frame (is the camera on?)."
                continue
            if not faces:
                problem = "No face in view: look at the camera."
                continue
            # faces are sorted largest first: the participant must be clearly the closest face
            area = lambda f: f["w"] * f["h"]
            if len(faces) > 1 and area(faces[0]) < ENROLL_DOMINANCE * area(faces[1]):
                problem = (f"Need exactly one face in view (now {len(faces)}): only the participant "
                           "should be close to the camera.")
                continue
            faces = faces[:1]
            if "lm" in faces[0]:
                bad = self._enroll_problem(self._face_quality(img, faces[0]))
                if bad:
                    problem = bad[0].upper() + bad[1:] + "."
                    continue
            vec = self._embed(img, faces[0])  # ~215 ms; embeddings are not kept per frame
            if vec is None:
                problem = "Face too small: come closer to the camera."
                continue
            vecs.append(vec)
            aligned = aligned and "lm" in faces[0]
        if len(vecs) < ENROLL_MIN_SAMPLES:
            raise RuntimeError(problem or "No usable face: look at the camera and hold still.")
        mean = np.sum(vecs, axis=0)
        mean = mean / max(1e-9, float(np.linalg.norm(mean)))
        other, sim, _ = self.gallery.match(mean)
        if other is not None and other != code:
            raise ValueError(f"This face is already enrolled as {other} (similarity {sim:.2f}).")
        n = self.gallery.enroll_many(code, vecs, aligned)  # GalleryFull (a ValueError) when full
        self._reset_ids()
        return n

    def delete_face(self, code):
        if self.gallery is None:
            raise RuntimeError(self.id_error or "face recognition is off")
        removed = self.gallery.remove(code)
        if removed:
            self._reset_ids(code)
        if self.book is not None:
            with self.book.lock:
                in_book = code in self.book.people
            if in_book:
                self.book.remove(code)  # a new Person-N with this code must not inherit the record
                removed = True
        return removed

    def gallery_status(self):
        people = self.gallery.listing() if self.gallery is not None else []
        for p in people:
            rec = self.book.summary(p["code"]) if self.book is not None else None
            p["label"] = rec["label"] if rec else None
            p["score"] = rec["score"] if rec else None
        return {
            "enabled": self.gallery is not None,
            "error": self.id_error,
            "people": people,
            "max": self.gallery.max_people if self.gallery is not None else None,
            "display": self.person_display is not None,
        }

    def _wants_faces(self):
        """FACE_ON_DEMAND: detect only while the page is open or a ROS node listens for faces."""
        if not FACE_ON_DEMAND or time.monotonic() - self.last_view < VIEWER_TIMEOUT_S:
            return True
        auto_on = bool(self.mission_config.get("auto_enroll", FACE_AUTO_ENROLL)) if getattr(self, "mission_config", None) else FACE_AUTO_ENROLL
        if auto_on or self.person_display is not None or (self.book is not None and self.book.enabled):
            return True  # the robot's screen / the yield behaviour need faces, page open or not
        try:
            return self.face_pub.get_num_connections() > 0
        except Exception:
            return True

    @staticmethod
    def _iou(a, b):
        x1, y1 = max(a["x"], b["x"]), max(a["y"], b["y"])
        x2 = min(a["x"] + a["w"], b["x"] + b["w"])
        y2 = min(a["y"] + a["h"], b["y"] + b["h"])
        inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        union = a["w"] * a["h"] + b["w"] * b["h"] - inter
        return inter / union if union > 0 else 0.0

    def _update_tracks(self, faces, now):
        """Match this detection's faces (largest first) to tracks by box overlap; new faces start
        new tracks. Unmatched tracks are kept TRACK_KEEP_S. Returns the tracks of `faces`, in order."""
        with self.lock:
            free = list(self.tracks)
            matched = []
            for f in faces:
                best = max(free, key=lambda t: self._iou(t["face"], f), default=None)
                if best is not None and self._iou(best["face"], f) >= TRACK_IOU:
                    free.remove(best)
                    best["face"], best["seen"] = f, now
                    matched.append(best)
                else:
                    matched.append({"face": f, "id": None, "sim": None, "t_id": 0.0, "seen": now})
            self.tracks = matched + [t for t in free if now - t["seen"] < TRACK_KEEP_S]
            return matched

    def _collecting(self):
        """True while unknown faces are sampled for automatic enrollment."""
        auto_on = bool(self.mission_config.get("auto_enroll", FACE_AUTO_ENROLL)) if getattr(self, "mission_config", None) else FACE_AUTO_ENROLL
        return auto_on and self.gallery is not None and self.gallery.count() < self.gallery.max_people

    def _next_auto_code(self):
        used = {p["code"] for p in self.gallery.listing()}
        n = 1
        while f"{AUTO_PREFIX}{n}" in used:
            n += 1
        return f"{AUTO_PREFIX}{n}"

    def _auto_enroll(self, cand, exclude=()):
        """Enroll a new Person-N from consistent samples of one unknown track. Returns the code
        (or an existing participant the samples turn out to be), else None. `exclude`: people
        recognized elsewhere in the same frame, who cannot be this face."""
        vs = cand[-AUTO_SAMPLES:]
        total = np.sum(vs, axis=0)
        fit = []
        for v in vs:  # similarity of each sample to the mean of the others
            rest = total - v
            fit.append(float(np.dot(v, rest)) / max(1e-9, float(np.linalg.norm(rest))))
        if min(fit) < AUTO_CONSISTENCY:
            del cand[len(cand) - len(vs) + int(np.argmin(fit))]  # drop the odd one out, collect on
            return None
        mean = np.sum(vs, axis=0)
        mean = mean / max(1e-9, float(np.linalg.norm(mean)))
        other = self.gallery.match(mean)[0]
        if other is not None:
            return other
        # The same person seen at another distance or light matches their own mean better than any
        # stranger does: add the samples to them instead of creating a duplicate Person-N.
        near = [(sim, c) for c, sim in self.gallery.mean_similarities(mean).items()
                if c not in exclude and sim >= AUTO_MERGE_SIM]
        if near:
            code = max(near)[1]
            self.gallery.enroll_many(code, vs, aligned=True)
            print(f"Auto-merged new samples into {code} (similarity {max(near)[0]:.2f})", flush=True)
            return code
        code = self._next_auto_code()
        try:
            self.gallery.enroll_many(code, vs, aligned=True)
        except ValueError:  # GalleryFull: someone was enrolled meanwhile
            return None
        print(f"Auto-enrolled {code} ({self.gallery.count()}/{self.gallery.max_people})", flush=True)
        return code

    def _recognize_one(self, img, tracks, now):
        """Embed at most ONE face per cycle: a new face first, then the stalest re-check. A track
        is identified from its recent embeddings together (acc), so one bad frame does not flip
        the name. Faces turned sideways are skipped: their embeddings are unreliable. Unknown
        faces are sampled for automatic enrollment while the gallery has room."""
        collecting = self._collecting()

        def due(t):
            if t["t_id"] == 0.0:
                return True
            wait = FACE_ID_REFRESH_S if t["id"] else (AUTO_SAMPLE_S if collecting else FACE_ID_RETRY_S)
            return now - t["t_id"] > wait

        pending = [t for t in tracks if due(t)]
        if not pending:
            return
        t = min(pending, key=lambda t: t["t_id"])  # never-tried (0.0) first, else the oldest
        face = t["face"]
        q = None
        if "lm" in face:
            q = self._face_quality(img, face)
            if q is None or abs(q["yaw"]) > FACE_ID_MAX_YAW:
                with self.lock:
                    t["t_id"] = now - FACE_ID_RETRY_S + 0.5  # look again soon, keep the current id
                return
        vec = self._embed(img, face)
        if vec is None:
            with self.lock:
                t["t_id"] = now
            return
        acc = t.get("acc")
        acc = vec if acc is None else acc * TRACK_EMB_DECAY + vec
        probe = acc / max(1e-9, float(np.linalg.norm(acc)))
        code, sim = self.gallery.match(probe)[:2] if self.gallery.count() else (None, 0.0)
        cand = t.setdefault("cand", [])
        if code is None and collecting:
            prob = "no face landmarks" if q is None else self._enroll_problem(q)
            if prob is None:
                cand.append(vec)
                with self.lock:
                    self.enroll_progress = {"active": True, "samples": len(cand), "needed": AUTO_SAMPLES,
                                            "problem": None, "t": now}
                if len(cand) >= AUTO_SAMPLES:
                    others = {o["id"] for o in tracks if o is not t and o["id"]}
                    code = self._auto_enroll(cand, exclude=others)
                    if code is not None:
                        sim = self.gallery.match(probe)[1]
                        cand.clear()
                        with self.lock:
                            self.enroll_progress = {"active": False, "samples": 0, "needed": AUTO_SAMPLES,
                                                    "problem": None, "t": 0.0}
            else:
                with self.lock:
                    self.enroll_progress = {"active": True, "samples": len(cand), "needed": AUTO_SAMPLES,
                                            "problem": prob, "t": now}
        elif code is not None:
            cand.clear()
            with self.lock:
                self.enroll_progress = {"active": False, "samples": 0, "needed": AUTO_SAMPLES,
                                        "problem": None, "t": 0.0}
            if (sim >= TOPUP_SIM and q is not None and self._enroll_problem(q) is None
                    and self.gallery.sample_count(code) < self._max_samples):
                self.gallery.enroll_many(code, [vec], aligned=True)  # steadier with each sample, up to 5
        with self.lock:
            t["acc"], t["id"], t["sim"], t["t_id"] = acc, code, round(sim, 3), now

    def _face_period(self):
        """Seconds between detections: the power profile's rate while a face was seen in the last
        FACE_IDLE_AFTER_S, its slower idle rate otherwise (the first detection switches back at once)."""
        from power_profile import FACE_IDLE_AFTER_S
        power = getattr(self, "power", None)
        hz, idle_hz = power.face_rates(FACE_HZ) if power is not None else (FACE_HZ, FACE_HZ)
        recent = time.monotonic() - self.face_seen < FACE_IDLE_AFTER_S
        return 1.0 / max(0.5, hz if recent else idle_hz)

    def _face_stale_s(self):
        """Faces older than this are not shown: at least FACE_STALE_S, more at a slow idle rate."""
        return max(FACE_STALE_S, 2.5 * self.face_period_s)

    def _power_loop(self):
        """Feeds battery readings to the power profile (low-battery saver), every 10 s."""
        while self.running:
            time.sleep(10.0)
            b = BATTERY.snapshot() if BATTERY is not None else None
            if b is not None:
                try:
                    self.power.on_battery(b.get("percentage"), b.get("charging"))
                except Exception as exc:
                    print(f"power loop: {exc}", flush=True)

    def _face_loop(self):
        last_seq = -1
        while self.running and not rospy.is_shutdown():
            period = self.face_period_s = self._face_period()
            if not self._wants_faces():
                if not self.face_paused:
                    self.face_paused = True
                    with self.lock:
                        self.faces, self.tracks, self.last_analyzed = [], [], None
                time.sleep(0.25)
                continue
            self.face_paused = False
            t0 = time.monotonic()
            with self.frame_cond:
                if self.frame_seq == last_seq:
                    self.frame_cond.wait(timeout=1.0)
                frame, seq = self.latest_jpeg, self.frame_seq
            if frame is None or seq == last_seq:
                continue
            last_seq = seq
            t1 = time.monotonic()  # latency = decode + detect (+ recognize), not the frame wait
            try:
                img = self.face_detector.decode(frame)
                if img is None:
                    continue
                faces, _ = self.face_detector.detect_image(img)
            except Exception as exc:
                self.face_error = f"detect failed: {exc}"
                time.sleep(1.0)
                continue
            now = time.monotonic()
            if faces:
                self.face_seen = now
            tracks = self._update_tracks(faces, now)
            if faces and self.gallery is not None and self._embedder_cls is not None and (
                    self.gallery.count() or self._collecting()):
                try:
                    self._recognize_one(img, tracks, now)
                    self.id_error = None
                except Exception as exc:
                    self.id_error = f"recognition failed: {exc}"
            if not faces or not self._collecting():
                with self.lock:
                    if self.enroll_progress.get("active"):
                        self.enroll_progress = {"active": False, "samples": 0, "needed": AUTO_SAMPLES,
                                                "problem": None, "t": 0.0}
            with self.lock:  # copy ids from the tracks onto this frame's faces
                for f, t in zip(faces, tracks):
                    if t["id"]:
                        f["id"], f["sim"] = t["id"], t["sim"]
                    else:
                        f.pop("id", None)
                        f.pop("sim", None)
            done = time.monotonic()
            self.face_error = None
            with self.lock:
                self.faces = faces
                self.face_latency_ms = int((done - t1) * 1000)
                self.face_time = done
                self.last_analyzed = (img, faces, done)
            if self.person_display is not None:
                self.person_display.update(faces)
            self.face_pub.publish(String(data=json.dumps({"t": rospy.get_time(), "faces": faces})))
            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    def _on_exec(self, msg):
        with self.lock:
            self.exec_time = time.monotonic()
            self.exec_left = float(msg.vel_left)
            self.exec_right = float(msg.vel_right)
        ex = (round(float(msg.vel_left), 2), round(float(msg.vel_right), 2))
        if ex != self.exec_logged:
            self.exec_logged = ex
            self._dlog("exec", l=ex[0], r=ex[1])

    def _dlog(self, kind, **kw):
        kw["t"] = int(time.monotonic() * 1000)
        kw["k"] = kind
        self.drive_log.append(kw)

    def _on_camera(self, msg):
        with self.frame_cond:
            self.latest_jpeg = bytes(msg.data)
            self.frame_seq += 1
            self.frame_cond.notify_all()

    def _on_tof(self, msg):
        self.tof.update(msg.range, getattr(msg, "min_range", None), getattr(msg, "max_range", None))

    def _publish_raw(self, left, right):
        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left = left
        msg.vel_right = right
        self.pub.publish(msg)

    def _on_enc(self, side, msg):
        self.odom.on_ticks(side, msg.data, msg.resolution)
        prev = self.enc_seen.get(side)
        if prev is None:
            self.enc_seen[side] = (msg.data, 0.0)  # the first message is not a movement
        elif prev[0] != msg.data:
            self.enc_seen[side] = (msg.data, time.monotonic())

    def _mark_stopped_locked(self, now):
        self.zero_since = now
        self._reassert_i = 0

    def set_wheels(self, left, right):
        left = max(-1.0, min(1.0, float(left)))
        right = max(-1.0, min(1.0, float(right)))
        with self.lock:
            now = time.monotonic()
            if left == 0.0 and right == 0.0:
                if self.cmd_left != 0.0 or self.cmd_right != 0.0 or self.zero_since is None:
                    self._mark_stopped_locked(now)
            else:
                self.zero_since = None
            self.cmd_left = left
            self.cmd_right = right
            self.last_cmd_time = now
        self._publish_raw(left, right)

    def drive_cmd(self, left, right, cid=None, seq=None, op=None, why=None, ct=None):
        """A drive command from a page -> (accepted, left, right, blocked).

        A page numbers its commands (cid, seq). One that arrives after a newer one from the
        same page is dropped: on a slow Wi-Fi an old "forward" can arrive after the "stop"
        sent when the key was released, and must not start the robot again. The check and
        the publish happen under one lock, so two commands can never pass each other here.
        """
        left = float(left) if math.isfinite(left) else 0.0
        right = float(right) if math.isfinite(right) else 0.0
        with self.cmd_lock:
            if cid is not None and seq is not None:
                now = time.monotonic()
                last = self.cmd_seq.get(cid)
                if last is not None and seq <= last[0]:
                    self._dlog("cmd", c=cid[:4], s=seq, l=round(left, 2), r=round(right, 2), w=why, ct=ct, ok=0)
                    return False, left, right, None
                if len(self.cmd_seq) > 32:  # forget pages that stopped sending a minute ago
                    self.cmd_seq = {k: v for k, v in self.cmd_seq.items() if now - v[1] < 60.0}
                self.cmd_seq[cid] = (seq, now)
            # The person takes over. A drive key while a route drives pauses it (manual drive; the
            # plan is kept, "Otonoma Al" resumes it from wherever the robot then is); while it is
            # paused the keys just drive. STOP (why "st") and a stop while it drives end the route.
            route = getattr(self, "route", None)
            if route is not None and route.active():
                rstate = route.state_now()
                moving = left != 0.0 or right != 0.0
                if why == "st":
                    route.stop("Durduruldu: STOP basıldı.")
                elif rstate == "paused":
                    pass
                elif moving:
                    route.pause("Elle sürüş: otonom duraklatıldı. Otonoma Al ile devam eder.", stop_wheels=False)
                else:
                    route.stop("Durduruldu: dur komutu geldi.")
            blocked = None
            if op is not None and op.active:
                left, right, blocked = op.filter_wheels(left, right)
            self.set_wheels(left, right)
            self._dlog("cmd", c=(cid or "")[:4], s=seq, l=round(left, 2), r=round(right, 2), w=why, ct=ct, ok=1,
                       b=1 if blocked else None)
            return True, left, right, blocked

    def stop(self):
        self._dlog("stop")
        with self.lock:
            self.cmd_left = 0.0
            self.cmd_right = 0.0
            self.last_cmd_time = time.monotonic()
            self._mark_stopped_locked(self.last_cmd_time)
        for _ in range(3):
            self._publish_raw(0.0, 0.0)
            time.sleep(0.03)
        led = getattr(self, "led", None)
        if led is not None:
            led.off()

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
                    self._mark_stopped_locked(time.monotonic())
                    should_stop = True
            if should_stop:
                self._publish_raw(0.0, 0.0)
                self._dlog("watchdog")
            else:
                self._guard_step(time.monotonic())

    def _guard_step(self, now):
        """While the wheels should stand still: send the zero again after a stop, and at once
        when an encoder says a wheel is turning. Checked and published under the lock, so a
        new drive command can never be overtaken by this zero."""
        with self.lock:
            zs = self.zero_since
            if zs is None or self.cmd_left != 0.0 or self.cmd_right != 0.0:
                return None
            if self._reassert_i < len(STOP_REASSERT_S) and now - zs >= STOP_REASSERT_S[self._reassert_i]:
                self._reassert_i += 1
                self._publish_raw(0.0, 0.0)
                return "reassert"
            if now - zs < GUARD_AFTER_S or now - self._guard_last < GUARD_EVERY_S:
                return None
            turning = [s for s, v in self.enc_seen.items() if v is not None and now - v[1] < GUARD_WINDOW_S]
            if not turning:
                return None
            self._guard_last = now
            self._publish_raw(0.0, 0.0)
            self.wheel_guard = {"count": self.wheel_guard["count"] + 1, "last": now, "side": ",".join(turning)}
        self._dlog("guard", side=",".join(turning))
        return "guard"

    def get_status(self):
        with self.lock:
            fresh = time.monotonic() - self.face_time < self._face_stale_s()
            face = {
                "enabled": self.face_detector is not None and self.face_error is None,
                "error": self.face_error,
                "fresh": fresh,
                "faces": self.faces if fresh else [],
                "latency_ms": self.face_latency_ms,
                "identity": self.gallery is not None and self.id_error is None,
                "identity_error": self.id_error,
                "paused": self.face_paused,
            }
            return {
                "face": face,
                "vehicle": self.vehicle,
                "wheel_guard": {"count": self.wheel_guard["count"], "side": self.wheel_guard["side"],
                                "ago_s": round(time.monotonic() - self.wheel_guard["last"], 1) if self.wheel_guard["last"] else None},
                "cmd_left": self.cmd_left,
                "cmd_right": self.cmd_right,
                "exec_left": self.exec_left,
                "exec_right": self.exec_right,
                "tof_m": self.tof.get(),
                "tof_state": self.tof.state(),
                "has_camera": self.latest_jpeg is not None,
                "odom": self.odom.state() if getattr(self, "odom", None) else None,
                "route": self.route.status() if getattr(self, "route", None) else None,
            }

    def get_status_all(self):
        out = self.get_status()
        enc = self.encounters  # read outside self.lock: the encounter takes self.lock for the faces
        out["hri"] = enc.brief() if enc is not None else None
        out["led"] = self.led.status() if getattr(self, "led", None) is not None else None
        out["enroll"] = self._enroll_status()
        out["operator"] = self.operator.status() if getattr(self, "operator", None) is not None else None
        out["probe"] = self.probe.status() if getattr(self, "probe", None) is not None else None
        return out

    def save_gyro_sign(self):
        """Keep the learned gyro sign for the next start (called from the status poll)."""
        odom = getattr(self, "odom", None)
        if odom is None or self._sign_saved or odom.gyro_sign is None:
            return
        self._sign_saved = True
        if save_calibration(self._odom_file, gyro_sign=odom.gyro_sign):
            print(f"Odometry: gyro sign {odom.gyro_sign:+.0f} saved in {self._odom_file}", flush=True)


STATE = None


def _stamp_s(msg):
    """A ROS message's header stamp in seconds, or None (no header, or not set)."""
    try:
        t = msg.header.stamp.to_sec()
        return t if t > 0 else None
    except Exception:
        return None


def read_calibration(path):
    """Learned values kept on the robot: gyro_sign (+1/-1) and trim (route drift correction)."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    out = {}
    if isinstance(data, dict):
        if data.get("gyro_sign") in (1, -1, 1.0, -1.0):
            out["gyro_sign"] = float(data["gyro_sign"])
        if isinstance(data.get("trim"), (int, float)) and abs(data["trim"]) <= 1.0:
            out["trim"] = float(data["trim"])
    return out


def save_calibration(path, **values):
    """Merge values into the calibration file. True when written."""
    data = read_calibration(path)
    data.update(values)
    try:
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f)
        os.replace(tmp, path)
        return True
    except OSError as exc:
        print(f"Calibration not saved ({path}): {exc}", flush=True)
        return False


def route_file_path():
    """/data/hri/routes.json on the robot (host-mounted, survives restarts), else next to the code."""
    env = os.environ.get("ROUTE_FILE")
    if env:
        return env
    if os.path.isdir("/data") and os.access("/data", os.W_OK):
        return "/data/hri/routes.json"
    return os.path.join(HERE, "routes.json")


def read_kinematics(vehicle):
    """Wheel radius and baseline from the robot's kinematics calibration (else DB21M defaults)."""
    radius, baseline = 0.0318, 0.1
    for name in (vehicle, "default"):
        path = f"/data/config/calibrations/kinematics/{name}.yaml"
        try:
            with open(path, "r", encoding="utf-8") as f:
                vals = dict(line.split(":", 1) for line in f if ":" in line)
            radius = float(vals.get("radius", radius))
            baseline = float(vals.get("baseline", baseline))
            break
        except (OSError, ValueError):
            continue
    return radius, baseline


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class TeleopHandler(http.server.BaseHTTPRequestHandler):
    # The drive commands and the status poll keep their connection open (HTTP/1.1 keep-alive):
    # no new TCP handshake per command, and one connection keeps them in order. Every other
    # answer closes its connection as before. No Nagle delay on the small answers.
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True
    timeout = 60  # an idle kept-alive connection is closed after this
    KEEPALIVE_PATHS = ("/cmd", "/status")

    def log_message(self, format, *args):
        return

    def parse_request(self):
        ok = super().parse_request()
        self._keep = ok and self.path.split("?", 1)[0] in self.KEEPALIVE_PATHS
        return ok

    def end_headers(self):
        if not getattr(self, "_keep", False) and not self.close_connection:
            self.send_header("Connection", "close")  # also sets close_connection
        super().end_headers()

    def _send_json(self, code, payload):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _route_post(self):
        route, routes = getattr(STATE, "route", None), getattr(STATE, "routes", None)
        if route is None:
            self._send_json(503, {"ok": False, "error": "Routes are not running (no odometry)."})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            data = json.loads((self.rfile.read(length) if length > 0 else b"{}").decode("utf-8"))
            action = self.path[len("/route/"):]
            if action == "start":
                route.start(data.get("points"), data.get("speed", 0.3), loop=bool(data.get("loop", False)))
            elif action == "stop":
                route.stop("Durduruldu.")
            elif action == "pause":
                # "Elle Devral": the person drives now; the page reads "Elle..." as manual drive
                route.pause("Elle devralındı: robot durdu. Yön tuşlarıyla sür, Otonoma Al ile devam eder."
                            if data.get("why") == "hand" else "Duraklatıldı.")
            elif action == "resume":
                route.resume()
            elif action == "save":
                routes.save(data.get("name"), data.get("points"))
            elif action == "delete":
                routes.delete(str(data.get("name", "")))
            else:
                self.send_error(404)
                return
            out = {"ok": True, "route": route.status()}
            if action in ("save", "delete"):
                out["routes"] = routes.list()
            self._send_json(200, out)
        except (ValueError, TypeError, IndexError) as exc:
            self._send_json(400, {"ok": False, "error": str(exc)})

    def _hri_post(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            data = json.loads((self.rfile.read(length) if length > 0 else b"{}").decode("utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Send a JSON object.")
            action = self.path[len("/hri/"):]
            if action == "corridor":
                route = getattr(STATE, "route", None)
                if route is None:
                    raise RuntimeError("Routes are not running (no odometry).")
                length_m = float(data.get("length", 1.5))
                if not CORRIDOR_MIN_M <= length_m <= CORRIDOR_MAX_M:
                    raise ValueError(f"Corridor length must be {CORRIDOR_MIN_M:g}-{CORRIDOR_MAX_M:g} m.")
                route.start([[0.0, length_m], [0.0, 0.0]], data.get("speed", 0.3), loop=True)
                self._send_json(200, {"ok": True, "route": route.status()})
                return
            if STATE.book is None:
                raise RuntimeError("The yield behaviour is off (needs face recognition).")
            if action == "enable":
                if not isinstance(data.get("enabled"), bool):
                    raise ValueError("enabled must be true or false.")
                STATE.book.set_enabled(data["enabled"])
            elif action == "score":
                STATE.hri_score(str(data.get("code", "")), data.get("index", 0), data.get("score"))
            elif action == "reset":
                code = data.get("code")
                STATE.book.reset(str(code) if code else None)
            else:
                self.send_error(404)
                return
            self._send_json(200, {"ok": True, **STATE.hri_status()})
        except (ValueError, TypeError, RuntimeError) as exc:
            self._send_json(400, {"ok": False, "error": str(exc)})
        except OSError as exc:
            self._send_json(500, {"ok": False, "error": f"Not saved on the robot: {exc}"})

    def _mission_post(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            data = json.loads((self.rfile.read(length) if length > 0 else b"{}").decode("utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Send a JSON object.")
            action = self.path[len("/mission/"):]
            if action == "config":
                if data.get("reset") is True:
                    cfg = STATE.mission_config.reset()
                else:
                    cfg = STATE.mission_config.update(data)
                self._send_json(200, {"ok": True, "config": cfg, "hri": STATE.hri_status(), "led": STATE.led.status()})
                return
            if action == "start":
                route = getattr(STATE, "route", None)
                if route is None:
                    raise RuntimeError("Routes are not running (no odometry).")
                mode = str(data.get("mode", "straight"))
                if mode not in ("straight", "corridor"):
                    raise ValueError("mode must be 'straight' or 'corridor'.")
                length_m = float(data.get("length", STATE.mission_config.get("walk_distance_m", 1.5)))
                if not 0.3 <= length_m <= 5.0:
                    raise ValueError("Walk length must be 0.3-5.0 m.")
                speed = float(data.get("speed", STATE.mission_config.get("walk_speed", 0.30)))
                loop = (mode == "corridor") or bool(data.get("loop", STATE.mission_config.get("walk_loop", False)))
                if "hri_enabled" in data and STATE.book is not None:
                    STATE.book.set_enabled(bool(data["hri_enabled"]))
                pts = [[0.0, length_m], [0.0, 0.0]] if loop else [[0.0, length_m]]
                route.start(pts, speed, loop=loop)
                self._send_json(200, {"ok": True, "route": route.status(), "hri": STATE.hri_status()})
                return
            if action == "stop":
                route = getattr(STATE, "route", None)
                if route is not None and route.active():
                    route.stop("Durduruldu.")
                STATE.stop()
                if STATE.person_display is not None:
                    STATE.person_display.clear_override()
                self._send_json(200, {"ok": True, **STATE.mission_status()})
                return
            if action == "led":
                mode = str(data.get("mode", "off"))
                duration = data.get("duration")
                hz = data.get("hz")
                led = STATE.led.set_mode(
                    mode,
                    duration=None if duration is None else float(duration),
                    hz=None if hz is None else float(hz),
                    source="test",
                )
                self._send_json(200, {"ok": True, "led": led})
                return
            if action == "test_display":
                if STATE.person_display is None:
                    raise RuntimeError("OLED display is not running.")
                mode = data.get("mode")
                if mode == "clear":
                    STATE.person_display.clear_override()
                else:
                    code = str(data.get("code") or "Person-1").strip() or "Person-1"
                    label = data.get("label")
                    if label not in ("good", "bad", None):
                        raise ValueError("label must be good, bad, or null.")
                    dur = float(data.get("duration", 4.0))
                    STATE.person_display.set_override(code, label, mode, duration_s=dur)
                self._send_json(200, {"ok": True, "mode": mode})
                return
            if action == "operator":
                on = bool(data.get("on", True))
                if on:
                    if STATE.probe.busy():
                        raise RuntimeError("Hareket testi sürüyor; önce bitmesini bekleyin.")
                    route = getattr(STATE, "route", None)
                    if route is not None and route.active():
                        route.stop("Operatör modu başladı.")
                    STATE.stop()
                    STATE.operator.start(lock_forward=bool(data.get("lock_forward", True)))
                else:
                    STATE.operator.stop()
                    STATE.stop()
                self._send_json(200, {"ok": True, "operator": STATE.operator.status()})
                return
            if action == "operator_lock":
                STATE.operator.set_lock(bool(data.get("lock_forward", True)))
                self._send_json(200, {"ok": True, "operator": STATE.operator.status()})
                return
            if action == "probe":
                sub = str(data.get("action", ""))
                if sub == "start":
                    route = getattr(STATE, "route", None)
                    if (route is not None and route.active()) or STATE.operator.active:
                        raise RuntimeError("Test için robot durmalı: önce görevi / operatör modunu durdurun.")
                    STATE.stop()
                    STATE.probe.start(str(data.get("expected", "")), float(data.get("duration", 6.0)))
                elif sub == "cancel":
                    STATE.probe.cancel()
                elif sub == "reset":
                    STATE.probe.reset_history()
                else:
                    raise ValueError(f"Unknown probe action: {sub}")
                self._send_json(200, {"ok": True, "probe": STATE.probe.status()})
                return
            if action == "walkthrough":
                if STATE.encounters is None:
                    raise RuntimeError("Mission HRI is off (needs face recognition).")
                STATE.encounters.demo_walkthrough(str(data.get("kind", "new")))
                self._send_json(200, {"ok": True, "hri": STATE.hri_status()})
                return
            if action == "simulate":
                if STATE.encounters is None or STATE.book is None:
                    raise RuntimeError("Mission HRI is off (needs face recognition).")
                sim_action = str(data.get("action", ""))
                code = str(data.get("code") or "").strip()
                if not code:
                    parts = STATE._participants()
                    code = parts[0] if parts else "Sim-1"
                min_enc = int(STATE.mission_config.get("min_encounters", 3))
                if sim_action in ("yield", "no_yield"):
                    res = STATE.encounters.simulate_encounter(code, sim_action)
                    lbl = res["summary"].get("label")
                    if STATE.person_display is not None and lbl in ("good", "bad"):
                        STATE.person_display.set_override(code, lbl, "you_go" if lbl == "good" else "i_go", duration_s=3.0)
                elif sim_action in ("good_demo", "bad_demo"):
                    STATE.book.reset(code)
                    sub_act = {"good_demo": "yield", "bad_demo": "no_yield"}[sim_action]
                    res = None
                    for _ in range(min_enc):
                        res = STATE.encounters.simulate_encounter(code, sub_act)
                    if STATE.person_display is not None:
                        disp_map = {
                            "good_demo": ("good", "you_go"),
                            "bad_demo": ("bad", "i_go"),
                        }
                        lbl, dmode = disp_map[sim_action]
                        STATE.person_display.set_override(code, lbl, dmode, duration_s=3.5)
                else:
                    raise ValueError(f"Unknown simulation action: {sim_action}")
                self._send_json(200, {"ok": True, "result": res, **STATE.mission_status()})
                return
            self.send_error(404)
        except (ValueError, TypeError, RuntimeError) as exc:
            self._send_json(400, {"ok": False, "error": str(exc)})
        except OSError as exc:
            self._send_json(500, {"ok": False, "error": f"Not saved on the robot: {exc}"})

    def _send_csv(self):
        enc = getattr(STATE, "encounters", None)
        rows = []
        if enc is not None and enc.log_path and os.path.exists(enc.log_path):
            with open(enc.log_path, encoding="utf-8") as f:
                for line in f:
                    try:
                        rows.append(json.loads(line))
                    except ValueError:
                        pass
        cols = ["time", "person", "class", "score_before", "seen_at_m", "person_did", "encounter_score",
                "robot", "led_signal", "seconds", "safety_stop", "score_after", "label_after"]
        out = io.StringIO()
        w = csv.writer(out)
        w.writerow(cols)
        for r in rows:
            w.writerow(["" if r.get(c) is None else r.get(c) for c in cols])
        body = out.getvalue().encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/csv; charset=utf-8")
        self.send_header("Content-Disposition", 'attachment; filename="encounters.csv"')
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/?"):
            gz = _accepts_gzip(self.headers.get("Accept-Encoding"))
            body = HTML_PAGE_GZ if gz else HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            if gz:
                self.send_header("Content-Encoding", "gzip")
            self.send_header("Vary", "Accept-Encoding")
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/status" or self.path.startswith("/status?"):
            STATE.last_poll = time.monotonic()  # a page is open: a route may keep driving
            STATE.save_gyro_sign()
            if "hidden=1" not in self.path:
                STATE.last_view = time.monotonic()  # the page is visible: faces are wanted (FACE_ON_DEMAND)
            self._send_json(200, STATE.get_status_all())
        elif self.path == "/faces/gallery":
            self._send_json(200, STATE.gallery_status())
        elif self.path == "/route/trace":
            route = getattr(STATE, "route", None)
            self._send_json(200, {"cols": ["t", "i", "x", "y", "theta", "err", "mode", "left", "right", "trim"],
                                  "trace": list(route.trace) if route else []})
        elif self.path == "/hri/status":
            self._send_json(200, STATE.hri_status())
        elif self.path == "/mission/status":
            self._send_json(200, {"ok": True, **STATE.mission_status()})
        elif self.path == "/mission/config":
            from mission_config import DEFAULTS as MISSION_DEFAULTS
            self._send_json(200, {"ok": True, "config": STATE.mission_config.all(), "defaults": MISSION_DEFAULTS})
        elif self.path == "/hri/log.csv":
            self._send_csv()
        elif self.path == "/route/list":
            routes = getattr(STATE, "routes", None)
            self._send_json(200, {"ok": routes is not None, "routes": routes.list() if routes else []})
        elif self.path == "/system":
            self._send_json(200, get_system_info())
        elif self.path == "/power":
            self._send_json(200, {"ok": True, **STATE.power.state()})
        elif self.path == "/drive/log":
            self._send_json(200, {"now": int(time.monotonic() * 1000), "log": list(STATE.drive_log)})
        elif self.path.startswith("/sound/") and self.path.endswith(".mp3"):
            # the lines the phone says during an encounter (voice_clips.py); cached by the browser
            try:
                import voice_clips
                body = voice_clips.clip(self.path[len("/sound/"):-len(".mp3")])
            except Exception:
                body = None
            if body is None:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "audio/mpeg")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "max-age=86400")
            self.end_headers()
            self.wfile.write(body)
        elif self.path.split("?", 1)[0] == "/stream":  # ?t=... only busts the browser cache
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
                    STATE.last_view = time.monotonic()  # someone is watching the stream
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
        if self.path == "/power":
            try:
                length = int(self.headers.get("Content-Length", "0"))
                data = json.loads((self.rfile.read(length) if length > 0 else b"{}").decode("utf-8"))
                err = STATE.power.set(profile=data.get("profile"), auto_saver=data.get("auto_saver"))
                with _system_lock:
                    _system_cache["data"] = None  # the next /system shows the new profile
                self._send_json(200 if err is None else 500, {"ok": err is None, "error": err, **STATE.power.state()})
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
        elif self.path == "/cmd":
            try:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                data = json.loads(raw.decode("utf-8"))
                left = float(data.get("left", 0.0))
                right = float(data.get("right", 0.0))
                cid, seq = data.get("cid"), data.get("seq")
                cid = str(cid)[:40] if cid is not None else None
                seq = int(seq) if seq is not None else None
                why = str(data.get("why"))[:4] if data.get("why") is not None else None
                ct = int(data["ct"]) if isinstance(data.get("ct"), (int, float)) else None
                if cid is not None and cid not in STATE.cmd_seq:  # a page's first command: which browser, which link
                    STATE._dlog("page", c=cid[:4], ip=self.client_address[0], ua=self.headers.get("User-Agent", "")[:160])
                op = getattr(STATE, "operator", None)
                accepted, left, right, blocked = STATE.drive_cmd(left, right, cid, seq, op, why, ct)
                # releasing the keys turns the LEDs off, except in operator mode: there the operator flashes them
                # (only when lit: the LEDs share the motors' I2C PWM chip, so needless writes crowd the stop)
                led = getattr(STATE, "led", None)
                if (accepted and left == 0.0 and right == 0.0 and led is not None and not (op is not None and op.active)
                        and (led.lit or led.mode != "off")):
                    led.off()
                self._send_json(200, {"ok": True, "stale": not accepted, "seq": seq,
                                      "left": left, "right": right, "blocked": blocked})
            except Exception as exc:
                self._keep = False  # the body may be unread: do not reuse this connection
                self._send_json(400, {"ok": False, "error": str(exc)})
        elif self.path == "/odom/reset":
            odom = getattr(STATE, "odom", None)
            if odom is None:
                self._send_json(503, {"ok": False, "error": "Odometry is not running."})
            else:
                odom.reset()
                self._send_json(200, {"ok": True, "odom": odom.state()})
        elif self.path == "/odom/reset_trim":
            route = getattr(STATE, "route", None)
            if route is None:
                self._send_json(503, {"ok": False, "error": "Route follower is not running."})
            else:
                route.reset_trim(0.0)
                self._send_json(200, {"ok": True, "route": route.status()})
        elif self.path.startswith("/route/"):
            self._route_post()
        elif self.path.startswith("/hri/"):
            self._hri_post()
        elif self.path.startswith("/mission/"):
            self._mission_post()
        elif self.path in ("/faces/enroll", "/faces/delete"):
            try:
                length = int(self.headers.get("Content-Length", "0"))
                data = json.loads((self.rfile.read(length) if length > 0 else b"{}").decode("utf-8"))
                code = str(data.get("code", "")).strip()
                if self.path == "/faces/enroll":
                    n = STATE.enroll_face(code)
                    self._send_json(200, {"ok": True, "code": code, "samples": n, **STATE.gallery_status()})
                else:
                    removed = STATE.delete_face(code)
                    self._send_json(200, {"ok": removed, "code": code, **STATE.gallery_status()})
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
        else:
            self.send_error(404)


def main():
    global STATE, BATTERY
    from battery_reader import BatteryReader
    BATTERY = BatteryReader(log=lambda m: print(m, flush=True))
    STATE = TeleopState()
    server = ThreadedHTTPServer((BIND, PORT), TeleopHandler)

    def shutdown_handler(signum, frame):
        STATE.running = False
        STATE.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)

    print(
        f"Duckiebot teleop server listening on http://{BIND}:{PORT} (vehicle={STATE.vehicle})",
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
