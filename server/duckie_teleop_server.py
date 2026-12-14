#!/usr/bin/env python3
"""Self-contained Duckiebot Web Teleop Server (keyboard + camera + ToF + watchdog)."""

import collections
import csv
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
CORRIDOR_MIN_M, CORRIDOR_MAX_M = 0.5, 3.0  # corridor mode: there and back over this length
# Battery + system info come from Duckietown's device-health container (host network, port 8085).
HEALTH_URL = os.environ.get("HEALTH_URL", "http://127.0.0.1:8085/")
SYSTEM_CACHE_S = 2.0

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#f3f5fa">
<title>Duckiebot Teleop</title>
<style>
  /* Light theme: every colour, radius and shadow the page and its canvases use. */
  :root {
    --bg: #f3f5fa;
    --card: #ffffff;
    --inset: #f7f9fc;
    --border: #e2e7ef;
    --border-strong: #c9d2df;
    --text: #1e293b;
    --muted: #64748b;
    --accent: #2f6fed;
    --accent-active: #1f56c9;
    --accent-soft: #e8f0fe;
    --brand: #ffc531;
    --danger: #dc2626;
    --danger-active: #b91c1c;
    --ok: #15803d;  /* white text on it stays readable (Good label) */
    --on-accent: #ffffff;
    --screen: #111827;
    --screen-text: #cbd5e1;
    --screen-raised: #1f2937;   /* boxes on the dark screen (operator mode) */
    --screen-border: #334155;
    --screen-ok: #86efac;       /* light tones readable on the dark screen */
    --screen-danger: #fca5a5;
    --screen-accent: #93c5fd;
    --shadow: 0 1px 2px rgba(16, 24, 40, 0.05), 0 4px 16px rgba(16, 24, 40, 0.06);
    --shadow-stop: 0 4px 14px rgba(220, 38, 38, 0.28);
    --radius: 16px;
    --radius-sm: 12px;
    --tap: 44px;
    --nav-h: 66px;
  }
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; -webkit-tap-highlight-color: transparent; }
  html { -webkit-text-size-adjust: 100%; }
  body {
    margin: 0;
    padding: 20px 16px 32px;
    font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
    line-height: 1.4;
    background: var(--bg);
    color: var(--text);
    display: flex;
    flex-direction: column;
    align-items: center;
    min-height: 100vh;
  }
  .container {
    width: 100%;
    max-width: 880px;
    display: flex;
    flex-direction: column;
    gap: 16px;
  }

  /* Header: brand on the left; battery, connection and a STOP that is there on every tab. */
  header {
    position: sticky;
    top: 8px;
    z-index: 20;
    display: flex;
    flex-wrap: wrap;
    gap: 10px;
    justify-content: space-between;
    align-items: center;
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    padding: 10px 12px 10px 14px;
    box-shadow: var(--shadow);
  }
  .brand { display: flex; align-items: center; gap: 12px; min-width: 0; }
  .brand-mark {
    width: 40px;
    height: 40px;
    flex: none;
    border-radius: var(--radius-sm);
    background: var(--brand);
    color: var(--text);
    display: grid;
    place-items: center;
  }
  .brand-mark svg { width: 24px; height: 24px; }
  header h1 { margin: 0; font-size: 1.1rem; font-weight: 700; line-height: 1.2; }
  .brand-sub { display: block; font-size: 0.8rem; font-weight: 500; color: var(--muted); }
  .header-right { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    font-size: 0.85rem;
    font-weight: 500;
    padding: 6px 12px;
    border-radius: 999px;
    background: var(--inset);
    border: 1px solid var(--border);
    white-space: nowrap;
  }
  .dot {
    width: 9px;
    height: 9px;
    flex: none;
    border-radius: 50%;
    background: var(--muted);
  }
  .dot.ok { background: var(--ok); }
  .dot.err { background: var(--danger); }

  /* Tabs: a segmented bar under the header; on a phone, an app bar at the bottom. */
  .tabs {
    display: grid;
    grid-template-columns: repeat(5, 1fr);
    gap: 6px;
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    padding: 6px;
    box-shadow: var(--shadow);
  }
  .tab {
    display: flex;
    align-items: center;
    justify-content: center;
    gap: 8px;
    min-height: var(--tap);
    background: transparent;
    color: var(--muted);
    border: 0;
    border-radius: var(--radius-sm);
    padding: 8px;
    font: inherit;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.12s, color 0.12s;
  }
  .tab svg { width: 20px; height: 20px; flex: none; }
  .tab:hover { color: var(--text); background: var(--inset); }
  .tab[aria-selected="true"] { background: var(--accent-soft); color: var(--accent-active); }
  .tab-panel { display: flex; flex-direction: column; gap: 16px; }
  .tab-panel[hidden] { display: none; }

  /* Camera: a dark screen in a light page. */
  .camera-box {
    position: relative;
    background: var(--screen);
    border-radius: var(--radius);
    overflow: hidden;
    aspect-ratio: 16 / 10;
    display: flex;
    align-items: center;
    justify-content: center;
    box-shadow: var(--shadow);
  }
  .camera-box img {
    width: 100%;
    height: 100%;
    object-fit: contain;
    display: block;
  }
  .camera-placeholder {
    position: absolute;
    color: var(--screen-text);
    font-size: 0.95rem;
    pointer-events: none;
  }
  .camera-overlay {
    position: absolute;
    inset: 0;
    width: 100%;
    height: 100%;
    pointer-events: none;
  }

  /* Stat boxes. */
  .hud {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 12px;
  }
  .stat {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
    padding: 12px 14px;
    min-width: 0;
  }
  .stat .label { font-size: 0.75rem; font-weight: 600; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }
  .stat .value { font-size: 1.2rem; font-weight: 700; margin-top: 4px; font-variant-numeric: tabular-nums; overflow-wrap: anywhere; }
  .stat .value.ok { color: var(--ok); }
  .stat .value.err { color: var(--danger); }

  /* Cards. */
  .controls-card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    padding: 20px;
    display: flex;
    flex-wrap: wrap;
    gap: 24px;
    align-items: center;
    justify-content: space-around;
    box-shadow: var(--shadow);
  }
  .faceid-card, .sys-card, .map-card, .route-card { flex-direction: column; align-items: stretch; gap: 16px; }
  .sys-card .stat, .map-card .stat { background: var(--inset); }  /* boxes inside a card: the inset fill */
  .card-title { font-size: 1rem; font-weight: 700; align-items: center; gap: 10px; }
  .card-title strong {
    font-size: 0.8rem;
    font-weight: 600;
    color: var(--muted);
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: 999px;
    padding: 3px 10px;
    white-space: nowrap;
  }

  /* Buttons. */
  .btn {
    min-height: var(--tap);
    background: var(--card);
    color: var(--text);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-sm);
    font: inherit;
    font-size: 0.95rem;
    font-weight: 600;
    cursor: pointer;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    transition: background 0.1s, border-color 0.1s, color 0.1s, transform 0.05s;
    touch-action: none;
  }
  .btn:hover { background: var(--inset); }
  a.btn { text-decoration: none; }
  .btn small { font-size: 0.75rem; color: var(--muted); font-weight: 500; }
  .btn.active, .btn:active {
    background: var(--accent);
    border-color: var(--accent);
    color: var(--on-accent);
    transform: scale(0.97);
  }
  .btn.active small, .btn:active small { color: var(--on-accent); }
  .btn-primary { background: var(--accent); border-color: var(--accent); color: var(--on-accent); }
  .btn-primary:hover { background: var(--accent-active); }
  .btn-stop {
    background: var(--danger);
    border-color: var(--danger);
    color: var(--on-accent);
    padding: 14px 24px;
    font-size: 1rem;
    letter-spacing: 0.04em;
    width: 100%;
    box-shadow: var(--shadow-stop);
  }
  .btn-stop:hover { background: var(--danger-active); }
  .btn-stop:active, .btn-stop.active { background: var(--danger-active); border-color: var(--danger-active); }
  .btn:disabled, .faceid-row input:disabled { opacity: 0.5; cursor: not-allowed; }
  .btn:disabled:hover { background: var(--card); }
  .btn-primary:disabled:hover { background: var(--accent); }
  .btn:focus-visible, .tab:focus-visible, input:focus-visible { outline: 2px solid var(--accent); outline-offset: 2px; }
  header .btn-stop { width: auto; padding: 8px 18px; font-size: 0.95rem; }
  .btn-row { display: flex; gap: 10px; flex-wrap: wrap; }
  .btn-row .btn, .faceid-row .btn { padding: 10px 18px; }
  .btn-row .spacer { flex: 1; }

  /* Driving. */
  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 84px);
    grid-template-rows: repeat(2, 76px);
    gap: 10px;
  }
  .dpad .btn { font-size: 1.3rem; border-radius: var(--radius); }
  .side-panel {
    flex: 1;
    min-width: 240px;
    display: flex;
    flex-direction: column;
    gap: 16px;
  }
  .slider-row { display: flex; flex-direction: column; gap: 8px; }
  .slider-row label, .slider-row .row-title { display: flex; justify-content: space-between; font-size: 0.9rem; }
  .slider-row label.card-title, .slider-row .row-title.card-title { font-size: 1rem; }
  .slider-pair { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; }
  input[type=range] { width: 100%; height: 28px; margin: 0; accent-color: var(--accent); cursor: pointer; }
  .hints {
    font-size: 0.85rem;
    color: var(--muted);
    line-height: 1.55;
  }
  .hints.err { color: var(--danger); }
  kbd {
    background: var(--inset);
    border: 1px solid var(--border-strong);
    border-bottom-width: 2px;
    border-radius: 5px;
    padding: 0 5px;
    font: inherit;
    font-size: 0.78rem;
    font-weight: 600;
    color: var(--text);
  }

  /* Text input and chips. */
  .faceid-row { display: flex; gap: 10px; }
  .faceid-row input[type=text] {
    flex: 1;
    min-width: 0;
    min-height: var(--tap);
    background: var(--inset);
    color: var(--text);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-sm);
    padding: 10px 14px;
    font: inherit;
    font-size: 1rem;  /* 16px: phones do not zoom into the field */
    user-select: text;
    -webkit-user-select: text;
  }
  .faceid-row input[type=text]:focus { background: var(--card); border-color: var(--accent); outline: none; box-shadow: 0 0 0 3px var(--accent-soft); }
  .faceid-list { display: flex; flex-wrap: wrap; gap: 8px; }
  .faceid-list .btn { min-width: 28px; min-height: 28px; padding: 0 8px; font-size: 0.85rem; border-radius: 999px; }
  .tag-good { color: var(--ok); font-weight: 600; }
  .tag-bad { color: var(--danger); font-weight: 600; }

  /* Who goes first: one row per participant, their last 5 encounter scores as buttons. */
  .hri-people { display: flex; flex-direction: column; gap: 8px; }
  .hri-person {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 8px 10px;
    padding: 10px 12px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .hri-person .hri-score { margin-left: auto; font-size: 0.85rem; font-weight: 600; color: var(--muted); font-variant-numeric: tabular-nums; }
  .hri-slots { display: flex; gap: 6px; flex-basis: 100%; }
  .hri-slots .btn { min-width: 44px; min-height: 36px; padding: 0 8px; font-size: 0.85rem; font-variant-numeric: tabular-nums; }
  .hri-slots .btn.empty { color: var(--muted); border-style: dashed; }
  .hri-log { margin: 0; padding-left: 20px; }

  /* Mission tab: LED headlight preview, step-by-step test lab, editable config grid. */
  .led-bar {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    flex-wrap: wrap;
    padding: 10px 14px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .led-dots { display: flex; align-items: center; gap: 10px; }
  .led-dot {
    width: 18px;
    height: 18px;
    border-radius: 50%;
    background: #cbd5e1;
    border: 2px solid #94a3b8;
    transition: background 0.08s, box-shadow 0.08s;
  }
  .led-dot.red { background: #ef4444; border-color: #b91c1c; box-shadow: 0 0 12px rgba(239, 68, 68, 0.85); }
  .led-dot.blue { background: #3b82f6; border-color: #1d4ed8; box-shadow: 0 0 12px rgba(59, 130, 246, 0.85); }
  .tag-mixed { color: #b45309; font-weight: 600; }
  .tag-new { color: var(--muted); font-weight: 600; }
  .mission-group { display: flex; flex-direction: column; gap: 8px; padding-top: 8px; border-top: 1px solid var(--border); }
  .mission-group-title { font-size: 0.82rem; font-weight: 700; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
  .cfg-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(185px, 1fr)); gap: 10px 12px; }
  .cfg-field {
    display: flex;
    flex-direction: column;
    gap: 4px;
    padding: 8px 10px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .cfg-field label { font-size: 0.78rem; font-weight: 600; color: var(--muted); }
  .cfg-field input[type=number], .cfg-field select, .mission-select {
    width: 100%;
    min-height: 36px;
    background: var(--card);
    color: var(--text);
    border: 1px solid var(--border-strong);
    border-radius: 8px;
    padding: 6px 10px;
    font: inherit;
    font-size: 0.95rem;
    user-select: text;
    -webkit-user-select: text;
  }
  .cfg-check { display: flex; flex-direction: row; align-items: center; justify-content: space-between; gap: 8px; }
  .cfg-check input[type=checkbox] { width: 20px; height: 20px; accent-color: var(--accent); cursor: pointer; }
  .mission-select { width: auto; min-width: 130px; min-height: var(--tap); }

  /* Mission live flow: "now" banner, 7-step encounter tracker, notification feed and toasts.
     Tones: good/ok = --ok, bad = --danger, mixed/warn = the .tag-mixed amber, info = --accent. */
  .m-now {
    padding: 14px 16px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-left: 5px solid var(--border-strong);
    border-radius: var(--radius-sm);
  }
  .m-now-title { font-size: 1.1rem; font-weight: 700; }
  .m-now-text { font-size: 0.85rem; color: var(--muted); margin-top: 2px; line-height: 1.55; }
  .m-now[data-level="warn"], .m-now[data-level="mixed"] { border-left-color: #b45309; background: color-mix(in srgb, #b45309 7%, var(--card)); }
  .m-now[data-level="bad"] { border-left-color: var(--danger); background: color-mix(in srgb, var(--danger) 7%, var(--card)); }
  .m-now[data-level="good"], .m-now[data-level="ok"] { border-left-color: var(--ok); background: color-mix(in srgb, var(--ok) 7%, var(--card)); }
  .m-now[data-level="info"] { border-left-color: var(--accent); background: var(--accent-soft); }
  .m-progress-row { display: flex; justify-content: space-between; align-items: baseline; gap: 10px; font-size: 0.85rem; }
  .m-progress-text { font-weight: 600; }
  .m-progress-count { color: var(--muted); font-weight: 600; font-variant-numeric: tabular-nums; }
  .m-progress-wrap { display: flex; flex-direction: column; gap: 6px; }
  .m-progress { height: 8px; background: var(--inset); border: 1px solid var(--border); border-radius: 999px; overflow: hidden; }
  .m-progress span { display: block; height: 100%; width: 0; background: var(--accent); border-radius: 999px; transition: width 0.3s; }
  .m-progress.complete span { background: var(--ok); }
  .m-steps { list-style: none; margin: 0; padding: 0; display: grid; gap: 8px; }
  .m-step {
    display: grid;
    grid-template-columns: 30px 1fr auto;
    gap: 2px 12px;
    align-items: start;
    padding: 10px 12px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
  }
  .m-step-ico {
    grid-row: span 2;
    width: 30px;
    height: 30px;
    border-radius: 50%;
    display: grid;
    place-items: center;
    font-size: 0.85rem;
    font-weight: 700;
    background: var(--card);
    border: 2px solid var(--border-strong);
    color: var(--muted);
  }
  .m-step-title { font-size: 0.95rem; font-weight: 700; }
  .m-step-time { font-size: 0.75rem; font-weight: 600; color: var(--muted); font-variant-numeric: tabular-nums; white-space: nowrap; }
  .m-step-detail { grid-column: 2 / 4; font-size: 0.85rem; color: var(--muted); line-height: 1.55; display: flex; flex-wrap: wrap; align-items: center; gap: 6px 8px; }
  /* not reached yet: muted words, never faded (faded muted text drops to ~2:1 contrast) */
  .m-step.todo .m-step-title, .m-step.skip .m-step-title { color: var(--muted); }
  .m-step.skip { border-style: dashed; }
  .m-step.active { background: var(--accent-soft); border-color: var(--accent); }
  .m-step.active .m-step-ico { border-color: var(--accent); color: var(--accent); animation: m-pulse 1.2s ease-in-out infinite; }
  .m-step.active .m-step-detail { color: var(--text); }
  .m-step.done .m-step-ico { background: var(--ok); border-color: var(--ok); color: var(--on-accent); }
  .m-step.done.tone-bad .m-step-ico { background: var(--danger); border-color: var(--danger); }
  .m-step.done.tone-mixed .m-step-ico { background: #b45309; border-color: #b45309; }
  .m-step.done.tone-bad { border-color: color-mix(in srgb, var(--danger) 35%, var(--border)); }
  .m-step.done.tone-good { border-color: color-mix(in srgb, var(--ok) 35%, var(--border)); }
  .m-step.done.tone-mixed { border-color: color-mix(in srgb, #b45309 35%, var(--border)); }
  .m-verdict { font-size: 0.85rem; font-weight: 700; padding: 2px 10px; border-radius: 999px; background: var(--card); border: 1px solid currentColor; }
  .m-mini { display: inline-flex; gap: 4px; }
  .m-mini span {
    min-width: 44px;
    min-height: 36px;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    padding: 2px 8px;
    text-align: center;
    font-size: 0.85rem;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
    background: var(--card);
    border: 1px solid var(--border-strong);
    border-radius: var(--radius-sm);
  }
  .m-mini span.empty { color: var(--muted); border-style: dashed; }
  @keyframes m-pulse { 0%, 100% { box-shadow: 0 0 0 0 color-mix(in srgb, var(--accent) 35%, transparent); } 50% { box-shadow: 0 0 0 6px transparent; } }
  .m-feed { list-style: none; margin: 0; padding: 0; display: flex; flex-direction: column; gap: 6px; max-height: 340px; overflow-y: auto; }
  .m-feed:empty { display: none; }
  .m-feed li, .m-toast {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 2px 10px;
    padding: 8px 12px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-left: 5px solid var(--accent);
    border-radius: var(--radius-sm);
    font-size: 0.85rem;
  }
  .m-feed strong, .m-toast strong { font-size: 0.9rem; }
  .m-feed time, .m-toast time { color: var(--muted); font-size: 0.75rem; font-variant-numeric: tabular-nums; }
  .m-feed .m-ev-text, .m-toast .m-ev-text { grid-column: 1 / -1; color: var(--muted); line-height: 1.55; }
  .m-feed li.lvl-warn, .m-feed li.lvl-mixed, .m-toast.lvl-warn, .m-toast.lvl-mixed { border-left-color: #b45309; }
  .m-feed li.lvl-bad, .m-toast.lvl-bad { border-left-color: var(--danger); }
  .m-feed li.lvl-good, .m-feed li.lvl-ok, .m-toast.lvl-good, .m-toast.lvl-ok { border-left-color: var(--ok); }
  .m-toast:focus-visible { outline: 2px solid var(--accent); outline-offset: 2px; }
  .m-toasts {
    position: fixed;
    right: 16px;
    bottom: 16px;
    z-index: 60;  /* above the operator screen */
    width: min(380px, calc(100vw - 32px));
    display: flex;
    flex-direction: column;
    gap: 8px;
    pointer-events: none;
  }
  .m-toast { pointer-events: auto; cursor: pointer; color: var(--text); background: var(--card); box-shadow: var(--shadow); padding: 10px 14px; animation: m-in 0.18s ease-out; }
  @keyframes m-in { from { transform: translateY(8px); opacity: 0; } to { transform: none; opacity: 1; } }
  /* Mission mode switch (also the motion test's expected-motion picker): a two/three-way segmented choice. */
  .btn-row.m-mode { width: 100%; }  /* the card wraps its items: without a width the row is measured too narrow (as .map-box) */
  .btn-row.m-mode .btn { flex: 1 1 0; min-width: 0; }  /* equal-width choices */
  .btn-row.m-mode.m-four .btn { flex: 1 1 140px; }    /* four choices: one row on wide screens, 2x2 on a phone */

  /* Motion understanding test: live distance chart and the verdict rows. */
  .p-chart { position: relative; height: 180px; background: var(--inset); border: 1px solid var(--border); border-radius: var(--radius-sm); overflow: hidden; }
  .p-chart canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; }
  .p-result { display: grid; gap: 8px; }
  .p-result[hidden] { display: none; }
  .p-row {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 2px 10px;
    padding: 8px 12px;
    background: var(--inset);
    border: 1px solid var(--border);
    border-left: 5px solid var(--border-strong);
    border-radius: var(--radius-sm);
    font-size: 0.85rem;
  }
  .p-row.ok { border-left-color: var(--ok); }
  .p-row.no { border-left-color: var(--danger); }
  .p-row strong { font-size: 0.95rem; }
  .p-row .p-mark { font-size: 1.1rem; font-weight: 700; }
  .p-row.ok .p-mark { color: var(--ok); }
  .p-row.no .p-mark { color: var(--danger); }
  .p-row .m-ev-text { grid-column: 1 / -1; color: var(--muted); line-height: 1.55; }

  /* Operator mode: the camera full screen, the command on top, the controls at the bottom (dark "screen" colours). */
  .op-overlay {
    position: fixed;
    inset: 0;
    z-index: 50;
    display: flex;
    flex-direction: column;
    gap: 8px;
    padding: 10px;
    background: var(--screen);
    color: var(--screen-text);
  }
  .op-overlay[hidden] { display: none; }
  .op-top { display: flex; flex-wrap: wrap; gap: 8px; align-items: stretch; }
  .op-cmd {
    flex: 1 1 420px;
    display: flex;
    align-items: center;
    gap: 16px;
    padding: 10px 16px;
    border-radius: var(--radius-sm);
    background: var(--ok);
    color: var(--on-accent);
  }
  .op-cmd[data-cmd="stop"] { background: var(--danger); }
  .op-cmd[data-cmd="slow"] { background: #b45309; }
  .op-cmd[data-cmd="off"] { background: var(--screen-border); }
  .op-cmd-word { font-size: clamp(1.8rem, 5vw, 3rem); font-weight: 700; letter-spacing: 0.03em; line-height: 1; white-space: nowrap; }
  .op-cmd-body { display: flex; flex-direction: column; gap: 2px; min-width: 0; }
  .op-cmd-body strong { font-size: 1.1rem; }
  .op-cmd-body span { font-size: 0.95rem; opacity: 0.95; }
  .op-led {
    flex: 0 1 300px;
    display: flex;
    align-items: center;
    padding: 10px 14px;
    border-radius: var(--radius-sm);
    border: 2px solid currentColor;
    font-weight: 700;
  }
  .op-led[hidden] { display: none; }
  .op-led.need-red { color: var(--screen-danger); }
  .op-led.need-blue { color: var(--screen-accent); }
  .op-led.done { color: var(--screen-ok); }
  .op-cam { flex: 1 1 auto; min-height: 0; display: flex; }
  .op-cam .camera-box { flex: 1; height: 100%; aspect-ratio: auto; border-radius: var(--radius-sm); box-shadow: none; }
  .op-steps { list-style: none; margin: 0; padding: 0; display: grid; grid-template-columns: repeat(7, 1fr); gap: 6px; }
  .op-steps li {
    padding: 6px 8px;
    border-radius: var(--radius-sm);
    background: var(--screen-raised);
    border: 1px solid var(--screen-border);
    font-size: 0.78rem;
    font-weight: 600;
    text-align: center;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .op-steps li.done { background: var(--ok); border-color: var(--ok); color: var(--on-accent); }
  .op-steps li.done.tone-bad { background: var(--danger); border-color: var(--danger); }
  .op-steps li.done.tone-mixed { background: #b45309; border-color: #b45309; }
  .op-steps li.active { border-color: var(--screen-accent); color: var(--on-accent); box-shadow: 0 0 0 2px color-mix(in srgb, var(--screen-accent) 35%, transparent); }
  .op-bottom { display: flex; flex-direction: column; gap: 8px; }
  .op-info { display: flex; flex-wrap: wrap; gap: 6px 16px; font-size: 0.9rem; font-variant-numeric: tabular-nums; }
  .op-blocked { color: var(--screen-danger); font-weight: 700; }
  .op-controls { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; justify-content: space-between; }
  .op-pad { display: grid; grid-template-columns: repeat(3, 72px); grid-template-rows: repeat(2, 52px); gap: 8px; }  /* the Drive pad's cross */
  .op-pad .op-up { grid-column: 2; grid-row: 1; }
  .op-pad .op-left { grid-column: 1; grid-row: 2; }
  .op-pad .op-down { grid-column: 2; grid-row: 2; }
  .op-pad .op-right { grid-column: 3; grid-row: 2; }
  .op-pad .btn, .op-actions .btn { min-height: 52px; }
  .op-pad .btn { font-size: 1.3rem; border-radius: var(--radius); }
  .op-actions { display: flex; flex-wrap: wrap; gap: 8px; }
  .op-actions .btn { padding: 6px 14px; }
  .op-actions .btn-stop { width: auto; padding: 6px 22px; }
  .btn-stop small { color: var(--on-accent); opacity: 0.85; }
  .op-red { border-color: var(--danger); color: var(--danger); }
  .op-blue { border-color: var(--accent); color: var(--accent); }
  .op-overlay .m-step-ico { display: none; }
  /* operator mode: notifications go to the top right of the camera, never over STOP and the drive keys */
  body.op-open .m-toasts { top: 100px; bottom: auto; width: min(340px, calc(100vw - 32px)); }

  @media (prefers-reduced-motion: reduce) {
    .m-step.active .m-step-ico, .m-toast { animation: none; }
    .m-progress span { transition: none; }
  }

  /* Route: the floor map. */
  .map-box {
    position: relative;
    width: 100%;  /* the card wraps its items: without this the box has no width to keep 4:3 from */
    background: var(--inset);
    border: 1px solid var(--border);
    border-radius: var(--radius-sm);
    aspect-ratio: 4 / 3;
    overflow: hidden;
  }
  .map-box canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; touch-action: none; }
  .map-box canvas.editable { cursor: crosshair; }

  /* Phones: tabs become a bottom app bar, grids fold to two columns, controls fill the width. */
  @media (max-width: 640px) {
    body { padding: 10px 10px calc(var(--nav-h) + 24px + env(safe-area-inset-bottom)); }
    .container { gap: 12px; }
    header { top: 6px; padding: 8px 10px; }
    .brand-mark { width: 36px; height: 36px; }
    .header-right { width: 100%; }
    header .btn-stop { margin-left: auto; padding: 8px 16px; }
    .tabs {
      position: fixed;
      left: 0;
      right: 0;
      bottom: 0;
      z-index: 30;
      gap: 4px;
      border-radius: 0;
      border-width: 1px 0 0;
      padding: 6px 8px calc(6px + env(safe-area-inset-bottom));
    }
    .tab { flex-direction: column; gap: 2px; padding: 6px 4px; font-size: 0.75rem; }
    .tab svg { width: 22px; height: 22px; }
    .tab:hover { background: transparent; }
    .tab[aria-selected="true"] { background: var(--accent-soft); }
    .tab-panel { gap: 12px; }
    .hud { grid-template-columns: repeat(2, 1fr); gap: 10px; }
    .controls-card { padding: 16px; gap: 18px; }
    .dpad { width: 100%; grid-template-columns: repeat(3, minmax(0, 96px)); grid-template-rows: repeat(2, 80px); justify-content: center; }
    .side-panel { min-width: 0; width: 100%; }
    .slider-pair { grid-template-columns: 1fr; }
    #tab-route .map-card { order: -1; }
    .faceid-list .btn { min-width: var(--tap); min-height: var(--tap); }
    .faceid-list .badge { flex-wrap: wrap; white-space: normal; }  /* a long code: the buttons drop a line */
    .hri-slots .btn { min-height: var(--tap); flex: 1 1 0; }
    input[type=range] { height: var(--tap); }  /* the map first: it is what the fingers work on */
    .btn-row .spacer { flex-basis: 100%; height: 0; margin-top: -10px; }  /* a line break, without a second row gap */
    .btn-row .btn { flex: 1 1 auto; }
    .m-toasts { left: 10px; right: 10px; width: auto; bottom: calc(var(--nav-h) + 12px + env(safe-area-inset-bottom)); }
    .m-step { grid-template-columns: 28px 1fr auto; padding: 10px; }
    .m-step-ico { width: 28px; height: 28px; }
    .op-overlay { padding: 6px; gap: 6px; }
    .op-cmd { padding: 8px 12px; gap: 12px; }
    .op-steps { grid-template-columns: repeat(7, minmax(0, 1fr)); gap: 4px; }
    .op-steps li { padding: 4px 2px; font-size: 0.75rem; }
    .op-controls { flex-direction: column; align-items: stretch; }
    .op-pad { grid-template-columns: repeat(3, 1fr); justify-content: center; }
    .op-actions .btn { flex: 1 1 auto; }
    body.op-open .m-toasts { top: 190px; bottom: auto; left: 10px; right: 10px; width: auto; }  /* below the command and the selector box */
  }
</style>
</head>
<body>
<div class="container">
  <header>
    <div class="brand">
      <div class="brand-mark" aria-hidden="true"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><rect x="4" y="8" width="16" height="11" rx="3"/><path d="M12 8V5"/><circle cx="12" cy="4" r="1"/><circle cx="9" cy="13.5" r="1" fill="currentColor"/><circle cx="15" cy="13.5" r="1" fill="currentColor"/></svg></div>
      <div><h1>Duckiebot Teleop</h1><span class="brand-sub" id="vehicle">Robot control</span></div>
    </div>
    <div class="header-right">
      <div class="badge" title="Battery"><span id="batDot" class="dot"></span><span id="batChip">Battery --</span></div>
      <div class="badge"><span id="connDot" class="dot"></span><span id="connText">Connecting...</span></div>
      <button class="btn btn-stop" id="btn-stop-top">STOP</button>
    </div>
  </header>

  <nav class="tabs" role="tablist" aria-label="Sections">
    <button class="tab" role="tab" id="tabbtn-drive" data-tab="drive" aria-controls="tab-drive" aria-selected="true"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M12 3l7 18-7-4-7 4z"/></svg><span>Drive</span></button>
    <button class="tab" role="tab" id="tabbtn-mission" data-tab="mission" aria-controls="tab-mission" aria-selected="false"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="4"/><circle cx="12" cy="12" r="1" fill="currentColor"/></svg><span>Mission</span></button>
    <button class="tab" role="tab" id="tabbtn-route" data-tab="route" aria-controls="tab-route" aria-selected="false"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="6" cy="19" r="2.5"/><circle cx="18" cy="5" r="2.5"/><path d="M8.5 19H16a3.5 3.5 0 0 0 0-7H8a3.5 3.5 0 0 1 0-7h7.5"/></svg><span>Route</span></button>
    <button class="tab" role="tab" id="tabbtn-faces" data-tab="faces" aria-controls="tab-faces" aria-selected="false"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="12" cy="8" r="4"/><path d="M4 21c0-4 4-6 8-6s8 2 8 6"/></svg><span>Faces</span></button>
    <button class="tab" role="tab" id="tabbtn-system" data-tab="system" aria-controls="tab-system" aria-selected="false"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><rect x="3" y="7" width="16" height="10" rx="2"/><path d="M21 11v2M7 10v4M11 10v4"/></svg><span>System</span></button>
  </nav>

  <section class="tab-panel" id="tab-drive" role="tabpanel" aria-labelledby="tabbtn-drive">
    <div class="camera-box">
      <div id="camPlaceholder" class="camera-placeholder">Waiting for camera stream...</div>
      <img id="camImg" src="/stream" alt="Duckiebot Camera" style="display:none;">
      <canvas id="faceOverlay" class="camera-overlay"></canvas>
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
      <div class="stat">
        <div class="label">Faces</div>
        <div class="value" id="faceVal">--</div>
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
  </section>

  <section class="tab-panel" id="tab-mission" role="tabpanel" aria-labelledby="tabbtn-mission" hidden>
    <div class="controls-card route-card" id="missionControlCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Canlı Görev Akışı</span><strong id="mPhase">HAZIR</strong></div>
      </div>
      <div class="btn-row m-mode" role="group" aria-label="Görev biçimi">
        <button class="btn" id="btn-m-mode-auto" aria-pressed="true">Otonom Gidiş<small>robot kendisi yürür</small></button>
        <button class="btn" id="btn-m-mode-op" aria-pressed="false">Operatör Modu<small>sen sürersin, sistem komut verir</small></button>
      </div>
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
        <div class="led-dots" id="mLedDots" aria-label="LED Selektör Önizleme">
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
      <div class="btn-row" id="mOpRow" hidden>
        <button class="btn btn-primary" id="btn-m-op-start">Operatör Modunu Başlat (Tam Ekran)</button>
        <button class="btn active" id="btn-m-op-lock" aria-pressed="true">DUR'da İleri Kilidi</button>
        <button class="btn btn-stop" id="btn-m-op-stop" style="width:auto;padding:10px 18px">STOP</button>
      </div>
      <div class="hints" id="mOpHint" hidden>Operatör modunda robotu sen sürersin (W A S D / oklar, ekrandaki tuşlar). Kamera tam ekran açılır; sistem her an ne yapman gerektiğini büyük harflerle yazar: İLERLE, DUR, YAVAŞ İLERLE. İyi insanda mavi selektörü (B), kötü insanda kırmızı selektörü (R) sen atarsın. Kilit açıkken DUR komutunda robot ileri gitmez.</div>
      <div class="btn-row" id="mAutoRow">
        <button class="btn btn-primary" id="btn-m-straight">Düz Yürü Başlat</button>
        <button class="btn" id="btn-m-corridor">Koridor (İleri-Geri)</button>
        <button class="btn" id="btn-m-pause" disabled>Duraklat</button>
        <button class="btn btn-stop" id="btn-m-stop" style="width:auto;padding:10px 18px">STOP</button>
      </div>
      <div class="btn-row">
        <button class="btn" id="btn-m-hri" aria-pressed="false">Görev HRI Aktif</button>
        <button class="btn" id="btn-m-auto" aria-pressed="false">Otomatik Yüz Kaydı</button>
        <button class="btn" id="btn-m-reset-trim">Düz Trim Sıfırla</button>
      </div>
      <div class="hints" id="mMsg">Robot düz yürürken karşısına çıkan kişi için önce durur, kişiyi tanır (kayıtlı değilse otomatik kaydeder) ve son 5 karşılaşmasına bakar: İyi insana mavi selektörle yol verir, Kötü insana kırmızı selektörle yol vermeden geçer, etiketi olmayan (yeni) kişiyi gözleyip iki sonuçtan biriyle puanlar: durup bekler ya da kenara çekilirse +1 yol verdi, robottan önce geçerse 0 yol vermedi.</div>
    </div>

    <div class="controls-card route-card" id="missionFeedCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Bildirimler</span><strong id="mFeedCount">0 bildirim</strong></div>
      </div>
      <ol class="m-feed" id="mFeed"></ol>
      <div class="hints" id="mFeedEmpty">Henüz bildirim yok. İnsan tespit edildiğinde, analiz bittiğinde ve robot yola devam ettiğinde burada ve ekranın köşesinde bildirim çıkar.</div>
      <div class="btn-row">
        <button class="btn" id="btn-m-feed-clear">Listeyi Temizle</button>
        <button class="btn active" id="btn-m-toast" aria-pressed="true">Açılır Bildirim</button>
      </div>
    </div>

    <div class="controls-card route-card" id="missionPeopleCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Kişi Analizi (5 Karşılaşma Defteri)</span><strong id="mPeopleCount">--</strong></div>
        <div class="faceid-row">
          <input type="text" id="mEnrollCode" maxlength="16" placeholder="İsteğe bağlı kod, örn. Kisi1" aria-label="Katılımcı kodu" autocomplete="off" spellcheck="false">
          <button class="btn btn-primary" id="btn-m-enroll">Kameradan Kaydet</button>
        </div>
      </div>
      <div class="hri-people" id="mPeople"></div>
      <ol class="hri-log hints" id="mLog" style="display:none"></ol>
      <div class="btn-row">
        <a class="btn" id="btn-m-csv" href="/hri/log.csv" download>CSV İndir</a>
        <button class="btn" id="btn-m-reset-all">Tüm Puanları Sıfırla</button>
      </div>
      <div class="hints" id="mPeopleMsg">Kutulara dokunarak puanı sırayla +1 (yol verdi) → 0 (yol vermedi) → sil şeklinde düzenleyebilirsiniz. 5 karşılaşma dolunca etiket otomatik belirlenir: en az %60'ında (5'te 3) yol verdiyse İyi, değilse Kötü.</div>
    </div>

    <div class="controls-card route-card" id="missionTestCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Adım Adım Test Paneli</span><strong id="mTestState">Test Hazır</strong></div>
      </div>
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
          <button class="btn" id="btn-m-test-walk-nohri">0.5 m Düz (HRI Kapalı)</button>
          <button class="btn" id="btn-m-test-walk-hri">1.0 m Düz (Görev Açık)</button>
        </div>
      </div>
      <div class="mission-group">
        <div class="mission-group-title">5. Karşılaşma &amp; 5-Tur Analiz Simülasyonu (Hareketsiz)</div>
        <div class="btn-row" style="align-items:center">
          <select id="mSimCode" class="mission-select" aria-label="Simülasyon kişisi"><option value="Sim-1">Sim-1</option></select>
          <button class="btn" data-sim="yield">+1 Yol Verdi</button>
          <button class="btn" data-sim="no_yield">0 Yol Vermedi</button>
        </div>
        <div class="btn-row" id="mSimDemoRow">
          <button class="btn" data-sim="good_demo">5× İyi İnsan + Mavi Selektör</button>
          <button class="btn" data-sim="bad_demo">5× Kötü İnsan + Kırmızı Selektör</button>
        </div>
      </div>
      <div class="hints" id="mTestMsg">Her adımı buradan tek tek test edebilirsiniz. Simülasyon ve LED/OLED testleri tekerleri hareket ettirmez.</div>
    </div>

    <div class="controls-card route-card" id="missionProbeCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Hareket Anlama Testi</span><strong id="pPhase">Hazır</strong></div>
      </div>
      <div class="btn-row m-mode m-four" id="pExpRow" role="group" aria-label="Beklenen hareket">
        <button class="btn active" data-exp="approach" aria-pressed="true">İlerliyor<small>durmadan yürür</small></button>
        <button class="btn" data-exp="stop_go" aria-pressed="false">Durup İlerliyor<small>1-2 s durur, sonra yürür</small></button>
        <button class="btn" data-exp="stop" aria-pressed="false">Duruyor<small>yerinde bekler</small></button>
        <button class="btn" data-exp="retreat" aria-pressed="false">Uzaklaşıyor<small>robottan geri gider</small></button>
      </div>
      <div class="btn-row" style="align-items:center">
        <select id="pDur" class="mission-select" aria-label="Kayıt süresi">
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
      <div class="hints" id="pMsg">İki cevap verilir. <b>Hareket analizi</b>: kaydın tamamına bakar (örn. "durdu 1.2 s → yaklaştı 0.80 m"). <b>Görev kararı</b>: gerçek karşılaşmadaki kuralı (durma, gözlem, robot kalkarken yeniden kontrol) aynı kodla ve ayarlarla çalıştırır: +1 yol verdi = Duruyor ya da Uzaklaşıyor; 0 yol vermedi = İlerliyor ya da Durup İlerliyor (önce o geçer). Görev en erken "En az durma" + "Bekleme tespiti" süresinde (varsayılan 4.5 s) karar verir: Duruyor testi için 6 s ya da daha uzun kayıt seçin. Robot hareket etmez.</div>
    </div>

    <div class="controls-card route-card" id="mSettingsCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Düzenlenebilir Görev Ayarları</span><strong id="mCfgState">Kayıtlı</strong></div>
      </div>
      <div id="mCfgForm"></div>
      <div class="btn-row">
        <button class="btn btn-primary" id="btn-m-cfg-save">Ayarları Kaydet</button>
        <button class="btn" id="btn-m-cfg-reset">Varsayılana Dön</button>
      </div>
      <div class="hints" id="mCfgMsg">Değişiklikler robottaki /data/hri/mission_config.json dosyasına kaydedilir ve anında geçerli olur.</div>
    </div>
  </section>

  <section class="tab-panel" id="tab-route" role="tabpanel" aria-labelledby="tabbtn-route" hidden>
    <div class="controls-card route-card">
      <div class="slider-row">
        <div class="row-title card-title"><span>Route</span><strong id="routeState">empty</strong></div>
      </div>
      <div class="btn-row">
        <button class="btn btn-primary" id="btn-route-start">Start route</button>
        <button class="btn" id="btn-route-pause" disabled>Pause</button>
        <span class="spacer"></span>
        <button class="btn active" id="btn-mode-points" aria-pressed="true">Add points</button>
        <button class="btn" id="btn-mode-draw" aria-pressed="false">Draw</button>
        <button class="btn" id="btn-route-undo">Undo</button>
        <button class="btn" id="btn-route-clear">Clear route</button>
      </div>
      <div class="btn-row" id="shapeRow">
        <button class="btn" data-shape="square">Square</button>
        <button class="btn" data-shape="triangle">Triangle</button>
        <button class="btn" data-shape="circle">Circle</button>
        <button class="btn" data-shape="outback">Out &amp; back</button>
        <button class="btn" data-shape="figure8">Figure 8</button>
      </div>
      <div class="slider-pair">
        <div class="slider-row">
          <label for="routeSize"><span>Shape size</span><strong id="routeSizeLabel">0.50 m</strong></label>
          <input type="range" id="routeSize" min="0.3" max="2.0" step="0.1" value="0.5">
        </div>
        <div class="slider-row">
          <label for="routeSpeed"><span>Route speed</span><strong id="routeSpeedLabel">0.30</strong></label>
          <input type="range" id="routeSpeed" min="0.15" max="0.50" step="0.05" value="0.30">
        </div>
      </div>
      <div class="hints" id="routeMsg">Pick a shape, click points on the map (drag a point to move it, double-click to remove it), or choose Draw and drag a line. Start route: the robot drives it from where it stands, the way it faces (up on the map). STOP or <kbd>Space</kbd> stops it at any time.</div>
    </div>

    <div class="controls-card map-card">
      <div class="slider-row">
        <div class="row-title card-title"><span>Map</span><strong id="odomState">--</strong></div>
      </div>
      <div class="map-box"><canvas id="mapCanvas" role="img" aria-label="Map of the robot's position, trail and route; click to add route points"></canvas></div>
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
          <div class="label">Heading</div>
          <div class="value" id="odomHeading">--</div>
        </div>
        <div class="stat">
          <div class="label">Distance</div>
          <div class="value" id="odomDist">--</div>
        </div>
      </div>
      <div class="btn-row">
        <button class="btn" id="btn-odom-reset">Reset position</button>
        <button class="btn" id="btn-trail-clear">Clear trail</button>
      </div>
      <div class="hints" id="odomMsg">Dashed line: the route. Blue line: where the robot really went. Drive by hand with <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> (the keys work on every tab) and watch the robot on the map. The green dot is where it stood at the last reset, facing up. Heading 0° is that direction; a left turn counts up.</div>
    </div>

    <div class="controls-card route-card" id="hriCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Who goes first</span><strong id="hriState">--</strong></div>
      </div>
      <div class="btn-row">
        <button class="btn" id="btn-hri-toggle" aria-pressed="false">Yield behaviour</button>
        <span class="spacer"></span>
        <button class="btn btn-primary" id="btn-corridor-start">Start corridor</button>
      </div>
      <div class="slider-row">
        <label for="corridorLen"><span>Corridor length</span><strong id="corridorLenLabel">1.5 m</strong></label>
        <input type="range" id="corridorLen" min="0.5" max="3.0" step="0.1" value="1.5">
      </div>
      <div class="hri-people" id="hriPeople"></div>
      <ol class="hri-log hints" id="hriLog" style="display:none"></ol>
      <div class="btn-row">
        <a class="btn" id="btn-hri-csv" href="/hri/log.csv" download>Download log (CSV)</a>
        <button class="btn" id="btn-hri-reset">Reset scores</button>
      </div>
      <div class="hints" id="hriMsg">When a person is ahead, the robot always stops first, then decides. Each encounter is one of two outcomes: +1 yielded (let the robot go first) or 0 did not (went first). After 5 encounters: Good if the person yielded in at least 60% of them (stop + blue flash + yield), otherwise Bad (red flash + pass). Tap a score to change it. See the Mission tab for full settings and tests.</div>
    </div>

    <div class="controls-card route-card">
      <div class="slider-row">
        <label for="routeName" class="card-title"><span>Saved routes</span><strong id="routeSavedState">--</strong></label>
        <div class="faceid-row">
          <input type="text" id="routeName" maxlength="24" placeholder="Route name, e.g. Lab square" aria-label="Route name" autocomplete="off" spellcheck="false">
          <button class="btn btn-primary" id="btn-route-save">Save</button>
        </div>
      </div>
      <div class="faceid-list" id="routeList" style="display:none"></div>
      <div class="hints" id="routeSavedMsg">Save the route on the robot to use it again. Click a saved route to load it.</div>
    </div>
  </section>

  <section class="tab-panel" id="tab-faces" role="tabpanel" aria-labelledby="tabbtn-faces" hidden>
    <div class="controls-card faceid-card">
      <div class="slider-row">
        <label for="faceCode" class="card-title"><span>Face ID</span><strong id="faceIdState">--</strong></label>
        <div class="faceid-row">
          <input type="text" id="faceCode" maxlength="16" placeholder="Participant code, e.g. P07" aria-label="Participant code" autocomplete="off" spellcheck="false">
          <button class="btn btn-primary" id="btn-enroll">Enroll</button>
        </div>
      </div>
      <div class="faceid-list" id="faceIdList" style="display:none"></div>
      <div class="hints" id="faceIdMsg">New faces are saved by themselves (Person-1 to 5) and recognized when they come back. Optional: type a code and Enroll. Good or Bad comes from how they yield (Route tab, Who goes first); the robot's screen can show it with an animation when they are in view. Only face embeddings are stored, never the image.</div>
    </div>
  </section>

  <section class="tab-panel" id="tab-system" role="tabpanel" aria-labelledby="tabbtn-system" hidden>
    <div class="controls-card sys-card">
      <div class="slider-row">
        <div class="row-title card-title"><span>Battery &amp; System</span><strong id="sysState">--</strong></div>
      </div>
      <div class="hud">
        <div class="stat">
          <div class="label">Battery</div>
          <div class="value" id="batPct">--</div>
        </div>
        <div class="stat">
          <div class="label">Power</div>
          <div class="value" id="batCharging">--</div>
        </div>
        <div class="stat">
          <div class="label">Time Left</div>
          <div class="value" id="batTime">--</div>
        </div>
        <div class="stat">
          <div class="label">Battery Temp</div>
          <div class="value" id="batTemp">--</div>
        </div>
      </div>
      <div class="hud">
        <div class="stat">
          <div class="label">CPU</div>
          <div class="value" id="sysCpu">--</div>
        </div>
        <div class="stat">
          <div class="label">CPU Temp</div>
          <div class="value" id="sysTemp">--</div>
        </div>
        <div class="stat">
          <div class="label">RAM</div>
          <div class="value" id="sysRam">--</div>
        </div>
        <div class="stat">
          <div class="label">Disk</div>
          <div class="value" id="sysDisk">--</div>
        </div>
      </div>
      <div class="hints" id="sysMsg">Reading battery and system info...</div>
    </div>

    <div class="controls-card sys-card" id="powerCard">
      <div class="slider-row">
        <div class="row-title card-title"><span>Energy profile</span><strong id="pwrState">--</strong></div>
      </div>
      <div class="btn-row m-mode" id="pwrRow" role="group" aria-label="Energy profile">
        <button class="btn" data-pwr="performance" aria-pressed="false">Performance<small>4 cores · 1479 MHz</small></button>
        <button class="btn" data-pwr="balanced" aria-pressed="false">Balanced<small>4 cores · 1224 MHz</small></button>
        <button class="btn" data-pwr="saver" aria-pressed="false">Saver<small>2 cores · 921 MHz</small></button>
      </div>
      <div class="btn-row">
        <button class="btn" id="btn-pwr-auto" aria-pressed="false">Saver on low battery</button>
      </div>
      <div class="hints" id="pwrMsg">Balanced is enough for missions. Saver makes the battery last longest; faces are then checked twice a second.</div>
    </div>
  </section>
</div>
<div class="m-toasts" id="mToasts" aria-live="polite"></div>
<div class="op-overlay" id="opOverlay" hidden role="dialog" aria-modal="true" aria-label="Operatör modu">
  <div class="op-top">
    <div class="op-cmd" id="opCmd" data-cmd="go">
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
      <div class="op-pad">
        <button class="btn op-up" data-opdir="w">▲<small>W</small></button>
        <button class="btn op-left" data-opdir="a">◀<small>A</small></button>
        <button class="btn op-down" data-opdir="s">▼<small>S</small></button>
        <button class="btn op-right" data-opdir="d">▶<small>D</small></button>
      </div>
      <div class="op-actions">
        <button class="btn op-red" id="btn-op-red">Kırmızı Selektör<small>R</small></button>
        <button class="btn op-blue" id="btn-op-blue">Mavi Selektör<small>B</small></button>
        <button class="btn" id="btn-op-led-off">LED Kapat<small>L</small></button>
        <button class="btn btn-stop" id="btn-op-stop">STOP<small>Boşluk</small></button>
        <button class="btn" id="btn-op-exit">Modu Kapat<small>Esc</small></button>
      </div>
    </div>
  </div>
</div>

<script>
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
const TABS = ['drive', 'mission', 'route', 'faces', 'system'];
const CAMERA_TABS = ['drive', 'mission', 'faces'];
const camBox = document.querySelector('.camera-box');
let currentTab = 'drive';
function cameraWanted() { return !document.hidden && CAMERA_TABS.includes(currentTab); }

function showTab(name) {
  if (!TABS.includes(name)) name = 'drive';
  const hadCamera = CAMERA_TABS.includes(currentTab);
  currentTab = name;
  for (const t of TABS) {
    document.getElementById('tab-' + t).hidden = t !== name;
    document.getElementById('tabbtn-' + t).setAttribute('aria-selected', t === name ? 'true' : 'false');
  }
  if (CAMERA_TABS.includes(name)) {
    document.getElementById('tab-' + name).prepend(camBox);
    if (!hadCamera && !document.hidden) openStream();
  } else if (hadCamera) {
    camImg.src = '';
    showCamWaiting();
  }
  if (location.hash !== '#' + name) history.replaceState(null, '', '#' + name);
  if (name === 'route') drawMap();
  if (name === 'mission' && typeof loadMission === 'function' && !missionLoaded) loadMission();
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
function releaseKeys() { if (activeDirs.size || lastSent.left || lastSent.right) stopNow(); }
faceCode.addEventListener('focus', releaseKeys);
document.getElementById('mEnrollCode').addEventListener('focus', releaseKeys);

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

window.addEventListener('blur', stopNow);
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
    text.textContent = 'Connected';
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
    renderHriBrief(s.hri);
    if (typeof renderMissionFromStatus === 'function') renderMissionFromStatus(s);
    if (!routesLoaded) loadRoutes();
  } catch (_) {
    serverDown = true;
    showCamWaiting();
    dot.className = 'dot err';
    text.textContent = 'Disconnected';
    drawFaces([]);
    clearOdom();
    hriState.textContent = '--';
    if (typeof renderMissionDisconnected === 'function') renderMissionDisconnected();
    if (runStatus) {
      renderRun(null);
      showRouteMsg('Disconnected: the robot pauses a running route by itself when the page stops answering.', true);
    }
  }
}
async function statusLoop() {
  await pollStatus();
  setTimeout(statusLoop, (currentTab === 'route' || currentTab === 'mission') ? STATUS_ROUTE_MS : STATUS_MS);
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
  const labelText = css.getPropertyValue('--text').trim();  // dark text on the bright person colours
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
    const label = f.id ? f.id + ' ' + Math.round(f.sim * 100) + '%' : 'Unknown';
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
const faceIdList = document.getElementById('faceIdList');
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

function renderGallery(g) {
  galleryLoaded = true;
  personSlot = Object.fromEntries(g.people.map((p) => [p.code, p.slot]));
  galleryEnabled = g.enabled;
  faceIdState.textContent = g.enabled
    ? g.people.length + (g.max ? '/' + g.max : '') + ' enrolled' : 'off';
  faceCode.disabled = btnEnroll.disabled = !g.enabled;
  if (!g.enabled && g.error) showFaceIdMsg('Face ID off: ' + g.error, true);
  faceIdList.style.display = g.people.length ? '' : 'none';
  faceIdList.replaceChildren(...g.people.map((p) => {
    const chip = document.createElement('span');
    chip.className = 'badge';
    const swatch = document.createElement('span');
    swatch.className = 'dot';
    swatch.style.background = personColor(p.code);
    chip.append(swatch, p.aligned === false ? p.code + ' · re-enroll' : p.code);
    if (p.aligned === false) chip.title = 'Enrolled with the old method: enroll ' + p.code + ' again for reliable recognition.';
    const del = document.createElement('button');
    del.className = 'btn';
    del.textContent = '×';
    del.title = 'Delete ' + p.code;
    del.setAttribute('aria-label', 'Delete ' + p.code);
    del.addEventListener('click', () => deleteFace(p.code));
    if (p.label) {
      const tag = document.createElement('span');
      tag.className = 'tag-' + p.label;
      tag.textContent = p.label + ' ' + p.score;
      chip.appendChild(tag);
    }
    chip.appendChild(del);
    return chip;
  }));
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
  if (err) showFaceIdMsg('Face ID error: ' + err, true);
  else if (lastIdError) showFaceIdMsg(FACE_ID_HINT, false);
  lastIdError = err;
}

async function enrollFace() {
  const code = faceCode.value.trim();
  if (!code) { showFaceIdMsg('Type a participant code first.', true); return; }
  if (btnEnroll.disabled) return;
  btnEnroll.disabled = true;  // the robot collects several frames: no double submit
  showFaceIdMsg('Enrolling ' + code + ': look at the camera and hold still...', false);
  try {
    const res = await faceIdPost('/faces/enroll', code);
    if (!res.ok) { showFaceIdMsg(res.error || 'Enroll failed.', true); loadGallery(); return; }  // header may be stale
    showFaceIdMsg('Enrolled ' + res.code + ' (' + res.samples + (res.samples > 1 ? ' samples).' : ' sample).'), false);
    renderGallery(res);
  } catch (_) {
    showFaceIdMsg('Enroll failed: disconnected.', true);
  } finally {
    btnEnroll.disabled = !galleryEnabled;
  }
}

async function deleteFace(code) {
  stopNow();  // a drive key released while the dialog is open would never reach the page
  if (!confirm('Delete ' + code + '? Their stored face embedding is removed.')) return;
  try {
    const res = await faceIdPost('/faces/delete', code);
    if (res.error) { showFaceIdMsg(res.error, true); loadGallery(); return; }
    showFaceIdMsg(res.ok ? 'Deleted ' + code + '.' : code + ' was not enrolled.', !res.ok);
    renderGallery(res);
  } catch (_) {
    showFaceIdMsg('Delete failed: disconnected.', true);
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
  return h > 0 ? h + 'h ' + String(m).padStart(2, '0') + 'm' : m + 'm';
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
  const power = b.present && b.charging === true ? 'Charging' : b.present && b.charging === false ? 'On battery' : '--';
  setStat('batCharging', power, power === 'Charging' ? 'ok' : null);
  setStat('batTime', power === 'On battery' ? fmtDuration(b.time_to_empty_s) : '--');
  setStat('batTemp', b.present ? fmtNum(b.temperature_c, ' °C', 1) : '--');
  setStat('sysCpu', fmtNum(s.cpu_pct, '%'));
  setStat('sysTemp', fmtNum(s.cpu_temp_c, ' °C', 1), has(s.cpu_temp_c) && s.cpu_temp_c >= CPU_HOT_C ? 'err' : null);
  setStat('sysRam', fmtNum(s.ram_pct, '%'));
  setStat('sysDisk', fmtNum(s.disk_pct, '%'));

  const pct = b.present ? fmtNum(b.percentage, '%') : '--';
  const bootMode = !b.present && b.usb_mode === 'boot';
  if (bootMode) {  // say why the battery boxes are empty, instead of leaving "--"
    setStat('batPct', 'Boot mode', 'err');
    setStat('batCharging', 'Unknown');
  }
  document.getElementById('sysState').textContent = bootMode ? 'Battery not readable'
    : pct + (pct !== '--' && power === 'Charging' ? ' · charging' : '');
  setBatChip(bootMode ? 'Battery: boot mode' : 'Battery ' + pct + (pct !== '--' && power === 'Charging' ? ' · charging' : ''),
             low || bootMode ? 'err' : b.present ? 'ok' : '');

  // Sentences first (problems in red, else a plain note), then the detail fragments joined by " · ".
  const alerts = [];
  let note = '';
  if (s.error) alerts.push(s.error);
  else if (bootMode) alerts.push('Battery board is in boot mode (USB 16d0:0557), not running its firmware: the battery cannot be read and the robot probably runs only from the charger. Unplugging the charger can switch the robot off, and the wheels may get no power. Power-cycle the battery; if it stays in boot mode, update the battery firmware.');
  else if (!b.present) note = 'No battery detected.';
  if (low) alerts.push('Battery low: charge soon.');
  if (has(s.health_status) && s.health_status !== 'ok') alerts.push('Device health reports: ' + s.health_status + '.');
  if (has(s.cpu_temp_c) && s.cpu_temp_c >= CPU_HOT_C) alerts.push('CPU is hot.');

  const details = [];
  if (has(b.power_w)) details.push('Draw ' + fmtNum(b.power_w, ' W', 1));
  if (b.present) {
    details.push('Cell ' + fmtNum(b.cell_voltage, ' V', 2), 'Input ' + fmtNum(b.input_voltage, ' V', 2),
                 'Current ' + fmtNum(b.current_a, ' A', 2), 'Cycles ' + fmtNum(b.cycle_count, ''));
  }
  if (has(s.gpu_pct)) details.push('GPU ' + fmtNum(s.gpu_pct, '%'));
  if (has(s.load1)) details.push('Load ' + fmtNum(s.load1, '', 2));
  if (has(s.disk_free_gb)) details.push(fmtNum(s.disk_free_gb, ' GB', 1) + ' free');
  details.push('Up ' + fmtDuration(s.uptime_s));
  if (s.jetpack && s.jetpack !== 'ND') details.push('JetPack ' + s.jetpack);

  const lead = alerts.concat(note ? [note] : []);
  setSysMsg((lead.length ? lead.join(' ') + ' ' : '') + details.join(' · '), alerts.length > 0);
  renderPower(s.power);
}

// Energy profile: CPU cores / top clock and how often faces are checked (power_profile.py).
const PWR_NAMES = { performance: 'Performance', balanced: 'Balanced', saver: 'Saver' };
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
    document.getElementById('pwrState').textContent = 'off';
    if (!pwrMissing) showPwrMsg('Energy profiles unavailable: the robot\'s server has no CPU control.', true);
    pwrMissing = true;
    return;
  }
  if (pwrMissing) { pwrMissing = false; showPwrMsg(PWR_HINT, false); }
  pwrData = p;
  for (const x of document.querySelectorAll('#pwrRow [data-pwr]')) {
    const on = x.dataset.pwr === p.profile;
    const lv = (p.levels || {})[x.dataset.pwr];  // the robot's own numbers for this profile
    if (lv) x.querySelector('small').textContent = lv.cores + ' cores · ' + lv.max_mhz + ' MHz';
    x.disabled = false;
    x.classList.toggle('active', on);
    x.setAttribute('aria-pressed', on ? 'true' : 'false');
  }
  btnPwrAuto.disabled = false;
  btnPwrAuto.classList.toggle('active', !!p.auto_saver);
  btnPwrAuto.setAttribute('aria-pressed', p.auto_saver ? 'true' : 'false');
  const hw = has(p.cores_online) && has(p.max_mhz) ? ' · ' + p.cores_online + ' cores · ' + p.max_mhz + ' MHz' : '';
  document.getElementById('pwrState').textContent = (PWR_NAMES[p.active] || '--') + (p.auto_active ? ' · low battery' : '') + hw;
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
    showPwrMsg(failText + ': disconnected.', true);
  } finally {
    pwrBusy = false;
    if (pwrData) renderPower(pwrData); else for (const b of pwrButtons()) b.disabled = false;
  }
}
for (const b of document.querySelectorAll('#pwrRow [data-pwr]')) {
  b.addEventListener('click', () => setPower({ profile: b.dataset.pwr }, 'Profile not changed',
    PWR_NAMES[b.dataset.pwr] + ' profile on.'));
}
btnPwrAuto.addEventListener('click', () => {
  if (!pwrData) return;
  const on = !pwrData.auto_saver;
  setPower({ auto_saver: on }, on ? 'Not turned on' : 'Not turned off',
    on ? 'Saver on low battery: on. At ' + BAT_LOW_PCT + '% or less on battery the robot switches to Saver, and back when it charges.'
       : 'Saver on low battery: off.');
});

function clearSystem() {  // never leave old numbers under a "disconnected" message
  for (const id of SYS_STATS) setStat(id, '--');
  document.getElementById('sysState').textContent = '--';
  document.getElementById('pwrState').textContent = '--';
  setBatChip('Battery --', '');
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
    setSysMsg('Battery & system info unavailable: disconnected.', true);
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
  const err = !o ? 'Odometry is not running on the robot.'
    : !o.ok ? 'No wheel encoder data yet: is the robot powered and the duckiebot-interface running?' : null;
  if (err !== lastOdomError) {
    if (err) showOdomMsg(err, true);
    else if (lastOdomError) showOdomMsg(ODOM_HINT, false, true);
    lastOdomError = err;
  }
  document.getElementById('odomState').textContent =
    !o ? 'off' : !o.ok ? 'no data' : o.source === 'gyro' ? 'encoders + gyro' : 'encoders only';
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
    showOdomMsg('Position unavailable: disconnected.', true);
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
    if (!res.ok) { showOdomMsg(res.error || 'Reset failed.', true); return; }
    trail.length = 0;
    pose = null;
    lastDistance = null;
    renderOdom(res.odom);
    showOdomMsg('Position reset: this spot is the new start point, facing up.', false);
  } catch (_) {
    showOdomMsg('Reset failed: disconnected.', true);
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
    st === 'running' && runStatus.loop ? 'corridor: lap ' + (runStatus.laps + 1)
    : st === 'running' ? 'driving: point ' + Math.min(runStatus.index + 1, runStatus.total) + ' of ' + runStatus.total
    : st === 'paused' ? 'paused at point ' + (runStatus.index + 1) + ' of ' + runStatus.total
    : st === 'waiting' ? 'obstacle: waiting'
    : pts.length ? pts.length + (pts.length > 1 ? ' points · ' : ' point · ') + fmtNum(routeLength(pts), ' m', 2)
    : 'empty';
  btnRouteStart.disabled = active;
  document.getElementById('btn-corridor-start').disabled = active;  // declared further down
  btnRoutePause.disabled = !active;
  btnRoutePause.textContent = st === 'paused' ? 'Resume' : 'Pause';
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
  if (routeActive()) { showRouteMsg('The robot is driving the route: stop or let it finish to edit.', false); return; }
  e.preventDefault();
  const m = mapPoint(e);
  if (mapMode === 'draw') {
    mapDrag = { kind: 'draw', pts: [{ x: m.x, y: m.y }] };
  } else {
    const k = pickPoint(m);
    if (k >= 0) {
      mapDrag = { kind: 'move', index: k, moved: false };  // an undo step only once it really moves
    } else if (route.length >= ROUTE_MAX_POINTS) {
      showRouteMsg('The route is full (' + ROUTE_MAX_POINTS + ' points).', true);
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
      showRouteMsg('Line drawn: ' + pts.length + ' points. The robot first drives from the green dot to its start.', false);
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
const SHAPE_NAMES = { square: 'Square', triangle: 'Triangle', circle: 'Circle', outback: 'Out & back', figure8: 'Figure 8' };
for (const b of document.querySelectorAll('#shapeRow .btn')) {
  b.addEventListener('click', () => {
    setRoute(shapePoints(b.dataset.shape, Number(routeSize.value)), b.dataset.shape);
    showRouteMsg(SHAPE_NAMES[b.dataset.shape] + ', ' + Number(routeSize.value).toFixed(2) + ' m. Place the robot with room around it, then Start route.', false);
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
  if (!route.length) { showRouteMsg('Make a route first: pick a shape, click points on the map, or draw a line.', true); return; }
  if (btnRouteStart.disabled) return;
  btnRouteStart.disabled = true;  // no double submit
  driveQuiet();  // else the drive heartbeat sends a stop, which ends the run
  try {
    const res = await routePost('/route/start', { points: route.map((p) => [p.x, p.y]), speed: Number(routeSpeed.value) });
    if (!res.ok) { showRouteMsg(res.error || 'Start failed.', true); return; }
    trail.length = 0;
    pose = null;
    lastDistance = null;
    runStatus = res.route;
    showRouteMsg('Driving the route. STOP or Space stops it at any time.', false);
  } catch (_) {
    showRouteMsg('Start failed: disconnected.', true);
  } finally {
    updateRouteUi();
    drawMap();
  }
}
btnRouteStart.addEventListener('click', startRoute);

// Who goes first (HRI yield behaviour): its state comes with /status, the table from /hri/status.
const hriState = document.getElementById('hriState');
const hriMsg = document.getElementById('hriMsg');
const hriPeople = document.getElementById('hriPeople');
const hriLog = document.getElementById('hriLog');
const btnHriToggle = document.getElementById('btn-hri-toggle');
const btnCorridor = document.getElementById('btn-corridor-start');
const corridorLen = document.getElementById('corridorLen');
const HRI_HINT = hriMsg.textContent;
const HRI_STATES = { idle: 'watching', stop: 'stopped', observe: 'watching', yield_good: 'blue yield', let_pass: 'letting them pass', pass: 'going', go: 'red pass' };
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
let hriData = null, hriSeen = null, hriLoading = false, hriBusy = false, hriLastMsg = '';
function showHriMsg(text, isErr) {
  hriMsg.textContent = text;
  hriMsg.classList.toggle('err', !!isErr);
}
function renderHriBrief(h) {
  if (!h) {  // no yield behaviour on the robot (face recognition off): the table says why
    hriState.textContent = 'off';
    if (!hriData) loadHri(null);
    return;
  }
  hriState.textContent = !h.enabled ? 'off'
    : h.state === 'idle' ? 'watching' : (h.person || 'someone') + ': ' + (HRI_STATES[h.state] || h.state);
  if (h.message && h.message !== hriLastMsg) { hriLastMsg = h.message; showHriMsg(h.message, false); }
  if (h.n !== hriSeen) loadHri(h.n);
}
async function loadHri(n) {
  if (hriLoading) return;  // no piling up while the robot is slow; the next poll asks again
  hriLoading = true;
  try {
    renderHri(await (await fetch('/hri/status')).json());
    hriSeen = n;  // only once loaded: a failed load is tried again on the next poll
  } catch (_) {}
  finally { hriLoading = false; }
}
function renderHri(d) {
  hriData = d;
  btnHriToggle.disabled = !d.available;
  btnHriToggle.classList.toggle('active', !!d.enabled);
  btnHriToggle.setAttribute('aria-pressed', d.enabled ? 'true' : 'false');
  document.getElementById('btn-hri-reset').disabled = !d.available;
  if (!d.available) { showHriMsg('Yield behaviour off: ' + (d.error || 'needs face recognition') + '.', true); }
  hriPeople.replaceChildren(...(d.people || []).map((p) => {
    const row = document.createElement('div');
    row.className = 'hri-person';
    const dot = document.createElement('span');
    dot.className = 'dot';
    dot.style.background = personColor(p.code);
    const name = document.createElement('strong');
    name.textContent = p.code;
    const score = document.createElement('span');
    score.className = 'hri-score' + (p.label ? ' tag-' + p.label : '');
    const needN = p.min_encounters || 5;
    score.textContent = p.score === null ? 'no score yet'
      : (p.yielded !== undefined ? p.yielded : Math.round(p.total)) + '/' + p.window_count + ' yielded'
        + (p.label === 'good' ? ' · Good' : p.label === 'bad' ? ' · Bad' : ' · new, needs ' + needN);
    const slots = document.createElement('span');
    slots.className = 'hri-slots';
    slots.setAttribute('role', 'group');
    slots.setAttribute('aria-label', 'Last encounter scores of ' + p.code + ', oldest first');
    const win = p.window || 5;
    const shown = p.scores.length < win ? p.scores.concat([null]) : p.scores;
    shown.forEach((v, k) => {
      const b = document.createElement('button');
      b.className = 'btn' + (v === null ? ' empty' : v > 0 ? ' tag-good' : ' tag-bad');
      b.textContent = fmtHriVal(v);
      const said = v === null ? '' : (v > 0 ? 'yielded (+1)' : 'did not yield (0)');
      b.title = v === null ? 'Add an encounter score' : 'Encounter ' + (k + 1) + ': ' + said + '. Tap to change.';
      b.setAttribute('aria-label', v === null ? 'Add an encounter for ' + p.code : 'Encounter ' + (k + 1) + ' of ' + p.code + ', ' + said);
      b.addEventListener('click', () => setHriScore(p.code, k, nextHriScore(v)));
      slots.appendChild(b);
    });
    row.append(dot, name, score, slots);
    return row;
  }));
  const log = d.log || [];
  hriLog.style.display = log.length ? '' : 'none';
  hriLog.replaceChildren(...log.map((e) => {
    const li = document.createElement('li');
    li.textContent = e.time.slice(11) + ' ' + e.person + ' ' + e.person_did + ', robot ' + e.robot
      + (e.encounter_score === null || e.encounter_score === undefined ? '' : ' · score ' + fmtHriVal(e.encounter_score))
      + (e.score_after === null || e.score_after === undefined ? '' : ', now ' + Number(e.score_after).toFixed(2) + (e.label_after ? ' (' + e.label_after + ')' : ''));
    return li;
  }));
}
async function hriPost(path, body, failText) {
  try {
    const res = await routePost(path, body);
    if (!res.ok) { showHriMsg(res.error || failText, true); return null; }
    renderHri(res);
    loadGallery();  // the Faces chips show the labels too
    return res;
  } catch (_) {
    showHriMsg(failText + ': disconnected.', true);
    return null;
  }
}
async function setHriScore(code, index, score) {
  if (hriBusy) return;  // a double tap must not change two scores
  hriBusy = true;
  for (const b of hriPeople.querySelectorAll('.hri-slots .btn')) b.disabled = true;
  try {
    if (await hriPost('/hri/score', { code, index, score }, 'Score not saved')) {
      showHriMsg(score === null ? 'Encounter ' + (index + 1) + ' of ' + code + ' removed.' : code + ': encounter ' + (index + 1) + ' set to ' + score + '.', false);
    } else if (hriData) {
      renderHri(hriData);  // buttons back
    }
  } finally {
    hriBusy = false;
  }
}
btnHriToggle.addEventListener('click', async () => {
  if (!hriData) return;
  const on = !hriData.enabled;
  if (await hriPost('/hri/enable', { enabled: on }, on ? 'Not turned on' : 'Not turned off')) {
    showHriMsg(on ? HRI_HINT : 'Yield behaviour off: the robot only stops for obstacles.', false);
  }
});
document.getElementById('btn-hri-reset').addEventListener('click', async () => {
  stopNow();  // a drive key released while the dialog is open would never reach the page
  if (!confirm('Reset the yield scores of everyone?')) return;
  if (await hriPost('/hri/reset', {}, 'Reset failed')) showHriMsg('Scores reset: everyone starts new.', false);
});
corridorLen.addEventListener('input', () => {
  document.getElementById('corridorLenLabel').textContent = Number(corridorLen.value).toFixed(1) + ' m';
});
btnCorridor.addEventListener('click', async () => {
  if (btnCorridor.disabled) return;
  btnCorridor.disabled = true;  // no double submit
  driveQuiet();  // else the drive heartbeat sends a stop, which ends the run
  try {
    const res = await routePost('/hri/corridor', { length: Number(corridorLen.value), speed: Number(routeSpeed.value) });
    if (!res.ok) { showRouteMsg(res.error || 'Start failed.', true); return; }
    trail.length = 0;
    pose = null;
    lastDistance = null;
    runStatus = res.route;
    showRouteMsg('Driving the corridor there and back. STOP or Space stops it at any time.', false);
  } catch (_) {
    showRouteMsg('Start failed: disconnected.', true);
  } finally {
    updateRouteUi();
    drawMap();
  }
});
btnRoutePause.addEventListener('click', async () => {
  const resume = runStatus && runStatus.state === 'paused';
  btnRoutePause.disabled = true;
  try {
    const res = await routePost(resume ? '/route/resume' : '/route/pause');
    if (!res.ok) showRouteMsg(res.error || (resume ? 'Resume failed.' : 'Pause failed.'), true);
    else renderRun(res.route);
  } catch (_) {
    showRouteMsg((resume ? 'Resume' : 'Pause') + ' failed: disconnected.', true);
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
  document.getElementById('routeSavedState').textContent = list.length ? list.length + ' saved' : 'none';
  routeList.style.display = list.length ? '' : 'none';
  routeList.replaceChildren(...list.map((r) => {
    const chip = document.createElement('span');
    chip.className = 'badge';
    const load = document.createElement('button');
    load.className = 'btn';
    load.textContent = r.name;
    load.title = 'Load ' + r.name + ' (' + r.points.length + ' points)';
    load.addEventListener('click', () => {
      if (routeActive()) { showSavedMsg('The robot is driving a route: stop it first.', true); return; }
      setRoute(r.points.map((p) => ({ x: p[0], y: p[1] })));
      routeName.value = r.name;
      showSavedMsg('Loaded ' + r.name + '.', false);
    });
    const del = document.createElement('button');
    del.className = 'btn';
    del.textContent = '×';
    del.title = 'Delete ' + r.name;
    del.setAttribute('aria-label', 'Delete ' + r.name);
    del.addEventListener('click', () => deleteRoute(r.name));
    chip.append(load, del);
    return chip;
  }));
}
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
    if (res.ok) renderRoutes(res.routes);
    else { renderRoutes([]); document.getElementById('routeSavedState').textContent = 'off'; showSavedMsg('Saved routes unavailable: routes are not running on the robot.', true); }
  } catch (_) {
    renderRoutes([]);
    document.getElementById('routeSavedState').textContent = '--';
    showSavedMsg('Saved routes unavailable: disconnected.', true);
  } finally {
    routesLoading = false;
  }
}
async function saveRoute() {
  const name = routeName.value.trim();
  if (!name) { showSavedMsg('Type a route name first.', true); return; }
  if (!route.length) { showSavedMsg('There is no route to save yet.', true); return; }
  if (btnRouteSave.disabled) return;
  btnRouteSave.disabled = true;
  try {
    const res = await routePost('/route/save', { name, points: route.map((p) => [p.x, p.y]) });
    if (!res.ok) { showSavedMsg(res.error || 'Save failed.', true); return; }
    renderRoutes(res.routes);
    showSavedMsg('Saved ' + name + '.', false);
  } catch (_) {
    showSavedMsg('Save failed: disconnected.', true);
  } finally {
    btnRouteSave.disabled = false;
  }
}
async function deleteRoute(name) {
  releaseKeys();  // a drive key released while the dialog is open would never reach the page
  if (!confirm('Delete the saved route ' + name + '?')) return;
  try {
    const res = await routePost('/route/delete', { name });
    if (!res.ok) { showSavedMsg(res.error || 'Delete failed.', true); return; }
    renderRoutes(res.routes);
    showSavedMsg('Deleted ' + name + '.', false);
  } catch (_) {
    showSavedMsg('Delete failed: disconnected.', true);
  }
}
btnRouteSave.addEventListener('click', saveRoute);
routeName.addEventListener('keydown', (e) => { if (e.key === 'Enter') saveRoute(); });

// Mission tab: straight walk, 5-encounter analysis (+1 yielded / 0 did not), red/blue LED flashers, test lab, settings.
const CFG_GROUPS = [
  ['Hareket', [
    ['walk_distance_m', 'Düz yürüme mesafesi (m)', 'number', 0.3, 5.0, 0.1],
    ['walk_speed', 'Yürüme hızı', 'number', 0.15, 0.50, 0.05],
    ['walk_loop', 'Koridor döngüsü (ileri-geri)', 'bool'],
    ['encounter_speed', 'Karşılaşma geçiş hızı', 'number', 0.15, 0.40, 0.05],
    ['safety_m', 'Güvenlik ToF sınırı (m)', 'number', 0.10, 0.40, 0.01],
  ]],
  ['Algılama & Duruş', [
    ['engage_m', 'Başlama mesafesi (m)', 'number', 0.5, 3.0, 0.1],
    ['min_stop_s', 'En az durma süresi (s)', 'number', 0.3, 4.0, 0.1],
    ['id_wait_s', 'Tanıma bekleme (s)', 'number', 1.0, 8.0, 0.5],
    ['enroll_wait_s', 'Otomatik kayıt bekleme (s)', 'number', 2.0, 10.0, 0.5],
    ['auto_enroll', 'Otomatik kişi kaydı', 'bool'],
    ['cooldown_s', 'Aynı kişi bekleme (s)', 'number', 2.0, 15.0, 0.5],
  ]],
  ['Yol Verdi mi? (+1 yol verdi / 0 yol vermedi)', [
    ['wait_detect_s', 'Bekleme tespiti (s)', 'number', 0.6, 6.0, 0.1],
    ['observe_max_s', 'Maks. gözlem süresi (s)', 'number', 2.0, 12.0, 0.5],
    ['approach_m', 'Yaklaşma eşiği (m)', 'number', 0.10, 0.50, 0.05],
    ['still_m', 'Sabit toleransı (m)', 'number', 0.03, 0.30, 0.01],
  ]],
  ['5 Karşılaşma Analizi', [
    ['min_encounters', 'Etiket için min karşılaşma', 'int', 1, 10, 1],
    ['window', 'Değerlendirilen son tur', 'int', 1, 10, 1],
    ['good_min', 'İyi insan: yol verme oranı en az (0.60 = %60)', 'number', 0.10, 1.00, 0.05],
    ['update_score_after_label', 'Etiket sonrası puanı güncelle', 'bool'],
  ]],
  ['İyi / Kötü Tepki & LED Selektör', [
    ['good_yield_wait_s', 'İyi insana bekleme (s)', 'number', 1.0, 15.0, 0.5],
    ['good_pass_if_waits', 'Çok beklerse robot geçsin', 'bool'],
    ['bad_stop_s', 'Kötü insan duruş süresi (s)', 'number', 0.0, 2.5, 0.1],
    ['led_enabled', 'Fiziksel LED selektör aktif', 'bool'],
    ['red_flash_hz', 'Kırmızı selektör hızı (Hz)', 'number', 1.0, 10.0, 0.5],
    ['blue_flash_hz', 'Mavi selektör hızı (Hz)', 'number', 1.0, 10.0, 0.5],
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
const mEnrollCode = document.getElementById('mEnrollCode');
const btnMStraight = document.getElementById('btn-m-straight');
const btnMCorridor = document.getElementById('btn-m-corridor');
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

function buildMissionConfigForm() {
  const frag = document.createDocumentFragment();
  for (const [title, fields] of CFG_GROUPS) {
    const grp = document.createElement('div');
    grp.className = 'mission-group';
    const h = document.createElement('div');
    h.className = 'mission-group-title';
    h.textContent = title;
    const grid = document.createElement('div');
    grid.className = 'cfg-grid';
    for (const [key, label, kind, lo, hi, step] of fields) {
      const box = document.createElement('div');
      box.className = 'cfg-field' + (kind === 'bool' ? ' cfg-check' : '');
      const lbl = document.createElement('label');
      lbl.htmlFor = 'cfg-' + key;
      lbl.textContent = label;
      const inp = document.createElement('input');
      inp.id = 'cfg-' + key;
      inp.dataset.cfg = key;
      inp.dataset.kind = kind;
      if (kind === 'bool') {
        inp.type = 'checkbox';
      } else {
        inp.type = 'number';
        inp.min = String(lo);
        inp.max = String(hi);
        inp.step = String(step);
      }
      inp.addEventListener('input', () => {
        missionCfgDirty = true;
        document.getElementById('mCfgState').textContent = 'Kaydedilmedi';
      });
      box.append(lbl, inp);
      grid.appendChild(box);
    }
    grp.append(h, grid);
    frag.appendChild(grp);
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
    else inp.value = String(cfg[k]);
  }
  btnMAuto.classList.toggle('active', !!cfg.auto_enroll);
  btnMAuto.setAttribute('aria-pressed', cfg.auto_enroll ? 'true' : 'false');
  missionCfgDirty = false;
  document.getElementById('mCfgState').textContent = 'Kayıtlı';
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
  return ['YENİ · veri az (' + (p.window_count || p.scores.length) + '/' + (p.min_encounters || 5) + ')', 'tag-new'];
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
      : (p.yielded !== undefined ? p.yielded : Math.round(p.total)) + '/' + p.window_count + ' yol verdi';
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
  btnMStraight.disabled = active;
  btnMCorridor.disabled = active;
  btnMPause.disabled = !active;
  btnMPause.textContent = st === 'paused' ? 'Devam' : 'Duraklat';
  btnMHri.disabled = !h || h.enabled === undefined;
  btnMHri.classList.toggle('active', !!h.enabled);
  btnMHri.setAttribute('aria-pressed', h.enabled ? 'true' : 'false');

  mPhase.textContent = !h.enabled ? 'HRI KAPALI'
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
      scoreTxt = (found.window_count || found.scores.length) + '/' + (found.min_encounters || 5)
        + (found.score !== null ? ' · ' + Number(found.score).toFixed(2) : '');
    }
  }
  document.getElementById('mScore').textContent = scoreTxt;
  document.getElementById('mTravel').textContent = s.odom && s.odom.ok ? Number(s.odom.distance).toFixed(2) + ' m' : '--';
  if (s.led) renderMissionLed(s.led);
  if (s.route && s.route.state === 'error' && s.route.message) { mMsg.textContent = s.route.message; mMsg.classList.add('err'); }
  if (h.encounter && h.encounter.demo) mPhase.textContent = 'TEST · ' + (h.encounter.person || 'AKIŞ');
  for (const f of [() => renderMissionFlow(s, h), () => handleMissionEvents(h), () => renderOperator(s), () => renderProbe(s.probe)]) {
    try { f(); } catch (err) { console.error('mission render', err); }
  }
  if (currentTab === 'mission' && (!missionLoaded || (h.n !== undefined && h.n !== missionSeenN))) loadMission();
}

function renderMissionDisconnected() {
  mPhase.textContent = 'BAĞLANTI YOK';
  mLedText.textContent = '--';
  mNow.dataset.level = 'bad';
  mNowTitle.textContent = 'Robota bağlantı yok';
  mNowText.textContent = 'Sayfa robottan cevap alamıyor. Kabloyu / Wi-Fi bağlantısını kontrol edin; çalışan görev kendiliğinden durur.';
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
        : 'Kamera yolun üzerinde ' + cfgNum('engage_m', 2.0).toFixed(1) + ' m içinde bir yüz görünce başlar.';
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
        detail = 'Son 5 karşılaşmada yol verme oranı %' + Math.round(cfgNum('good_min', 0.6) * 100)
          + ' ve üstü İyi, altı Kötü. 5 karşılaşma dolmadıysa YENİ · veri az: robot gözleyip puanlar.';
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
      ico.textContent = m.state === 'done' ? (m.tone === 'bad' ? '!' : '✓') : String(i + 1);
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
    title = 'Görev HRI kapalı';
    text = 'HRI kapalıyken robot insanlar için durmaz. "Görev HRI Aktif" düğmesiyle açın.';
  } else if (live && lastEv) {
    level = lastEv.level; title = lastEv.title; text = lastEv.text;
  } else if (st === 'running' || st === 'waiting') {
    level = 'info';
    title = 'Robot yolda · önünü izliyor';
    text = 'Önüne biri çıkınca durur; adımlar aşağıda tek tek ilerler.';
  } else if (st === 'paused') {
    level = 'warn';
    title = 'Görev duraklatıldı';
    text = (s.route && s.route.message) || 'Devam ile sürdürebilirsiniz.';
  } else {
    title = 'Robot hazır';
    text = 'Düz Yürü Başlat ile görevi başlatın ya da "Adım Adım Test Paneli"ndeki "Canlı Akış ve Bildirim Testi" ile adımları robot hareket etmeden deneyin.';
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
  setTimeout(() => t.remove(), (ev.kind === 'detect' || ev.kind === 'pause') ? 9000 : 6000);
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
      document.getElementById('missionControlCard').scrollIntoView({ behavior: 'smooth', block: 'start' });
    }
  });
}
renderMissionFlow({}, { enabled: true });
renderMissionFeed();

// ---- Mission mode: autonomous walk or operator-driven ----
const btnModeAuto = document.getElementById('btn-m-mode-auto');
const btnModeOp = document.getElementById('btn-m-mode-op');
const btnOpLock = document.getElementById('btn-m-op-lock');
let missionMode = 'auto', opLock = true;
try {
  missionMode = localStorage.getItem('missionMode') === 'operator' ? 'operator' : 'auto';
  opLock = localStorage.getItem('opLock') !== 'off';
} catch (_) {}
function setMissionMode(m) {
  missionMode = m;
  try { localStorage.setItem('missionMode', m); } catch (_) {}
  const op = m === 'operator';
  btnModeAuto.classList.toggle('active', !op);
  btnModeAuto.setAttribute('aria-pressed', op ? 'false' : 'true');
  btnModeOp.classList.toggle('active', op);
  btnModeOp.setAttribute('aria-pressed', op ? 'true' : 'false');
  document.getElementById('mAutoRow').hidden = op;
  document.getElementById('mOpRow').hidden = !op;
  document.getElementById('mOpHint').hidden = !op;
}
function renderOpLock() {
  btnOpLock.classList.toggle('active', opLock);
  btnOpLock.setAttribute('aria-pressed', opLock ? 'true' : 'false');
  document.getElementById('opLock').textContent = 'Kilit: ' + (opLock ? 'açık' : 'kapalı');
}
btnModeAuto.addEventListener('click', () => setMissionMode('auto'));
btnModeOp.addEventListener('click', () => setMissionMode('operator'));
btnOpLock.addEventListener('click', async () => {
  const want = !opLock;
  if (opOpen && !(await missionPost('/mission/operator_lock', { lock_forward: want }, mMsg, 'Kilit değiştirilemedi'))) return;
  opLock = want;
  try { localStorage.setItem('opLock', opLock ? 'on' : 'off'); } catch (_) {}
  renderOpLock();
});
document.getElementById('btn-m-op-stop').addEventListener('click', stopNow);
setMissionMode(missionMode);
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
  const res = await missionPost('/mission/operator', { on: true, lock_forward: opLock }, mMsg, 'Operatör modu başlatılamadı');
  if (!res) return;
  opOpen = true;
  opSeenActive = false;
  opOverlay.hidden = false;
  document.body.classList.add('op-open');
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
  stopNow();
  opOverlay.hidden = true;
  document.body.classList.remove('op-open');
  opOverlay.after(mToasts);
  document.getElementById('btn-m-op-start').focus();
  if (CAMERA_TABS.includes(currentTab)) document.getElementById('tab-' + currentTab).prepend(camBox);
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
    g.fillText('görev kararı', Math.min(X(r.mission_at_s) + 4, w - 80), pad.t + 10);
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
    g.fillText(p.phase === 'idle' ? 'Test başlayınca kişinin uzaklığı burada çizilir.' : 'Yüz bekleniyor...', pad.l + 8, hgt / 2);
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
      note.textContent = 'Not: Kişi "Bekleme tespiti" süresi (' + cfgNum('wait_detect_s', 3.0).toFixed(1)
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

async function startMissionWalk(mode, overrides) {
  driveQuiet();
  const payload = Object.assign({ mode }, overrides || {});
  const res = await missionPost('/mission/start', payload, mMsg, 'Görev başlatılamadı');
  if (res) {
    trail.length = 0;
    pose = null;
    lastDistance = null;
    runStatus = res.route;
    mMsg.textContent = mode === 'corridor' ? 'Koridor görevi başladı. STOP ile durdurabilirsiniz.' : 'Düz yürüme görevi başladı.';
  }
}

btnMStraight.addEventListener('click', () => startMissionWalk('straight'));
btnMCorridor.addEventListener('click', () => startMissionWalk('corridor'));
btnMPause.addEventListener('click', async () => {
  const resume = runStatus && runStatus.state === 'paused';
  const res = await missionPost(resume ? '/route/resume' : '/route/pause', {}, mMsg, 'İşlem başarısız');
  if (res) renderRun(res.route);
});
document.getElementById('btn-m-stop').addEventListener('click', async () => {
  driveQuiet();
  await missionPost('/mission/stop', {}, mMsg, 'Durdurulamadı');
  mMsg.textContent = 'Durduruldu.';
});
btnMHri.addEventListener('click', async () => {
  const on = !(hriData && hriData.enabled);
  const res = await missionPost('/hri/enable', { enabled: on }, mMsg, 'HRI değiştirilemedi');
  if (res) { await loadMission(); mMsg.textContent = on ? 'Görev HRI açıldı.' : 'Görev HRI kapatıldı.'; }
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

document.getElementById('btn-m-enroll').addEventListener('click', async () => {
  const code = mEnrollCode.value.trim();
  if (!code) { mPeopleMsg.textContent = 'Önce bir katılımcı kodu yazın.'; mPeopleMsg.classList.add('err'); return; }
  mPeopleMsg.textContent = code + ' kaydediliyor: kameraya bakın...';
  mPeopleMsg.classList.remove('err');
  const res = await missionPost('/faces/enroll', { code }, mPeopleMsg, 'Kayıt başarısız');
  if (res) { mPeopleMsg.textContent = res.code + ' kaydedildi.'; await loadMission(); loadGallery(); }
});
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
  if (!confirm(code + ' silinsin mi? Yüz ve puan geçmişi kaldırılır.')) return;
  const res = await missionPost('/faces/delete', { code }, mPeopleMsg, 'Silinemedi');
  if (res) { await loadMission(); loadGallery(); mPeopleMsg.textContent = code + ' silindi.'; }
}
document.getElementById('btn-m-reset-all').addEventListener('click', async () => {
  stopNow();
  if (!confirm('Tüm kişilerin karşılaşma puanları sıfırlansın mı?')) return;
  const res = await missionPost('/hri/reset', {}, mPeopleMsg, 'Sıfırlanamadı');
  if (res) { await loadMission(); mPeopleMsg.textContent = 'Tüm puanlar sıfırlandı.'; }
});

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
  await startMissionWalk('straight', { length: 0.5, hri_enabled: false });
  mTestMsg.textContent = '0.5 m düz yürüme testi (HRI kapalı) başlatıldı.';
});
document.getElementById('btn-m-test-walk-hri').addEventListener('click', async () => {
  await startMissionWalk('straight', { length: 1.0, hri_enabled: true });
  mTestMsg.textContent = '1.0 m düz yürüme testi (Görev açık) başlatıldı.';
});
for (const b of document.querySelectorAll('#missionTestCard [data-sim]')) {
  b.addEventListener('click', async () => {
    const action = b.dataset.sim;
    const code = mSimCode.value || 'Sim-1';
    const res = await missionPost('/mission/simulate', { action, code }, mTestMsg, 'Simülasyon başarısız');
    if (res && res.result) {
      const s = res.result.summary;
      const lbl = s.label === 'good' ? 'İyi İnsan (Mavi Selektör)' : s.label === 'bad' ? 'Kötü İnsan (Kırmızı Selektör)' : s.class;
      mTestMsg.textContent = 'Simülasyon (' + s.code + '): ' + s.window_count + '/' + s.min_encounters + ' tur · ort ' + (s.score !== null ? Number(s.score).toFixed(2) : '--') + ' → ' + lbl;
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

updateRouteUi();
loadRoutes();
showTab(location.hash.slice(1));
loadGallery();
statusLoop();
pollSystem();
setInterval(pollSystem, 2000);
</script>
</body>
</html>
"""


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
        self.exec_right = 0.0
        self.tof_m = None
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
                lambda msg: self.odom.on_gyro(msg.angular_velocity.z),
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
            get_tof=lambda: self.tof_m,
            client_alive=lambda: time.monotonic() - self.last_poll < CLIENT_TIMEOUT_S,
            trim=read_calibration(self._odom_file).get("trim", 0.0),
            on_trim=lambda t: save_calibration(self._odom_file, trim=t),
            gate=self._hri_gate,
            get_obstacle_m=lambda: self.mission_config.get("safety_m", 0.15),
            get_encounter_cap=lambda: self.mission_config.get("encounter_speed", 0.20),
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
                    self.book, self._faces_now, lambda: self.tof_m, self._travel_now,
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

        # Operator-driven mission (operator_mode.py) and the motion understanding test (motion_probe.py),
        # both ticked ~10x a second by one helper thread.
        from operator_mode import OperatorMission
        from motion_probe import MotionProbe
        self.operator = OperatorMission(
            lambda: self.encounters,
            client_alive=lambda: time.monotonic() - self.last_poll < CLIENT_TIMEOUT_S,
            get_slow_cap=lambda: self.mission_config.get("encounter_speed", 0.25),
        )
        self.probe = MotionProbe(self._faces_now, lambda: self.tof_m, config=self.mission_config,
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
    def _hri_gate(self, now, turning):
        enc = self.encounters
        return enc.gate(now, turning) if enc is not None else ("drive", None)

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
            "tof_m": self.tof_m,
            "enroll": self._enroll_status(),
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
            encounter=self.encounters.display_state if self.encounters is not None else None)
        threading.Thread(target=self.person_display.loop, daemon=True).start()
        print("Person display on (labels from the yield scores)", flush=True)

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
            route = getattr(self, "route", None)
            if route is not None and route.active():
                route.stop("Stopped: STOP or a drive key was pressed.")  # the person takes over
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
                "tof_m": self.tof_m,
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
                route.start(data.get("points"), data.get("speed", 0.3))
            elif action == "stop":
                route.stop("Stopped.")
            elif action == "pause":
                route.pause()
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
                    route.stop("Stopped.")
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
                min_enc = int(STATE.mission_config.get("min_encounters", 5))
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
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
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
