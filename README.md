<p align="center">
  <img src="docs/images/banner.svg" alt="This Time, I Will Wait: a Duckiebot that learns who gives way" width="100%">
</p>

<p align="center">
  <img alt="Python 3" src="https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white">
  <img alt="ROS Noetic" src="https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&logoColor=white">
  <img alt="Jetson Nano" src="https://img.shields.io/badge/NVIDIA-Jetson%20Nano-76B900?logo=nvidia&logoColor=white">
  <img alt="Duckietown" src="https://img.shields.io/badge/Duckietown-DB21M-F7C600">
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-YuNet%20%2B%20SFace-5C3EE8?logo=opencv&logoColor=white">
  <img alt="UI" src="https://img.shields.io/badge/UI-TR%20%7C%20EN-0EA5E9">
  <img alt="License MIT" src="https://img.shields.io/badge/License-MIT-22C55E">
</p>

<p align="center">
  <b>AID 466 Human–Robot Interaction project.</b><br>
  The robot stops for a person on its path, recognizes them, and scores every encounter:<br>
  <b>+1</b> if the person gave way, <b>0</b> if they did not. After three encounters it knows who is
  <b>good</b> and who is <b>bad</b>,<br>and from then on it <b>yields</b> to good people (blue light) and
  <b>passes</b> bad ones (red light).
</p>

<p align="center">
  <a href="#how-the-experiment-works">How it works</a> ·
  <a href="#screenshots">Screenshots</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#tests">Tests</a> ·
  <a href="#documentation">Docs</a>
</p>

<p align="center">
  <img src="docs/images/ui-desktop-mission.png" alt="The web UI on a laptop: Mission tab with the autonomous drive plan and the live mission flow" width="100%">
</p>

---

## How the experiment works

<p align="center">
  <img src="docs/images/experiment.svg" alt="The 5-lap experiment: laps 1–3 observe and score, laps 4–5 act on the label" width="100%">
</p>

1. **Notice.** The camera finds a face on the path within **1.5 m**; the robot slows down and comes closer.
2. **Stop and identify.** It stops about **0.7 m** from the person (front ToF sensor + camera) and matches the face to a
   participant code such as `P07`.
3. **Score (laps 1–3).** Did the person give way? **+1** yes, **0** no. The score is stored per participant code.
4. **Label.** After 3 scored encounters: mean ≥ 0.5 → **good**, otherwise **bad**.
5. **Act (laps 4–5).** A good person gets a stop, a **blue** flash and *"Please, go ahead."*; the robot waits at least
   3 s until the path is clear. A bad person gets a **red** flash and *"Please wait, I'll go first."*, and the robot
   drives on. If an act-lap encounter is missed, up to 3 extra laps are added.
6. **End.** The phone says *"The experiment is over. Thank you for taking part."*

The voice lines are played by the phone that has the web page open (tap **Sesi Aç / Enable Sound** once). The full
mission design is in [docs/MISSION_PLANI.md](docs/MISSION_PLANI.md) (Turkish).

## Screenshots

The robot is driven from a phone: any browser, no app. Turkish and English interface.

<table>
  <tr>
    <td align="center" width="25%"><img src="docs/images/phone-mission.png" alt="Mission tab: route, turn point, speed, stopping and noticing distance" width="100%"><br><sub><b>Mission plan</b><br>route, turn point, stop and noticing distance</sub></td>
    <td align="center" width="25%"><img src="docs/images/phone-plan.png" alt="Plan drawing with turn point, noticing zone and the person's spot; start and STOP buttons" width="100%"><br><sub><b>Plan drawing</b><br>turn point, noticing zone, start / STOP</sub></td>
    <td align="center" width="25%"><img src="docs/images/phone-system.png" alt="System tab: battery, charging, CPU, RAM, disk and energy profile" width="100%"><br><sub><b>System</b><br>battery, charging, CPU, energy profile</sub></td>
    <td align="center" width="25%"><img src="docs/images/phone-settings.png" alt="Settings tab: interface language and mission settings" width="100%"><br><sub><b>Settings</b><br>language and mission settings</sub></td>
  </tr>
</table>

## Architecture

<p align="center">
  <img src="docs/images/architecture.svg" alt="Phone browser over HTTP 8888 to the teleop server on the Jetson Nano; ROS Noetic for camera, ToF, wheels, LEDs and OLED" width="100%">
</p>

The whole robot side is one Python 3 server (stdlib + the Duckiebot's own `rospy`) that runs inside the existing
`duckiebot-interface` container. No extra packages on the robot.

| Path | What is in it |
|---|---|
| [`server/duckie_teleop_server.py`](server/duckie_teleop_server.py) | HTTP server, web page, camera stream, drive commands, mission loop |
| [`server/encounter.py`](server/encounter.py) | One encounter: notice → slow approach → stop → identify → yield / pass |
| [`server/yield_policy.py`](server/yield_policy.py) | +1 / 0 scores per participant and the good / bad label |
| [`server/face_detection.py`](server/face_detection.py), [`server/face_identity.py`](server/face_identity.py) | YuNet face detector (converted for OpenCV 4.2) and SFace recognition |
| [`server/route_follow.py`](server/route_follow.py), [`server/odometry.py`](server/odometry.py) | Back-and-forth laps, pure-pursuit line following, U-turns, drift trim |
| [`server/mission_config.py`](server/mission_config.py) | Mission settings saved on the robot (laps, distances, speeds) |
| [`server/led_control.py`](server/led_control.py), [`server/person_display.py`](server/person_display.py), [`server/voice_clips.py`](server/voice_clips.py) | Blue / red flash, OLED label, phone voice lines (TR / EN) |
| [`server/battery_reader.py`](server/battery_reader.py), [`server/power_profile.py`](server/power_profile.py) | Battery over USB serial, energy profiles |
| [`server/ui_lang_en.py`](server/ui_lang_en.py) | English version of every interface text |
| [`sdcard/`](sdcard) | Robot-side boot services: setup, Wi-Fi hotspot order, Ethernet, optimisation |
| [`tools/`](tools) | Deploy, self-tests, offline tests, trace replay |
| [`docs/`](docs) | Plans, setup guide, project history (Turkish) |

## Features

**Human–robot interaction**
- **One-shot face ID**: type a participant code (`P07`), have that person face the camera, press **Enroll**. Only a
  128-number embedding is stored, never an image or a name.
- **Encounter logic**: double-checked face before stopping, stop distance from the front ToF sensor, a short
  look-ahead so a walking person is not overrun, and a clear-path check before driving on.
- **5-lap experiment** with automatic lap counting, label freezing in the act laps and an end announcement.
- **Operator mode**: you drive, the screen tells you GO / HOLD / GO SLOW and you trigger the flashes (R red, B blue).

**Driving and the web UI**
- **Keyboard and touch driving** (`W`/`A`/`S`/`D` or arrows, hold to drive, release to stop).
- **Safety watchdog**: wheels stop if the tab is hidden or no heartbeat arrives for 0.45 s. Drive commands carry a
  sequence number, so a late "forward" on slow Wi-Fi never undoes a "stop".
- **Live camera** (MJPEG, ~15 fps) with face boxes and codes, wheel speeds and ToF distance.
- **Route map** from wheel odometry, **System** tab with battery, charging and CPU, three **energy profiles**.
- **Turkish / English** interface, dark theme, phone layout with a bottom tab bar.

## Quick start

### Run from a Linux laptop over Ethernet

```bash
git clone https://github.com/BARD48/Robotic_Human_Robot_interaction.git
cd Robotic_Human_Robot_interaction
./install.sh
```

Plug in the Ethernet cable and run:

```bash
duckie-teleop
```

Your browser opens **`http://192.168.77.2:8888`** (or whatever `BOT_IP` / `PORT` you configured). Over the robot's
Wi-Fi hotspot, open `http://<robot-ip>:8888` on the phone.

### Deploy code changes to the robot

```bash
bash tools/robot/deploy.sh                    # copy + restart the server (~10–20 s)
ROBOT_IP=<wifi ip> bash tools/robot/deploy.sh # over Wi-Fi
```

Deploy never touches the robot's settings (`hri.env`) or participant data (`/data/hri`).
Step-by-step setup on a new computer (Windows or Linux, connecting, deploying, tests, replaying real encounters):
**[docs/BASKA_BILGISAYARDA_CALISMA.md](docs/BASKA_BILGISAYARDA_CALISMA.md)** (Turkish).

### Prerequisites

- **Laptop**: Linux with `NetworkManager` (`nmcli`), `ssh`/`scp` and `python3` for the launcher; any OS for the web UI.
- **Duckiebot**: Duckietown OS (ROS Noetic / `daffy`) with the `ros` and `duckiebot-interface` containers and a
  static Ethernet IP (default `192.168.77.2`).

## Controls

| Input | Action |
|---|---|
| `W` / `↑` | Drive forward |
| `S` / `↓` | Drive reverse |
| `A` / `←` | Spin left (or curve left when held with `W`/`S`) |
| `D` / `→` | Spin right (or curve right when held with `W`/`S`) |
| `Space` | Immediate emergency stop |
| `+` / `-` or `E` / `Q` | Increase / decrease speed (`0.15`–`0.80`) |

The Drive tab has on-screen arrow buttons and a speed slider; the red **STOP** button is on every tab.

## CLI commands

- `duckie-teleop` (or `duckie-teleop start`): bring up Ethernet, start the teleop server and open the browser
- `duckie-teleop start --no-browser`: start without opening a browser tab
- `duckie-teleop status`: check the Ethernet IP, ping and web server health
- `duckie-teleop stop`: stop the teleop server and bring down `duckiebot-eth`
- `duckie-teleop stop --all`: also stop the `ros` and `duckiebot-interface` containers on the Duckiebot
- `duckie-teleop ssh`: open an SSH shell to the Duckiebot

## Configuration

`./install.sh` writes `~/.config/duckie-teleop/config.env`. See [`config.example.env`](config.example.env) for all
options (`BOT_IP`, `LOCAL_IP`, `BOT_USER`, `IFACE`, `PORT`). Mission settings (laps, distances, speeds) are edited in
the **Settings** tab and saved on the robot in `/data/hri/mission_config.json`.

The server detects the robot's ROS namespace from `VEHICLE_NAME` (falling back to the Duckiebot's hostname).

## Tests

Offline tests run on any computer with Python 3, no robot needed:

```bash
python tools/test_person_stop.py    # encounters: stop distance, yield / pass, experiment laps
python tools/test_route_turns.py    # route following and U-turns
python tools/test_yield_rules.py    # scoring and the good / bad label
python tools/replay_traces.py encounter_traces.jsonl  # replay recorded encounters against the current code
```

On the robot:

- `tools/run_selftest.sh host`: read-only checks (Jetson model, L4T, RAM, disk, containers, OpenCV).
- `tools/run_selftest.sh [camera tof encoders imu wheels leds button display face faceid] [--interactive] [--motion]`:
  sensor tests inside the container. `--motion` drives the motors: put the robot on a stand first.
  On the robot itself: `~/duckie_teleop/hri-test.sh`.

## Face detection and recognition

- `tools/fetch_models.sh`: download the face models into `models/` (res10 SSD fallback detector and the SFace
  recognizer). The YuNet detector converted for the robot's OpenCV 4.2 is already in the repository.
- `python tools/test_face_offline.py image.jpg` or `--webcam`: test face detection on the laptop.
- Threshold: cosine similarity `FACE_ID_THRESHOLD` (default 0.45). Calibrate with
  `python tools/test_face_id_offline.py --matrix a1.jpg a2.jpg b1.jpg ...`.
- Delete a participant with × in the **People** tab (withdrawal). Turn face ID off with `FACE_ID=0` in
  `~/duckie_teleop/hri.env`.

## Privacy

- Participant data stays on the robot in `/data/hri`: face embeddings (no images, no names), scores and encounter
  logs. It is **never** committed; `.gitignore` blocks the files and trace folders.
- Passwords and Wi-Fi keys are not in this repository.
- The questionnaire builder ([docs/deney/deney_formu_olustur.gs](docs/deney/deney_formu_olustur.gs)) creates the
  Google Form used after each phase; responses live in the form's own sheet, not here.

## Documentation

All in Turkish.

| Document | Contents |
|---|---|
| [BASKA_BILGISAYARDA_CALISMA.md](docs/BASKA_BILGISAYARDA_CALISMA.md) | Working from a new computer, step by step |
| [MISSION_PLANI.md](docs/MISSION_PLANI.md) | Mission and encounter design |
| [HRI_YOL_VERME_PLANI.md](docs/HRI_YOL_VERME_PLANI.md) | Yielding behaviour plan |
| [KURULUM_PLANI.md](docs/KURULUM_PLANI.md) | Installation plan and SD card |
| [OPTIMIZASYON_PLANI.md](docs/OPTIMIZASYON_PLANI.md) | RAM, boot and power optimisation |
| [UI_TASARIM_SISTEMI.md](docs/UI_TASARIM_SISTEMI.md) | Web UI design system |
| [proje-gecmisi/](docs/proje-gecmisi) | Project history, decisions, timeline and open items |

## Troubleshooting

### Ethernet shows `NO-CARRIER` / `Link detected: no` on Realtek laptops
Some laptops with Realtek RTL8168/8111 (`r8169`) Ethernet controllers get stuck in PCIe `D3cold` power-save mode
(`Unable to change power state from D3cold to D0, device inaccessible` in `journalctl -k`). To prevent this:

```bash
sudo cp troubleshooting/50-r8169-pm.rules /etc/udev/rules.d/
sudo reboot
```

### Camera image is blurry
Duckiebot IMX219 wide-angle cameras have a **manual-focus threaded lens**. Keep the web UI open, point the robot at
an object 0.5–1.5 m away, remove any protective film and gently twist the black lens ring until the image is sharp.

### No camera image on the phone
The camera is only shown on the Drive, Mission, People and Test tabs. After the server restarts, reload the page.

## License

[MIT](LICENSE)
