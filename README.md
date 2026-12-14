# Duckiebot Plug-and-Play Web Teleop

> **AID 466 HRI project — "This Time, I Will Wait".** Setting this project up on another computer (connecting to the robot,
> deploying, tests, replaying real encounters): **[docs/BASKA_BILGISAYARDA_CALISMA.md](docs/BASKA_BILGISAYARDA_CALISMA.md)** (Turkish).
> The robot stops for a person ahead, recognizes them, scores each encounter +1 (yielded) / 0 (did not yield) and, after
> 5 encounters, yields to "good" people (blue LED) and passes "bad" ones (red LED): [docs/MISSION_PLANI.md](docs/MISSION_PLANI.md).

Drive a Duckiebot over Ethernet from any browser using your keyboard, with a live camera feed, front ToF distance HUD, and a single-command Linux launcher.

## Features

- **Keyboard driving (`keydown` / `keyup`)**: Hold `W`/`A`/`S`/`D` or Arrow keys to drive (combine e.g. `W`+`A` for smooth curves); release to stop immediately.
- **Safety watchdog**: Automatically stops the wheels if you switch tabs/windows or if no heartbeat arrives for `0.45s`.
- **Ordered drive commands**: Each command carries a page id and a sequence number; the robot drops one that arrives after a newer one, so a late "forward" on a slow Wi-Fi never undoes a "stop". Drive commands and the status poll reuse one kept-alive connection; a stop is resent until the robot confirms it.
- **Live telemetry**: Streams the Duckiebot camera (`/stream`, MJPEG ~15 FPS), executed wheel velocities, and front Time-of-Flight (ToF) distance sensor.
- **Zero external dependencies**: Uses only Python 3 stdlib + the Duckiebot's existing `rospy` / `duckiebot-interface` container.
- **One-command launcher**: Automatically configures your laptop's Ethernet static IP (without disrupting Wi-Fi internet), starts ROS/wheel containers if needed, launches the web UI, and opens your browser.

## Prerequisites

- **Laptop**: Linux with `NetworkManager` (`nmcli`), `ssh`/`scp`, and `python3`.
- **Duckiebot**: Duckietown OS (ROS Noetic / `daffy`) with `ros` and `duckiebot-interface` Docker containers and a static Ethernet IP (default `192.168.77.2`).

## Quick Start

```bash
git clone <your-repo-url>
cd duckiebot-teleop
./install.sh
```

Then plug in the Ethernet cable and run:

```bash
duckie-teleop
```

Your browser will open **`http://192.168.77.2:8888`** (or whatever `BOT_IP` / `PORT` you configured).

## Controls

| Input | Action |
|---|---|
| `W` / `↑` | Drive forward |
| `S` / `↓` | Drive reverse |
| `A` / `←` | Spin left (or curve left when held with `W`/`S`) |
| `D` / `→` | Spin right (or curve right when held with `W`/`S`) |
| `Space` | Immediate emergency stop |
| `+` / `-` or `E` / `Q` | Increase / decrease speed (`0.15`–`0.80`) |

On-screen directional buttons, a speed slider, and a red **STOP** button are also included.

## CLI Commands

- `duckie-teleop` (or `duckie-teleop start`) — bring up Ethernet, start the teleop server, and open the browser
- `duckie-teleop start --no-browser` — start without auto-opening a browser tab
- `duckie-teleop status` — check Ethernet IP, ping, and web server health
- `duckie-teleop stop` — stop the teleop server and bring down `duckiebot-eth`
- `duckie-teleop stop --all` — also stop the `ros` and `duckiebot-interface` containers on the Duckiebot
- `duckie-teleop ssh` — open an SSH shell to the Duckiebot

## Configuration

`./install.sh` writes `~/.config/duckie-teleop/config.env`. See [`config.example.env`](config.example.env) for all options (`BOT_IP`, `LOCAL_IP`, `BOT_USER`, `IFACE`, `PORT`).

The teleop server automatically detects the robot's ROS namespace from `VEHICLE_NAME` (falling back to the Duckiebot's hostname).

## Self-tests, face detection and face recognition

- `tools/run_selftest.sh host` — read-only checks on the robot (Jetson model, L4T, RAM, disk, containers, OpenCV inside `duckiebot-interface`).
- `tools/run_selftest.sh [camera tof encoders imu wheels leds button display face faceid] [--interactive] [--motion]` — sensor tests run inside the container. `--motion` drives the motors: put the robot on a stand first. On the robot itself: `~/duckie_teleop/hri-test.sh`.
- `tools/fetch_models.sh` — download the face models into `models/`: res10 SSD detector and SFace recognizer.
- `python tools/test_face_offline.py image.jpg` or `--webcam` — test face detection on the laptop.
- `tools/deploy_to_robot.sh` — copy the current code and models to the robot over the Ethernet cable and restart the UI.

**One-shot face recognition (Face ID panel in the UI).** Type a participant code (e.g. `P07`), have that one person face the camera, press **Enroll**: one frame is enough. Recognized faces are labelled with their code in the camera view and in `/<vehicle>/face_detector/faces` (`id`, `sim`).
- Stored: only a 128-number SFace embedding per sample plus the code, in `/data/hri/face_gallery.json` on the robot. No images, no names (names are rejected).
- Delete a participant with × (withdrawal). Turn the feature off with `FACE_ID=0` in `~/duckie_teleop/hri.env`.
- Threshold: cosine similarity `FACE_ID_THRESHOLD` (default 0.45). Calibrate with `python tools/test_face_id_offline.py --matrix a1.jpg a2.jpg b1.jpg ...`.
- Faces are not landmark-aligned (OpenCV 4.2 on the robot). On public-domain test portraits, the same person scored 0.67–0.68 and different people at most 0.32. Check this with your own participants and room lighting before the study.

See [`docs/KURULUM_PLANI.md`](docs/KURULUM_PLANI.md) for the installation plan (Turkish).

## Troubleshooting

### Ethernet shows `NO-CARRIER` / `Link detected: no` on Realtek laptops
Some laptops with Realtek RTL8168/8111 (`r8169`) Ethernet controllers wedge in PCIe `D3cold` power-save mode (`Unable to change power state from D3cold to D0, device inaccessible` in `journalctl -k`). To prevent this permanently:

```bash
sudo cp troubleshooting/50-r8169-pm.rules /etc/udev/rules.d/
sudo reboot
```

### Camera image is blurry
Duckiebot IMX219 wide-angle CSI cameras use a **manual-focus threaded lens** (no autofocus). Keep the teleop web UI open, point the robot at an object ~0.5–1.5 m away, make sure no protective film is left on the lens, and gently twist the black lens ring until the image is sharp.

## License

[MIT](LICENSE)
