#!/usr/bin/env python3
"""Duckiebot sensor / subsystem self-test. Runs INSIDE the duckiebot-interface container.

Usage (normally via tools/run_selftest.sh from the laptop):
  python3 duckie_selftest.py [tests...] [--motion] [--interactive] [--model-dir DIR]

Tests: topics camera tof encoders imu wheels leds button display face faceid   (default: all)

Safety: the `wheels` test only drives the motors when --motion is given, and it is meant
to be run with the robot ON A STAND (wheels in the air). It always ends with a stop command.
Topic names are discovered at runtime from ROS, so they need not match daffy defaults exactly.
"""

import argparse
import os
import socket
import sys
import threading
import time

import rospy

VEH = os.environ.get("VEHICLE_NAME") or socket.gethostname()
RESULTS = []  # (name, status, detail)


def report(name, status, detail=""):
    RESULTS.append((name, status, detail))
    print(f"[{status:4}] {name:9} {detail}", flush=True)


def find_topic(suffixes, type_hint=None):
    """Return (topic, type) of the first published topic ending with one of suffixes."""
    topics = rospy.get_published_topics()
    for suffix in suffixes:
        for name, ttype in topics:
            if name.endswith(suffix) and (type_hint is None or ttype.endswith(type_hint)):
                return name, ttype
    if type_hint:
        for name, ttype in topics:
            if ttype.endswith(type_hint) and f"/{VEH}/" in name:
                return name, ttype
    return None, None


class Sampler:
    """Subscribe for `duration` seconds and collect messages."""

    def __init__(self, topic, msg_cls, duration, keep=200):
        self.msgs = []
        self.stamps = []
        self.lock = threading.Lock()
        self.keep = keep
        sub = rospy.Subscriber(topic, msg_cls, self._cb, queue_size=10, buff_size=2**22)
        time.sleep(duration)
        sub.unregister()

    def _cb(self, msg):
        with self.lock:
            self.stamps.append(time.monotonic())
            if len(self.msgs) < self.keep:
                self.msgs.append(msg)

    @property
    def rate(self):
        if len(self.stamps) < 2:
            return 0.0
        return (len(self.stamps) - 1) / (self.stamps[-1] - self.stamps[0])


# ---------------------------------------------------------------- tests

def test_topics(args):
    topics = sorted(rospy.get_published_topics())
    mine = [t for t in topics if f"/{VEH}/" in t[0]]
    report("topics", "PASS" if mine else "FAIL", f"{len(mine)} topics under /{VEH}/")
    if args.verbose:
        for name, ttype in mine:
            print(f"         {name}  [{ttype}]")


def test_camera(args):
    from sensor_msgs.msg import CompressedImage

    topic, _ = find_topic(["camera_node/image/compressed"], "CompressedImage")
    if not topic:
        return report("camera", "FAIL", "no CompressedImage topic")
    s = Sampler(topic, CompressedImage, 3.0, keep=1)
    if not s.msgs:
        return report("camera", "FAIL", f"{topic}: no frames in 3 s")
    size = len(s.msgs[0].data)
    res = ""
    try:
        import cv2
        import numpy as np

        img = cv2.imdecode(np.frombuffer(s.msgs[0].data, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            h, w = img.shape[:2]
            res = f", {w}x{h}, mean brightness {img.mean():.0f}/255"
            if img.mean() < 15:
                res += " (VERY DARK: lens cap or lighting?)"
    except Exception:
        pass
    status = "PASS" if s.rate >= 10 else "WARN"
    report("camera", status, f"{s.rate:.1f} Hz, {size/1024:.0f} KiB/frame{res}")


def test_tof(args):
    from sensor_msgs.msg import Range

    topic, _ = find_topic(["front_center_tof_driver_node/range", "tof_driver_node/range"], "Range")
    if not topic:
        return report("tof", "FAIL", "no Range topic")
    s = Sampler(topic, Range, 3.0)
    vals = [m.range for m in s.msgs if 0.0 < m.range < m.max_range + 0.01]
    if not s.msgs:
        return report("tof", "FAIL", f"{topic}: no data in 3 s")
    if not vals:
        return report("tof", "WARN", f"{s.rate:.1f} Hz but all readings out of range (nothing in front?)")
    vals.sort()
    med = vals[len(vals) // 2]
    spread = vals[-1] - vals[0]
    report("tof", "PASS", f"{s.rate:.1f} Hz, median {med*100:.1f} cm, spread {spread*100:.1f} cm "
           f"(range {s.msgs[0].min_range:.2f}-{s.msgs[0].max_range:.2f} m)")
    if args.interactive:
        input("         Put your hand ~10 cm in front of the ToF sensor and press Enter...")
        s2 = Sampler(topic, Range, 1.5)
        near = [m.range for m in s2.msgs if 0.0 < m.range < 5.0]
        ok = near and min(near) < 0.2
        report("tof-hand", "PASS" if ok else "FAIL",
               f"min {min(near)*100:.1f} cm" if near else "no valid readings")


def _encoder_topics():
    left, _ = find_topic(["left_wheel_encoder_node/tick"], "WheelEncoderStamped")
    right, _ = find_topic(["right_wheel_encoder_node/tick"], "WheelEncoderStamped")
    return left, right


def test_encoders(args):
    from duckietown_msgs.msg import WheelEncoderStamped

    left, right = _encoder_topics()
    if not (left and right):
        return report("encoders", "FAIL", f"topics missing (left={left}, right={right})")
    out = []
    ok = True
    for side, topic in (("L", left), ("R", right)):
        s = Sampler(topic, WheelEncoderStamped, 2.0, keep=1)
        if not s.msgs:
            ok = False
            out.append(f"{side}: no data")
        else:
            m = s.msgs[0]
            out.append(f"{side}: {s.rate:.0f} Hz, ticks={m.data}, res={m.resolution}")
    report("encoders", "PASS" if ok else "FAIL", "; ".join(out) +
           ("  (turn a wheel by hand during `wheels` test to see ticks change)" if ok else ""))


def test_imu(args):
    from sensor_msgs.msg import Imu

    topic, _ = find_topic(["imu_node/data", "imu/data"], "Imu")
    if not topic:
        return report("imu", "FAIL", "no Imu topic")
    s = Sampler(topic, Imu, 2.0)
    if not s.msgs:
        return report("imu", "FAIL", f"{topic}: no data")
    az = sum(m.linear_acceleration.z for m in s.msgs) / len(s.msgs)
    gz = max(abs(m.angular_velocity.z) for m in s.msgs)
    # At rest on a flat table |az| should be close to g.
    status = "PASS" if 8.0 < abs(az) < 11.6 else "WARN"
    report("imu", status, f"{s.rate:.0f} Hz, mean acc_z {az:.2f} m/s^2 (expect ~9.8 at rest), max |gyro_z| {gz:.3f} rad/s")


def test_wheels(args):
    if not args.motion:
        return report("wheels", "SKIP", "add --motion (robot on a stand, wheels in the air) to drive motors")
    from duckietown_msgs.msg import WheelEncoderStamped, WheelsCmdStamped

    cmd_topic = f"/{VEH}/wheels_driver_node/wheels_cmd"
    exec_topic, _ = find_topic(["wheels_driver_node/wheels_cmd_executed"], "WheelsCmdStamped")

    pub = rospy.Publisher(cmd_topic, WheelsCmdStamped, queue_size=1)
    time.sleep(1.0)  # let the publisher connect

    ticks = {}
    executed = []

    def enc_cb(side):
        def cb(msg):
            ticks.setdefault(side, []).append(msg.data)
        return cb

    left, right = _encoder_topics()
    subs = []
    if left and right:
        subs += [rospy.Subscriber(left, WheelEncoderStamped, enc_cb("L")),
                 rospy.Subscriber(right, WheelEncoderStamped, enc_cb("R"))]
    if exec_topic:
        subs.append(rospy.Subscriber(exec_topic, WheelsCmdStamped,
                                     lambda m: executed.append((m.vel_left, m.vel_right))))

    def drive(vl, vr, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = WheelsCmdStamped()
            msg.header.stamp = rospy.Time.now()
            msg.vel_left, msg.vel_right = vl, vr
            pub.publish(msg)
            time.sleep(0.1)

    phases = [("forward", 0.3, 0.3), ("reverse", -0.3, -0.3), ("spin-L", -0.25, 0.25)]
    try:
        for label, vl, vr in phases:
            ticks.clear()
            drive(vl, vr, 1.2)
            drive(0.0, 0.0, 0.4)
            dl = (ticks.get("L", [0])[-1] - ticks.get("L", [0])[0]) if ticks.get("L") else None
            dr = (ticks.get("R", [0])[-1] - ticks.get("R", [0])[0]) if ticks.get("R") else None
            if dl is None or dr is None:
                report(f"w-{label}", "WARN", "motors commanded; no encoder data to verify")
                continue
            # Encoder sign convention may differ per build: check that both moved and
            # that the left/right relation matches the command (same vs opposite direction).
            moved = abs(dl) > 5 and abs(dr) > 5
            same_dir = (dl > 0) == (dr > 0)
            expect_same = (vl > 0) == (vr > 0)
            ok = moved and same_dir == expect_same
            report(f"w-{label}", "PASS" if ok else "FAIL", f"ticks dL={dl}, dR={dr}")
    finally:
        for _ in range(5):
            drive(0.0, 0.0, 0.1)
        for s in subs:
            s.unregister()
    report("wheels", "PASS" if executed else "WARN",
           f"wheels_cmd_executed echoed {len(executed)} msgs" if executed else "no executed echo seen")


def test_leds(args):
    from std_msgs.msg import String

    try:
        from duckietown_msgs.srv import ChangePattern
    except Exception as exc:
        return report("leds", "FAIL", f"ChangePattern srv not importable: {exc}")
    srv_name = f"/{VEH}/led_emitter_node/set_pattern"
    try:
        rospy.wait_for_service(srv_name, timeout=4.0)
    except rospy.ROSException:
        return report("leds", "FAIL", f"service {srv_name} not available (is led_emitter_node running?)")
    call = rospy.ServiceProxy(srv_name, ChangePattern)
    seen = []
    try:
        for pattern in ("RED", "GREEN", "BLUE", "WHITE"):
            call(String(data=pattern))
            seen.append(pattern)
            time.sleep(0.8)
    except Exception as exc:
        report("leds", "FAIL", f"set_pattern failed after {seen}: {exc}")
        return
    finally:
        try:
            call(String(data="LIGHT_OFF"))
        except Exception:
            pass
    detail = "cycled " + "/".join(seen)
    if args.interactive:
        ans = input("         Did the LEDs show red, green, blue, white? [y/n] ").strip().lower()
        report("leds", "PASS" if ans.startswith("y") else "FAIL", detail + " (visually confirmed)" if ans.startswith("y") else detail)
    else:
        report("leds", "PASS", detail + " (service OK; use --interactive to confirm visually)")


def test_button(args):
    topic, ttype = find_topic(["button_driver_node/event"], "ButtonEvent")
    if not topic:
        return report("button", "SKIP", "no ButtonEvent topic (model may have no top button)")
    if not args.interactive:
        return report("button", "PASS", f"topic present: {topic} (use --interactive to press it)")
    from duckietown_msgs.msg import ButtonEvent

    print("         Press the top button briefly within 8 s (a LONG press may shut the robot down!)")
    s = Sampler(topic, ButtonEvent, 8.0)
    report("button", "PASS" if s.msgs else "FAIL", f"{len(s.msgs)} events")


def test_display(args):
    topic, ttype = find_topic(["display_driver_node/fragments", "display_driver_node/display"])
    nodes = []
    try:
        import rosnode

        nodes = [n for n in rosnode.get_node_names() if "display" in n]
    except Exception:
        pass
    if topic or nodes:
        report("display", "PASS", f"display interface present: {topic or nodes}")
    else:
        report("display", "SKIP", "no display node/topic found")


def test_face(args):
    from sensor_msgs.msg import CompressedImage

    here = os.path.dirname(os.path.abspath(__file__))
    sys.path[:0] = [here, os.path.join(here, "..", "server")]  # robot copy / repo layout
    try:
        from face_detection import FaceDetector
        det = FaceDetector(args.model_dir)
    except Exception as exc:
        return report("face", "FAIL", str(exc))
    topic, _ = find_topic(["camera_node/image/compressed"], "CompressedImage")
    if not topic:
        return report("face", "FAIL", "no camera topic")
    if args.interactive:
        input("         Stand ~1 m in front of the camera, face it, and press Enter...")
    s = Sampler(topic, CompressedImage, 4.0, keep=15)
    if not s.msgs:
        return report("face", "FAIL", "no frames")
    lat, hits, best = [], 0, 0.0
    for m in s.msgs:
        faces, dt = det.detect(bytes(m.data))
        lat.append(dt)
        if faces:
            hits += 1
            best = max(best, faces[0]["conf"])
    lat.sort()
    med = lat[len(lat) // 2]
    detail = (f"OpenCV {det.opencv_version}, median {med*1000:.0f} ms/frame (~{1/med:.1f} FPS max), "
              f"faces in {hits}/{len(s.msgs)} frames, best conf {best:.2f}")
    status = "PASS" if (hits > 0 or not args.interactive) else "FAIL"
    report("face", status, detail)


def test_faceid(args):
    """One-shot recognition: model loads, embeddings are sane, gallery is writable. Never edits the gallery."""
    import numpy as np
    from sensor_msgs.msg import CompressedImage

    here = os.path.dirname(os.path.abspath(__file__))
    sys.path[:0] = [here, os.path.join(here, "..", "server")]
    try:
        from face_detection import FaceDetector
        from face_identity import EMBED_DIM, FaceEmbedder, FaceGallery, default_gallery_path
        det = FaceDetector(args.model_dir)
        emb = FaceEmbedder(args.model_dir)
    except Exception as exc:
        return report("faceid", "FAIL", str(exc))
    probe = np.random.RandomState(0).randint(0, 255, (200, 200, 3)).astype(np.uint8)
    vec = emb.embed(probe, {"x": 0.0, "y": 0.0, "w": 1.0, "h": 1.0})
    if vec is None or vec.shape != (EMBED_DIM,) or abs(float(np.linalg.norm(vec)) - 1.0) > 1e-3:
        return report("faceid", "FAIL", f"bad embedding: {None if vec is None else vec.shape}")
    path = os.environ.get("FACE_GALLERY") or default_gallery_path(here)
    gdir = os.path.dirname(path)
    try:
        os.makedirs(gdir, exist_ok=True)
        probe_file = os.path.join(gdir, ".selftest_write")
        open(probe_file, "w").close()
        os.remove(probe_file)
        writable = True
    except OSError:
        writable = False
    try:
        gallery = FaceGallery(path)
        people = len(gallery.listing())
    except Exception as exc:
        return report("faceid", "FAIL", f"gallery unreadable ({path}): {exc}")
    detail = f"gallery {path}: {people} participant(s)" + ("" if writable else ", NOT writable")
    topic, _ = find_topic(["camera_node/image/compressed"], "CompressedImage")
    if topic:
        if args.interactive:
            input("         Stand ~1 m in front of the camera, face it, and press Enter...")
        s = Sampler(topic, CompressedImage, 3.0, keep=8)
        lat, ids = [], set()
        for m in s.msgs:
            img = det.decode(bytes(m.data))
            faces, _ = det.detect_image(img) if img is not None else ([], 0)
            if faces:
                t0 = time.monotonic()
                v = emb.embed(img, faces[0])
                lat.append(time.monotonic() - t0)
                if v is not None:
                    ids.add(gallery.match(v)[0] or "unknown")
        if lat:
            lat.sort()
            detail += f", embedding {lat[len(lat) // 2] * 1000:.0f} ms/face, seen: {sorted(ids)}"
        else:
            detail += ", no face in view (embedding timing skipped)"
    report("faceid", "PASS" if writable else "WARN", detail)


TESTS = {
    "topics": test_topics, "camera": test_camera, "tof": test_tof, "encoders": test_encoders,
    "imu": test_imu, "wheels": test_wheels, "leds": test_leds, "button": test_button,
    "display": test_display, "face": test_face, "faceid": test_faceid,
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tests", nargs="*", help="tests to run (default: all): " + " ".join(TESTS))
    ap.add_argument("--motion", action="store_true", help="allow the wheels test to drive motors")
    ap.add_argument("--interactive", action="store_true", help="ask for hand/button/visual checks")
    ap.add_argument("--model-dir", default=os.environ.get("FACE_MODEL_DIR", "/tmp/duckie_teleop/models"))
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    unknown = [t for t in args.tests if t not in TESTS]
    if unknown:
        ap.error(f"unknown test(s): {unknown}; choose from {list(TESTS)}")

    rospy.init_node("duckie_selftest", anonymous=True, disable_signals=True)
    print(f"Duckiebot self-test  vehicle={VEH}  python={sys.version.split()[0]}", flush=True)
    for name in (args.tests or list(TESTS)):
        try:
            TESTS[name](args)
        except Exception as exc:
            report(name, "FAIL", f"exception: {exc!r}")

    counts = {}
    for _, st, _ in RESULTS:
        counts[st] = counts.get(st, 0) + 1
    print("\nSummary: " + ", ".join(f"{k}={v}" for k, v in sorted(counts.items())), flush=True)
    sys.exit(1 if counts.get("FAIL") else 0)


if __name__ == "__main__":
    main()
