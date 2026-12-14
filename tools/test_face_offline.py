#!/usr/bin/env python3
"""Laptop-side face detector test (no robot, no ROS).

  python tools/test_face_offline.py image1.jpg [image2.jpg ...]   # detect on files
  python tools/test_face_offline.py --webcam                      # live laptop webcam, q to quit
"""

import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "server"))
from face_detection import FaceDetector  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("images", nargs="*")
    ap.add_argument("--webcam", action="store_true")
    ap.add_argument("--conf", type=float, default=0.5)
    args = ap.parse_args()
    det = FaceDetector(os.path.join(ROOT, "models"), args.conf)
    print(f"OpenCV {det.opencv_version}")

    for path in args.images:
        with open(path, "rb") as f:
            faces, dt = det.detect(f.read())
        print(f"{path}: {len(faces)} face(s), {dt*1000:.0f} ms  {faces}")

    if args.webcam:
        import cv2

        cap = cv2.VideoCapture(0)
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            jpeg = cv2.imencode(".jpg", frame)[1].tobytes()
            faces, dt = det.detect(jpeg)
            h, w = frame.shape[:2]
            for fc in faces:
                x, y = int(fc["x"] * w), int(fc["y"] * h)
                cv2.rectangle(frame, (x, y), (x + int(fc["w"] * w), y + int(fc["h"] * h)), (0, 255, 0), 2)
                cv2.putText(frame, f"{fc['conf']:.2f}", (x, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(frame, f"{dt*1000:.0f} ms", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            cv2.imshow("face test (q to quit)", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
