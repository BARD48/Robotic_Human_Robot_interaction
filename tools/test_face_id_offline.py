#!/usr/bin/env python3
"""Test / calibrate one-shot face recognition without the robot.

  python tools/test_face_id_offline.py --matrix a1.jpg a2.jpg b1.jpg ...
      cosine similarity of the largest face in every pair of photos. Name files <person><n>.jpg
      (obama1.jpg, obama2.jpg ...) and it also reports same-person vs different-person ranges and
      the threshold the robot uses.

  python tools/test_face_id_offline.py --enroll P01 ref.jpg probe1.jpg probe2.jpg
      one-shot: enroll the face in ref.jpg as P01 (temporary gallery), then try to recognize probes.

Needs opencv-python (or headless) + numpy and models/ (tools/fetch_models.sh). Nothing is saved.
"""

import argparse
import itertools
import os
import re
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "server")]

from face_detection import FaceDetector  # noqa: E402
from face_identity import DEFAULT_MARGIN, DEFAULT_THRESHOLD, FaceEmbedder, FaceGallery  # noqa: E402

import cv2  # noqa: E402
import numpy as np  # noqa: E402


def largest_face_embedding(det, emb, path):
    img = cv2.imread(path)
    if img is None:
        sys.exit(f"cannot read {path}")
    faces, _ = det.detect_image(img)
    if not faces:
        return None, "no face"
    vec = emb.embed(img, faces[0])
    return vec, f"{len(faces)} face(s), conf {faces[0]['conf']:.2f}" if vec is not None else "face too small"


def person_of(path):
    return re.sub(r"[\d_-]*$", "", os.path.splitext(os.path.basename(path))[0]).lower()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--matrix", action="store_true", help="pairwise similarities")
    g.add_argument("--enroll", metavar="CODE", help="enroll the first image as CODE, match the rest")
    ap.add_argument("images", nargs="+")
    ap.add_argument("--model-dir", default=os.path.join(HERE, "..", "models"))
    ap.add_argument("--threshold", type=float, default=DEFAULT_THRESHOLD)
    a = ap.parse_args()

    det = FaceDetector(a.model_dir)
    emb = FaceEmbedder(a.model_dir)
    vecs = {}
    for p in a.images:
        v, info = largest_face_embedding(det, emb, p)
        print(f"{os.path.basename(p):28s} {info}")
        if v is not None:
            vecs[p] = v

    if a.matrix:
        same, diff = [], []
        print(f"\n{'pair':45s} cosine  same?")
        for p, q in itertools.combinations(vecs, 2):
            s = float(np.dot(vecs[p], vecs[q]))
            is_same = person_of(p) == person_of(q)
            (same if is_same else diff).append(s)
            flag = "accept" if s >= a.threshold else "reject"
            print(f"{os.path.basename(p) + ' ~ ' + os.path.basename(q):45s} {s:6.3f}  {'same' if is_same else 'diff'} -> {flag}")
        print(f"\nthreshold {a.threshold:.2f} (margin {DEFAULT_MARGIN:.2f} applies between enrolled people)")
        if same:
            print(f"same person : min {min(same):.3f}  max {max(same):.3f}  ({sum(s < a.threshold for s in same)} of {len(same)} would be missed)")
        if diff:
            print(f"diff person : min {min(diff):.3f}  max {max(diff):.3f}  ({sum(s >= a.threshold for s in diff)} of {len(diff)} would be confused)")
        return

    ref = a.images[0]
    if ref not in vecs:
        sys.exit("no usable face in the enrollment image")
    with tempfile.TemporaryDirectory() as tmp:
        gal = FaceGallery(os.path.join(tmp, "g.json"), threshold=a.threshold)
        gal.enroll(a.enroll, vecs[ref])
        print(f"\nenrolled {a.enroll} from {os.path.basename(ref)} (1 sample)")
        for p in a.images[1:]:
            if p not in vecs:
                print(f"  {os.path.basename(p):28s} no usable face")
                continue
            code, best, _ = gal.match(vecs[p])
            print(f"  {os.path.basename(p):28s} -> {code or 'unknown':8s} (similarity {best:.3f})")


if __name__ == "__main__":
    main()
