#!/usr/bin/env python3
"""Benchmark the robot's face recognition on LFW (public dataset), the way the robot uses it.

  python tools/bench_face_id.py /path/to/lfw_funneled [--trials 300] [--pipelines yunet,res10]

Each trial enrolls 5 random people (gallery max 5) with 1 or 5 photos each, then shows
  - other photos of the enrolled people  -> correct / confused with someone else / rejected
  - photos of people who are NOT enrolled -> false accept (named as someone) or rejected
for a range of thresholds, using the same rule as FaceGallery.match (best >= threshold and
best - second >= margin). Pipelines: yunet = YuNet landmarks + SFace alignment (robot default),
res10 = res10 box + plain crop (old). Nothing is written; no image leaves the machine.
"""

import argparse
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "server")]

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from face_detection import FaceDetector  # noqa: E402
from face_identity import DEFAULT_MARGIN, FaceEmbedder, face_quality  # noqa: E402

THRESHOLDS = [0.25, 0.30, 0.35, 0.40, 0.45, 0.50]


def central_face(faces, cx=0.5, cy=0.5):
    """LFW: the labelled person is the face covering the photo centre (else the largest)."""
    for f in faces:
        if f["x"] <= cx <= f["x"] + f["w"] and f["y"] <= cy <= f["y"] + f["h"]:
            return f
    return faces[0] if faces else None


def embed_all(paths, det, emb, scale=1.0):
    out, t_det, t_emb = {}, [], []
    for p in paths:
        img = cv2.imread(p)
        if scale != 1.0:  # simulate faces further from the camera (LFW eye distance ~44 px)
            img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            img = cv2.copyMakeBorder(img, 0, max(0, 240 - img.shape[0]), 0, max(0, 320 - img.shape[1]),
                                     cv2.BORDER_CONSTANT)
        t0 = time.monotonic()
        faces, _ = det.detect_image(img)
        t_det.append(time.monotonic() - t0)
        h0, w0 = img.shape[:2]
        f = central_face(faces, min(0.5, 125 * scale / w0) if scale != 1.0 else 0.5,
                         min(0.5, 125 * scale / h0) if scale != 1.0 else 0.5)
        if f is None:
            continue
        t0 = time.monotonic()
        v = emb.embed(img, f)
        t_emb.append(time.monotonic() - t0)
        if v is not None:
            out[p] = (v, face_quality(img, f))
    return out, float(np.median(t_det)) * 1000, float(np.median(t_emb)) * 1000 if t_emb else 0.0


def match(gallery, vec, margin):
    """gallery: list of (code, [vecs]) -> (code, best, second) with FaceGallery.match's rule."""
    scores = sorted(((max(float(np.dot(s, vec)) for s in vs), c) for c, vs in gallery), reverse=True)
    best, code = scores[0]
    second = scores[1][0] if len(scores) > 1 else 0.0
    return code, best, second


def run_trials(vecs, people, unknown_pool, k, trials, margin, rng):
    stats = {t: [0, 0, 0, 0, 0] for t in THRESHOLDS}  # correct, confused, rejected, unk_fa, unk_total
    n_known = 0
    eligible = [p for p in people if sum(1 for x in people[p] if x in vecs) >= k + 1]
    for _ in range(trials):
        chosen = rng.sample(eligible, 5)
        gallery, probes = [], []
        for person in chosen:
            imgs = [x for x in people[person] if x in vecs]
            rng.shuffle(imgs)
            gallery.append((person, [vecs[x][0] for x in imgs[:k]]))
            probes += [(person, vecs[x][0]) for x in imgs[k:k + 4]]
        unknown = [x for x in rng.sample(unknown_pool, 20) if x in vecs]
        results = [(truth, match(gallery, v, margin)) for truth, v in probes]
        unk = [match(gallery, vecs[x][0], margin) for x in unknown]
        n_known += len(results)
        for t in THRESHOLDS:
            s = stats[t]
            for truth, (code, best, second) in results:
                if best >= t and best - second >= margin:
                    s[0 if code == truth else 1] += 1
                else:
                    s[2] += 1
            s[3] += sum(1 for code, best, second in unk if best >= t and best - second >= margin)
            s[4] += len(unk)
    return stats, n_known


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("lfw_dir")
    ap.add_argument("--model-dir", default=os.path.join(HERE, "..", "models"))
    ap.add_argument("--trials", type=int, default=300)
    ap.add_argument("--people", type=int, default=60, help="identities with >= 6 photos to use")
    ap.add_argument("--per-person", type=int, default=10)
    ap.add_argument("--unknown", type=int, default=400, help="photos of other people (impostors)")
    ap.add_argument("--pipelines", default="yunet,res10")
    ap.add_argument("--margin", type=float, default=DEFAULT_MARGIN)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--scale", type=float, default=1.0, help="shrink photos (smaller, further faces)")
    a = ap.parse_args()

    rng = random.Random(a.seed)
    names = sorted(n for n in os.listdir(a.lfw_dir) if os.path.isdir(os.path.join(a.lfw_dir, n)))
    files = {n: sorted(os.path.join(a.lfw_dir, n, f) for f in os.listdir(os.path.join(a.lfw_dir, n))) for n in names}
    many = [n for n in names if len(files[n]) >= 6]
    rng.shuffle(many)
    people = {n: files[n][:a.per_person] for n in many[:a.people]}
    others = [f for n in names if n not in people for f in files[n][:1]]
    unknown_pool = rng.sample(others, a.unknown)
    paths = [p for v in people.values() for p in v] + unknown_pool
    print(f"LFW: {len(people)} enrolled-candidate people ({sum(map(len, people.values()))} photos), "
          f"{len(unknown_pool)} impostor photos; {a.trials} trials x 5 enrolled; margin {a.margin}")

    emb = FaceEmbedder(a.model_dir)
    for pipe in a.pipelines.split(","):
        det = FaceDetector(a.model_dir, backend=pipe)
        rng_p = random.Random(a.seed)  # same trials for every pipeline
        vecs, ms_det, ms_emb = embed_all(paths, det, emb, a.scale)
        print(f"\n== {pipe}: face+embedding found in {len(vecs)}/{len(paths)} photos; "
              f"median detect {ms_det:.0f} ms, embed {ms_emb:.0f} ms (this machine)")
        if pipe == "yunet":
            q = [v[1] for v in vecs.values() if v[1]]
            print("   quality: eye_px median %.0f, |yaw| median %.2f, sharp median %.0f" % (
                np.median([x["eye_px"] for x in q]), np.median([abs(x["yaw"]) for x in q]),
                np.median([x["sharp"] for x in q])))
        for k in (1, 5):
            stats, n = run_trials(vecs, people, unknown_pool, k, a.trials, a.margin, random.Random(a.seed))
            print(f"   enroll {k} photo(s)/person, {n} known probes:")
            print("     thr   correct  confused  rejected | impostor accepted")
            for t in THRESHOLDS:
                c, w, r, fa, ut = stats[t]
                tot = c + w + r
                print(f"     {t:.2f}  {100*c/tot:6.1f}%  {100*w/tot:6.1f}%  {100*r/tot:6.1f}%  | {100*fa/max(1,ut):6.1f}%")
        del rng_p


if __name__ == "__main__":
    main()
