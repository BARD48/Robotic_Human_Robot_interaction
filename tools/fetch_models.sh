#!/usr/bin/env bash
# Download the face models into models/ and verify checksums:
#   res10 SSD face detector (~5 MB, fallback), YuNet face detector + landmarks (~0.3 MB, default)
#   and SFace face recognizer (~37 MB).
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/models"
mkdir -p "$DIR"
fetch() {  # url file sha256
  if [ -f "$DIR/$2" ] && echo "$3  $DIR/$2" | sha256sum -c --status; then
    echo "ok   $2"; return
  fi
  curl -fsSL -o "$DIR/$2" "$1"
  echo "$3  $DIR/$2" | sha256sum -c --status || { echo "checksum mismatch: $2" >&2; exit 1; }
  echo "got  $2"
}
fetch https://raw.githubusercontent.com/opencv/opencv/4.x/samples/dnn/face_detector/deploy.prototxt \
  deploy.prototxt dcd661dc48fc9de0a341db1f666a2164ea63a67265c7f779bc12d6b3f2fa67e9
fetch https://raw.githubusercontent.com/opencv/opencv_3rdparty/dnn_samples_face_detector_20180205_fp16/res10_300x300_ssd_iter_140000_fp16.caffemodel \
  res10_300x300_ssd_iter_140000_fp16.caffemodel 510ffd2471bd81e3fcc88a5beb4eae4fb445ccf8333ebc54e7302b83f4158a76
# SFace (opencv_zoo, Apache-2.0); loads with cv2.dnn.readNetFromONNX in OpenCV 4.2
fetch https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/face_recognition_sface/face_recognition_sface_2021dec.onnx   face_recognition_sface_2021dec.onnx 0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79
# YuNet 2022mar (opencv_zoo, MIT): its Slice nodes use the opset-10 form OpenCV 4.2 cannot read, so
# it is rewritten once by tools/onnx_legacy_slice.py (needs `pip install onnx`). The original is
# checksum-verified; the rewrite only moves the Slice values (verified against OpenCV's own
# FaceDetectorYN: identical boxes and landmarks).
fetch https://media.githubusercontent.com/media/opencv/opencv_zoo/c97242ce7f2a554e288b50eabd9f5df957e78801/models/face_detection_yunet/face_detection_yunet_2022mar.onnx \
  face_detection_yunet_2022mar.onnx 50ef07f702a31741ca46a4c0d947773b64143b9362780237bf0d427d6c79bab7
CV42="$DIR/face_detection_yunet_2022mar_cv42.onnx"
if [ ! -f "$CV42" ]; then
  python3 "$(dirname "${BASH_SOURCE[0]}")/onnx_legacy_slice.py" "$DIR/face_detection_yunet_2022mar.onnx" "$CV42" >/dev/null
  echo "made $(basename "$CV42")"
else
  echo "ok   $(basename "$CV42")"
fi
