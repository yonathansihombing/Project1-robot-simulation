#!/usr/bin/env python3
"""MODE UJI TERPISAH (bukan bagian simulasi Gazebo): deteksi kotak biru/hijau pada gambar statis atau webcam fisik.

    python3 scripts/test_detection_static.py foto.png            # gambar statis
    python3 scripts/test_detection_static.py --webcam 0          # webcam fisik (tekan q untuk keluar)
Parameter HSV sama dengan config/params.yaml (camera_detector). Butuh opencv-python/python3-opencv.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "project1_sim"))
import cv2  # noqa: E402

from project1_sim.core.detection import DetectionParams, DetectionTracker, annotate, detect_boxes  # noqa: E402


def report(bgr, tracker, params):
    d = detect_boxes(bgr, params)
    conf = tracker.update(d)
    for c in ("blue", "green"):
        for b in d[c]:
            print(f"{c.upper():5s} area={b.area:7.0f} pusat=({b.cx:.0f},{b.cy:.0f}) cx_norm={b.cx_norm:+.2f} valid={conf[c]}")
    print("LED biru akan:", "MENYALA" if conf["blue"] else "MATI")
    return annotate(bgr, d, conf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", nargs="?")
    ap.add_argument("--webcam", type=int, default=None)
    ap.add_argument("--confirm-frames", type=int, default=1)
    a = ap.parse_args()
    params, tracker = DetectionParams(), DetectionTracker(a.confirm_frames)
    if a.webcam is not None:
        cap = cv2.VideoCapture(a.webcam)
        while cap.isOpened():
            ok, frame = cap.read()
            if not ok:
                break
            cv2.imshow("deteksi (q=keluar)", report(frame, tracker, params))
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        return
    if not a.image:
        ap.error("beri path gambar atau --webcam N")
    img = cv2.imread(a.image)
    if img is None:
        sys.exit(f"gagal membaca {a.image}")
    out = report(img, tracker, params)
    cv2.imwrite("deteksi_hasil.png", out)
    print("hasil anotasi: deteksi_hasil.png")


if __name__ == "__main__":
    main()
