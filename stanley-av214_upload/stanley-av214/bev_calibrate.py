"""Langkah 7 — kalibrasi Bird's Eye View dengan 4 AprilTag (ID 0-3).

Mobil diam, 4 tag diletakkan rata di lantai sesuai apriltag.layout di config.yaml.
  python3 bev_calibrate.py               # live (lewat VNC)  s=simpan  q=keluar
  python3 bev_calibrate.py --auto        # tanpa layar: simpan otomatis setelah 15 frame valid berturut-turut
  python3 bev_calibrate.py --image foto.png   # dari satu foto
Hasil: calib/bev.yaml + calib/bev_check.png
"""
import argparse

import cv2
import numpy as np

from bev_calibrator import BEVCalibrator
from common import Camera, TagDetector, draw_tags, load_camera_calib, load_config, path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", help="kalibrasi dari file gambar")
    ap.add_argument("--auto", action="store_true", help="tanpa GUI, simpan otomatis")
    args = ap.parse_args()

    cfg = load_config()
    K, D = load_camera_calib(cfg)
    bev = BEVCalibrator(cfg, K, D)
    det = TagDetector(cfg["apriltag"]["family"], cfg["apriltag"]["quad_decimate"])
    print("Detektor AprilTag:", det.impl)
    cam = Camera(cfg["camera"], source=args.image)
    gui = not args.auto and args.image is None
    streak = 0
    while True:
        frame = cam.read()
        if frame is None:
            break
        dets = det.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        ok, msg = bev.solve(dets)
        vis = draw_tags(frame.copy(), dets)
        cv2.putText(vis, msg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0) if ok else (0, 0, 255), 2)
        warped = bev.draw_grid(bev.warp(frame)) if bev.H is not None else None

        if args.image or args.auto:
            streak = streak + 1 if ok else 0
            print(msg)
            if ok and (args.image or streak >= 15):
                save(bev, cfg, vis, warped)
                break
            if args.image:
                break
            continue

        cv2.imshow("kamera", vis)
        if warped is not None:
            cv2.imshow("BEV (grid 10 cm, kotak hijau = posisi tag seharusnya)", warped)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("s"):
            if ok:
                save(bev, cfg, vis, warped)
            else:
                print("Belum valid:", msg)
    cam.release()
    if gui:
        cv2.destroyAllWindows()


def save(bev, cfg, vis, warped):
    out = path(cfg["bev"]["file"])
    bev.save(out)
    h = vis.shape[0]
    w2 = int(warped.shape[1] * h / warped.shape[0])
    cv2.imwrite(path("calib/bev_check.png"), np.hstack([vis, cv2.resize(warped, (w2, h))]))
    print(f"Tersimpan {out}  (RMS {bev.rms_mm:.1f} mm). Cek visual: calib/bev_check.png")


if __name__ == "__main__":
    main()
