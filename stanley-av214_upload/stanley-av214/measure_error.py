"""Validasi Error_Calculator (KAK: ey [m] dan psi_e [rad] dari kamera vs posisi aktual).

Letakkan mobil DIAM pada offset/sudut yang diukur dengan penggaris & busur, lalu:
  python3 measure_error.py
Masukkan nilai sebenarnya -> skrip merata-ratakan 30 frame dan mencatat ke calib/error_validation.csv.
Saran titik uji: ey = -10, -5, 0, +5, +10 cm (psi=0) dan psi = -10, +10 deg (ey=0).
Konvensi: ey + = garis di KIRI mobil (mobil di kanan garis); psi + = garis serong ke kiri.
"""
import csv
import math
import os

import cv2
import numpy as np

from bev_calibrator import BEVCalibrator
from common import Camera, load_camera_calib, load_config, path
from lane_detector import LaneDetector


def main():
    cfg = load_config()
    K, D = load_camera_calib(cfg)
    bev = BEVCalibrator(cfg, K, D)
    bev.load(path(cfg["bev"]["file"]))
    lane = LaneDetector(cfg["lane"], bev)
    cam = Camera(cfg["camera"])
    out = path("calib/error_validation.csv")
    new = not os.path.exists(out)
    f = open(out, "a", newline="")
    w = csv.writer(f)
    if new:
        w.writerow(["ey_true_cm", "psi_true_deg", "ey_cam_cm", "psi_cam_deg", "ey_std_cm", "err_ey_cm", "err_psi_deg"])
    try:
        while True:
            s = input("ey sebenarnya [cm] dan psi [deg], mis. '5 0' (q = selesai): ").strip()
            if s.lower() == "q":
                break
            ey_t, psi_t = (float(v) for v in s.split())
            eys, psis = [], []
            while len(eys) < 30:
                fr = cam.read()
                lane.last_cte = None
                r = lane.detect(bev.warp(fr), render=False)
                if r.has_lock:
                    eys.append(r.cte * 100)
                    psis.append(math.degrees(r.he))
            ey, ps, sd = np.mean(eys), np.mean(psis), np.std(eys)
            print(f"   kamera: ey {ey:+.2f} cm (std {sd:.2f}), psi {ps:+.2f} deg | error {ey-ey_t:+.2f} cm, {ps-psi_t:+.2f} deg")
            w.writerow([ey_t, psi_t, round(ey, 2), round(ps, 2), round(sd, 2), round(ey - ey_t, 2), round(ps - psi_t, 2)])
            f.flush()
    finally:
        f.close()
        cam.release()
        print("Tersimpan:", out)


if __name__ == "__main__":
    main()
