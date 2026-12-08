"""Langkah 4a — ambil foto papan catur untuk kalibrasi kamera.

python3 capture_checkerboard.py
  SPACE = simpan frame (hanya jika papan terdeteksi)   q = selesai
Target: 20-30 foto, variasi posisi (tengah, keempat sudut, tepi),
kemiringan (+-30 derajat), dan jarak. Jalankan lewat desktop VNC.
"""
import argparse
import os
import time

import cv2

from common import Camera, load_config, path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="calib/images")
    args = ap.parse_args()
    cfg = load_config()
    cb = cfg["checkerboard"]
    pattern = (cb["inner_cols"], cb["inner_rows"])
    out = path(args.out)
    os.makedirs(out, exist_ok=True)
    cam = Camera(cfg["camera"])
    n = len([f for f in os.listdir(out) if f.endswith(".png")])
    print(f"Pola {pattern}, tersimpan {n} gambar. SPACE=simpan, q=keluar")
    while True:
        frame = cam.read()
        if frame is None:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_FAST_CHECK)
        vis = frame.copy()
        if found:
            cv2.drawChessboardCorners(vis, pattern, corners, found)
        cv2.putText(vis, f"tersimpan: {n}  {'TERDETEKSI' if found else 'tidak terdeteksi'}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if found else (0, 0, 255), 2)
        cv2.imshow("checkerboard", vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord(" ") and found:
            fn = os.path.join(out, f"cb_{time.strftime('%H%M%S')}_{n:03d}.png")
            cv2.imwrite(fn, frame)
            n += 1
            print("simpan", fn)
    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
