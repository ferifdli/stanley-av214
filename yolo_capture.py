"""Langkah 2 — ambil data training YOLO dari kamera mobil.

python3 yolo_capture.py --interval 0.5            # simpan otomatis tiap 0.5 s
python3 yolo_capture.py --interval 0              # manual: SPACE = simpan
python3 yolo_capture.py --headless --interval 1 --max 300
Gambar -> dataset/raw/<sesi>/  (resolusi sama dengan kamera saat jalan)
"""
import argparse
import os
import time

import cv2

from common import Camera, has_display, load_config, path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--interval", type=float, default=0.5)
    ap.add_argument("--max", type=int, default=1000)
    ap.add_argument("--session", default=time.strftime("%Y%m%d_%H%M%S"))
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()
    cfg = load_config()
    out = path(os.path.join("dataset/raw", args.session))
    os.makedirs(out, exist_ok=True)
    cam = Camera(cfg["camera"])
    gui = not args.headless and has_display()
    n, last = 0, 0.0
    print(f"Simpan ke {out}. {'SPACE=simpan, ' if gui else ''}q/Ctrl+C=keluar")
    try:
        while n < args.max:
            f = cam.read()
            if f is None:
                break
            save = args.interval > 0 and time.time() - last >= args.interval
            if gui:
                v = f.copy()
                cv2.putText(v, f"{n} gambar", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.imshow("capture", v)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("q"):
                    break
                save |= k == ord(" ")
            if save:
                cv2.imwrite(os.path.join(out, f"{args.session}_{n:05d}.jpg"), f, [cv2.IMWRITE_JPEG_QUALITY, 95])
                n += 1
                last = time.time()
    except KeyboardInterrupt:
        pass
    cam.release()
    print(f"{n} gambar tersimpan di {out}")


if __name__ == "__main__":
    main()
