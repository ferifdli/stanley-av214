"""Langkah 3 — jalankan YOLO di Raspberry Pi (live kamera atau video).

python3 yolo_detect.py                         # model dari config (yolo.model)
python3 yolo_detect.py --model models/best.pt --source video.mp4
Menampilkan FPS. Di Pi 4 harapkan ~3-8 FPS (NCNN, imgsz 320); Pi 5 ~8-20 FPS.
"""
import argparse
import time

import cv2

from common import Camera, has_display, load_config, path
from yolo_utils import draw_dets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model")
    ap.add_argument("--source")
    ap.add_argument("--imgsz", type=int)
    args = ap.parse_args()
    cfg = load_config()
    y = cfg["yolo"]
    from ultralytics import YOLO

    model = YOLO(path(args.model or y["model"]), task="detect")
    imgsz = args.imgsz or y["imgsz"]
    cam = Camera(cfg["camera"], source=args.source)
    gui = has_display()
    fps = 0.0
    while True:
        f = cam.read()
        if f is None:
            break
        t0 = time.time()
        r = model.predict(f, imgsz=imgsz, conf=y["conf"], verbose=False)[0]
        fps = 0.9 * fps + 0.1 / max(time.time() - t0, 1e-3)
        dets = [(model.names[int(b.cls)], float(b.conf), b.xyxy[0].tolist()) for b in r.boxes]
        if gui:
            v = draw_dets(f.copy(), dets)
            cv2.putText(v, f"{fps:.1f} FPS", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.imshow("yolo", v)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        else:
            print(f"{fps:5.1f} FPS  " + ", ".join(f"{c}:{p:.2f}" for c, p, _ in dets))
    cam.release()


if __name__ == "__main__":
    main()
