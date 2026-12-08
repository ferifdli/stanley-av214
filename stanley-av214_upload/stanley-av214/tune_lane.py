"""Setel ambang HSV stiker kuning di gambar BEV (jalankan lewat VNC).

python3 tune_lane.py                 # live kamera
python3 tune_lane.py --source rekaman.mp4
Geser trackbar sampai hanya stiker yang berwarna magenta. Tekan p untuk
mencetak nilai, lalu salin ke lane.hsv_low / hsv_high di config.yaml.
"""
import argparse

import cv2

from bev_calibrator import BEVCalibrator
from common import Camera, load_camera_calib, load_config, path
from lane_detector import LaneDetector


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source")
    args = ap.parse_args()
    cfg = load_config()
    K, D = load_camera_calib(cfg)
    bev = BEVCalibrator(cfg, K, D)
    bev.load(path(cfg["bev"]["file"]))
    lane = LaneDetector(cfg["lane"], bev)
    cam = Camera(cfg["camera"], source=args.source)

    win = "tune HSV"
    cv2.namedWindow(win)
    names = ["H_lo", "S_lo", "V_lo", "H_hi", "S_hi", "V_hi"]
    init = list(cfg["lane"]["hsv_low"]) + list(cfg["lane"]["hsv_high"])
    for n, v in zip(names, init):
        cv2.createTrackbar(n, win, int(v), 179 if n.startswith("H") else 255, lambda _: None)
    while True:
        frame = cam.read()
        if frame is None:
            break
        vals = [cv2.getTrackbarPos(n, win) for n in names]
        lane.set_hsv(vals[:3], vals[3:])
        res = lane.detect(bev.warp(frame))
        cv2.imshow(win, res.debug)
        cv2.imshow("mask", res.mask)
        k = cv2.waitKey(30) & 0xFF
        if k == ord("p"):
            print(f"  hsv_low:  {vals[:3]}\n  hsv_high: {vals[3:]}")
        if k == ord("q"):
            print(f"  hsv_low:  {vals[:3]}\n  hsv_high: {vals[3:]}")
            break
    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
