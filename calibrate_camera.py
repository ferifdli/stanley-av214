"""Langkah 4b — hitung matriks kamera K dan distorsi D dari foto papan catur.

python3 calibrate_camera.py
Hasil: calib/camera_calib.yaml dan calib/undistort_check.png
Target: RMS reprojection error < 0.5 px (bagus), < 1.0 px (masih bisa dipakai).
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np
import yaml

from common import load_config, path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default="calib/images")
    args = ap.parse_args()
    cfg = load_config()
    cb = cfg["checkerboard"]
    pattern = (cb["inner_cols"], cb["inner_rows"])
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * cb["square_m"]

    files = sorted(glob.glob(os.path.join(path(args.images), "*.png")) + glob.glob(os.path.join(path(args.images), "*.jpg")))
    obj_pts, img_pts, used = [], [], []
    size = None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    for f in files:
        img = cv2.imread(f)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        ok, c = cv2.findChessboardCorners(gray, pattern, None)
        if not ok:
            print("  lewati (tidak terdeteksi):", os.path.basename(f))
            continue
        c = cv2.cornerSubPix(gray, c, (11, 11), (-1, -1), crit)
        obj_pts.append(objp)
        img_pts.append(c)
        used.append(f)
    if len(used) < 10:
        raise SystemExit(f"Hanya {len(used)} gambar valid. Butuh minimal 10 (disarankan 20+).")

    want = (cfg["camera"]["width"], cfg["camera"]["height"])
    if size != want:
        raise SystemExit(f"Ukuran gambar {size} != resolusi config {want}")

    def calib(op, ip):
        rms, K, D, rv, tv = cv2.calibrateCamera(op, ip, size, None, None)
        errs = []
        for o, i, r, t in zip(op, ip, rv, tv):
            p, _ = cv2.projectPoints(o, r, t, K, D)
            errs.append(np.sqrt(np.mean(np.sum((p - i) ** 2, axis=2))))
        return rms, K, D, np.array(errs)

    rms, K, D, errs = calib(obj_pts, img_pts)
    # buang gambar outlier (error > 2x median) lalu ulangi
    keep = errs <= max(2 * np.median(errs), 0.3)
    if (~keep).any():
        for f, e in zip(used, errs):
            if e > max(2 * np.median(errs), 0.3):
                print(f"  buang outlier {os.path.basename(f)} (err {e:.2f}px)")
        obj_pts = [o for o, k in zip(obj_pts, keep) if k]
        img_pts = [i for i, k in zip(img_pts, keep) if k]
        rms, K, D, errs = calib(obj_pts, img_pts)

    print(f"\nGambar dipakai : {len(obj_pts)}")
    print(f"RMS reproj err : {rms:.3f} px  ({'BAGUS' if rms < 0.5 else 'cukup' if rms < 1.0 else 'BURUK - ulangi pengambilan foto'})")
    print("K =\n", np.array2string(K, precision=2))
    print("D =", np.array2string(D.ravel(), precision=4))
    hfov = 2 * np.degrees(np.arctan(size[0] / (2 * K[0, 0])))
    vfov = 2 * np.degrees(np.arctan(size[1] / (2 * K[1, 1])))
    print(f"FOV ~ {hfov:.1f} x {vfov:.1f} derajat")

    out = path(cfg["camera"]["calib_file"])
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        yaml.safe_dump({"width": size[0], "height": size[1], "K": K.tolist(), "D": D.ravel().tolist(),
                        "rms_px": float(rms), "n_images": len(obj_pts), "hfov_deg": float(hfov),
                        "created": time.strftime("%Y-%m-%d %H:%M:%S")}, f, sort_keys=False)
    print("Tersimpan:", out)

    img = cv2.imread(used[0])
    und = cv2.undistort(img, K, D)
    cv2.imwrite(path("calib/undistort_check.png"), np.hstack([img, und]))
    print("Cek visual: calib/undistort_check.png (kiri asli, kanan tanpa distorsi; garis lurus harus lurus)")


if __name__ == "__main__":
    main()
