"""
BEVCalibrator untuk kamera nyata (pengganti bev_calibrator.py versi Webots).

Ide dasarnya:
  * 4 AprilTag (ID 0..3) diletakkan rata di lantai pada posisi yang DIUKUR
    di frame kendaraan (X maju, Y kiri, origin = tengah poros depan).
  * Sudut tag dideteksi, distorsi lensa dihilangkan (pakai hasil kalibrasi
    kamera), lalu dihitung homografi gambar -> bidang lantai (metrik).
  * Hasilnya disimpan (bev.yaml) dan dipakai ulang selama kamera tidak
    bergeser, jadi tag TIDAK perlu terlihat saat mobil berjalan.

Gambar BEV: lebar 2*y_half_width*ppm, tinggi (x_max-x_min)*ppm.
  u = cx - Y*ppm   (kanan gambar = kanan mobil)
  v = cy - X*ppm   (atas gambar = depan mobil)
  (cx, cy) = cam_center = posisi titik referensi pada gambar BEV.
"""
import itertools
import time

import cv2
import numpy as np
import yaml


class BEVCalibrator:
    def __init__(self, cfg, K, D):
        self.K, self.D = K, D
        self.img_w, self.img_h = cfg["camera"]["width"], cfg["camera"]["height"]
        b = cfg["bev"]
        self.ppm = float(b["ppm"])
        self.x_min, self.x_max = float(b["x_min_m"]), float(b["x_max_m"])
        self.y_half = float(b["y_half_width_m"])
        self.bev_w = int(round(2 * self.y_half * self.ppm))
        self.bev_h = int(round((self.x_max - self.x_min) * self.ppm))
        self.cam_center = (self.bev_w / 2.0, self.bev_h + self.x_min * self.ppm)
        self.layout = cfg["apriltag"]["layout"]
        self.tag_size = float(cfg["apriltag"]["tag_size_m"])
        self.max_rms_mm = float(cfg["apriltag"].get("max_rms_mm", 8.0))
        self.H = None          # homografi: piksel gambar TANPA distorsi -> piksel BEV
        self.rms_mm = None
        self.max_err_mm = None
        self.map1 = self.map2 = None

    # ----- konversi koordinat -------------------------------------------
    def world_to_bev(self, X, Y):
        cx, cy = self.cam_center
        return cx - np.asarray(Y) * self.ppm, cy - np.asarray(X) * self.ppm

    def bev_to_world(self, u, v):
        cx, cy = self.cam_center
        return (cy - np.asarray(v)) / self.ppm, (cx - np.asarray(u)) / self.ppm

    def _undistort(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.undistortPoints(pts, self.K, self.D, P=self.K).reshape(-1, 2)

    # ----- kalibrasi ------------------------------------------------------
    def solve(self, detections):
        """detections: list objek dengan .tag_id dan .corners (4x2, gambar asli).
        Return (ok, pesan)."""
        dets = {d.tag_id: d for d in detections if d.tag_id in self.layout}
        missing = sorted(set(self.layout) - set(dets))
        if missing:
            return False, f"Tag belum terlihat: {missing}"

        ids = sorted(self.layout)
        img_c = np.array([self._undistort(dets[i].corners).mean(axis=0) for i in ids])
        bev_c = np.array([self.world_to_bev(*self.layout[i]) for i in ids], dtype=np.float64)
        H0, _ = cv2.findHomography(img_c, bev_c, 0)
        if H0 is None:
            return False, "Homografi awal gagal (tag segaris?)"

        # Cocokkan tiap sudut terdeteksi dengan sudut teoretis tanpa peduli orientasi tag
        s = self.tag_size / 2.0 * self.ppm
        src, dst = list(img_c), list(bev_c)
        for i in ids:
            und = self._undistort(dets[i].corners)
            proj = cv2.perspectiveTransform(und.reshape(-1, 1, 2), H0).reshape(-1, 2)
            cu, cv_ = self.world_to_bev(*self.layout[i])
            ideal = np.array([[cu - s, cv_ - s], [cu + s, cv_ - s], [cu + s, cv_ + s], [cu - s, cv_ + s]])
            best, best_cost = None, 1e18
            for perm in itertools.permutations(range(4)):
                cost = np.sum((proj - ideal[list(perm)]) ** 2)
                if cost < best_cost:
                    best, best_cost = perm, cost
            src.extend(und)
            dst.extend(ideal[list(best)])
        src, dst = np.array(src), np.array(dst)
        H, _ = cv2.findHomography(src, dst, 0)
        if H is None:
            return False, "Homografi gagal"

        err_px = np.linalg.norm(cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2) - dst, axis=1)
        self.rms_mm = float(np.sqrt(np.mean(err_px ** 2)) / self.ppm * 1000)
        self.max_err_mm = float(err_px.max() / self.ppm * 1000)
        self.H = H
        self._build_maps()
        if self.rms_mm > self.max_rms_mm:
            return False, f"Residu terlalu besar: RMS {self.rms_mm:.1f} mm (maks {self.max_rms_mm})"
        return True, f"OK  RMS {self.rms_mm:.1f} mm, maks {self.max_err_mm:.1f} mm"

    def _build_maps(self):
        """Peta remap tunggal: piksel BEV -> piksel gambar asli (undistort + homografi sekaligus)."""
        u, v = np.meshgrid(np.arange(self.bev_w, dtype=np.float64), np.arange(self.bev_h, dtype=np.float64))
        pts = np.stack([u.ravel(), v.ravel(), np.ones(u.size)], axis=0)
        und = np.linalg.inv(self.H) @ pts
        w = und[2]
        valid = w > 1e-9
        und_xy = und[:2] / np.where(valid, w, 1.0)
        m = 0.15  # toleransi di luar bingkai sebelum dianggap tidak valid
        valid &= (und_xy[0] > -m * self.img_w) & (und_xy[0] < (1 + m) * self.img_w)
        valid &= (und_xy[1] > -m * self.img_h) & (und_xy[1] < (1 + m) * self.img_h)
        Kinv = np.linalg.inv(self.K)
        rays = Kinv @ np.vstack([und_xy, np.ones(u.size)])
        img, _ = cv2.projectPoints(rays.T.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.D)
        img = img.reshape(-1, 2)
        img[~valid] = -1
        mx = img[:, 0].reshape(self.bev_h, self.bev_w).astype(np.float32)
        my = img[:, 1].reshape(self.bev_h, self.bev_w).astype(np.float32)
        self.map1, self.map2 = cv2.convertMaps(mx, my, cv2.CV_16SC2)

    # ----- pemakaian --------------------------------------------------------
    def warp(self, frame):
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    def process(self, frame, detections):
        """Antarmuka mirip versi Webots: (warped, M, cam_center, ppm, is_valid)."""
        ok, _ = self.solve(detections)
        warped = self.warp(frame) if self.H is not None else None
        return warped, self.H, self.cam_center, self.ppm, ok

    def draw_grid(self, bev, step_m=0.10):
        out = bev.copy()
        for X in np.arange(0, self.x_max + 1e-9, step_m):
            _, v = self.world_to_bev(X, 0)
            cv2.line(out, (0, int(v)), (self.bev_w, int(v)), (80, 80, 80), 1)
            cv2.putText(out, f"{X:.1f}", (2, int(v) - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 200, 255), 1)
        for Y in np.arange(-self.y_half, self.y_half + 1e-9, step_m):
            u, _ = self.world_to_bev(0, Y)
            cv2.line(out, (int(u), 0), (int(u), self.bev_h), (80, 80, 80), 1)
        s = self.tag_size / 2
        for i, (X, Y) in self.layout.items():
            u0, v0 = self.world_to_bev(X + s, Y + s)
            u1, v1 = self.world_to_bev(X - s, Y - s)
            cv2.rectangle(out, (int(u0), int(v0)), (int(u1), int(v1)), (0, 255, 0), 1)
        return out

    # ----- simpan / muat ------------------------------------------------
    def save(self, p):
        data = {
            "H": self.H.tolist(), "ppm": self.ppm, "cam_center": list(self.cam_center),
            "bev_w": self.bev_w, "bev_h": self.bev_h, "x_min_m": self.x_min, "x_max_m": self.x_max,
            "y_half_width_m": self.y_half, "img_w": self.img_w, "img_h": self.img_h,
            "rms_mm": self.rms_mm, "max_err_mm": self.max_err_mm,
            "layout": {int(k): list(v) for k, v in self.layout.items()}, "tag_size_m": self.tag_size,
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        with open(p, "w") as f:
            yaml.safe_dump(data, f, sort_keys=False)

    def load(self, p):
        with open(p) as f:
            d = yaml.safe_load(f)
        if (d["img_w"], d["img_h"]) != (self.img_w, self.img_h):
            raise ValueError("bev.yaml dibuat di resolusi lain. Kalibrasi BEV ulang.")
        if abs(d["ppm"] - self.ppm) > 1e-6 or d["bev_w"] != self.bev_w or d["bev_h"] != self.bev_h:
            raise ValueError("Parameter bev di config berubah sejak kalibrasi. Kalibrasi BEV ulang.")
        self.H = np.array(d["H"], dtype=np.float64)
        self.rms_mm = d.get("rms_mm")
        self._build_maps()
        return d
