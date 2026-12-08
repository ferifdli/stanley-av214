"""
Deteksi garis tengah putus-putus (stiker kuning) pada gambar BEV.

Perbedaan penting dari versi Webots:
  * Webots: jalan gelap + marka putih  -> threshold grayscale terang.
  * Lab   : infraboard PUTIH + stiker KUNING -> grayscale tidak bisa
            membedakan (putih justru lebih terang). Dipakai masker HSV kuning.
  * Filter luas/aspek dalam satuan METER, bukan piksel, sehingga tidak
    perlu disetel ulang bila ppm berubah.
  * Jika hanya 1 stiker terlihat, arah garis diambil dari sumbu panjang
    stiker itu (versi Webots butuh >= 2 titik).

Keluaran (frame kendaraan, origin = titik referensi / poros depan):
  cte : jarak lateral garis dari mobil [m], + = garis di KIRI mobil
  he  : sudut garis relatif arah hadap mobil [rad], + = garis berbelok ke kiri
"""
import math

import cv2
import numpy as np


class LaneResult:
    def __init__(self):
        self.has_lock = False
        self.cte = 0.0
        self.he = 0.0
        self.n_dashes = 0
        self.lookahead_lat = 0.0   # offset lateral garis pada jarak rho (dipakai BLF)
        self.debug = None
        self.mask = None


class LaneDetector:
    def __init__(self, lane_cfg, bev):
        self.c = lane_cfg
        self.bev = bev
        self.ppm = bev.ppm
        self.low = np.array(lane_cfg["hsv_low"], dtype=np.uint8)
        self.high = np.array(lane_cfg["hsv_high"], dtype=np.uint8)
        k = max(3, int(0.015 * self.ppm) | 1)          # ~1.5 cm: menutup lubang teks/garis hitam di stiker
        self.k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        self.k_open = np.ones((3, 3), np.uint8)
        self.dash_area = lane_cfg["dash_length_m"] * lane_cfg["dash_width_m"]
        self.last_cte = None
        self.yolo = None
        if lane_cfg.get("detector", "hsv") == "yolo":
            from ultralytics import YOLO
            from common import path

            self.yolo = YOLO(path(lane_cfg["yolo_model"]), task="detect")

    def _yolo_dashes(self, bev_img):
        """Deteksi stiker dengan YOLO (cara kode pembimbing): pusat bbox = titik jalur."""
        r = self.yolo.predict(bev_img, imgsz=self.c.get("yolo_imgsz", 320), conf=self.c.get("yolo_conf", 0.25),
                              iou=0.3, agnostic_nms=True, verbose=False)[0]
        out = []
        for b in r.boxes:
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            cnt = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], np.int32).reshape(-1, 1, 2)
            out.append((self._to_vehicle((x1 + x2) / 2, (y1 + y2) / 2), None, cnt))
        return out

    def set_hsv(self, low, high):
        self.low, self.high = np.array(low, np.uint8), np.array(high, np.uint8)

    def _to_vehicle(self, u, v):
        X, Y = self.bev.bev_to_world(u, v)
        return np.array([float(X), float(Y)])

    def detect(self, bev_img, rho=0.4, render=True):
        r = LaneResult()
        if self.yolo is not None:
            r.mask = np.zeros(bev_img.shape[:2], np.uint8)
            return self._finish(r, bev_img, self._yolo_dashes(bev_img), rho, render)
        hsv = cv2.cvtColor(bev_img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.low, self.high)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.k_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k_close)
        r.mask = mask
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

        dashes = []  # (centroid_vehicle, axis_unit_vehicle, contour)
        for cnt in contours:
            area_m2 = cv2.contourArea(cnt) / self.ppm ** 2
            if not (self.c["min_area_ratio"] * self.dash_area <= area_m2 <= self.c["max_area_ratio"] * self.dash_area):
                continue
            (_, _), (w, h), _ = cv2.minAreaRect(cnt)
            if min(w, h) < 1 or max(w, h) / min(w, h) < self.c["min_aspect"]:
                continue
            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            cu, cv_ = M["m10"] / M["m00"], M["m01"] / M["m00"]
            vx, vy, _, _ = cv2.fitLine(cnt, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
            p = self._to_vehicle(cu, cv_)
            d = self._to_vehicle(cu + vx, cv_ + vy) - p
            d /= np.linalg.norm(d) + 1e-12
            if d[0] < 0:
                d = -d                       # arahkan sumbu ke depan
            dashes.append((p, d, cnt))
        return self._finish(r, bev_img, dashes, rho, render)

    def _finish(self, r, bev_img, dashes, rho, render):
        mask = r.mask
        direction = None
        dashes.sort(key=lambda t: t[0][0])   # urut dari yang paling dekat (X kecil)
        r.n_dashes = len(dashes)

        if dashes and (dashes[0][1] is not None or len(dashes) >= 2):
            p1, d1, _ = dashes[0]
            direction = d1
            if len(dashes) >= 2:
                p2 = dashes[1][0]
                dd = p2 - p1
                if np.linalg.norm(dd) > 1e-6:
                    dd /= np.linalg.norm(dd)
                    # pakai garis antar-pusat hanya jika konsisten dengan sumbu stiker (< 35 derajat)
                    if d1 is None:
                        direction = dd if dd[0] > 0 else -dd   # YOLO: arah dari 2 pusat terdekat
                    elif dd[0] > 0 and abs(math.atan2(dd[0] * d1[1] - dd[1] * d1[0], dd @ d1)) < math.radians(35):
                        direction = dd
        if direction is not None:
            p1 = dashes[0][0]
            he = math.atan2(direction[1], direction[0])
            cte = p1[1] * direction[0] - p1[0] * direction[1] - self.c["lane_offset_m"]
            # offset lateral garis pada jarak rho di depan (untuk BLF)
            if abs(direction[0]) > 1e-6:
                t = (rho - p1[0]) / direction[0]
                r.lookahead_lat = float(p1[1] + t * direction[1] - self.c["lane_offset_m"])

            if self.last_cte is not None and abs(cte - self.last_cte) > self.c["max_jump_m"]:
                r.has_lock = False
                self.last_cte = None          # izinkan re-akuisisi pada frame berikutnya
            else:
                r.has_lock = True
                r.cte, r.he = float(cte), float(he)
                self.last_cte = cte

        if render:
            dbg = bev_img.copy()
            overlay = np.zeros_like(dbg)
            overlay[mask > 0] = (255, 0, 255)
            dbg = cv2.addWeighted(dbg, 1.0, overlay, 0.4, 0)
            for i, (p, d, cnt) in enumerate(dashes):
                cv2.drawContours(dbg, [cnt], -1, (0, 255, 0) if i < 2 else (0, 128, 0), 2)
            cx, cy = self.bev.cam_center
            cyi = int(min(cy, self.bev.bev_h - 3))
            cv2.circle(dbg, (int(cx), cyi), 6, (255, 0, 0), -1)
            if r.has_lock and direction is not None:
                p1, _, _ = dashes[0]
                a = p1 - direction * p1[0]               # titik garis pada X=0
                b = p1 + direction * 2.0
                ua, va = self.bev.world_to_bev(*a)
                ub, vb = self.bev.world_to_bev(*b)
                cv2.line(dbg, (int(ua), int(va)), (int(ub), int(vb)), (0, 255, 255), 2)
            col = (0, 255, 0) if r.has_lock else (0, 0, 255)
            cv2.putText(dbg, f"CTE {r.cte*100:+.1f} cm", (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
            cv2.putText(dbg, f"HE  {math.degrees(r.he):+.1f} deg", (5, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
            cv2.putText(dbg, f"dash {r.n_dashes}", (5, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
            r.debug = dbg
        return r
