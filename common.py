"""Utilitas bersama: konfigurasi, kamera, kalibrasi kamera, detektor AprilTag."""
import os
import time

import cv2
import numpy as np
import yaml

ROOT = os.path.dirname(os.path.abspath(__file__))


def path(p):
    """Path relatif terhadap folder proyek."""
    return p if os.path.isabs(p) else os.path.join(ROOT, p)


def load_config(cfg_path="config.yaml"):
    with open(path(cfg_path)) as f:
        cfg = yaml.safe_load(f)
    cfg["apriltag"]["layout"] = {int(k): v for k, v in cfg["apriltag"]["layout"].items()}
    return cfg


# ---------------------------------------------------------------------------
# Kamera
# ---------------------------------------------------------------------------
class Camera:
    """Picamera2 (Raspberry Pi CSI) atau OpenCV (kamera USB / file video / gambar).

    read() -> frame BGR uint8, atau None jika habis.
    """

    def __init__(self, cam_cfg, source=None):
        self.w, self.h = cam_cfg["width"], cam_cfg["height"]
        backend = cam_cfg["backend"] if source is None else "opencv"
        self.backend = backend
        self.still = None
        if backend == "picamera2":
            from picamera2 import Picamera2
            from libcamera import Transform

            self.picam = Picamera2()
            tf = Transform(hflip=int(cam_cfg.get("hflip", False)), vflip=int(cam_cfg.get("vflip", False)))
            # "RGB888" di Picamera2 menghasilkan array dengan urutan BGR -> langsung cocok untuk OpenCV
            extra = {}
            if cam_cfg.get("raw_size"):
                extra["raw"] = {"size": tuple(cam_cfg["raw_size"])}   # mode sensor full-FOV
            conf = self.picam.create_video_configuration(
                main={"size": (self.w, self.h), "format": "RGB888"},
                transform=tf, **extra,
                controls={"FrameRate": cam_cfg.get("fps", 30)},
                buffer_count=4,
            )
            self.picam.configure(conf)
            self.picam.start()
            lp = cam_cfg.get("lens_position")
            if lp is not None:
                from libcamera import controls

                self.picam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": float(lp)})
            time.sleep(1.0)  # beri waktu auto-exposure stabil
        else:
            src = cam_cfg.get("device", 0) if source is None else source
            if isinstance(src, str) and src.isdigit():
                src = int(src)
            if isinstance(src, str) and src.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")):
                self.still = cv2.imread(src)
                if self.still is None:
                    raise FileNotFoundError(src)
                return
            self.cap = cv2.VideoCapture(src)
            if isinstance(src, int):
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
                self.cap.set(cv2.CAP_PROP_FPS, cam_cfg.get("fps", 30))
            if not self.cap.isOpened():
                raise RuntimeError(f"Tidak bisa membuka sumber video: {src}")

    def read(self):
        if self.still is not None:
            return self.still.copy()
        if self.backend == "picamera2":
            return self.picam.capture_array("main")
        ok, frame = self.cap.read()
        return frame if ok else None

    def release(self):
        if self.backend == "picamera2":
            self.picam.stop()
        elif self.still is None:
            self.cap.release()


# ---------------------------------------------------------------------------
# Kalibrasi kamera (intrinsik)
# ---------------------------------------------------------------------------
def load_camera_calib(cfg):
    p = path(cfg["camera"]["calib_file"])
    if not os.path.exists(p):
        raise FileNotFoundError(f"{p} belum ada. Jalankan calibrate_camera.py dulu.")
    with open(p) as f:
        c = yaml.safe_load(f)
    K = np.array(c["K"], dtype=np.float64)
    D = np.array(c["D"], dtype=np.float64).reshape(-1, 1)
    size = (int(c["width"]), int(c["height"]))
    want = (cfg["camera"]["width"], cfg["camera"]["height"])
    if size != want:
        raise ValueError(f"Kalibrasi dibuat di {size}, tapi config meminta {want}. Kalibrasi ulang.")
    return K, D


# ---------------------------------------------------------------------------
# Detektor AprilTag: pupil_apriltags bila ada, fallback ke cv2.aruco
# ---------------------------------------------------------------------------
class TagDetection:
    def __init__(self, tag_id, corners):
        self.tag_id = int(tag_id)
        self.corners = np.asarray(corners, dtype=np.float64).reshape(4, 2)
        self.center = self.corners.mean(axis=0)


class TagDetector:
    def __init__(self, family="tag36h11", quad_decimate=1.0):
        try:
            from pupil_apriltags import Detector

            self.impl = "pupil_apriltags"
            self.det = Detector(families=family, nthreads=4, quad_decimate=quad_decimate, refine_edges=1)
        except ImportError:
            self.impl = "cv2.aruco"
            d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            p = cv2.aruco.DetectorParameters()
            p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
            self.det = cv2.aruco.ArucoDetector(d, p)

    def detect(self, gray):
        if self.impl == "pupil_apriltags":
            res = self.det.detect(gray)
            return [TagDetection(r.tag_id, r.corners) for r in res]
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None:
            return []
        return [TagDetection(i, c) for i, c in zip(ids.flatten(), corners)]


def draw_tags(img, dets, color=(0, 0, 255)):
    for d in dets:
        pts = d.corners.astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, color, 2)
        c = tuple(int(v) for v in d.center)
        cv2.putText(img, str(d.tag_id), c, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    return img


def has_display():
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
