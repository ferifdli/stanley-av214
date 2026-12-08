"""Pembungkus YOLO (Ultralytics) untuk dipakai di loop kendali tanpa memperlambatnya."""
import threading
import time


class YoloWatcher:
    """Jalankan inferensi di thread terpisah pada frame terbaru.
    .should_stop -> True bila objek kelas stop_classes cukup dekat (bbox tinggi)."""

    def __init__(self, ycfg):
        from ultralytics import YOLO

        self.c = ycfg
        self.model = YOLO(ycfg["model"], task="detect")
        self.names = self.model.names
        self.frame = None
        self.lock = threading.Lock()
        self.should_stop = False
        self.last_dets = []
        self.fps = 0.0
        self.running = True
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    def submit(self, frame):
        with self.lock:
            self.frame = frame

    def _loop(self):
        while self.running:
            with self.lock:
                f, self.frame = self.frame, None
            if f is None:
                time.sleep(0.005)
                continue
            t0 = time.time()
            r = self.model.predict(f, imgsz=self.c["imgsz"], conf=self.c["conf"], verbose=False)[0]
            dets, stop = [], False
            H = f.shape[0]
            for b in r.boxes:
                cls = self.names[int(b.cls)]
                x1, y1, x2, y2 = b.xyxy[0].tolist()
                dets.append((cls, float(b.conf), (x1, y1, x2, y2)))
                if cls in self.c["stop_classes"] and (y2 - y1) / H >= self.c["stop_min_box_h_frac"]:
                    stop = True
            self.last_dets, self.should_stop = dets, stop
            self.fps = 0.8 * self.fps + 0.2 / max(time.time() - t0, 1e-3)

    def close(self):
        self.running = False


def draw_dets(img, dets):
    import cv2

    for cls, conf, (x1, y1, x2, y2) in dets:
        cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), (0, 165, 255), 2)
        cv2.putText(img, f"{cls} {conf:.2f}", (int(x1), int(y1) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)
    return img
