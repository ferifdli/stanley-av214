"""
Web Control — Autonomous Vehicle with Stanley Controller (Regu 214)

Server web kecil di Raspberry Pi: user cukup membuka browser (HP/laptop) untuk
melihat kamera live, memilih gain k & kecepatan, menekan MULAI / STOP, dan melihat hasil.
Tidak perlu instal paket tambahan (hanya library Python bawaan + modul proyek ini).

Jalankan manual (untuk uji):   python3 av_web.py            -> buka http://<IP-Pi>:8000
Mode uji tanpa motor:          python3 av_web.py --dry-run
Tanpa hardware (di laptop):    python av_web.py --mock   [--video runs/<run>/video.mp4]
Sebagai layanan otomatis:      lihat install_web.sh

Keamanan:
  * STOP di web, Ctrl+C, atau web ditutup  -> mobil berhenti.
  * Deadman: jika tidak ada browser yang membuka halaman > 2 detik saat mobil jalan -> berhenti.
  * Berhenti sendiri bila garis hilang > 1 detik (ujung lintasan) atau batas waktu tercapai.
"""
import argparse
import csv
import json
import math
import os
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np


def _load_project():
    """Modul proyek dimuat hanya saat memakai hardware (mode --mock tidak membutuhkannya)."""
    global CarBridge, BEVCalibrator, Camera, load_camera_calib, load_config, path
    global RateLimiter, speed_profile, stanley_steer, LaneDetector
    from actuator import CarBridge
    from bev_calibrator import BEVCalibrator
    from common import Camera, load_camera_calib, load_config, path
    from controllers import RateLimiter, speed_profile, stanley_steer
    from lane_detector import LaneDetector


def path(p):
    return p if os.path.isabs(p) else os.path.join(HERE, p)

HERE = os.path.dirname(os.path.abspath(__file__))
K_CHOICES = {"0.8": 0.8, "1.0": 1.0, "1.2": 1.2}
SPEED_CHOICES = {"pelan": 0.15, "normal": 0.20, "cepat": 0.5, "sangat_cepat": 2.0}
DUR_CHOICES = {"20": 20, "30": 30, "45": 45}


class Controller:
    """Satu thread yang memiliki kamera + Arduino; web hanya mengirim perintah."""

    def __init__(self, dry_run=False):
        self.cfg = load_config()
        c = self.cfg["controller"]
        self.c = c
        K, D = load_camera_calib(self.cfg)
        self.bev = BEVCalibrator(self.cfg, K, D)
        self.bev.load(path(self.cfg["bev"]["file"]))
        self.lane = LaneDetector(self.cfg["lane"], self.bev)
        self.cam = Camera(self.cfg["camera"])
        self.car = CarBridge(self.cfg, dry_run=dry_run)
        self.dry = dry_run
        self.fps = self.cfg["camera"].get("fps", 30)
        self.lock = threading.Lock()
        self.jpeg = None
        self.jpeg_id = 0
        self.last_client = 0.0
        self.quit = False
        # status untuk web
        self.state = "SIAP"          # SIAP / JALAN / MENGANALISIS / ERROR
        self.reason = ""
        self.has_lock = False
        self.last_lock_t = 0.0
        self.n_dashes = 0
        self.cte = 0.0
        self.he = 0.0
        self.steer = 0.0
        self.v = 0.0
        self.elapsed = 0.0
        self.k = c["k"]
        self.vmax = c["v_max_mps"]
        self.duration = 30
        self.result = None           # hasil run terakhir
        self.cmd = None              # "start"/"stop" dari web
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    # ---------------- perintah dari web ----------------
    def start(self, k, vmax, duration):
        with self.lock:
            if self.state in ("JALAN", "MENGANALISIS"):
                return False, "Mobil sedang berjalan / menganalisis"
            if time.time() - self.last_lock_t > 0.7:
                return False, "Garis belum terlihat kamera. Letakkan mobil tepat di atas garis kuning."
            self.k, self.vmax, self.duration = k, vmax, duration
            self.cmd = "start"
            return True, "Mulai"

    def stop(self, reason="Dihentikan dari web"):
        with self.lock:
            self.cmd = ("stop", reason)
        return True, "Berhenti"

    def status(self):
        self.last_client = time.time()
        return {
            "state": self.state, "reason": self.reason, "dry_run": self.dry,
            "has_lock": time.time() - self.last_lock_t < 0.7, "n_dashes": self.n_dashes,
            "cte_cm": round(self.cte * 100, 1), "he_deg": round(math.degrees(self.he), 1),
            "steer_deg": round(math.degrees(self.steer), 1), "v": round(self.v, 2),
            "elapsed": round(self.elapsed, 1), "k": self.k, "vmax": self.vmax, "duration": self.duration,
            "result": self.result,
        }

    # ---------------- loop kendali ----------------
    def _loop(self):
        cfg, c = self.cfg, self.c
        steer_rl = RateLimiter(math.radians(c["steer_rate_deg_s"]))
        armed = False
        t0 = 0.0
        lost = 0
        last_v = 0.0
        t_prev = time.time()
        log = logf = vw = None
        run_dir = None
        frame_i = 0
        while not self.quit:
            try:
                frame = self.cam.read()
                if frame is None:
                    time.sleep(0.05)
                    continue
                now = time.time()
                dt, t_prev = now - t_prev, now
                frame_i += 1
                warped = self.bev.warp(frame)
                res = self.lane.detect(warped, rho=c["blf"]["rho_m"], render=True)

                # ----- perintah dari web -----
                with self.lock:
                    cmd, self.cmd = self.cmd, None
                if cmd == "start" and not armed:
                    c["k"] = self.k
                    c["v_max_mps"] = self.vmax
                    run_name = time.strftime("%Y%m%d_%H%M%S") + f"_web_k{self.k}_v{self.vmax}"
                    run_dir = path(os.path.join(cfg["logging"]["dir"], run_name))
                    os.makedirs(run_dir, exist_ok=True)
                    import yaml
                    with open(os.path.join(run_dir, "config_used.yaml"), "w") as f:
                        yaml.safe_dump(cfg, f, sort_keys=False)
                    logf = open(os.path.join(run_dir, "log.csv"), "w", newline="")
                    log = csv.writer(logf)
                    log.writerow(["t", "dt", "armed", "has_lock", "n_dashes", "cte_m", "he_rad", "lat_rho_m",
                                  "delta_cmd_rad", "delta_sent_rad", "v_cmd_mps", "out_a", "out_b", "yolo_stop",
                                  "latency_ms", "odom_x", "odom_y", "odom_theta", "v_meas_mps"])
                    armed, t0, lost, last_v = True, now, 0, 0.0
                    self.lane.last_cte = None
                    self.state, self.reason, self.result = "JALAN", "", None
                end_reason = None
                if isinstance(cmd, tuple) and cmd[0] == "stop" and armed:
                    end_reason = cmd[1]

                # ----- hukum kendali (sama dengan stanley_field.py) -----
                lost = 0 if res.has_lock else lost + 1
                delta_cmd, v_cmd = 0.0, 0.0
                if res.has_lock:
                    v_cmd = speed_profile(res.cte, res.he, c)
                    delta_cmd = stanley_steer(res.cte, res.he, v_cmd, c["k"], c["k_soft"], c["heading_gain"])
                    last_v = v_cmd
                else:
                    delta_cmd, v_cmd = steer_rl.y, last_v
                delta_rl = steer_rl(delta_cmd, dt)

                if armed and end_reason is None:
                    self.elapsed = now - t0
                    if lost > max(cfg["lane"]["lost_frames_stop"], int(self.fps * 1.0)):
                        end_reason = "Garis habis / hilang — mobil berhenti otomatis"
                    elif self.elapsed > self.duration:
                        end_reason = f"Batas waktu {self.duration} detik tercapai"
                    elif now - self.last_client > 2.0:
                        end_reason = "Halaman web tertutup / koneksi putus — berhenti demi keamanan"

                go = armed and end_reason is None and lost < cfg["lane"]["lost_frames_stop"]
                if go:
                    out_a, out_b, delta_sent = self.car.command(delta_rl, v_cmd)
                else:
                    self.car.stop()
                    out_a, out_b, delta_sent = self.car.last[0], 0, delta_rl
                    v_cmd = 0.0

                if armed and log:
                    vm = self.car.meas_speed_mps()
                    log.writerow([round(now - t0, 4), round(dt, 4), 1, int(res.has_lock), res.n_dashes,
                                  round(res.cte, 4), round(res.he, 4), round(res.lookahead_lat, 4),
                                  round(delta_cmd, 4), round(delta_sent, 4), round(v_cmd, 3), out_a, out_b, 0,
                                  "", 0, 0, 0, round(vm, 3) if vm == vm else ""])

                # ----- status + gambar untuk web -----
                self.has_lock, self.n_dashes = res.has_lock, res.n_dashes
                if res.has_lock:
                    self.last_lock_t = now
                self.cte, self.he, self.steer, self.v = res.cte, res.he, delta_sent, v_cmd
                panel = self._panel(frame, res, delta_sent, go)
                if armed and cfg["logging"]["record_video"]:
                    if vw is None:
                        vw = cv2.VideoWriter(os.path.join(run_dir, "video.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                             self.fps, (panel.shape[1], panel.shape[0]))
                    vw.write(panel)
                if frame_i % 2 == 0:
                    ok, buf = cv2.imencode(".jpg", panel, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ok:
                        self.jpeg, self.jpeg_id = buf.tobytes(), self.jpeg_id + 1

                # ----- akhir run -----
                if armed and end_reason is not None:
                    armed = False
                    self.car.stop()
                    if logf:
                        logf.close()
                    if vw:
                        vw.release()
                    log = logf = vw = None
                    self.state, self.reason = "MENGANALISIS", end_reason
                    threading.Thread(target=self._analyze, args=(run_dir, end_reason), daemon=True).start()
            except Exception as e:  # jangan biarkan loop mati diam-diam
                traceback.print_exc()
                self.car.stop()
                self.state, self.reason = "ERROR", f"{type(e).__name__}: {e}"
                armed = False
                time.sleep(0.5)
        self.car.close()
        self.cam.release()

    def _panel(self, frame, res, delta, go):
        dbg = res.debug
        cx, cy = self.bev.cam_center
        cy = min(cy, self.bev.bev_h - 3)
        L = 80
        cv2.line(dbg, (int(cx), int(cy)), (int(cx - L * math.sin(delta)), int(cy - L * math.cos(delta))), (0, 0, 255), 3)
        h = frame.shape[0]
        w2 = int(dbg.shape[1] * h / dbg.shape[0])
        return np.hstack([frame, cv2.resize(dbg, (w2, h))])

    def _analyze(self, run_dir, reason):
        result = {"run": os.path.basename(run_dir), "reason": reason}
        try:
            import analyze_run as ar

            d = ar.load(run_dir)
            ar.plot(run_dir, d)
            mt = ar.metrics(d)
            result["metrics"] = {k: (float(v) if isinstance(v, (int, float, np.floating)) else v) for k, v in mt.items()}
            result["checks"] = [{"name": n, "ok": bool(ok)} for n, ok in ar.kak_check(mt)]
            result["plot"] = f"/runs/{os.path.basename(run_dir)}/plot.png"
        except Exception as e:
            result["error"] = f"Analisis gagal: {e}"
        self.result = result
        self.state = "SIAP"


class MockController:
    """Mode --mock: tanpa kamera/Arduino/kalibrasi. Untuk mengembangkan tampilan web di laptop mana pun."""

    def __init__(self, source=None):
        self.cfg = {"logging": {"dir": "runs"}}
        self.jpeg, self.jpeg_id = None, 0
        self.state, self.reason, self.result = "SIAP", "", None
        self.k, self.vmax, self.duration, self.t0 = 1.2, 0.2, 30, 0.0
        self.cap = cv2.VideoCapture(source) if source else None
        self.quit = False
        self.t = threading.Thread(target=self._gen, daemon=True)
        self.t.start()

    def _gen(self):
        i = 0
        while not self.quit:
            img = None
            if self.cap is not None:
                ok, img = self.cap.read()
                if not ok:
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
            if img is None:
                img = np.full((360, 940, 3), 70, np.uint8)
                x = 470 + int(60 * math.sin(i / 25))
                for y in range(-60, 360, 70):
                    yy = (y + i * 4) % 420 - 60
                    cv2.rectangle(img, (x - 8, yy), (x + 8, yy + 40), (0, 210, 240), -1)
                cv2.putText(img, "MODE MOCK (tanpa kamera)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            self.jpeg, self.jpeg_id = buf.tobytes(), self.jpeg_id + 1
            i += 1
            if self.state == "JALAN" and time.time() - self.t0 > min(self.duration, 8):
                self._finish("Garis habis / hilang — mobil berhenti otomatis")
            time.sleep(1 / 25)

    def _finish(self, reason):
        el = time.time() - self.t0
        self.state, self.reason = "SIAP", reason
        self.result = {"run": f"mock_{int(time.time())}", "reason": reason,
                       "metrics": {"durasi_s": el, "lock_%": 99.0, "cte_rms_cm": 4.0 / self.k, "cte_maks_cm": 14.0 / self.k,
                                   "steer_maks_deg": 17.0 * self.k, "osc_amp_deg_>1Hz": 0.3},
                       "checks": [{"name": "CTE RMS <= 5 cm", "ok": True}]}

    def status(self):
        el = time.time() - self.t0 if self.state == "JALAN" else 0.0
        return {"state": self.state, "reason": self.reason, "mock": True, "dry_run": True, "has_lock": True, "n_dashes": 7,
                "cte_cm": round(2 * math.sin(time.time()), 1), "he_deg": 1.0,
                "steer_deg": round(8 * math.sin(time.time() / 2), 1), "v": self.vmax if self.state == "JALAN" else 0.0,
                "elapsed": round(el, 1), "k": self.k, "vmax": self.vmax, "duration": self.duration, "result": self.result}

    def start(self, k, vmax, duration):
        if self.state != "SIAP":
            return False, "Mobil sedang berjalan"
        self.k, self.vmax, self.duration, self.t0 = k, vmax, duration, time.time()
        self.state, self.reason, self.result = "JALAN", "", None
        return True, "Mulai"

    def stop(self, reason="Dihentikan dari web"):
        if self.state == "JALAN":
            self._finish(reason)
        return True, "Berhenti"


CTRL = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "web", "index.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")
        if u.path.startswith("/static/"):
            name = os.path.basename(u.path)
            fp = os.path.join(HERE, "web", name)
            if os.path.exists(fp):
                ctype = {"png": "image/png", "jpg": "image/jpeg", "svg": "image/svg+xml"}.get(name.rsplit(".", 1)[-1], "application/octet-stream")
                with open(fp, "rb") as f:
                    return self._send(200, f.read(), ctype)
        if u.path == "/api/status":
            return self._send(200, CTRL.status())
        if u.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = -1
            try:
                while True:
                    if CTRL.jpeg_id != last and CTRL.jpeg:
                        last, jpg = CTRL.jpeg_id, CTRL.jpeg
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                         str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(1 / 15)
            except (BrokenPipeError, ConnectionResetError):
                return
        if u.path.startswith("/runs/") and u.path.endswith("plot.png"):
            p = os.path.normpath(os.path.join(path(CTRL.cfg["logging"]["dir"]), u.path[len("/runs/"):]))
            if p.startswith(path(CTRL.cfg["logging"]["dir"])) and os.path.exists(p):
                with open(p, "rb") as f:
                    return self._send(200, f.read(), "image/png")
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(n).decode() if n else ""
        try:
            data = json.loads(body) if body else {}
        except json.JSONDecodeError:
            data = {k: v[0] for k, v in parse_qs(body).items()}
        if u.path == "/api/start":
            k = K_CHOICES.get(str(data.get("k", "1.0")), 1.0)
            v = SPEED_CHOICES.get(str(data.get("speed", "normal")), 0.20)
            dur = DUR_CHOICES.get(str(data.get("duration", "30")), 30)
            ok, msg = CTRL.start(k, v, dur)
            return self._send(200 if ok else 409, {"ok": ok, "msg": msg})
        if u.path == "/api/stop":
            ok, msg = CTRL.stop()
            return self._send(200, {"ok": ok, "msg": msg})
        return self._send(404, {"error": "not found"})


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    global CTRL
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="tanpa motor (uji tampilan)")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--mock", action="store_true", help="tanpa hardware: untuk mengembangkan tampilan web di laptop")
    ap.add_argument("--video", help="(dengan --mock) putar file video sebagai pengganti kamera")
    args = ap.parse_args()
    os.chdir(HERE)
    if args.mock:
        CTRL = MockController(args.video)
    else:
        _load_project()
        CTRL = Controller(dry_run=args.dry_run)
    srv = Server(("0.0.0.0", args.port), Handler)
    if args.mock:
        import socket
        try:
            sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sk.connect(("8.8.8.8", 80)); ip = sk.getsockname()[0]; sk.close()
        except OSError:
            ip = "<IP-laptop>"
        print(f"Mode mock siap.  Laptop: http://localhost:{args.port}   HP (WiFi yang sama): http://{ip}:{args.port}")
    else:
        print(f"Web control siap: http://<IP-Pi>:{args.port}  (hotspot Pi: http://10.42.0.1:{args.port})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        CTRL.stop("Server dimatikan")
        time.sleep(0.3)
        CTRL.quit = True
        CTRL.t.join(timeout=2)
        srv.server_close()


if __name__ == "__main__":
    main()
