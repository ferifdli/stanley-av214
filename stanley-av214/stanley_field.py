"""
Uji lapangan Stanley Controller — mobil nyata (Raspberry Pi + Arduino).
Port dari kode Webots: Driver/GPS/Keyboard Webots diganti kamera Pi,
serial Arduino, dan keyboard jendela OpenCV.

Contoh:
  python3 stanley_field.py --dry-run               # tanpa motor: cek CTE/HE & arah setir di layar
  python3 stanley_field.py                          # mode normal (lewat VNC)
  python3 stanley_field.py --headless --auto-start 5 --max-time 30
  python3 stanley_field.py --k 1.5 --vmax 0.25      # override gain untuk eksperimen

Tombol (jendela OpenCV aktif):  g = jalan   SPACE = berhenti   q = keluar
Ctrl+C di terminal selalu menghentikan mobil.
Log: runs/<waktu>_<controller>_k<k>/log.csv (+ video.mp4)
"""
import argparse
import csv
import math
import os
import signal
import time

import cv2
import numpy as np
import yaml

from actuator import CarBridge
from bev_calibrator import BEVCalibrator
from common import Camera, has_display, load_camera_calib, load_config, path
from controllers import RateLimiter, blf_steer, speed_profile, stanley_steer
from lane_detector import LaneDetector

STOP = False


def _sigint(*_):
    global STOP
    STOP = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="tanpa serial/motor")
    ap.add_argument("--source", help="file video / index kamera (override config)")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--auto-start", type=float, default=None, help="mulai jalan otomatis setelah N detik")
    ap.add_argument("--max-time", type=float, default=None, help="berhenti otomatis setelah N detik berjalan")
    ap.add_argument("--controller", choices=["stanley", "blf"])
    ap.add_argument("--k", type=float)
    ap.add_argument("--vmax", type=float)
    ap.add_argument("--udp", action="store_true", help="Stanley dihitung di Simulink via UDP (arsitektur KAK)")
    ap.add_argument("--tag", default="", help="label tambahan nama folder log")
    args = ap.parse_args()
    signal.signal(signal.SIGINT, _sigint)

    cfg = load_config()
    c = cfg["controller"]
    if args.controller:
        c["type"] = args.controller
    if args.k is not None:
        c["k"] = args.k
    if args.vmax is not None:
        c["v_max_mps"] = args.vmax
    if args.udp:
        c["source"] = "udp"
    veh = cfg["vehicle"]
    gui = not args.headless and has_display()

    K, D = load_camera_calib(cfg)
    bev = BEVCalibrator(cfg, K, D)
    bev.load(path(cfg["bev"]["file"]))
    lane = LaneDetector(cfg["lane"], bev)
    cam = Camera(cfg["camera"], source=args.source)
    car = CarBridge(cfg, dry_run=args.dry_run)
    steer_rl = RateLimiter(math.radians(c["steer_rate_deg_s"]))

    link = None
    if c.get("source") == "udp":
        from udp_link import UdpLink

        link = UdpLink(cfg["udp"])
        print(f"Mode UDP: kirim ke Simulink {cfg['udp']['simulink_ip']}:{cfg['udp']['simulink_port']}, terima di :{cfg['udp']['local_port']}")

    yolo = None
    if cfg["yolo"]["enable_in_controller"]:
        from yolo_utils import YoloWatcher

        ycfg = dict(cfg["yolo"], model=path(cfg["yolo"]["model"]))
        yolo = YoloWatcher(ycfg)

    run_name = time.strftime("%Y%m%d_%H%M%S") + f"_{'udp' if link else c['type']}_k{c['k']}_v{c['v_max_mps']}" + (f"_{args.tag}" if args.tag else "")
    run_dir = path(os.path.join(cfg["logging"]["dir"], run_name))
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, "config_used.yaml"), "w") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    logf = open(os.path.join(run_dir, "log.csv"), "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "dt", "armed", "has_lock", "n_dashes", "cte_m", "he_rad", "lat_rho_m",
                  "delta_cmd_rad", "delta_sent_rad", "v_cmd_mps", "out_a", "out_b", "yolo_stop",
                  "latency_ms", "odom_x", "odom_y", "odom_theta", "v_meas_mps"])
    vw = None

    armed = False
    start_at = time.time() + args.auto_start if args.auto_start is not None else None
    armed_t0 = None
    lost = 0
    last_v = 0.0
    ox = oy = oth = 0.0          # odometri bicycle model (dari perintah v & delta), untuk state x,y,theta
    t_prev = time.time()
    t_start = t_prev
    frame_i = 0
    print(f"Log -> {run_dir}\n{'DRY RUN (motor mati). ' if args.dry_run else ''}Tekan g untuk jalan, SPACE berhenti, q keluar.")

    try:
        while not STOP:
            frame = cam.read()
            if frame is None:
                break
            now = time.time()
            dt, t_prev = now - t_prev, now
            frame_i += 1

            warped = bev.warp(frame)
            res = lane.detect(warped, rho=c["blf"]["rho_m"], render=gui or cfg["logging"]["record_video"])

            if yolo and frame_i % cfg["yolo"]["every_n_frames"] == 0:
                yolo.submit(frame)
            yolo_stop = bool(yolo and yolo.should_stop)

            if start_at and not armed and now >= start_at:
                armed, armed_t0, start_at = True, now, None
                print("JALAN (auto-start)")
            if armed and args.max_time and now - armed_t0 > args.max_time:
                print("max-time tercapai")
                break

            lost = 0 if res.has_lock else lost + 1
            delta_cmd, v_cmd = 0.0, 0.0
            latency_ms = float("nan")
            udp_ok = True
            if link:
                link.send(now, res.cte, res.he, ox, oy, oth, res.has_lock)
                t_wait = time.time()
                while not link.poll() and time.time() - t_wait < 0.05:
                    time.sleep(0.001)
                udp_ok = link.alive()
                latency_ms = link.latency_ms
                delta_cmd, v_cmd = link.delta, link.v
            elif res.has_lock:
                v_ref = speed_profile(res.cte, res.he, c)
                if c["type"] == "stanley":
                    delta_cmd = stanley_steer(res.cte, res.he, v_ref, c["k"], c["k_soft"], c["heading_gain"])
                else:
                    b = c["blf"]
                    delta_cmd = blf_steer(res.lookahead_lat, res.he, v_ref, veh["wheelbase_m"], b["rho_m"], b["alpha_bar_deg"], b["kb"])
                v_cmd = v_ref
            go = armed and lost < cfg["lane"]["lost_frames_stop"] and not yolo_stop and udp_ok
            if res.has_lock:
                last_v = v_cmd
            else:
                delta_cmd = steer_rl.y          # tahan setir & kecepatan terakhir selama garis hilang sebentar
                v_cmd = last_v
            delta_rl = steer_rl(delta_cmd, dt)
            if go:
                out_a, out_b, delta_sent = car.command(delta_rl, v_cmd)
            else:
                car.stop()
                out_a, out_b, delta_sent = car.last[0], 0, delta_rl
                v_cmd = 0.0
            # odometri (model sepeda kinematik), origin = posisi saat program mulai
            oth += v_cmd / veh["wheelbase_m"] * math.tan(delta_sent) * dt
            ox += v_cmd * math.cos(oth) * dt
            oy += v_cmd * math.sin(oth) * dt

            log.writerow([round(now - t_start, 4), round(dt, 4), int(armed), int(res.has_lock), res.n_dashes,
                          round(res.cte, 4), round(res.he, 4), round(res.lookahead_lat, 4),
                          round(delta_cmd, 4), round(delta_sent, 4), round(v_cmd, 3), out_a, out_b, int(yolo_stop),
                          round(latency_ms, 1) if latency_ms == latency_ms else "", round(ox, 4), round(oy, 4), round(oth, 4),
                          round(car.meas_speed_mps(), 3) if car.meas_speed_mps() == car.meas_speed_mps() else ""])

            if res.debug is not None:
                dbg = res.debug
                cx, cy = bev.cam_center
                cy = min(cy, bev.bev_h - 3)
                L = 80
                ex, ey = int(cx - L * math.sin(delta_sent)), int(cy - L * math.cos(delta_sent))
                cv2.line(dbg, (int(cx), int(cy)), (ex, ey), (0, 0, 255), 3)
                state = "JALAN" if go else ("STOP-YOLO" if yolo_stop else ("UDP PUTUS" if not udp_ok else ("HILANG" if armed else "SIAP (g)")))
                if link:
                    cv2.putText(dbg, f"UDP {'OK' if udp_ok else 'PUTUS'} {latency_ms:.0f} ms", (5, 78),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0) if udp_ok else (0, 0, 255), 2)
                cv2.putText(dbg, f"steer {math.degrees(delta_sent):+.1f}deg v {v_cmd:.2f} {state}",
                            (5, bev.bev_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 2)
                raw = frame.copy()
                if yolo:
                    from yolo_utils import draw_dets

                    draw_dets(raw, yolo.last_dets)
                h = raw.shape[0]
                w2 = int(dbg.shape[1] * h / dbg.shape[0])
                panel = np.hstack([raw, cv2.resize(dbg, (w2, h))])
                if cfg["logging"]["record_video"]:
                    if vw is None:
                        vw = cv2.VideoWriter(os.path.join(run_dir, "video.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                             cfg["camera"]["fps"], (panel.shape[1], panel.shape[0]))
                    vw.write(panel)
                if gui:
                    cv2.imshow("Stanley field test", panel)
                    k = cv2.waitKey(1) & 0xFF
                    if k == ord("g"):
                        armed, armed_t0 = True, time.time()
                        lane.last_cte = None
                        print("JALAN")
                    elif k == ord(" "):
                        armed = False
                        print("BERHENTI")
                    elif k == ord("q"):
                        break
    finally:
        car.close()
        cam.release()
        logf.close()
        if vw:
            vw.release()
        if yolo:
            yolo.close()
        if link:
            link.close()
        if gui:
            cv2.destroyAllWindows()
        print(f"Selesai. Analisis: python3 analyze_run.py {run_dir}")


if __name__ == "__main__":
    main()
