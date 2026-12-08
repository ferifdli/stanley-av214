"""Uji sintetis tanpa hardware: render lantai (4 tag + stiker kuning) lewat model
kamera berdistorsi, lalu cek BEV & CTE/HE terhadap nilai sebenarnya.

python3 tests/synthetic_test.py [path/ke/apriltag-imgs/tag36h11]
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bev_calibrator import BEVCalibrator  # noqa: E402
from common import TagDetector, load_config  # noqa: E402
from lane_detector import LaneDetector  # noqa: E402

TAG_DIR = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/apriltag-imgs/tag36h11")
W, H = 640, 480
K = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])
D = np.array([-0.28, 0.09, 0.0, 0.0, -0.01]).reshape(-1, 1)
CAM_POS = np.array([0.08, 0.0, 0.26])     # kamera di atas & sedikit depan poros depan
PITCH = math.radians(38)                  # menunduk
GPPM = 2000                               # resolusi tekstur lantai (px/m)
GX0, GX1, GY = -0.2, 1.8, 1.0             # X dari -0.2..1.8 m, Y dari -1..1 m


def cam_rot(yaw_err=0.0):
    z = np.array([math.cos(PITCH), 0, -math.sin(PITCH)])
    x = np.array([0, -1.0, 0])
    y = np.cross(z, x)
    R = np.vstack([x, y, z])
    cy, sy = math.cos(yaw_err), math.sin(yaw_err)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return R @ Rz.T


def g2px(X, Y):
    return (GY - Y) * GPPM, (GX1 - X) * GPPM   # (col, row)


def make_ground(cfg, e0, he0, rot_tag1=True):
    gw, gh = int(2 * GY * GPPM), int((GX1 - GX0) * GPPM)
    rng = np.random.default_rng(0)
    g = np.full((gh, gw, 3), 228, np.uint8)
    g = cv2.add(g, rng.integers(0, 12, g.shape, dtype=np.uint8))
    # garis-garis corrugated infraboard
    for r in range(0, gh, 8):
        cv2.line(g, (0, r), (gw, r), (215, 215, 215), 1)
    s_black = cfg["apriltag"]["tag_size_m"]
    full = s_black * 10 / 8
    for tid, (X, Y) in cfg["apriltag"]["layout"].items():
        t = cv2.imread(os.path.join(TAG_DIR, f"tag36_11_{tid:05d}.png"))
        n = int(round(full * GPPM))
        t = cv2.resize(t, (n, n), interpolation=cv2.INTER_NEAREST)
        if rot_tag1 and tid == 1:
            t = cv2.rotate(t, cv2.ROTATE_90_CLOCKWISE)   # uji: orientasi tag bebas
        c, r = g2px(X, Y)
        r0, c0 = int(round(r - n / 2)), int(round(c - n / 2))
        g[r0:r0 + n, c0:c0 + n] = t
    # stiker kuning putus-putus sepanjang garis
    d = np.array([math.cos(he0), math.sin(he0)])
    nrm = np.array([-d[1], d[0]])
    p0 = np.array([0.0, e0])
    L, Wd, gap = cfg["lane"]["dash_length_m"], cfg["lane"]["dash_width_m"], 0.22
    s = -0.15
    while s < 2.0:
        a, b = p0 + d * s, p0 + d * (s + L)
        corners = [a + nrm * Wd / 2, b + nrm * Wd / 2, b - nrm * Wd / 2, a - nrm * Wd / 2]
        poly = np.array([g2px(*q) for q in corners], np.int32)
        cv2.fillPoly(g, [poly], (0, 0, 0))
        inner = [a + nrm * (Wd / 2 - 0.003) + d * 0.003, b + nrm * (Wd / 2 - 0.003) - d * 0.003,
                 b - nrm * (Wd / 2 - 0.003) - d * 0.003, a - nrm * (Wd / 2 - 0.003) + d * 0.003]
        cv2.fillPoly(g, [np.array([g2px(*q) for q in inner], np.int32)], (0, 215, 255))
        for k in range(8):   # "huruf" hitam di tengah stiker
            q = a + d * (0.03 + k * 0.018)
            c1, r1 = g2px(*(q - nrm * 0.004))
            c2, r2 = g2px(*(q + nrm * 0.004 + d * 0.010))
            cv2.rectangle(g, (int(c1), int(r1)), (int(c2), int(r2)), (20, 20, 20), -1)
        s += L + gap
    return g


def render(ground, yaw_err=0.0):
    R = cam_rot(yaw_err)
    u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    rays_c = np.hstack([n, np.ones((len(n), 1))])
    rays_v = rays_c @ R            # R^T * d  (baris)
    t = -CAM_POS[2] / np.where(rays_v[:, 2] < -1e-6, rays_v[:, 2], np.nan)
    X = CAM_POS[0] + t * rays_v[:, 0]
    Y = CAM_POS[1] + t * rays_v[:, 1]
    c, r = g2px(X, Y)
    mx = np.nan_to_num(c, nan=-1).reshape(H, W).astype(np.float32)
    my = np.nan_to_num(r, nan=-1).reshape(H, W).astype(np.float32)
    img = cv2.remap(ground, mx, my, cv2.INTER_AREA if False else cv2.INTER_LINEAR, borderValue=(90, 90, 90))
    img = cv2.GaussianBlur(img, (3, 3), 0.7)
    noise = np.random.default_rng(1).normal(0, 3, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


def main():
    cfg = load_config()
    cfg["camera"]["width"], cfg["camera"]["height"] = W, H   # uji sintetis memakai kamera virtual 640x480
    det = TagDetector(cfg["apriltag"]["family"], 1.0)
    print("detektor:", det.impl)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
    os.makedirs(out, exist_ok=True)

    # 1) Kalibrasi BEV
    g = make_ground(cfg, e0=0.05, he0=math.radians(4))
    img = render(g)
    dets = det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    print("tag terdeteksi:", sorted(d.tag_id for d in dets))
    bev = BEVCalibrator(cfg, K, D)
    ok, msg = bev.solve(dets)
    print("BEV:", msg)
    assert ok, msg

    # cek akurasi metrik BEV: proyeksikan titik dunia ke gambar, lalu ke BEV
    R = cam_rot()
    errs = []
    for X in np.linspace(0.25, 0.85, 7):
        for Y in np.linspace(-0.3, 0.3, 7):
            pc = R @ (np.array([X, Y, 0]) - CAM_POS)
            ip, _ = cv2.projectPoints(pc.reshape(1, 1, 3), np.zeros(3), np.zeros(3), K, D)
            ip = ip.reshape(2)
            if not (0 <= ip[0] < W and 0 <= ip[1] < H):
                continue
            und = cv2.undistortPoints(ip.reshape(1, 1, 2), K, D, P=K)
            bp = cv2.perspectiveTransform(und, bev.H).reshape(2)
            Xe, Ye = bev.bev_to_world(*bp)
            errs.append(math.hypot(Xe - X, Ye - Y))
    errs = np.array(errs) * 1000
    print(f"Error posisi BEV pada {len(errs)} titik uji: rata2 {errs.mean():.2f} mm, maks {errs.max():.2f} mm")
    assert errs.max() < 5

    warped = bev.warp(img)
    cv2.imwrite(os.path.join(out, "synthetic_camera.png"), img)
    cv2.imwrite(os.path.join(out, "synthetic_bev.png"), bev.draw_grid(warped))

    # 2) Deteksi lajur pada beberapa kasus
    lane = LaneDetector(cfg["lane"], bev)
    cases = [(0.0, 0.0), (0.05, 4.0), (-0.08, -6.0), (0.12, 10.0), (-0.03, 15.0)]
    worst_c = worst_h = 0
    for e0, hd in cases:
        lane.last_cte = None
        im = render(make_ground(cfg, e0, math.radians(hd)))
        r = lane.detect(bev.warp(im))
        true_cte = e0 * math.cos(math.radians(hd))
        ec, eh = abs(r.cte - true_cte) * 1000, abs(math.degrees(r.he) - hd)
        worst_c, worst_h = max(worst_c, ec), max(worst_h, eh)
        print(f"  true cte {true_cte*100:+6.2f} cm he {hd:+5.1f}° | est {r.cte*100:+6.2f} cm {math.degrees(r.he):+5.1f}° "
              f"| dash {r.n_dashes} lock {r.has_lock} | err {ec:.1f} mm {eh:.2f}°")
        assert r.has_lock
        cv2.imwrite(os.path.join(out, f"lane_{e0:+.2f}_{hd:+.0f}.png"), r.debug)
    print(f"Error terburuk: CTE {worst_c:.1f} mm, HE {worst_h:.2f}°")
    assert worst_c < 10 and worst_h < 2.0
    print("SEMUA UJI LULUS")
    return bev


if __name__ == "__main__":
    main()
