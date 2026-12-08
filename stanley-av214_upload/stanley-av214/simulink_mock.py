"""Pengganti Simulink untuk uji jalur UDP (jalankan di laptop ATAU di Pi sendiri).

Melakukan persis yang harus dilakukan model Simulink:
  terima [seq, t, ey, psi_e, x, y, theta, lock] -> Stanley -> saturasi +-30 deg
  -> kirim [seq, delta, v] ke Pi.
python3 simulink_mock.py --pi-ip 192.168.1.50            # dari laptop
python3 simulink_mock.py --pi-ip 127.0.0.1               # di Pi yang sama (tes lokal)
Pakai untuk: (1) membuktikan sisi Pi benar sebelum Simulink siap, (2) cadangan saat demo.
"""
import argparse
import math
import socket
import struct

from controllers import speed_profile, stanley_steer
from common import load_config
from udp_link import RX_FMT, TX_FMT


def main():
    cfg = load_config()
    u, c = cfg["udp"], cfg["controller"]
    ap = argparse.ArgumentParser()
    ap.add_argument("--pi-ip", required=True)
    ap.add_argument("--k", type=float, default=c["k"])
    args = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", int(u["simulink_port"])))
    dmax = math.radians(cfg["vehicle"]["max_steer_deg"])
    print(f"Mock Simulink: dengar :{u['simulink_port']}, balas ke {args.pi_ip}:{u['local_port']}, k={args.k}")
    n = 0
    while True:
        data, _ = sock.recvfrom(1024)
        seq, t, ey, pe, x, y, th, lock = struct.unpack(TX_FMT, data[:struct.calcsize(TX_FMT)])
        if lock > 0.5:
            v = speed_profile(ey, pe, c)
            d = stanley_steer(ey, pe, v, args.k, c["k_soft"], c["heading_gain"])
        else:
            v, d = 0.0, 0.0
        d = max(-dmax, min(dmax, d))
        sock.sendto(struct.pack(RX_FMT, seq, d, v), (args.pi_ip, int(u["local_port"])))
        n += 1
        if n % 30 == 0:
            print(f"seq {int(seq)} ey {ey*100:+.1f}cm psi {math.degrees(pe):+.1f}deg -> delta {math.degrees(d):+.1f}deg v {v:.2f}")


if __name__ == "__main__":
    main()
