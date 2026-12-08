"""Link UDP Raspberry Pi <-> Simulink (sesuai KAK: state x,y,theta + error -> Simulink; delta,v -> Pi).

Format paket: array float64 little-endian (cocok dengan blok UDP Receive/Send Simulink, tipe double).
  Pi -> Simulink (8 double): [seq, t_capture, ey_m, psi_e_rad, x_m, y_m, theta_rad, has_lock]
  Simulink -> Pi (3 double): [seq_echo, delta_rad, v_mps]
Simulink cukup meneruskan elemen 1 (seq) kembali apa adanya -> Pi bisa mengukur latency
kamera -> Pi -> UDP -> Simulink -> UDP -> Pi -> perintah servo.
"""
import socket
import struct
import time

TX_FMT = "<8d"
RX_FMT = "<3d"


class UdpLink:
    def __init__(self, ucfg):
        self.remote = (ucfg["simulink_ip"], int(ucfg["simulink_port"]))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", int(ucfg["local_port"])))
        self.sock.setblocking(False)
        self.timeout = float(ucfg.get("timeout_s", 0.3))
        self.seq = 0
        self.sent = {}            # seq -> t_capture
        self.last_rx_time = 0.0
        self.delta, self.v = 0.0, 0.0
        self.latency_ms = float("nan")

    def send(self, t_capture, ey, psi_e, x, y, theta, has_lock):
        self.seq += 1
        self.sent[self.seq] = t_capture
        if len(self.sent) > 200:
            for k in list(self.sent)[:100]:
                del self.sent[k]
        pkt = struct.pack(TX_FMT, self.seq, t_capture, ey, psi_e, x, y, theta, float(has_lock))
        self.sock.sendto(pkt, self.remote)
        return self.seq

    def poll(self):
        """Ambil balasan terbaru (buang yang lama). Return True jika ada balasan baru."""
        got = False
        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except BlockingIOError:
                break
            if len(data) < struct.calcsize(RX_FMT):
                continue
            seq, delta, v = struct.unpack(RX_FMT, data[:struct.calcsize(RX_FMT)])
            seq = int(round(seq))
            self.delta, self.v = delta, v
            if seq in self.sent:
                self.latency_ms = (time.time() - self.sent[seq]) * 1000
            self.last_rx_time = time.time()
            got = True
        return got

    def alive(self):
        return time.time() - self.last_rx_time < self.timeout

    def close(self):
        self.sock.close()
