"""Jembatan serial Raspberry Pi -> Arduino.

Dua protokol (pilih di config: actuator.protocol):

1) "supervisor"  (DEFAULT) — firmware pembimbing (ServoTimer2 + Encoder + QuickPID + IMU):
   Pi -> Arduino : 0xA5 | float steer (0..100) | float speed (RPM encoder) | CRC(XOR 8 byte)
                   steer -> pulsa servo = 1000 + 10*steer us (50 = 1500 us = tengah)
                   |speed| < 20 -> motor berhenti (deadband firmware)
   Arduino -> Pi : 0xB5 | float steer | float rpm_terukur | CRC   (tiap 100 ms)
                   0xC5 | len | IMU... | CRC,  0xD5 | len | PID... | CRC
   CATATAN: firmware ini TIDAK punya watchdog -> skrip selalu mengirim stop saat keluar.

2) "simple" — firmware car_bridge_l298p.ino (teks):  "C <servo_us> <pwm>\n", "S\n".
"""
import math
import struct
import threading
import time


def _crc(b):
    c = 0
    for x in b:
        c ^= x
    return c


class CarBridge:
    def __init__(self, cfg, dry_run=False):
        self.a = cfg["actuator"]
        self.veh = cfg["vehicle"]
        self.proto = self.a.get("protocol", "supervisor")
        self.dry = dry_run
        self.ser = None
        self.last = (self.a["servo_center_us"], 0)
        self.meas_rpm = float("nan")      # RPM terukur encoder (protokol supervisor)
        self._stop_rx = False
        if not dry_run:
            import serial

            self.ser = serial.Serial(self.a["port"], self.a["baud"], timeout=0.05)
            # Arduino reset saat port dibuka; firmware pembimbing juga kalibrasi IMU di setup()
            time.sleep(self.a.get("boot_wait_s", 4.0))
            self.ser.reset_input_buffer()
            if self.proto == "supervisor":
                self._rx = threading.Thread(target=self._rx_loop, daemon=True)
                self._rx.start()
            self.stop()

    # ------------------------------------------------------------------
    def _rx_loop(self):
        buf = bytearray()
        while not self._stop_rx:
            try:
                buf += self.ser.read(64)
            except Exception:
                break
            while len(buf) >= 10:
                h = buf[0]
                if h == 0xB5:
                    pkt, crc = buf[1:9], buf[9]
                    if _crc(pkt) == crc:
                        _, rpm = struct.unpack("<ff", bytes(pkt))
                        self.meas_rpm = rpm
                    del buf[:10]
                elif h in (0xC5, 0xD5) and len(buf) >= 2:
                    n = buf[1]
                    if len(buf) < n + 3:
                        break
                    del buf[:n + 3]
                else:
                    del buf[:1]

    def _send_supervisor(self, steer_units, rpm):
        steer_units = max(0.0, min(100.0, float(steer_units)))
        payload = struct.pack("<ff", steer_units, float(rpm))
        if self.ser:
            self.ser.write(bytes([0xA5]) + payload + bytes([_crc(payload)]))

    def _write(self, line):
        if self.ser:
            self.ser.write((line + "\n").encode())

    # ------------------------------------------------------------------
    def v_to_pwm(self, v):
        """Kecepatan [m/s] -> perintah motor (RPM utk supervisor, PWM utk simple)."""
        if abs(v) < 1e-4:
            return 0
        if self.proto == "supervisor":
            rpm = abs(v) / self.a["mps_per_rpm"]
            rpm = min(max(rpm, self.a.get("rpm_min", 25)), self.a.get("rpm_max", 400))
            return int(round(math.copysign(rpm, v) * self.a["motor_sign"]))
        pwm = self.a["pwm_deadband"] + abs(v) * self.a["pwm_per_mps"]
        pwm = min(pwm, self.a["pwm_max"])
        return int(round(math.copysign(pwm, v) * self.a["motor_sign"]))

    def meas_speed_mps(self):
        if self.proto != "supervisor" or self.meas_rpm != self.meas_rpm:
            return float("nan")
        return self.meas_rpm * self.a["mps_per_rpm"] * self.a["motor_sign"]

    def steer_to_us(self, delta_rad):
        mx = math.radians(self.veh["max_steer_deg"])
        delta = max(-mx, min(mx, delta_rad))
        us = self.a["servo_center_us"] + self.a["steer_sign"] * math.degrees(delta) * self.a["servo_us_per_deg"]
        return int(round(us)), delta

    def command(self, delta_rad, v_mps):
        """Kirim perintah. Return (servo_us, motor_cmd, delta_terpakai)."""
        us, delta = self.steer_to_us(delta_rad)
        cmd = self.v_to_pwm(v_mps)
        self.raw(us, cmd)
        return us, cmd, delta

    def raw(self, servo_us, motor_cmd):
        """servo_us = pulsa servo; motor_cmd = RPM (supervisor) atau PWM (simple)."""
        if self.proto == "supervisor":
            self._send_supervisor((servo_us - 1000) / 10.0, motor_cmd)
        else:
            self._write(f"C {int(servo_us)} {int(motor_cmd)}")
        self.last = (int(servo_us), int(motor_cmd))

    def stop(self):
        if self.proto == "supervisor":
            self._send_supervisor((self.last[0] - 1000) / 10.0, 0.0)
        else:
            self._write("S")

    def close(self):
        for _ in range(3):
            self.stop()
            time.sleep(0.03)
        self._stop_rx = True
        if self.ser:
            time.sleep(0.05)
            self.ser.close()
