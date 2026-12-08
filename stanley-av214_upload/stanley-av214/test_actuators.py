"""Uji & kalibrasi aktuator (servo setir + motor). ANGKAT RODA dari lantai dulu.

python3 test_actuators.py
Perintah (ketik lalu Enter):
  servo 1500        set servo (us). Cari nilai saat roda lurus -> servo_center_us
  left / right      servo ke center +-  (max_steer_deg * servo_us_per_deg)
  pwm 120 2         motor 120 selama 2 detik (negatif = mundur).
                    protocol supervisor: angka = RPM encoder (min ~25); simple: angka = PWM
  run 0.25 3        jalan pakai pemetaan v->PWM di config: 0.25 m/s selama 3 s
  stop              berhenti
  q                 keluar
Watchdog Arduino 300 ms -> skrip ini mengulang perintah tiap 100 ms selama durasi.
"""
import time

from actuator import CarBridge
from common import load_config


def hold(car, servo_us, pwm, dur):
    t0 = time.time()
    while time.time() - t0 < dur:
        car.raw(servo_us, pwm)
        time.sleep(0.1)
    car.raw(servo_us, 0)
    if car.proto == "supervisor":
        print(f"   RPM terukur terakhir (encoder): {car.meas_rpm:.1f}")


def main():
    cfg = load_config()
    a, v = cfg["actuator"], cfg["vehicle"]
    car = CarBridge(cfg)
    servo = a["servo_center_us"]
    print(__doc__)
    try:
        while True:
            parts = input("> ").strip().split()
            if not parts:
                continue
            c = parts[0]
            if c == "q":
                break
            if c == "servo":
                servo = int(parts[1])
                hold(car, servo, 0, 0.5)
            elif c in ("left", "right"):
                sgn = 1 if c == "left" else -1
                servo = int(a["servo_center_us"] + sgn * a["steer_sign"] * v["max_steer_deg"] * a["servo_us_per_deg"])
                print("servo =", servo)
                hold(car, servo, 0, 0.5)
            elif c == "pwm":
                hold(car, servo, int(parts[1]), float(parts[2]) if len(parts) > 2 else 1.0)
            elif c == "run":
                pwm = car.v_to_pwm(float(parts[1]))
                print("pwm =", pwm)
                hold(car, servo, pwm, float(parts[2]) if len(parts) > 2 else 1.0)
            elif c == "stop":
                car.stop()
            else:
                print("perintah tidak dikenal")
    finally:
        car.close()


if __name__ == "__main__":
    main()
