# AV-214 — Autonomous Vehicle with Stanley Controller

Mobil otonom skala kecil yang mengikuti garis putus-putus kuning menggunakan **Stanley Controller**.
Tugas Perancangan Terintegrasi (TF4001) — **Regu 214**, Teknik Fisika, Institut Teknologi Bandung.

| | |
|---|---|
| Komputer utama | Raspberry Pi 4 + Camera Module 3 (imx708) |
| Aktuator | Arduino Uno (PID kecepatan dari encoder, servo setir) |
| Persepsi | Koreksi distorsi → Bird's-Eye View (4 AprilTag) → deteksi stiker kuning (HSV) |
| Kendali | δ = ψₑ + atan(k·eᵧ / (k_soft + v)), saturasi ±30°, pembatas laju setir |
| Antarmuka | Halaman web (kamera langsung, Mulai/Stop, hasil uji) lewat hotspot WiFi mobil |

Panduan lengkap ada di **Technical Guide** dan **User Guide** AV-214.

## Mulai cepat (Raspberry Pi OS Bookworm 64-bit)

```bash
git clone https://github.com/ferifdli/stanley-av214.git ~/stanley_field_v5
cd ~/stanley_field_v5
bash setup_pi.sh                     # pustaka Python + venv ~/venv-stanley
source ~/venv-stanley/bin/activate
python3 test_actuators.py            # uji servo & motor (ANGKAT RODA)
bash install_web.sh                  # web otomatis jalan saat Pi menyala
bash hotspot_on.sh                   # WiFi "AV-214", buka http://10.42.0.1:8000
```

## Kalibrasi (sekali per mobil, lewat desktop VNC)

```bash
python3 capture_checkerboard.py && python3 calibrate_camera.py   # kamera
python3 bev_calibrate.py                                          # Bird's-Eye View (tag 0–3)
python3 tune_lane.py                                              # warna garis HSV
python3 measure_error.py                                          # validasi galat kamera
```

> Kamera dan Arduino hanya bisa dipakai satu program. Hentikan web dulu sebelum menjalankan skrip lain:
> `sudo systemctl stop av-web` (nyalakan lagi: `sudo systemctl start av-web`).

## Uji dan analisis

```bash
python3 stanley_field.py --dry-run          # tanpa motor
python3 stanley_field.py                    # g = jalan, SPASI = berhenti, q = keluar
python3 stanley_field.py --udp              # Stanley dihitung di Simulink (UDP 5005/5006)
python3 analyze_run.py runs/<folder>        # metrik, grafik, cek kriteria KAK
```

Mengembangkan tampilan web di laptop tanpa mobil:

```bash
pip install opencv-python numpy pyyaml
python av_web.py --mock                     # buka http://localhost:8000
```

## Struktur folder

| File / folder | Isi |
|---|---|
| `av_web.py`, `web/` | Server dan halaman web kendali |
| `stanley_field.py` | Program uji lapangan (lokal / UDP) |
| `config.yaml` | Semua parameter kamera, lintasan, kendaraan, kendali, aktuator |
| `lane_detector.py`, `bev_calibrator.py`, `controllers.py`, `actuator.py` | Modul inti |
| `calib/` | Hasil kalibrasi kamera dan BEV |
| `arduino/` | Kode Arduino cadangan (firmware supervisor tidak disertakan) |
| `runs/` | Data percobaan (tidak diunggah ke repo) |

## Tim

Feri Fadli Hasibuan (13323044) · Kornelius Anthoney Efrain Naibaho (13323042) ·
Amira Zahira Aulia Rahma (13323080) · Muhammad Reza Indarto (13323025)

Klien: Augie Widyotriatmo, S.T., M.T., Ph.D. · Dosen pengawas: Faqihza Mukhlish, S.T., M.T., Ph.D.
