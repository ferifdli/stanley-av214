#!/usr/bin/env bash
# Jalankan sekali di Raspberry Pi:  bash setup_pi.sh
set -e
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-yaml python3-serial python3-matplotlib python3-venv
# venv yang tetap bisa melihat picamera2 dari apt
python3 -m venv --system-site-packages ~/venv-stanley
source ~/venv-stanley/bin/activate
pip install --upgrade pip
pip install pupil-apriltags || echo ">> pupil-apriltags gagal, akan memakai cv2.aruco (tetap jalan)"
pip install ultralytics ncnn || echo ">> ultralytics gagal; ulangi nanti saat masuk tahap YOLO"
sudo usermod -aG dialout "$USER"   # akses /dev/ttyACM0 tanpa sudo (logout/login sekali)
python3 -c "import cv2, yaml, serial; print('OpenCV', cv2.__version__)"
python3 -c "from picamera2 import Picamera2; print('picamera2 OK')"
echo "Selesai. Aktifkan tiap kali buka terminal:  source ~/venv-stanley/bin/activate"
