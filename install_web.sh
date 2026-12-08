#!/bin/bash
# Pasang web control sebagai layanan yang otomatis jalan saat Raspberry Pi menyala.
# Jalankan dari folder ~/stanley_field_v5:   bash install_web.sh
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
USER_NAME="$(whoami)"
sudo tee /etc/systemd/system/av-web.service > /dev/null <<UNIT
[Unit]
Description=AV214 Web Control (Stanley Controller)
After=network-online.target
Wants=network-online.target

[Service]
User=${USER_NAME}
WorkingDirectory=${DIR}
ExecStart=/usr/bin/python3 ${DIR}/av_web.py
Restart=on-failure
RestartSec=3
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable av-web
sudo systemctl restart av-web
sleep 6
systemctl --no-pager status av-web | head -12
echo
echo "Web control aktif. Buka di browser: http://$(hostname -I | awk '{print $1}'):8000"
