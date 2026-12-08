#!/bin/bash
# Jadikan Raspberry Pi hotspot WiFi sendiri (otomatis aktif setiap Pi menyala).
# Nama WiFi: AV-214   Password: stanley214   Alamat web: http://10.42.0.1:8000
# PERHATIAN: koneksi SSH/VNC lewat hotspot HP akan PUTUS setelah perintah ini.
#            Sambungkan laptop/HP ke WiFi "AV-214", lalu buka 10.42.0.1.
SSID="${1:-AV-214}"
PASS="${2:-stanley214}"
sudo nmcli connection delete AV214-Hotspot >/dev/null 2>&1 || true
sudo nmcli connection add type wifi ifname wlan0 con-name AV214-Hotspot autoconnect yes ssid "$SSID" \
  802-11-wireless.mode ap 802-11-wireless.band bg ipv4.method shared \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS"
sudo nmcli connection modify AV214-Hotspot connection.autoconnect-priority 100
echo "Mengaktifkan hotspot $SSID ... (koneksi saat ini akan putus)"
sudo nmcli connection up AV214-Hotspot
