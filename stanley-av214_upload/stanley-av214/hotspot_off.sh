#!/bin/bash
# Matikan hotspot Pi; Pi kembali tersambung otomatis ke WiFi/hotspot HP yang sudah dikenal.
sudo nmcli connection modify AV214-Hotspot connection.autoconnect no
sudo nmcli connection down AV214-Hotspot
echo "Hotspot Pi dimatikan. Pi akan mencari WiFi yang dikenal (hotspot HP)."
