# Web Control — Autonomous Vehicle (Regu 214)

File baru (tidak mengubah file lama):
- av_web.py        : server web + loop kendali (kamera live, MULAI/STOP, hasil & grafik)
- web/index.html   : tampilan web (HP/laptop)
- install_web.sh   : pasang sebagai layanan otomatis saat Pi menyala (systemd: av-web)
- hotspot_on.sh    : Pi menjadi hotspot "AV-214" (password stanley214), web di http://10.42.0.1:8000
- hotspot_off.sh   : kembali ke hotspot HP

Tanpa hardware (di laptop, untuk mengubah tampilan):
              pip install opencv-python numpy
              python av_web.py --mock        lalu buka http://localhost:8000
              (edit web/index.html, lalu refresh browser)

Uji manual di Pi:   python3 av_web.py --dry-run   (motor mati)   lalu buka http://<IP-Pi>:8000
              python3 av_web.py             (motor aktif)
Layanan:      sudo systemctl stop av-web    (WAJIB sebelum memakai stanley_field.py / tune_lane.py / test_actuators.py,
                                             karena kamera & Arduino dipakai web)
              sudo systemctl start av-web
              journalctl -u av-web -f       (lihat log/error)
Keamanan: STOP di web; berhenti otomatis di ujung garis, saat batas waktu, atau bila halaman web ditutup > 2 detik.
