# Ringkasan perubahan (versi final untuk tes ASV Aterkia)

Basis: `Buoy_Detection_System` (aplikasi desktop PySide6, 2 kamera, deteksi YOLO, kontrol thruster).

## Ditambahkan
1. **Telemetri roll, pitch, yaw dari Pixhawk** (kisi-kisi tes: "fokus utama roll, pitch, yaw").
   - `thruster_controller.py`: `_request_telemetry()` meminta pesan MAVLink `ATTITUDE` (20 Hz), `_read_messages()` membacanya (radian → derajat), `status()` menyediakan `roll`, `pitch`, `yaw`, `heading`, `attitude_age`.
   - `ui.py`: baris kartu baru ROLL / PITCH / YAW + status `LIVE` / `NO DATA` / `DISCONNECTED` (`_update_attitude()`).
   - `config.py`: `ATTITUDE_RATE_HZ`, `ATTITUDE_STALE_S`, `TELEMETRY_REREQUEST_S`.
   - `run_headless.py`: roll/pitch/yaw ikut tercetak di baris status.
2. **`test_telemetry.py`**: skrip kecil untuk menguji pembacaan roll/pitch/yaw saja (tanpa kamera, tanpa thruster). Juga cocok sebagai bahan penjelasan "alur pembacaan data dari Pixhawk".

## Diperbaiki
3. **`.gitignore` tidak lagi mengabaikan `weights/best.pt`** — sebelumnya model tidak ikut ke GitHub, sehingga setelah `git clone` di mini PC deteksi buoy tidak jalan.
4. **`config.py`: `CAMERA_BACKENDS` mengikuti OS** — Windows tetap DSHOW → MSMF → ANY, Linux/mini PC langsung ANY (lebih cepat dan tidak mencoba backend Windows).
5. **README** diperbarui: model sudah ikut di repo, langkah setup cepat dari GitHub, panduan telemetri.

## Tidak diubah (sengaja)
Deteksi (`detector.py`, `worker.py`), aturan keputusan (`decision.py`), kontrol thruster dan fitur keselamatannya (watchdog, jeda ganti arah, emergency stop), serta tampilan lama.

## Sudah diuji / belum diuji
- Sudah diuji (simulasi tanpa perangkat): logika pembacaan ATTITUDE dengan pesan MAVLink palsu, konversi radian → derajat, pembersihan data saat putus, permintaan stream untuk PX4 dan ArduPilot, logika tampilan kartu, dan `decision.py`. Semua file Python lolos kompilasi.
- **Belum diuji**: tampilan GUI PySide6 yang sebenarnya, koneksi ke Pixhawk asli, kamera asli, dan thruster asli. Ini perlu dicoba langsung di laptop kamu sebelum push (lihat checklist).

## Pembaruan: satu kamera + peta
- **Satu kamera depan**: `ui.py` `ROLES = ("front",)`, `config.py` `DECISION_CAMERAS = ("front",)` dan `REAR_CAMERA_INDEX = -1`. Jika kamera belakang dipakai lagi, ubah ketiganya.
- **Peta Leaflet** (pola dari versi temannya): `map_widget.py`, folder `map/` (Leaflet lokal), `ui.py` (`_update_map`, panel peta di samping video), `main.py` (`AA_ShareOpenGLContexts`, import `ui` sebelum `QApplication`).
- **GPS**: `thruster_controller.py` meminta `GLOBAL_POSITION_INT` dan `GPS_RAW_INT` (`GPS_RATE_HZ`), `status()` menambah `position`, `gps_fix_name`, `gps_sats`, `gps_hdop`.
- `config.py`: pengaturan `MAP_*` dan `GPS_RATE_HZ`. `.gitignore`: `map_cache/`.
- Diuji: parsing GPS dengan pesan MAVLink palsu, dan GUI terbuka (mode offscreen) dengan satu panel kamera + peta. **Belum diuji** dengan Pixhawk, GPS, dan kamera asli.

