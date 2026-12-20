# Buoy Detection System

Dashboard GUI untuk ASV (Autonomous Surface Vehicle) yang membaca telemetri Pixhawk dan mendeteksi buoy merah dan hijau dari kamera secara real-time menggunakan model YOLOv8.

![Dashboard](docs/screenshot.png)

## Fitur

- Telemetri roll, pitch, dan yaw dari Pixhawk
- Deteksi buoy merah dan hijau dari kamera, lengkap dengan label dan persentase keyakinan
- Dukungan dua kamera (depan dan belakang)
- Keputusan otomatis: hijau = maju, merah = mundur, lainnya = netral
- Tombol Emergency Stop untuk keamanan

## Instalasi

Pastikan Python dan Git sudah terpasang (Python 3.12 direkomendasikan).

```bash
git clone https://github.com/vdanicc/Buoy-Detection-System.git
cd Buoy-Detection-System
python -m venv .venv
```

Aktifkan environment:

```bash
# Windows (PowerShell)
.\.venv\Scripts\Activate.ps1

# Linux / macOS
source .venv/bin/activate
```

Pasang library:

```bash
pip install -r requirements.txt
```

## Menjalankan

```bash
python main.py
```

1. Klik **Refresh Camera**, lalu pilih kamera.
2. Klik **Start Detection** dan tunggu model termuat.
3. Klik **Connect Pixhawk** untuk menampilkan roll, pitch, dan yaw.

Tutup QGroundControl atau Mission Planner terlebih dahulu, karena satu port tidak bisa dipakai dua program.

## Struktur proyek

| File | Fungsi |
|---|---|
| `main.py` | Titik masuk aplikasi |
| `ui.py` | Tampilan dashboard |
| `detector.py` | Deteksi buoy dengan YOLOv8 |
| `thruster_controller.py` | Komunikasi dengan Pixhawk |
| `config.py` | Pengaturan aplikasi |
| `weights/best.pt` | Model hasil training |