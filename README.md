# Buoy Detection System

Dashboard GUI untuk ASV yang membaca telemetri **Pixhawk** (roll, pitch, yaw) dan mendeteksi **buoy merah dan hijau** dari kamera memakai model YOLOv8.

## Fitur

- Telemetri roll, pitch, dan yaw dari Pixhawk (MAVLink `ATTITUDE`)
- Deteksi buoy merah dan hijau real-time dari kamera (`weights/best.pt`)
- Keputusan otomatis: hijau = MAJU, merah = MUNDUR, lainnya = NETRAL
- Tombol EMERGENCY STOP (`Esc`), AUTO THRUST mati secara default

## Cara menjalankan

Butuh Python 3.12.

```powershell
git clone https://github.com/vdanicc/Buoy-Detection-System.git
cd Buoy-Detection-System
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python main.py
```

Di dashboard: **Refresh Camera**, pilih kamera, **Start Detection**, lalu **Connect Pixhawk**.
Tutup QGroundControl dulu karena satu port tidak bisa dipakai dua program.

Uji telemetri saja: `python test_telemetry.py --port COM5`

## File utama

| File | Fungsi |
|---|---|
| `main.py` | Titik masuk aplikasi |
| `ui.py` | Tampilan dashboard |
| `detector.py` | Deteksi buoy dengan YOLOv8 |
| `thruster_controller.py` | Komunikasi MAVLink ke Pixhawk |
| `config.py` | Pengaturan kamera, port, dan threshold |