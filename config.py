"""Central configuration for the Buoy Detection System."""
import sys
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent

# Place your trained Roboflow/Ultralytics weights here.
MODEL_PATH = PROJECT_DIR / "weights" / "best.pt"
CAPTURES_DIR = PROJECT_DIR / "captures"

# Camera indices to scan when Refresh Camera is clicked.
CAMERA_SCAN_RANGE = range(0, 6)

# ---------------------------------------------------------------------------
# Dua kamera: depan (front) dan belakang (rear).
# Indeks default; di GUI bisa dipilih ulang lewat dropdown.
# ---------------------------------------------------------------------------
FRONT_CAMERA_INDEX = 0
REAR_CAMERA_INDEX = -1   # -1 = kamera belakang TIDAK dipakai (versi satu kamera depan)
# Resolusi capture. Turunkan ke 640x480 jika mini PC berat / USB bandwidth
# tidak cukup untuk dua kamera sekaligus.
CAMERA_FRAME_WIDTH = 1280
CAMERA_FRAME_HEIGHT = 720

# Detection defaults.
DEFAULT_CONFIDENCE = 0.45
DEFAULT_IMAGE_SIZE = 640
AVAILABLE_IMAGE_SIZES = (320, 416, 512, 640, 800, 960)

# Optional explicit mapping from the EXACT class names in your model to a
# canonical target. Use lowercase keys; accepted values are "red" or "green".
# Example if model.names is {0: "buoy_merah", 1: "buoy_hijau"}:
# CLASS_NAME_MAP = {"buoy_merah": "red", "buoy_hijau": "green"}
CLASS_NAME_MAP = {"red_buoy": "red", "green_buoy": "green"}

# Automatic aliases are checked after CLASS_NAME_MAP. Extend these tuples if
# your Roboflow class names use another naming convention.
RED_CLASS_ALIASES = (
    "red buoy", "buoy red", "red", "buoy merah", "merah", "red_buoy",
    "buoy_red", "redbuoy",
)
GREEN_CLASS_ALIASES = (
    "green buoy", "buoy green", "green", "buoy hijau", "hijau", "green_buoy",
    "buoy_green", "greenbuoy",
)

# OpenCV camera backend preference.
# Windows: coba DSHOW, lalu MSMF, lalu ANY. Linux/mini PC: cukup "ANY" (V4L2).
CAMERA_BACKENDS = ("DSHOW", "MSMF", "ANY") if sys.platform.startswith("win") else ("ANY",)

# Keep the video preview responsive on high-resolution displays.
MAX_PREVIEW_WIDTH = 1200
MAX_PREVIEW_HEIGHT = 900


# ===========================================================================
# PIXHAWK / MAVLINK
# ===========================================================================
# Port koneksi ke Pixhawk:
#   "auto"                 -> cari port USB Pixhawk otomatis
#   "COM5"                 -> Windows (lihat Device Manager > Ports)
#   "/dev/ttyACM0"         -> Linux (USB) ; "/dev/ttyUSB0" untuk adaptor USB-serial
#   "udpin:0.0.0.0:14550"  -> Pixhawk pakai modul WiFi telemetry (ESP8266/ESP32)
#   "udpin:0.0.0.0:14551"  -> lewat MAVProxy di mini PC (lihat README)
MAVLINK_CONNECTION = "auto"
MAVLINK_BAUD = 115200
# Program tampil sebagai "ground station" dengan sysid 255 (sama seperti QGC).
MAVLINK_SOURCE_SYSTEM = 255
MAVLINK_SOURCE_COMPONENT = 190
HEARTBEAT_TIMEOUT_S = 3.0          # link dianggap putus jika tidak ada heartbeat

# Telemetri attitude (roll, pitch, yaw) dari pesan MAVLink ATTITUDE.
ATTITUDE_RATE_HZ = 20              # minta Pixhawk mengirim ATTITUDE sebanyak ini per detik
ATTITUDE_STALE_S = 1.0             # data attitude lebih tua dari ini ditampilkan "-" (tidak valid)
TELEMETRY_REREQUEST_S = 10.0       # minta ulang stream tiap sekian detik (jika Pixhawk reboot)

# Firmware Pixhawk:
#   "auto"      -> dikenali otomatis dari heartbeat (disarankan)
#   "px4"       -> PX4 (perintah lewat MANUAL_CONTROL, seperti joystick QGC)
#   "ardupilot" -> ArduRover (perintah lewat RC override channel throttle)
AUTOPILOT = "auto"

# Mode yang dipilih saat ARM. Untuk PX4 dan ArduRover sama-sama "MANUAL".
VEHICLE_MODE = "MANUAL"

# Frekuensi kirim perintah ke Pixhawk. PX4 menganggap joystick hilang jika
# tidak ada perintah selama COM_RC_LOSS_T (default 0.5 s), jadi kirim 20x/detik.
CONTROL_RATE_HZ = 20

# ===========================================================================
# THRUSTER (1 thruster, ESC bidirectional)
# ===========================================================================
DEFAULT_THRUST_PERCENT = 30        # tenaga awal (0-100 %). Mulai kecil!
MAX_THRUST_PERCENT = 100           # batas atas slider di GUI
# True jika thruster terpasang terbalik (hijau malah mundur).
REVERSE_THRUSTER_DIRECTION = False

# Khusus ArduRover (diabaikan untuk PX4): channel 3 = throttle, RC3_TRIM = 1500.
THROTTLE_RC_CHANNEL = 3
PWM_NEUTRAL = 1500                 # thruster diam
PWM_MIN = 1100                     # mundur penuh
PWM_MAX = 1900                     # maju penuh
# Khusus PX4: PWM diatur di QGC > Configure > Actuators (Disarmed 1500,
# Minimum 1100, Maximum 1900). Program mengirim nilai joystick 0..1000,
# 500 = diam, >500 = maju, <500 = mundur.

# Watchdog: jika program tidak memberi perintah baru selama ini -> NETRAL.
COMMAND_TIMEOUT_S = 0.7
# Saat pindah maju <-> mundur, thruster ditahan netral dulu (melindungi ESC).
DIRECTION_CHANGE_PAUSE_S = 0.5

# ===========================================================================
# LOGIKA KEPUTUSAN
# ===========================================================================
# Kamera yang dipakai untuk keputusan: ("front", "rear") atau ("front",).
DECISION_CAMERAS = ("front",)   # hanya kamera depan; tambahkan "rear" jika kamera belakang dipakai lagi
# Buoy harus terlihat terus selama ini sebelum thruster bergerak (anti-flicker).
CONFIRM_TIME_S = 0.3
# Jika buoy hilang sesaat (deteksi kedip), aksi terakhir ditahan selama ini
# lalu thruster NETRAL.
LOST_HOLD_S = 0.3
# Data kamera lebih tua dari ini dianggap tidak valid (kamera macet/putus).
CAMERA_STALE_S = 1.0

# ===========================================================================
# PETA LEAFLET (posisi kapal dari GPS Pixhawk)
# ===========================================================================
GPS_RATE_HZ = 5                    # minta Pixhawk kirim posisi GPS sebanyak ini per detik
MAP_HTML = PROJECT_DIR / "map" / "map.html"   # halaman peta Leaflet
MAP_CACHE_DIR = PROJECT_DIR / "map_cache"     # cache gambar peta (seperti cache browser)
MAP_DEFAULT_LAYER = "satelit"      # "satelit" atau "jalan"
MAP_DEFAULT_CENTER = (-2.5, 118.0) # titik tengah peta sebelum GPS fix (tengah Indonesia)
MAP_DEFAULT_ZOOM = 5
MAP_FIX_ZOOM = 18                  # zoom saat GPS pertama kali fix
MAP_UPDATE_HZ = 4                  # update posisi kapal di peta per detik
MAP_TRACK_MIN_STEP_M = 0.5         # titik jejak baru jika kapal bergeser >= ini (meter)
MAP_TRACK_MAX_POINTS = 5000        # jumlah maksimal titik jejak
MAP_USER_AGENT = "BuoyDetectionSystem/1.0 (ASV student project; PySide6 QtWebEngine)"
