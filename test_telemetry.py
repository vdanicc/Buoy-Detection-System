"""Uji telemetri Pixhawk: baca roll, pitch, yaw. Thruster TIDAK disentuh, kamera tidak dipakai.

Ini versi paling sederhana dari "alur pembacaan data dari Pixhawk":

    1. Buka koneksi MAVLink (USB / serial) ke Pixhawk
    2. Tunggu HEARTBEAT  -> artinya Pixhawk hidup dan kita tahu sysid-nya
    3. Minta Pixhawk mengirim pesan ATTITUDE beberapa kali per detik
    4. Baca pesan ATTITUDE: roll, pitch, yaw dalam RADIAN -> ubah ke DERAJAT

Program utama (GUI) melakukan hal yang sama di thruster_controller.py
(method _try_connect, _request_telemetry, dan _read_messages).

Contoh:
    python test_telemetry.py                    (port dari config.py)
    python test_telemetry.py --port COM5
    python test_telemetry.py --port /dev/ttyACM0 --seconds 20

Tutup QGroundControl dulu: satu port serial tidak bisa dipakai dua program.
Tekan Ctrl+C untuk berhenti.
"""
from __future__ import annotations

import argparse
import math
import time

from config import ATTITUDE_RATE_HZ, MAVLINK_BAUD, MAVLINK_CONNECTION
from thruster_controller import ThrusterController

MAV_CMD_SET_MESSAGE_INTERVAL = 511
MSG_ID_ATTITUDE = 30
MAV_DATA_STREAM_EXTRA1 = 10
MAV_AUTOPILOT_PX4 = 12


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default=MAVLINK_CONNECTION, help="COM5, /dev/ttyACM0, udpin:0.0.0.0:14550, auto")
    parser.add_argument("--baud", type=int, default=MAVLINK_BAUD)
    parser.add_argument("--seconds", type=float, default=0.0, help="lama membaca (0 = sampai Ctrl+C)")
    args = parser.parse_args()

    from pymavlink import mavutil  # import di sini agar pesan error jelas jika belum terinstal

    port = args.port
    if port.lower() == "auto":
        port = ThrusterController(connection="auto")._candidate_devices()[0]
    print(f"[1] Membuka koneksi ke {port} ...")
    master = mavutil.mavlink_connection(port, baud=args.baud)

    print("[2] Menunggu HEARTBEAT dari Pixhawk (maks 10 detik) ...")
    heartbeat = master.wait_heartbeat(timeout=10)
    if heartbeat is None:
        print("GAGAL: tidak ada heartbeat. Cek kabel USB, port, dan tutup QGroundControl.")
        return 1
    print(f"    Terhubung. sysid={master.target_system}, firmware={'PX4' if heartbeat.autopilot == MAV_AUTOPILOT_PX4 else 'ArduPilot'}")

    print(f"[3] Meminta ATTITUDE {ATTITUDE_RATE_HZ} kali per detik ...")
    interval_us = int(1_000_000 / max(1, ATTITUDE_RATE_HZ))
    master.mav.command_long_send(
        master.target_system, master.target_component,
        MAV_CMD_SET_MESSAGE_INTERVAL, 0, MSG_ID_ATTITUDE, interval_us, 0, 0, 0, 0, 0,
    )
    if heartbeat.autopilot != MAV_AUTOPILOT_PX4:
        master.mav.request_data_stream_send(
            master.target_system, master.target_component, MAV_DATA_STREAM_EXTRA1, int(ATTITUDE_RATE_HZ), 1
        )

    print("[4] Membaca ATTITUDE (miringkan / putar Pixhawk, angkanya harus berubah). Ctrl+C = berhenti.\n")
    start = time.monotonic()
    count = 0
    try:
        while args.seconds <= 0 or time.monotonic() - start < args.seconds:
            msg = master.recv_match(type="ATTITUDE", blocking=True, timeout=2)
            if msg is None:
                print("\rTidak ada pesan ATTITUDE (2 detik). Cek koneksi / pengaturan MAVLink Pixhawk.   ", end="")
                continue
            count += 1
            roll, pitch, yaw = (math.degrees(v) for v in (msg.roll, msg.pitch, msg.yaw))
            print(f"\rroll {roll:+7.1f}°   pitch {pitch:+7.1f}°   yaw {yaw:+7.1f}°   ({count} pesan)   ", end="")
    except KeyboardInterrupt:
        pass
    finally:
        master.close()
    elapsed = max(time.monotonic() - start, 1e-6)
    print(f"\n\nSelesai. {count} pesan ATTITUDE dalam {elapsed:.1f} detik (~{count / elapsed:.1f} Hz).")
    return 0 if count else 1


if __name__ == "__main__":
    raise SystemExit(main())
