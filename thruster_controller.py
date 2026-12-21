"""Kontrol 1 thruster lewat Pixhawk memakai MAVLink. Mendukung PX4 dan ArduRover.

PX4 (dikenali otomatis dari heartbeat):
    Program -> MANUAL_CONTROL (sama seperti joystick QGroundControl) -> PX4 mode MANUAL
            -> output yang di-set "Motor" di QGC Actuators -> ESC bidirectional -> thruster
    Nilai joystick z: 500 = diam, 1000 = maju penuh, 0 = mundur penuh.
    Syarat di PX4: COM_RC_IN_MODE = 1 (Joystick/MAVLink).

ArduRover:
    Program -> RC_CHANNELS_OVERRIDE channel 3 -> mode MANUAL -> SERVO3 -> ESC -> thruster
    PWM 1500 = diam, >1500 = maju, <1500 = mundur.

Fitur keamanan:
    - Watchdog: jika set_command() tidak dipanggil selama COMMAND_TIMEOUT_S -> NETRAL.
    - Jeda netral saat pindah arah maju <-> mundur.
    - Jika program mati total: PX4 memicu "Manual Control Loss failsafe" setelah
      COM_RC_LOSS_T; ArduPilot melepas override setelah RC_OVERRIDE_TIME.
    - emergency_stop(): netral + force disarm.

Semua komunikasi serial/UDP dikerjakan oleh SATU thread internal, sehingga
method publik aman dipanggil dari GUI thread.
"""
from __future__ import annotations

import math
import queue
import threading
import time
from collections import deque
from typing import Any

from config import (
    ATTITUDE_RATE_HZ,
    AUTOPILOT,
    COMMAND_TIMEOUT_S,
    CONTROL_RATE_HZ,
    DEFAULT_THRUST_PERCENT,
    DIRECTION_CHANGE_PAUSE_S,
    GPS_RATE_HZ,
    HEARTBEAT_TIMEOUT_S,
    MAVLINK_BAUD,
    MAVLINK_CONNECTION,
    MAVLINK_SOURCE_COMPONENT,
    MAVLINK_SOURCE_SYSTEM,
    PWM_MAX,
    PWM_MIN,
    PWM_NEUTRAL,
    REVERSE_THRUSTER_DIRECTION,
    TELEMETRY_REREQUEST_S,
    THROTTLE_RC_CHANNEL,
    VEHICLE_MODE,
)
from decision import FORWARD, MOVING, NEUTRAL, REVERSE

# USB vendor ID yang umum dipakai flight controller ArduPilot/PX4.
_PIXHAWK_USB_VIDS = {0x1209, 0x26AC, 0x2DAE, 0x3162}
_PIXHAWK_KEYWORDS = ("pixhawk", "ardupilot", "px4", "cube", "holybro", "fmu", "mavlink")

# Nomor mode ArduRover (cadangan jika pymavlink tidak bisa memetakan).
_ROVER_MODES = {"MANUAL": 0, "ACRO": 1, "STEERING": 3, "HOLD": 4, "LOITER": 5}
# PX4 "main mode" (custom_mode bit 16-23).
_PX4_MAIN_MODES = {"MANUAL": 1, "ALTCTL": 2, "POSCTL": 3, "POSITION": 3, "ACRO": 5, "STABILIZED": 7}

_FORCE_DISARM_MAGIC = 21196
_MAV_AUTOPILOT_ARDUPILOTMEGA = 3
_MAV_AUTOPILOT_PX4 = 12
_MAV_CMD_DO_SET_MODE = 176
_MAV_CMD_SET_MESSAGE_INTERVAL = 511
_MAVLINK_MSG_ID_ATTITUDE = 30
_MAV_DATA_STREAM_EXTRA1 = 10      # ArduPilot: grup stream yang berisi ATTITUDE
_MAV_DATA_STREAM_POSITION = 6     # ArduPilot: grup stream yang berisi posisi GPS
_MSG_ID_GPS_RAW_INT = 24
_MSG_ID_GLOBAL_POSITION_INT = 33
_POSITION_STALE_S = 3.0           # posisi GPS lebih tua dari ini dianggap basi
GPS_FIX_NAMES = {0: "NO GPS", 1: "NO FIX", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed", 7: "static", 8: "PPP"}


def throttle_for(command: str, thrust_percent: float) -> float:
    """Perintah + persen tenaga -> throttle ternormalisasi -1.0 .. +1.0."""
    pct = max(0.0, min(100.0, float(thrust_percent))) / 100.0
    if REVERSE_THRUSTER_DIRECTION and command in MOVING:
        command = REVERSE if command == FORWARD else FORWARD
    if command == FORWARD:
        return pct
    if command == REVERSE:
        return -pct
    return 0.0


def pwm_from_throttle(throttle: float) -> int:
    """Throttle -1..1 -> PWM µs (dipakai ArduPilot, dan sebagai perkiraan untuk PX4)."""
    t = max(-1.0, min(1.0, float(throttle)))
    if t >= 0:
        pwm = PWM_NEUTRAL + (PWM_MAX - PWM_NEUTRAL) * t
    else:
        pwm = PWM_NEUTRAL + (PWM_NEUTRAL - PWM_MIN) * t
    return int(round(max(PWM_MIN, min(PWM_MAX, pwm))))


def px4_z_from_throttle(throttle: float) -> int:
    """Throttle -1..1 -> MANUAL_CONTROL.z 0..1000 (PX4: 500 = netral)."""
    t = max(-1.0, min(1.0, float(throttle)))
    return int(round(500 + 500 * t))


def pwm_for(command: str, thrust_percent: float) -> int:
    """Kompatibilitas lama: perintah + persen -> PWM."""
    return pwm_from_throttle(throttle_for(command, thrust_percent))


class ThrusterController:
    def __init__(
        self,
        connection: str = MAVLINK_CONNECTION,
        baud: int = MAVLINK_BAUD,
        thrust_percent: float = DEFAULT_THRUST_PERCENT,
        autopilot: str = AUTOPILOT,
    ) -> None:
        if not 1 <= int(THROTTLE_RC_CHANNEL) <= 8:
            raise ValueError("THROTTLE_RC_CHANNEL harus 1..8")
        self.connection = str(connection)
        self.baud = int(baud)
        self._autopilot_setting = str(autopilot).lower()

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._requests: "queue.Queue[str]" = queue.Queue()
        self._messages: deque[str] = deque(maxlen=100)
        self._thread: threading.Thread | None = None
        self._master = None
        self._mavutil = None
        self._disarm_on_exit = True

        # Perintah dari luar
        self._command = NEUTRAL
        self._command_time = float("-inf")
        self._thrust_percent = float(thrust_percent)

        # Status
        self._connected = False
        self._port = ""
        self._autopilot = ""          # "px4" / "ardupilot"
        self._armed = False
        self._mode = "-"
        self._vehicle_type: int | None = None
        self._last_heartbeat = float("-inf")
        self._throttle = 0.0
        self._pwm = PWM_NEUTRAL
        self._signal = "-"
        self._output = NEUTRAL
        self._watchdog_active = False
        self._error = ""

        # Telemetri attitude (derajat). None = belum ada data.
        self._roll: float | None = None
        self._pitch: float | None = None
        self._yaw: float | None = None
        self._attitude_time = float("-inf")

        # Posisi GPS untuk peta
        self._position: tuple[float, float] | None = None       # (lintang, bujur)
        self._position_time = float("-inf")
        self._gps: tuple[int, int, float | None] | None = None  # (fix_type, satelit, hdop)
        self._gps_time = float("-inf")
        self._gps_raw_position: tuple[float, float] | None = None  # cadangan dari GPS_RAW_INT

        # Jeda pindah arah
        self._last_dir = NEUTRAL
        self._last_dir_time = float("-inf")

    # ------------------------------------------------------------------ API
    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="ThrusterController", daemon=True)
        self._thread.start()

    def stop(self, disarm: bool = True, timeout: float = 3.0) -> None:
        """Netral, (opsional) disarm, tutup koneksi."""
        with self._lock:
            self._command = NEUTRAL
            self._command_time = time.monotonic()
        self._disarm_on_exit = disarm
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def set_command(self, command: str) -> None:
        """Panggil terus (mis. 10x/detik). Jika berhenti dipanggil -> watchdog netral."""
        if command not in (FORWARD, REVERSE, NEUTRAL):
            command = NEUTRAL
        with self._lock:
            self._command = command
            self._command_time = time.monotonic()

    def set_thrust_percent(self, percent: float) -> None:
        with self._lock:
            self._thrust_percent = max(0.0, min(100.0, float(percent)))

    def arm(self) -> None:
        """Ubah mode ke MANUAL lalu ARM."""
        self._requests.put("arm")

    def disarm(self) -> None:
        self._requests.put("disarm")

    def emergency_stop(self) -> None:
        """Netral seketika + force disarm."""
        with self._lock:
            self._command = NEUTRAL
            self._command_time = time.monotonic()
        self._requests.put("estop")

    def status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            gps = self._gps if now - self._gps_time <= _POSITION_STALE_S else None
            position = self._position if now - self._position_time <= _POSITION_STALE_S else None
            if position is None and gps and gps[0] >= 2 and self._gps_raw_position:
                position = self._gps_raw_position
            return {
                "connected": self._connected,
                "port": self._port,
                "autopilot": self._autopilot or "-",
                "armed": self._armed,
                "mode": self._mode,
                "heartbeat_age": now - self._last_heartbeat,
                "throttle": self._throttle,
                "pwm": self._pwm,          # ArduPilot: PWM asli; PX4: perkiraan
                "signal": self._signal,    # teks sinyal yang dikirim
                "output": self._output,
                "requested": self._command,
                "watchdog": self._watchdog_active,
                "thrust_percent": self._thrust_percent,
                "error": self._error,
                # Telemetri attitude dari Pixhawk (derajat)
                "roll": self._roll,
                "pitch": self._pitch,
                "yaw": self._yaw,                      # -180..180
                "heading": None if self._yaw is None else self._yaw % 360.0,  # 0..360
                "attitude_age": now - self._attitude_time,
                # GPS / peta
                "position": position,
                "gps_fix_name": GPS_FIX_NAMES.get(gps[0], "?") if gps else "-",
                "gps_sats": gps[1] if gps else None,
                "gps_hdop": gps[2] if gps else None,
            }

    def pop_messages(self) -> list[str]:
        out: list[str] = []
        while self._messages:
            out.append(self._messages.popleft())
        return out

    # ------------------------------------------------------------ internal
    def _log(self, text: str) -> None:
        self._messages.append(f"{time.strftime('%H:%M:%S')}  {text}")

    def _set_error(self, text: str) -> None:
        with self._lock:
            self._error = text
        if text:
            self._log(text)

    def _run(self) -> None:
        period = 1.0 / max(1.0, float(CONTROL_RATE_HZ))
        last_send = 0.0
        last_gcs_heartbeat = 0.0
        last_telemetry_request = 0.0
        while not self._stop_event.is_set():
            if self._master is None:
                if not self._try_connect():
                    self._stop_event.wait(2.0)
                continue
            try:
                self._read_messages()
                self._process_requests()
                now = time.monotonic()
                throttle = self._compute_output(now)
                if now - last_send >= period:
                    self._send_throttle(throttle)
                    last_send = now
                if now - last_gcs_heartbeat >= 1.0:
                    self._send_gcs_heartbeat()
                    last_gcs_heartbeat = now
                if now - last_telemetry_request >= TELEMETRY_REREQUEST_S:
                    self._request_telemetry()
                    last_telemetry_request = now
                with self._lock:
                    self._connected = (now - self._last_heartbeat) <= HEARTBEAT_TIMEOUT_S
            except Exception as exc:  # port dicabut, dll.
                self._set_error(f"Link Pixhawk error: {exc}. Mencoba sambung ulang...")
                self._close_master()
            time.sleep(0.01)
        self._shutdown()

    # ---- koneksi
    def _import_mavutil(self):
        if self._mavutil is None:
            from pymavlink import mavutil  # lazy import

            self._mavutil = mavutil
        return self._mavutil

    def _candidate_devices(self) -> list[str]:
        if self.connection.lower() != "auto":
            return [self.connection]
        try:
            from serial.tools import list_ports
        except ImportError as exc:
            raise RuntimeError("pyserial belum terinstal: pip install pyserial") from exc

        found: list[str] = []
        others: list[str] = []
        for port in list_ports.comports():
            text = " ".join(
                str(x) for x in (port.description, port.manufacturer, port.product, port.hwid) if x
            ).lower()
            if (port.vid in _PIXHAWK_USB_VIDS) or any(k in text for k in _PIXHAWK_KEYWORDS):
                found.append(port.device)
            else:
                others.append(f"{port.device} ({port.description})")
        if not found:
            raise RuntimeError(
                "Pixhawk tidak ditemukan otomatis. Port yang ada: "
                + (", ".join(others) or "tidak ada")
                + ". Isi MAVLINK_CONNECTION di config.py (mis. 'COM5' atau '/dev/ttyACM0')."
            )
        return sorted(found, key=lambda d: (len(d), d))

    def _resolve_autopilot(self, hb) -> str:
        if self._autopilot_setting in ("px4", "ardupilot"):
            return self._autopilot_setting
        if int(hb.autopilot) == _MAV_AUTOPILOT_PX4:
            return "px4"
        return "ardupilot"

    def _try_connect(self) -> bool:
        try:
            mavutil = self._import_mavutil()
        except ImportError:
            self._set_error("pymavlink belum terinstal: pip install pymavlink pyserial")
            self._stop_event.wait(3.0)
            return False
        try:
            devices = self._candidate_devices()
        except Exception as exc:
            self._set_error(str(exc))
            return False

        for device in devices:
            if self._stop_event.is_set():
                return False
            master = None
            try:
                self._log(f"Menghubungkan ke Pixhawk: {device} ...")
                master = mavutil.mavlink_connection(
                    device,
                    baud=self.baud,
                    source_system=MAVLINK_SOURCE_SYSTEM,
                    source_component=MAVLINK_SOURCE_COMPONENT,
                )
                hb = self._wait_autopilot_heartbeat(master, timeout=5.0)
                if hb is None:
                    self._log(f"Tidak ada heartbeat dari {device}")
                    master.close()
                    continue
                master.target_system = hb.get_srcSystem()
                master.target_component = hb.get_srcComponent()
                self._master = master
                autopilot = self._resolve_autopilot(hb)
                with self._lock:
                    self._port = device
                    self._autopilot = autopilot
                    self._connected = True
                    self._vehicle_type = int(hb.type)
                    self._last_heartbeat = time.monotonic()
                    self._armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self._mode = mavutil.mode_string_v10(hb)
                self._set_error("")
                self._log(
                    f"Terhubung {device} · {autopilot.upper()} · sysid {master.target_system} · mode {self._mode}"
                )
                try:
                    self._request_telemetry()
                except Exception as exc:
                    self._log(f"Gagal minta stream telemetri: {exc}")
                if int(hb.type) not in (
                    mavutil.mavlink.MAV_TYPE_SURFACE_BOAT,
                    mavutil.mavlink.MAV_TYPE_GROUND_ROVER,
                ):
                    self._log("PERINGATAN: kendaraan bukan Rover/Boat. Periksa Airframe di QGC.")
                return True
            except Exception as exc:
                self._log(f"Gagal buka {device}: {exc}")
                if master is not None:
                    try:
                        master.close()
                    except Exception:
                        pass
        self._set_error("Pixhawk belum terhubung. Tutup QGC/Mission Planner, cek kabel USB / port di config.py.")
        return False

    def _wait_autopilot_heartbeat(self, master, timeout: float):
        mavutil = self._mavutil
        deadline = time.monotonic() + timeout
        try:
            master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
            )
        except Exception:
            pass
        while time.monotonic() < deadline and not self._stop_event.is_set():
            msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                continue
            if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                continue
            return msg
        return None

    def _close_master(self) -> None:
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
        self._master = None
        with self._lock:
            self._connected = False
            self._armed = False
            self._roll = self._pitch = self._yaw = None
            self._attitude_time = float("-inf")
            self._position = self._gps = self._gps_raw_position = None
            self._position_time = self._gps_time = float("-inf")

    # ---- minta stream telemetri
    def _request_telemetry(self) -> None:
        """Minta Pixhawk mengirim ATTITUDE (roll/pitch/yaw) ATTITUDE_RATE_HZ kali per detik."""
        master = self._master
        if master is None:
            return
        interval_us = int(1_000_000 / max(1.0, float(ATTITUDE_RATE_HZ)))
        # Cara modern (PX4 dan ArduPilot 4.x): SET_MESSAGE_INTERVAL untuk pesan ATTITUDE.
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            _MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            _MAVLINK_MSG_ID_ATTITUDE,
            interval_us,
            0, 0, 0, 0, 0,
        )
        # Posisi GPS untuk peta: GLOBAL_POSITION_INT dan GPS_RAW_INT.
        gps_interval_us = int(1_000_000 / max(1.0, float(GPS_RATE_HZ)))
        for msg_id in (_MSG_ID_GLOBAL_POSITION_INT, _MSG_ID_GPS_RAW_INT):
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                _MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                gps_interval_us,
                0, 0, 0, 0, 0,
            )
        if self._autopilot != "px4":
            master.mav.request_data_stream_send(
                master.target_system,
                master.target_component,
                _MAV_DATA_STREAM_POSITION,
                int(GPS_RATE_HZ),
                1,
            )
            # Cadangan untuk ArduPilot lama: minta grup stream EXTRA1 (berisi ATTITUDE).
            master.mav.request_data_stream_send(
                master.target_system,
                master.target_component,
                _MAV_DATA_STREAM_EXTRA1,
                int(ATTITUDE_RATE_HZ),
                1,
            )

    # ---- baca pesan
    def _read_messages(self) -> None:
        mavutil = self._mavutil
        master = self._master
        for _ in range(200):
            msg = master.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "BAD_DATA" or msg.get_srcSystem() != master.target_system:
                continue
            if mtype == "HEARTBEAT":
                if msg.get_srcComponent() != master.target_component:
                    continue
                with self._lock:
                    self._last_heartbeat = time.monotonic()
                    was_armed = self._armed
                    self._armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    mode = mavutil.mode_string_v10(msg)
                    mode_changed = mode != self._mode
                    self._mode = mode
                if was_armed != self._armed:
                    self._log("ARMED" if self._armed else "DISARMED")
                if mode_changed:
                    self._log(f"Mode: {mode}")
            elif mtype == "ATTITUDE":
                # roll, pitch, yaw dikirim Pixhawk dalam RADIAN -> ubah ke derajat.
                with self._lock:
                    self._roll = math.degrees(msg.roll)
                    self._pitch = math.degrees(msg.pitch)
                    self._yaw = math.degrees(msg.yaw)
                    self._attitude_time = time.monotonic()
            elif mtype == "GLOBAL_POSITION_INT":
                if msg.lat != 0 or msg.lon != 0:
                    with self._lock:
                        self._position = (msg.lat / 1e7, msg.lon / 1e7)   # derajat = nilai / 10^7
                        self._position_time = time.monotonic()
            elif mtype == "GPS_RAW_INT":
                hdop = None if msg.eph in (0, 0xFFFF) else msg.eph / 100.0
                sats = int(msg.satellites_visible) if msg.satellites_visible != 255 else 0
                with self._lock:
                    self._gps = (int(msg.fix_type), sats, hdop)
                    self._gps_time = time.monotonic()
                    if msg.fix_type >= 2 and (msg.lat != 0 or msg.lon != 0):
                        self._gps_raw_position = (msg.lat / 1e7, msg.lon / 1e7)
            elif mtype == "STATUSTEXT":
                self._log(f"Pixhawk: {msg.text}")
            elif mtype == "COMMAND_ACK":
                ok = msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
                if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    self._log(
                        "Perintah ARM/DISARM diterima" if ok
                        else f"ARM/DISARM DITOLAK (result={msg.result}). Lihat pesan Pixhawk di atas."
                    )
                elif msg.command == _MAV_CMD_DO_SET_MODE:
                    self._log("Ganti mode diterima" if ok else f"Ganti mode DITOLAK (result={msg.result})")

    # ---- permintaan arm/disarm/estop
    def _process_requests(self) -> None:
        while True:
            try:
                req = self._requests.get_nowait()
            except queue.Empty:
                return
            if req == "arm":
                self._send_set_mode(VEHICLE_MODE)
                self._send_arm(True)
            elif req == "disarm":
                self._send_throttle(0.0)
                self._send_arm(False)
            elif req == "estop":
                self._send_throttle(0.0)
                self._send_arm(False, force=True)
                self._log("EMERGENCY STOP: netral + force disarm")

    def _send_set_mode(self, mode_name: str) -> None:
        mavutil = self._mavutil
        name = mode_name.upper()
        if self._autopilot == "px4":
            main_mode = _PX4_MAIN_MODES.get(name)
            if main_mode is None:
                self._set_error(f"Mode PX4 {mode_name} tidak dikenal")
                return
            self._master.mav.command_long_send(
                self._master.target_system,
                self._master.target_component,
                _MAV_CMD_DO_SET_MODE,
                0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                main_mode,
                0, 0, 0, 0, 0,
            )
        else:
            mapping = None
            if self._vehicle_type is not None:
                try:
                    mapping = mavutil.mode_mapping_byname(self._vehicle_type)
                except Exception:
                    mapping = None
            mode_id = (mapping or _ROVER_MODES).get(name)
            if mode_id is None:
                self._set_error(f"Mode {mode_name} tidak dikenal")
                return
            self._master.mav.set_mode_send(
                self._master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                int(mode_id),
            )
        self._log(f"Minta mode {name}")

    def _send_arm(self, arm: bool, force: bool = False) -> None:
        mavutil = self._mavutil
        self._master.mav.command_long_send(
            self._master.target_system,
            self._master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1 if arm else 0,
            _FORCE_DISARM_MAGIC if force else 0,
            0, 0, 0, 0, 0,
        )
        self._log("Minta ARM" if arm else ("Minta FORCE DISARM" if force else "Minta DISARM"))

    # ---- output thruster
    def _compute_output(self, now: float) -> float:
        with self._lock:
            command = self._command
            command_time = self._command_time
            percent = self._thrust_percent

        watchdog = now - command_time > COMMAND_TIMEOUT_S
        if watchdog:
            command = NEUTRAL

        effective = NEUTRAL
        if command in MOVING:
            opposite_recent = (
                self._last_dir in MOVING
                and command != self._last_dir
                and now - self._last_dir_time < DIRECTION_CHANGE_PAUSE_S
            )
            if not opposite_recent:
                effective = command
                self._last_dir = command
                self._last_dir_time = now

        throttle = throttle_for(effective, percent)
        with self._lock:
            if watchdog and not self._watchdog_active and self._output != NEUTRAL:
                self._log("Watchdog: tidak ada perintah baru -> NETRAL")
            self._watchdog_active = watchdog
            self._output = effective
            self._throttle = throttle
            self._pwm = pwm_from_throttle(throttle)
            if self._autopilot == "px4":
                self._signal = f"joystick {px4_z_from_throttle(throttle)} (~PWM {self._pwm})"
            else:
                self._signal = f"PWM {self._pwm}"
        return throttle

    def _send_throttle(self, throttle: float) -> None:
        if self._autopilot == "px4":
            # MANUAL_CONTROL: x=maju/pitch, y=roll, z=throttle 0..1000, r=yaw, buttons
            self._master.mav.manual_control_send(
                self._master.target_system, 0, 0, px4_z_from_throttle(throttle), 0, 0
            )
        else:
            # 0 = lepas channel ke remote RC asli (hanya throttle yang diambil alih).
            channels = [0] * 8
            channels[int(THROTTLE_RC_CHANNEL) - 1] = pwm_from_throttle(throttle)
            self._master.mav.rc_channels_override_send(
                self._master.target_system, self._master.target_component, *channels
            )

    def _release_override(self) -> None:
        if self._autopilot == "px4":
            return  # PX4: cukup berhenti mengirim MANUAL_CONTROL
        self._master.mav.rc_channels_override_send(
            self._master.target_system, self._master.target_component, *([0] * 8)
        )

    def _send_gcs_heartbeat(self) -> None:
        mavutil = self._mavutil
        self._master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
        )

    def _shutdown(self) -> None:
        if self._master is None:
            return
        try:
            for _ in range(5):
                self._send_throttle(0.0)
                time.sleep(0.05)
            if self._disarm_on_exit:
                self._send_arm(False)
                for _ in range(4):
                    self._send_throttle(0.0)
                    time.sleep(0.05)
            self._release_override()
        except Exception:
            pass
        with self._lock:
            self._throttle = 0.0
            self._pwm = PWM_NEUTRAL
            self._output = NEUTRAL
        self._close_master()
        self._log("Koneksi Pixhawk ditutup")
