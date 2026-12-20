"""Mode TANPA GUI untuk mini PC di kapal: 2 kamera + YOLO + thruster.

Contoh:
    # Uji logika saja, tanpa Pixhawk (thruster tidak disentuh):
    python run_headless.py --dry-run --show

    # Operasi penuh: sambung Pixhawk, ARM otomatis, thruster bergerak:
    python run_headless.py --arm --percent 30

    # Hanya kamera depan:
    python run_headless.py --rear -1 --arm

Tanpa --arm, program terhubung ke Pixhawk tetapi Anda harus ARM sendiri
(lewat remote RC / Mission Planner). Ctrl+C = netral + disarm + keluar.
"""
from __future__ import annotations

import argparse
import threading
import time

import cv2

from camera_manager import CameraManager
from config import (
    CAMERA_FRAME_HEIGHT,
    CAMERA_FRAME_WIDTH,
    CAMERA_STALE_S,
    CONFIRM_TIME_S,
    DECISION_CAMERAS,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
    DEFAULT_THRUST_PERCENT,
    FRONT_CAMERA_INDEX,
    LOST_HOLD_S,
    MAVLINK_CONNECTION,
    REAR_CAMERA_INDEX,
)
from decision import COMMAND_LABELS, NEUTRAL, ThrustDecision


class CameraLoop(threading.Thread):
    """Baca kamera + deteksi YOLO terus-menerus di thread sendiri."""

    def __init__(self, role: str, index: int, decision: ThrustDecision, lock: threading.Lock,
                 confidence: float, imgsz: int, show: bool) -> None:
        super().__init__(name=f"cam-{role}", daemon=True)
        self.role, self.index = role, index
        self.decision, self.lock = decision, lock
        self.confidence, self.imgsz, self.show = confidence, imgsz, show
        self.stop_event = threading.Event()
        self.latest_frame = None
        self.fps = 0.0
        self.error = ""

    def run(self) -> None:
        from detector import BuoyDetector  # import berat, di thread

        cap, backend = CameraManager.open_camera(self.index)
        if cap is None:
            self.error = f"Kamera {self.role} (indeks {self.index}) gagal dibuka"
            print(self.error)
            return
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_FRAME_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_FRAME_HEIGHT)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print(f"[{self.role}] kamera {self.index} terbuka ({backend})")
        try:
            detector = BuoyDetector()
        except Exception as exc:
            self.error = f"Model gagal dimuat: {exc}"
            print(self.error)
            cap.release()
            return
        prev = time.perf_counter()
        try:
            while not self.stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    self.error = f"Kamera {self.role} gagal membaca frame"
                    print(self.error)
                    break
                annotated, stats = detector.detect(frame, self.confidence, self.imgsz)
                with self.lock:
                    self.decision.update(self.role, stats["red"], stats["green"], time.monotonic())
                now = time.perf_counter()
                inst = 1.0 / max(now - prev, 1e-6)
                prev = now
                self.fps = inst if self.fps == 0 else 0.85 * self.fps + 0.15 * inst
                if self.show:
                    self.latest_frame = annotated
        finally:
            cap.release()


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--front", type=int, default=FRONT_CAMERA_INDEX, help="indeks kamera depan (-1 = tidak dipakai)")
    p.add_argument("--rear", type=int, default=REAR_CAMERA_INDEX, help="indeks kamera belakang (-1 = tidak dipakai)")
    p.add_argument("--port", default=MAVLINK_CONNECTION, help="port Pixhawk (COM5, /dev/ttyACM0, auto, udpin:...)")
    p.add_argument("--percent", type=float, default=DEFAULT_THRUST_PERCENT, help="tenaga thruster (persen)")
    p.add_argument("--conf", type=float, default=DEFAULT_CONFIDENCE, help="confidence threshold 0-1")
    p.add_argument("--imgsz", type=int, default=DEFAULT_IMAGE_SIZE, help="ukuran input YOLO")
    p.add_argument("--arm", action="store_true", help="ARM otomatis setelah terhubung (thruster LANGSUNG aktif)")
    p.add_argument("--dry-run", action="store_true", help="tanpa Pixhawk, hanya cetak keputusan")
    p.add_argument("--show", action="store_true", help="tampilkan jendela video (butuh monitor/remote desktop)")
    args = p.parse_args()

    decision = ThrustDecision(
        cameras=tuple(DECISION_CAMERAS), confirm_time_s=CONFIRM_TIME_S,
        lost_hold_s=LOST_HOLD_S, stale_timeout_s=CAMERA_STALE_S,
    )
    lock = threading.Lock()
    loops = [
        CameraLoop(role, idx, decision, lock, args.conf, args.imgsz, args.show)
        for role, idx in (("front", args.front), ("rear", args.rear)) if idx >= 0
    ]
    if not loops:
        print("Tidak ada kamera dipilih.")
        return 1
    if len({loop.index for loop in loops}) != len(loops):
        print("Indeks kamera depan dan belakang tidak boleh sama.")
        return 1

    ctrl = None
    if not args.dry_run:
        from thruster_controller import ThrusterController

        ctrl = ThrusterController(connection=args.port, thrust_percent=args.percent)
        ctrl.start()

    for loop in loops:
        loop.start()

    arm_attempts = 0
    last_arm_try = 0.0
    last_print = 0.0
    last_cmd = None
    try:
        while True:
            now = time.monotonic()
            with lock:
                cmd = decision.compute(now)
                reason = decision.reason
                red, green, fresh = decision.totals(now)

            if cmd != last_cmd:
                print(f"\n>> KEPUTUSAN: {COMMAND_LABELS[cmd]}  ({reason})")
                last_cmd = cmd

            if ctrl is not None:
                ctrl.set_command(cmd)
                for msg in ctrl.pop_messages():
                    print(msg)
                st = ctrl.status()
                # ARM otomatis: maksimal 3 percobaan, hanya di awal.
                if args.arm and st["connected"] and not st["armed"] and arm_attempts < 3 \
                        and now - last_arm_try > 5.0:
                    arm_attempts += 1
                    last_arm_try = now
                    print(f"ARM otomatis (percobaan {arm_attempts}/3)")
                    ctrl.arm()
                if st["armed"]:
                    arm_attempts = 3  # sudah pernah armed: jangan re-arm otomatis

            if now - last_print > 1.0:
                last_print = now
                fps = " ".join(f"{l.role}:{l.fps:4.1f}fps" for l in loops)
                if ctrl is not None:
                    st = ctrl.status()
                    link = f"{st['autopilot'].upper()}={'OK' if st['connected'] else '--'} {st['mode']} " \
                           f"{'ARMED' if st['armed'] else 'DISARMED'} {st['signal']}"
                    if st["roll"] is not None and st["attitude_age"] <= 1.0:
                        link += f" | R{st['roll']:+.1f} P{st['pitch']:+.1f} Y{st['yaw']:+.1f}"
                    else:
                        link += " | attitude=-"
                else:
                    link = "DRY-RUN"
                print(f"\rR={red} G={green} cams={','.join(fresh) or '-'} | {COMMAND_LABELS[cmd]:<6} | {link} | {fps}   ", end="")

            if args.show:
                for loop in loops:
                    if loop.latest_frame is not None:
                        cv2.imshow(f"Kamera {loop.role}", loop.latest_frame)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break

            if all(not l.is_alive() for l in loops):
                print("\nSemua kamera berhenti.")
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nCtrl+C -> berhenti")
    finally:
        if ctrl is not None:
            ctrl.set_command(NEUTRAL)
            ctrl.stop(disarm=True)
            for msg in ctrl.pop_messages():
                print(msg)
        for loop in loops:
            loop.stop_event.set()
        for loop in loops:
            loop.join(timeout=3)
        if args.show:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
