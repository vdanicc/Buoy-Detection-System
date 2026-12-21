"""PySide6 desktop interface: 2 kamera (depan & belakang) + kontrol thruster Pixhawk."""
from __future__ import annotations

import html
import time
from datetime import datetime

import cv2
from PySide6.QtCore import Qt, QSize, QTimer
from PySide6.QtGui import QCloseEvent, QGuiApplication, QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from camera_manager import CameraManager
from config import (
    ATTITUDE_STALE_S,
    AVAILABLE_IMAGE_SIZES,
    CAMERA_STALE_S,
    CAPTURES_DIR,
    CONFIRM_TIME_S,
    DECISION_CAMERAS,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
    DEFAULT_THRUST_PERCENT,
    FRONT_CAMERA_INDEX,
    LOST_HOLD_S,
    MAP_UPDATE_HZ,
    MAVLINK_CONNECTION,
    MAX_THRUST_PERCENT,
    MODEL_PATH,
    REAR_CAMERA_INDEX,
)
from decision import COMMAND_LABELS, FORWARD, NEUTRAL, REVERSE, ThrustDecision
from map_widget import MapWidget  # peta Leaflet (QtWebEngine)
from thruster_controller import ThrusterController
from worker import DetectionWorker

ROLES = ("front",)   # versi satu kamera: hanya kamera depan
ROLE_TITLES = {"front": "KAMERA DEPAN", "rear": "KAMERA BELAKANG"}
NOT_USED = -1


def heading_name(deg: float) -> str:
    """Derajat heading -> arah mata angin (N, NE, E, ...)."""
    names = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
    return names[int(((deg % 360) + 22.5) // 45) % 8]

APP_STYLE = """
QWidget { background-color: #071321; color: #e8f0f8; font-family: 'Segoe UI'; font-size: 10pt; }
QLabel { background: transparent; }
QScrollArea { background: transparent; border: none; }
QScrollBar:vertical { background: transparent; width: 8px; margin: 0; }
QScrollBar::handle:vertical { background: #2b4a66; border-radius: 4px; min-height: 30px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QFrame#header { background: #0b1d31; border: 1px solid #1b3855; border-radius: 14px; }
QFrame#panel { background: #0c1d2e; border: 1px solid #1a3550; border-radius: 14px; }
QFrame#videoPanel { background: #050d16; border: 1px solid #1b3a56; border-radius: 14px; }
QLabel#appTitle { color: #f4f8fc; font-size: 17pt; font-weight: 800; letter-spacing: 1px; }
QLabel#subtitle { color: #91a9c0; font-size: 9pt; }
QLabel#sectionTitle { color: #84a7c7; font-size: 9pt; font-weight: 700; letter-spacing: 1px; }
QLabel#videoTitle { color: #84a7c7; font-size: 9pt; font-weight: 800; letter-spacing: 1px; background: transparent; }
QLabel#fieldLabel { color: #a9bfd3; font-size: 9pt; font-weight: 600; }
QLabel#statusPill { background: #183a55; color: #80d7ff; border-radius: 9px; padding: 7px 13px; font-weight: 800; }
QLabel#statusPill[state='running'] { background: #123e34; color: #63e6ae; }
QLabel#statusPill[state='error'] { background: #4b2029; color: #ff8793; }
QLabel#videoPlaceholder { color: #6e879e; font-size: 13pt; font-weight: 700; background: transparent; }
QFrame#metricCard { background: #10263a; border: 1px solid #20415f; border-radius: 12px; padding: 12px; }
QLabel#metricLabel { color: #8ea8bf; font-size: 9pt; font-weight: 700; letter-spacing: 1px; }
QLabel#metricValue { color: #f1f7fc; font-size: 24pt; font-weight: 800; }
QLabel#redValue { color: #ff6675; font-size: 24pt; font-weight: 800; }
QLabel#greenValue { color: #5de3a1; font-size: 24pt; font-weight: 800; }
QLabel#statusValue { color: #c9d6e2; font-size: 15pt; font-weight: 800; }
QLabel#commandValue { color: #c9d6e2; font-size: 20pt; font-weight: 900; }
QLabel#smallInfo { color: #9bb3c8; font-size: 9pt; }
QLabel#linkInfo { color: #c9d6e2; font-size: 9pt; background: #071625; border: 1px solid #1c3a54; border-radius: 8px; padding: 7px; }
QComboBox { background: #071625; border: 1px solid #294966; border-radius: 8px; padding: 6px 10px; min-height: 24px; }
QComboBox:hover { border-color: #3d83b4; }
QComboBox QAbstractItemView { background: #10263a; selection-background-color: #1d5276; color: #e8f0f8; }
QPushButton { background: #153d5e; color: #f4f8fc; border: 1px solid #2b638d; border-radius: 9px; padding: 8px 10px; min-height: 22px; font-weight: 700; }
QPushButton:hover { background: #1b527b; }
QPushButton:disabled { color: #60758a; background: #162536; border-color: #243648; }
QPushButton#startButton { background: #137a5a; border-color: #23a77e; }
QPushButton#startButton:hover { background: #18936b; }
QPushButton#stopButton { background: #682d38; border-color: #9b4656; }
QPushButton#stopButton:hover { background: #833b49; }
QPushButton#captureButton { background: #25486a; border-color: #467eaa; }
QPushButton#autoButton:checked { background: #137a5a; border-color: #2fd39b; }
QPushButton#estopButton { background: #b3132b; border: 2px solid #ff5a6e; border-radius: 11px; padding: 12px; min-height: 26px; font-size: 13pt; font-weight: 900; }
QPushButton#estopButton:hover { background: #d0193a; }
QSlider::groove:horizontal { height: 6px; background: #1b354c; border-radius: 3px; }
QSlider::handle:horizontal { background: #49b6e8; width: 16px; margin: -5px 0; border-radius: 8px; }
QListWidget { background: #071625; border: 1px solid #1c3a54; border-radius: 8px; padding: 4px; color: #b8c9d8; font-size: 9pt; }
QListWidget::item { padding: 3px; border-bottom: 1px solid #162c40; }
QFrame#footer { background: #091a29; border: 1px solid #18344d; border-radius: 9px; }
QLabel#footerText { color: #7f9ab2; font-size: 9pt; }
"""

COMMAND_COLORS = {FORWARD: "#5de3a1", REVERSE: "#ff6675", NEUTRAL: "#c9d6e2"}
COMMAND_ARROWS = {FORWARD: "▲", REVERSE: "▼", NEUTRAL: "■"}


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Buoy Detection System · Thruster Control")
        self.setMinimumSize(QSize(1100, 680))
        screen = QGuiApplication.primaryScreen()
        if screen is not None:
            area = screen.availableGeometry()
            self.resize(min(1600, area.width() - 40), min(920, area.height() - 60))
        else:
            self.resize(1400, 820)
        self.setStyleSheet(APP_STYLE)

        self.workers: dict[str, DetectionWorker | None] = {role: None for role in ROLES}
        self.last_images: dict[str, QImage | None] = {role: None for role in ROLES}
        self.role_stats: dict[str, dict] = {}
        self.role_errors: dict[str, str] = {}
        self.camera_messages: dict[str, str] = {}
        self.closing = False
        self.refreshing_cameras = False
        self.last_counts = (0, 0, 0)
        self._last_map_update = 0.0

        self.decision = ThrustDecision(
            cameras=tuple(DECISION_CAMERAS),
            confirm_time_s=CONFIRM_TIME_S,
            lost_hold_s=LOST_HOLD_S,
            stale_timeout_s=CAMERA_STALE_S,
        )
        self.controller: ThrusterController | None = None
        self.last_decision = NEUTRAL

        self._build_interface()
        self._refresh_model_path_status()
        self.refresh_cameras()
        for combo in self.camera_combos.values():
            combo.currentIndexChanged.connect(self._update_video_layout)
        self._update_video_layout()

        # Loop kontrol 10 Hz: hitung keputusan & kirim ke thruster.
        self.control_timer = QTimer(self)
        self.control_timer.timeout.connect(self._control_tick)
        self.control_timer.start(100)

        # ESC = EMERGENCY STOP (berfungsi di mana pun fokus keyboard berada).
        self.estop_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self.estop_shortcut.setContext(Qt.ShortcutContext.ApplicationShortcut)
        self.estop_shortcut.activated.connect(self.emergency_stop)

    # ================================================================ UI
    def _build_interface(self) -> None:
        root = QWidget()
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(16, 14, 16, 12)
        root_layout.setSpacing(10)

        # Header
        header = QFrame(objectName="header")
        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(20, 8, 20, 8)
        title_box = QVBoxLayout()
        title_box.addWidget(QLabel("BUOY DETECTION SYSTEM", objectName="appTitle"))
        title_box.addWidget(
            QLabel("YOLOv8 · 2 KAMERA · TELEMETRI PIXHAWK · THRUSTER (HIJAU = MAJU, MERAH = MUNDUR)", objectName="subtitle")
        )
        header_layout.addLayout(title_box)
        header_layout.addStretch(1)
        self.system_status = QLabel("READY", objectName="statusPill")
        self.system_status.setProperty("state", "ready")
        header_layout.addWidget(self.system_status, 0, Qt.AlignmentFlag.AlignVCenter)
        root_layout.addWidget(header)

        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self._scrollable(self._build_sidebar(), 290))
        body.addLayout(self._build_center(), 1)
        body.addWidget(self._scrollable(self._build_thruster_panel(), 330))
        root_layout.addLayout(body, 1)

        # Footer
        footer = QFrame(objectName="footer")
        footer_layout = QHBoxLayout(footer)
        footer_layout.setContentsMargins(12, 7, 12, 7)
        self.footer_camera = QLabel("CAMERA: DISCONNECTED", objectName="footerText")
        self.footer_model = QLabel("MODEL: CHECKING", objectName="footerText")
        self.footer_thruster = QLabel("PIXHAWK: DISCONNECTED", objectName="footerText")
        footer_layout.addWidget(self.footer_camera)
        footer_layout.addStretch(1)
        footer_layout.addWidget(self.footer_model)
        footer_layout.addStretch(1)
        footer_layout.addWidget(self.footer_thruster)
        root_layout.addWidget(footer)

        self.setCentralWidget(root)

    def _build_sidebar(self) -> QFrame:
        sidebar = QFrame(objectName="panel")
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(14, 14, 14, 14)
        side.setSpacing(8)

        side.addWidget(QLabel("CAMERA CONTROL", objectName="sectionTitle"))
        self.camera_combos: dict[str, QComboBox] = {}
        for role in ROLES:
            side.addWidget(QLabel(ROLE_TITLES[role].title(), objectName="fieldLabel"))
            combo = QComboBox()
            self.camera_combos[role] = combo
            side.addWidget(combo)
        self.refresh_button = QPushButton("↻  Refresh Camera")
        self.refresh_button.clicked.connect(self.refresh_cameras)
        side.addWidget(self.refresh_button)
        self.camera_info = QLabel("Camera: not selected", objectName="smallInfo")
        self.camera_info.setWordWrap(True)
        side.addWidget(self.camera_info)

        self._add_separator(side)
        side.addWidget(QLabel("SYSTEM ACTIONS", objectName="sectionTitle"))
        self.start_button = QPushButton("▶  Start Detection", objectName="startButton")
        self.start_button.clicked.connect(self.start_detection)
        side.addWidget(self.start_button)
        self.stop_button = QPushButton("■  Stop Detection", objectName="stopButton")
        self.stop_button.clicked.connect(self.stop_detection)
        self.stop_button.setEnabled(False)
        side.addWidget(self.stop_button)
        self.capture_button = QPushButton("◎  Capture Image", objectName="captureButton")
        self.capture_button.clicked.connect(self.capture_image)
        self.capture_button.setEnabled(False)
        side.addWidget(self.capture_button)

        self._add_separator(side)
        side.addWidget(QLabel("DETECTION SETTINGS", objectName="sectionTitle"))
        conf_row = QHBoxLayout()
        conf_row.addWidget(QLabel("Confidence threshold", objectName="fieldLabel"))
        conf_row.addStretch(1)
        self.confidence_value = QLabel(f"{int(DEFAULT_CONFIDENCE * 100)}%")
        self.confidence_value.setStyleSheet("color: #5cc8f2; font-weight: 800;")
        conf_row.addWidget(self.confidence_value)
        side.addLayout(conf_row)
        self.confidence_slider = QSlider(Qt.Orientation.Horizontal)
        self.confidence_slider.setRange(10, 95)
        self.confidence_slider.setValue(int(DEFAULT_CONFIDENCE * 100))
        self.confidence_slider.valueChanged.connect(self._on_confidence_changed)
        side.addWidget(self.confidence_slider)
        side.addWidget(QLabel("Model input size", objectName="fieldLabel"))
        self.image_size_combo = QComboBox()
        for size in AVAILABLE_IMAGE_SIZES:
            self.image_size_combo.addItem(f"{size} × {size}", size)
        default_index = self.image_size_combo.findData(DEFAULT_IMAGE_SIZE)
        self.image_size_combo.setCurrentIndex(max(0, default_index))
        self.image_size_combo.currentIndexChanged.connect(self._on_settings_changed)
        side.addWidget(self.image_size_combo)

        self._add_separator(side)
        side.addWidget(QLabel("MODEL INFORMATION", objectName="sectionTitle"))
        self.model_status_label = QLabel("MODEL: NOT LOADED", objectName="smallInfo")
        self.model_status_label.setWordWrap(True)
        side.addWidget(self.model_status_label)
        self.model_path_label = QLabel(f"Weights: {MODEL_PATH.name}", objectName="smallInfo")
        self.model_path_label.setWordWrap(True)
        side.addWidget(self.model_path_label)
        self.device_label = QLabel("Device: -", objectName="smallInfo")
        self.device_label.setWordWrap(True)
        side.addWidget(self.device_label)

        side.addStretch(1)
        side.addWidget(QLabel("LOCAL INFERENCE · YOLO / OPENCV", objectName="smallInfo"))
        return sidebar

    def _build_center(self) -> QVBoxLayout:
        center = QVBoxLayout()
        center.setSpacing(10)

        videos = QHBoxLayout()
        videos.setSpacing(10)
        self.video_labels: dict[str, QLabel] = {}
        self.video_titles: dict[str, QLabel] = {}
        self.video_panels: dict[str, QFrame] = {}
        for role in ROLES:
            panel = QFrame(objectName="videoPanel")
            layout = QVBoxLayout(panel)
            layout.setContentsMargins(8, 6, 8, 8)
            layout.setSpacing(4)
            title = QLabel(f"{ROLE_TITLES[role]} · OFF", objectName="videoTitle")
            self.video_titles[role] = title
            self.video_panels[role] = panel
            layout.addWidget(title)
            label = QLabel("NO CAMERA", objectName="videoPlaceholder")
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            label.setMinimumSize(320, 240)
            label.setStyleSheet("background: #050d16; border-radius: 9px;")
            self.video_labels[role] = label
            layout.addWidget(label, 1)
            videos.addWidget(panel, 1)

        # Panel peta Leaflet di sebelah video (posisi kapal dari GPS Pixhawk)
        map_panel = QFrame(objectName="videoPanel")
        map_layout = QVBoxLayout(map_panel)
        map_layout.setContentsMargins(8, 6, 8, 8)
        map_layout.setSpacing(4)
        self.map_title = QLabel("PETA · MENUNGGU GPS", objectName="videoTitle")
        map_layout.addWidget(self.map_title)
        self.map_widget = MapWidget()
        self.map_widget.setMinimumSize(280, 200)
        map_layout.addWidget(self.map_widget, 1)
        videos.addWidget(map_panel, 1)
        center.addLayout(videos, 1)
        center.setStretch(0, 1)

        metrics = QHBoxLayout()
        metrics.setSpacing(10)
        self.red_metric = self._metric_card("RED BUOY", "0", "redValue")
        self.green_metric = self._metric_card("GREEN BUOY", "0", "greenValue")
        self.total_metric = self._metric_card("TOTAL OBJEK", "0", "metricValue")
        self.fps_metric = self._metric_card("FPS (DEPAN / BELAKANG)", "0 / 0", "metricValue")  # tidak ditampilkan; FPS ada di judul video
        self.command_metric = self._metric_card("KEPUTUSAN", "■ NETRAL", "commandValue")
        metrics.addWidget(self.red_metric, 2)
        metrics.addWidget(self.green_metric, 2)
        metrics.addWidget(self.command_metric, 3)
        center.addLayout(metrics)

        # Telemetri attitude dari Pixhawk (pesan MAVLink ATTITUDE)
        attitude = QHBoxLayout()
        attitude.setSpacing(10)
        self.roll_metric = self._metric_card("ROLL (°)", "-", "metricValue")
        self.pitch_metric = self._metric_card("PITCH (°)", "-", "metricValue")
        self.yaw_metric = self._metric_card("YAW (°)", "-", "metricValue")
        self.attitude_status_metric = self._metric_card("TELEMETRI PIXHAWK", "DISCONNECTED", "statusValue")
        for card in (self.roll_metric, self.pitch_metric, self.yaw_metric):
            attitude.addWidget(card, 2)
        attitude.addWidget(self.attitude_status_metric, 3)
        center.addLayout(attitude)
        return center

    def _build_thruster_panel(self) -> QFrame:
        panel = QFrame(objectName="panel")
        right = QVBoxLayout(panel)
        right.setContentsMargins(14, 14, 14, 14)
        right.setSpacing(8)

        right.addWidget(QLabel("PIXHAWK / THRUSTER", objectName="sectionTitle"))
        self.link_label = QLabel(f"Port: {MAVLINK_CONNECTION}\nStatus: DISCONNECTED", objectName="linkInfo")
        self.link_label.setWordWrap(True)
        right.addWidget(self.link_label)

        self.connect_button = QPushButton("⟳  Connect Pixhawk")
        self.connect_button.clicked.connect(self.toggle_pixhawk_connection)
        right.addWidget(self.connect_button)

        arm_row = QHBoxLayout()
        self.arm_button = QPushButton("ARM", objectName="startButton")
        self.arm_button.clicked.connect(self.arm_vehicle)
        self.disarm_button = QPushButton("DISARM", objectName="stopButton")
        self.disarm_button.clicked.connect(self.disarm_vehicle)
        arm_row.addWidget(self.arm_button)
        arm_row.addWidget(self.disarm_button)
        right.addLayout(arm_row)

        self.auto_button = QPushButton("AUTO THRUST: OFF", objectName="autoButton")
        self.auto_button.setCheckable(True)
        self.auto_button.toggled.connect(self._on_auto_toggled)
        right.addWidget(self.auto_button)

        thrust_row = QHBoxLayout()
        thrust_row.addWidget(QLabel("Tenaga thruster", objectName="fieldLabel"))
        thrust_row.addStretch(1)
        self.thrust_value = QLabel(f"{DEFAULT_THRUST_PERCENT}%")
        self.thrust_value.setStyleSheet("color: #5cc8f2; font-weight: 800;")
        thrust_row.addWidget(self.thrust_value)
        right.addLayout(thrust_row)
        self.thrust_slider = QSlider(Qt.Orientation.Horizontal)
        self.thrust_slider.setRange(0, int(MAX_THRUST_PERCENT))
        self.thrust_slider.setValue(int(DEFAULT_THRUST_PERCENT))
        self.thrust_slider.valueChanged.connect(self._on_thrust_changed)
        right.addWidget(self.thrust_slider)

        self.output_label = QLabel("Output: - · NETRAL", objectName="linkInfo")
        self.output_label.setWordWrap(True)
        right.addWidget(self.output_label)

        self.estop_button = QPushButton("⛔  EMERGENCY STOP  (Esc)", objectName="estopButton")
        self.estop_button.clicked.connect(self.emergency_stop)
        right.addWidget(self.estop_button)

        self._add_separator(right)
        right.addWidget(QLabel("EVENT LOG", objectName="sectionTitle"))
        self.event_log = QListWidget()
        self.event_log.setMinimumHeight(150)
        self.event_log.setWordWrap(True)
        self.event_log.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        right.addWidget(self.event_log, 1)
        self._update_thruster_buttons()
        return panel

    @staticmethod
    def _scrollable(panel: QWidget, width: int) -> QScrollArea:
        """Bungkus panel samping agar bisa di-scroll (tidak terhimpit di layar kecil)."""
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFixedWidth(width)
        scroll.setWidget(panel)
        return scroll

    @staticmethod
    def _add_separator(layout) -> None:
        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setStyleSheet("color: #203b53; background: #203b53; max-height: 1px;")
        layout.addWidget(line)

    @staticmethod
    def _metric_card(title: str, value: str, value_object_name: str) -> QFrame:
        card = QFrame(objectName="metricCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 8, 14, 8)
        layout.setSpacing(2)
        label = QLabel(title, objectName="metricLabel")
        number = QLabel(value, objectName=value_object_name)
        layout.addWidget(label)
        layout.addWidget(number)
        card.value_label = number
        return card

    def _log(self, text: str, with_time: bool = True) -> None:
        line = f"{datetime.now().strftime('%H:%M:%S')}  {text}" if with_time else text
        self.event_log.insertItem(0, line)
        while self.event_log.count() > 60:
            self.event_log.takeItem(self.event_log.count() - 1)

    # =========================================================== cameras
    def _refresh_model_path_status(self) -> None:
        if MODEL_PATH.is_file():
            self.model_path_label.setText(f"Weights found: {MODEL_PATH.name}")
            self.model_status_label.setText("MODEL: READY TO LOAD")
            self.footer_model.setText("MODEL: FILE FOUND")
        else:
            self.model_path_label.setText(f"Missing: {MODEL_PATH}")
            self.model_status_label.setText("MODEL: best.pt belum ditemukan. Preview kamera tetap bisa digunakan.")
            self.footer_model.setText("MODEL: FILE NOT FOUND")

    def refresh_cameras(self) -> None:
        if self._any_worker_running():
            return
        self.refreshing_cameras = True
        previous = {role: combo.currentData() for role, combo in self.camera_combos.items()}
        defaults = {"front": FRONT_CAMERA_INDEX, "rear": REAR_CAMERA_INDEX}
        self.camera_info.setText("Scanning camera indexes...")
        self.refresh_button.setEnabled(False)
        try:
            cameras = CameraManager.list_available_cameras()
            for role, combo in self.camera_combos.items():
                combo.clear()
                combo.addItem("— Tidak dipakai —", NOT_USED)
                for camera in cameras:
                    combo.addItem(f"{camera['name']}  ·  {camera['backend']}", int(camera["index"]))
                wanted = previous[role] if previous[role] not in (None, NOT_USED) else defaults[role]
                idx = combo.findData(wanted)
                if idx < 0:
                    # Indeks default tidak ada: pilih kamera pertama yang belum dipakai.
                    taken = {c.currentData() for r, c in self.camera_combos.items() if r != role}
                    free = [int(cam["index"]) for cam in cameras if int(cam["index"]) not in taken]
                    idx = combo.findData(free[0]) if free else 0
                combo.setCurrentIndex(idx)
            if cameras:
                self.camera_info.setText(
                    f"{len(cameras)} kamera terdeteksi. Pilih indeks berbeda untuk depan & belakang."
                )
            else:
                self.camera_info.setText("Tidak ada kamera. Colokkan kamera lalu Refresh.")
        except Exception as exc:
            self.camera_info.setText(f"Camera scan error: {exc}")
        finally:
            self.refresh_button.setEnabled(True)
            self.refreshing_cameras = False

    def _update_video_layout(self, *_args) -> None:
        """Dua panel kamera (depan & belakang) selalu ditampilkan."""
        for panel in self.video_panels.values():
            panel.setVisible(True)

    def _on_confidence_changed(self, value: int) -> None:
        self.confidence_value.setText(f"{value}%")
        self._on_settings_changed()

    def _on_settings_changed(self, *_args) -> None:
        for worker in self.workers.values():
            if worker is not None and worker.isRunning():
                worker.update_settings(
                    self.confidence_slider.value() / 100.0,
                    int(self.image_size_combo.currentData()),
                )

    def _any_worker_running(self) -> bool:
        return any(w is not None for w in self.workers.values())

    def start_detection(self) -> None:
        if self._any_worker_running():
            return
        selected = {role: self.camera_combos[role].currentData() for role in ROLES}
        selected = {r: i for r, i in selected.items() if i not in (None, NOT_USED)}
        if not selected:
            QMessageBox.warning(self, "Camera", "Pilih minimal satu kamera (depan atau belakang).")
            return
        if len(set(selected.values())) != len(selected):
            QMessageBox.warning(self, "Camera", "Kamera depan dan belakang tidak boleh indeks yang sama.")
            return

        self.role_errors.clear()
        self.role_stats.clear()
        self.decision.reset()
        for role, index in selected.items():
            self._start_worker(role, int(index))

        self.start_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self.refresh_button.setEnabled(False)
        for combo in self.camera_combos.values():
            combo.setEnabled(False)
        self._set_status("STARTING", "ready")

    def _start_worker(self, role: str, camera_index: int) -> None:
        worker = DetectionWorker(
            camera_index=camera_index,
            role=role,
            confidence=self.confidence_slider.value() / 100.0,
            image_size=int(self.image_size_combo.currentData()),
        )
        worker.frame_ready.connect(self._on_frame_ready)
        worker.stats_updated.connect(self._on_stats_updated)
        worker.model_status.connect(self._on_model_status)
        worker.camera_status.connect(self._on_camera_status)
        worker.error_occurred.connect(self._on_worker_error)
        worker.finished.connect(lambda r=role: self._on_worker_finished(r))
        self.workers[role] = worker
        self.video_titles[role].setText(f"{ROLE_TITLES[role]} · OPENING INDEX {camera_index}")
        worker.start()

    def stop_detection(self) -> None:
        running = False
        for worker in self.workers.values():
            if worker is not None and worker.isRunning():
                worker.stop()
                running = True
        self.stop_button.setEnabled(False)
        if running:
            self._set_status("STOPPING", "ready")
        else:
            self._set_idle_state()

    def _on_frame_ready(self, role: str, image: QImage) -> None:
        self.last_images[role] = image
        self._show_image(role)
        self.capture_button.setEnabled(True)

    def _show_image(self, role: str) -> None:
        image = self.last_images.get(role)
        label = self.video_labels[role]
        if image is None:
            return
        label.setPixmap(
            QPixmap.fromImage(image).scaled(
                label.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
        )

    def _on_stats_updated(self, role: str, stats: dict) -> None:
        stats = dict(stats)
        stats["received"] = time.monotonic()
        self.role_stats[role] = stats
        self.decision.update(role, int(stats.get("red", 0)), int(stats.get("green", 0)), stats["received"])
        self.device_label.setText(f"Device: {stats.get('device', '-')}")
        self.video_titles[role].setText(
            f"{ROLE_TITLES[role]} · R {stats.get('red', 0)}  G {stats.get('green', 0)} · {float(stats.get('fps', 0.0)):.1f} FPS"
        )

    def _on_model_status(self, role: str, loaded: bool, message: str) -> None:
        self.model_status_label.setText(message)
        self.footer_model.setText("MODEL: LOADED" if loaded else "MODEL: ERROR / MISSING")
        if not loaded:
            self._log(f"[{role}] {message}")

    def _on_camera_status(self, role: str, message: str) -> None:
        self.camera_messages[role] = message
        parts = [
            f"{'DEPAN' if r == 'front' else 'BELAKANG'}: {self.camera_messages[r]}"
            for r in ROLES
            if self.camera_messages.get(r)
        ]
        self.footer_camera.setText("   |   ".join(parts))
        if "CONNECTED" in message:
            self._set_status("RUNNING", "running")

    def _on_worker_error(self, role: str, message: str) -> None:
        self.role_errors[role] = message
        self._set_status("ERROR", "error")
        self._log(f"[{ROLE_TITLES[role]}] {message}")

    def _on_worker_finished(self, role: str) -> None:
        worker = self.workers.get(role)
        self.workers[role] = None
        if worker is not None:
            worker.deleteLater()
        self.decision.forget(role)
        self.role_stats.pop(role, None)
        self.video_titles[role].setText(f"{ROLE_TITLES[role]} · OFF")
        if self.closing:
            return
        if self._any_worker_running():
            return  # kamera lain masih jalan
        if self.role_errors:
            self._set_status("ERROR", "error")
        else:
            self._set_idle_state()
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.capture_button.setEnabled(False)
        self.refresh_button.setEnabled(True)
        for combo in self.camera_combos.values():
            combo.setEnabled(True)

    def _set_idle_state(self) -> None:
        self._set_status("READY", "ready")
        self.footer_camera.setText("CAMERA: DISCONNECTED")
        self.camera_messages.clear()
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.capture_button.setEnabled(False)

    def _set_status(self, text: str, state: str) -> None:
        self.system_status.setText(text)
        self.system_status.setProperty("state", state)
        self.system_status.style().unpolish(self.system_status)
        self.system_status.style().polish(self.system_status)

    def capture_image(self) -> None:
        CAPTURES_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        saved = []
        for role, worker in self.workers.items():
            if worker is None:
                continue
            frame = worker.get_latest_frame()
            if frame is None:
                continue
            filename = f"buoy_{role}_{stamp}.jpg"
            if cv2.imwrite(str(CAPTURES_DIR / filename), frame):
                saved.append(filename)
        if saved:
            self._log("CAPTURE: " + ", ".join(saved))
        else:
            QMessageBox.information(self, "Capture", "Belum ada frame kamera untuk disimpan.")

    # ========================================================== thruster
    def toggle_pixhawk_connection(self) -> None:
        if self.controller is None:
            self.controller = ThrusterController(thrust_percent=self.thrust_slider.value())
            self.controller.start()
            self._log(f"Menghubungkan Pixhawk ({MAVLINK_CONNECTION})...")
        else:
            self.auto_button.setChecked(False)
            self.controller.stop(disarm=True)
            for msg in self.controller.pop_messages():
                self._log(msg, with_time=False)
            self.controller = None
            self._log("Pixhawk diputus (netral + disarm)")
        self._update_thruster_buttons()

    def _controller_connected(self) -> bool:
        return self.controller is not None and bool(self.controller.status().get("connected"))

    def arm_vehicle(self) -> None:
        if not self._controller_connected():
            QMessageBox.warning(self, "Pixhawk", "Pixhawk belum terhubung.")
            return
        answer = QMessageBox.question(
            self,
            "ARM thruster",
            "Pastikan tidak ada tangan/benda di dekat baling-baling thruster.\n"
            "ARM sekarang? (thruster tetap NETRAL sampai AUTO THRUST dinyalakan)",
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.controller.arm()

    def disarm_vehicle(self) -> None:
        self.auto_button.setChecked(False)
        if self.controller is not None:
            self.controller.disarm()

    def emergency_stop(self) -> None:
        self.auto_button.setChecked(False)
        if self.controller is not None:
            self.controller.emergency_stop()
        self._log("⛔ EMERGENCY STOP")

    def _on_auto_toggled(self, checked: bool) -> None:
        if checked and not self._controller_connected():
            self.auto_button.blockSignals(True)
            self.auto_button.setChecked(False)
            self.auto_button.blockSignals(False)
            QMessageBox.warning(self, "Auto thrust", "Hubungkan Pixhawk terlebih dahulu.")
            return
        self.auto_button.setText("AUTO THRUST: ON" if checked else "AUTO THRUST: OFF")
        self._log("AUTO THRUST ON" if checked else "AUTO THRUST OFF (netral)")

    def _on_thrust_changed(self, value: int) -> None:
        self.thrust_value.setText(f"{value}%")
        if self.controller is not None:
            self.controller.set_thrust_percent(value)

    def _update_thruster_buttons(self) -> None:
        has = self.controller is not None
        self.connect_button.setText("✕  Disconnect Pixhawk" if has else "⟳  Connect Pixhawk")
        self.arm_button.setEnabled(has)
        self.disarm_button.setEnabled(has)
        self.auto_button.setEnabled(has)

    def _update_attitude(self, st: dict | None) -> None:
        """Tampilkan roll/pitch/yaw (derajat) dari Pixhawk; "-" jika belum ada / basi."""
        status_label = self.attitude_status_metric.value_label
        has_link = st is not None and bool(st.get("connected"))
        fresh = (
            has_link
            and st.get("roll") is not None
            and float(st.get("attitude_age", float("inf"))) <= ATTITUDE_STALE_S
        )
        if fresh:
            self.roll_metric.value_label.setText(f"{st['roll']:+.1f}")
            self.pitch_metric.value_label.setText(f"{st['pitch']:+.1f}")
            self.yaw_metric.value_label.setText(f"{st['yaw']:+.1f}")
            status_label.setText("LIVE")
            status_label.setStyleSheet("color: #5de3a1;")
            status_label.setToolTip(f"Data terakhir {float(st['attitude_age']) * 1000:.0f} ms lalu")
            return
        for card in (self.roll_metric, self.pitch_metric, self.yaw_metric):
            card.value_label.setText("-")
        if has_link:
            status_label.setText("NO DATA")
            status_label.setStyleSheet("color: #ffcc66;")
            status_label.setToolTip("Pixhawk terhubung tetapi pesan ATTITUDE belum/tidak masuk")
        else:
            status_label.setText("DISCONNECTED")
            status_label.setStyleSheet("color: #c9d6e2;")
            status_label.setToolTip("Klik Connect Pixhawk")

    def _update_map(self, st: dict) -> None:
        """Kirim posisi + arah kapal ke peta (dibatasi MAP_UPDATE_HZ per detik)."""
        now = time.monotonic()
        if now - self._last_map_update < 1.0 / max(0.5, float(MAP_UPDATE_HZ)):
            return
        self._last_map_update = now
        pos = st.get("position")
        heading = st.get("heading") if st.get("roll") is not None and st.get("attitude_age", 99) <= ATTITUDE_STALE_S else None
        fix, sats, hdop = st.get("gps_fix_name", "-"), st.get("gps_sats"), st.get("gps_hdop")
        gps_text = f"GPS <b>{html.escape(str(fix))}</b>" + (f" · {sats} satelit" if sats is not None else "") \
            + (f" · HDOP {hdop:.1f}" if hdop is not None else "")
        if pos is not None:
            lat, lon = pos
            info = gps_text + (f"<br><span class='muted'>heading {heading:05.1f}° {heading_name(heading)}</span>"
                               if heading is not None else "")
            self.map_title.setText(f"PETA · {lat:.6f}, {lon:.6f} · GPS {fix}")
        else:
            info = gps_text + "<br><span class='muted'>Menunggu posisi GPS ...</span>"
            self.map_title.setText(f"PETA · MENUNGGU GPS ({fix})")
        self.map_widget.update_boat(pos, heading, info)

    def _control_tick(self) -> None:
        now = time.monotonic()
        command = self.decision.compute(now)

        if command != self.last_decision:
            self._log(f"Keputusan: {COMMAND_LABELS[command]} ({self.decision.reason})")
            self.last_decision = command

        # Tampilan metrik gabungan
        fresh = {r: s for r, s in self.role_stats.items() if now - s["received"] <= CAMERA_STALE_S}
        red = sum(int(s.get("red", 0)) for s in fresh.values())
        green = sum(int(s.get("green", 0)) for s in fresh.values())
        total = sum(int(s.get("total", 0)) for s in fresh.values())
        fps_f = float(fresh.get("front", {}).get("fps", 0.0))
        fps_r = float(fresh.get("rear", {}).get("fps", 0.0))
        self.red_metric.value_label.setText(str(red))
        self.green_metric.value_label.setText(str(green))
        self.total_metric.value_label.setText(str(total))
        self.fps_metric.value_label.setText(f"{fps_f:.0f} / {fps_r:.0f}")
        cmd_label = self.command_metric.value_label
        cmd_label.setText(f"{COMMAND_ARROWS[command]} {COMMAND_LABELS[command]}")
        cmd_label.setStyleSheet(f"color: {COMMAND_COLORS[command]};")
        cmd_label.setToolTip(self.decision.reason)

        # Kirim ke thruster (selalu dikirim agar watchdog tidak aktif)
        if self.controller is not None:
            auto = self.auto_button.isChecked()
            self.controller.set_command(command if auto else NEUTRAL)
            st = self.controller.status()
            self._update_attitude(st)
            self._update_map(st)
            for msg in self.controller.pop_messages():
                self._log(msg, with_time=False)
            if auto and not st["connected"]:
                self.auto_button.setChecked(False)
                self._log("Link Pixhawk putus -> AUTO OFF")
            link = "CONNECTED" if st["connected"] else "MENCARI / PUTUS"
            self.link_label.setText(
                f"Port: {st['port'] or MAVLINK_CONNECTION}\n"
                f"Status: {link} · {st['autopilot'].upper()}\n"
                f"Mode: {st['mode']} · {'ARMED' if st['armed'] else 'DISARMED'}"
                + (f"\n⚠ {st['error']}" if st["error"] and not st["connected"] else "")
            )
            out = st["output"]
            extra = " · WATCHDOG" if st["watchdog"] else ""
            self.output_label.setText(
                f"Output: {st['signal']} · {COMMAND_LABELS.get(out, out)}{extra}\n"
                f"Alasan: {self.decision.reason if auto else 'AUTO OFF'}"
            )
            self.output_label.setStyleSheet(f"color: {COMMAND_COLORS.get(out, '#c9d6e2')};")
            self.footer_thruster.setText(
                f"PIXHAWK: {link} · {st['mode']} · {'ARMED' if st['armed'] else 'DISARMED'} · {st['signal']}"
            )
        else:
            self._update_attitude(None)
            if time.monotonic() - self._last_map_update >= 1.0:
                self._last_map_update = time.monotonic()
                self.map_title.setText("PETA · PIXHAWK BELUM TERHUBUNG")
                self.map_widget.update_boat(None, None, "<span class='muted'>Pixhawk belum terhubung</span>")
            self.link_label.setText(f"Port: {MAVLINK_CONNECTION}\nStatus: DISCONNECTED")
            self.output_label.setText("Output: - (Pixhawk belum terhubung)")
            self.footer_thruster.setText("PIXHAWK: DISCONNECTED")

    # ============================================================ window
    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        for role in ROLES:
            self._show_image(role)

    def closeEvent(self, event: QCloseEvent) -> None:
        self.closing = True
        self.control_timer.stop()
        self.map_widget.shutdown()
        if self.controller is not None:
            self.controller.stop(disarm=True)
            self.controller = None
        for worker in self.workers.values():
            if worker is not None and worker.isRunning():
                worker.stop()
        for worker in self.workers.values():
            if worker is not None:
                # Tunggu inferensi selesai & kamera dilepas sebelum keluar.
                worker.wait()
        event.accept()