"""YOLOv8 custom-model loading, class mapping, and frame annotation."""
from __future__ import annotations

from pathlib import Path
import re
from typing import Any

import cv2
import torch
from ultralytics import YOLO

from config import (
    CLASS_NAME_MAP,
    GREEN_CLASS_ALIASES,
    MODEL_PATH,
    RED_CLASS_ALIASES,
)


class BuoyDetector:
    """Loads a local Ultralytics .pt model and runs inference on frames."""

    RED_BGR = (45, 55, 235)
    GREEN_BGR = (55, 205, 105)
    OTHER_BGR = (225, 180, 70)

    def __init__(self, model_path: str | Path = MODEL_PATH) -> None:
        self.model_path = Path(model_path)
        if not self.model_path.is_file():
            raise FileNotFoundError(
                f"Model tidak ditemukan: {self.model_path}\n"
                "Letakkan file hasil training Roboflow bernama best.pt di folder weights."
            )

        self.device = 0 if torch.cuda.is_available() else "cpu"
        self.device_label = (
            f"GPU: {torch.cuda.get_device_name(0)}" if torch.cuda.is_available() else "CPU"
        )
        self.model = YOLO(str(self.model_path))
        self.class_names = self._read_class_names(self.model.names)

    @staticmethod
    def _read_class_names(names: Any) -> dict[int, str]:
        if isinstance(names, dict):
            return {int(key): str(value) for key, value in names.items()}
        if isinstance(names, (list, tuple)):
            return {index: str(value) for index, value in enumerate(names)}
        return {}

    @staticmethod
    def _normalise_name(name: str) -> str:
        value = name.strip().lower().replace("_", " ").replace("-", " ")
        return re.sub(r"\s+", " ", value)

    @classmethod
    def _resolve_kind(cls, class_name: str) -> str:
        """Map a model class to red/green using config overrides then aliases."""
        normalised = cls._normalise_name(class_name)
        explicit_map = {
            cls._normalise_name(str(key)): str(value).strip().lower()
            for key, value in CLASS_NAME_MAP.items()
        }
        mapped = explicit_map.get(normalised)
        if mapped in ("red", "green"):
            return mapped

        red_aliases = {cls._normalise_name(value) for value in RED_CLASS_ALIASES}
        green_aliases = {cls._normalise_name(value) for value in GREEN_CLASS_ALIASES}
        if normalised in red_aliases:
            return "red"
        if normalised in green_aliases:
            return "green"
        return "other"

    def detect(
        self,
        frame,
        confidence: float = 0.45,
        image_size: int = 640,
    ) -> tuple[Any, dict[str, Any]]:
        """Return an annotated BGR frame and current-frame detection statistics."""
        results = self.model.predict(
            source=frame,
            conf=float(confidence),
            imgsz=int(image_size),
            device=self.device,
            verbose=False,
        )

        annotated = frame.copy()
        red_count = 0
        green_count = 0
        total_count = 0
        labels: list[str] = []

        if results:
            boxes = results[0].boxes
            if boxes is not None:
                for box in boxes:
                    class_id = int(box.cls[0].item())
                    confidence_value = float(box.conf[0].item())
                    class_name = self.class_names.get(class_id, f"class_{class_id}")
                    kind = self._resolve_kind(class_name)
                    xyxy = box.xyxy[0].tolist()
                    x1, y1, x2, y2 = [int(value) for value in xyxy]

                    if kind == "red":
                        color = self.RED_BGR
                        red_count += 1
                    elif kind == "green":
                        color = self.GREEN_BGR
                        green_count += 1
                    else:
                        color = self.OTHER_BGR

                    total_count += 1
                    labels.append(class_name)
                    percent = int(round(confidence_value * 100))
                    if kind == "red":
                        label = f"MERAH {percent}%"
                        text_color = (255, 255, 255)
                    elif kind == "green":
                        label = f"HIJAU {percent}%"
                        text_color = (20, 20, 20)  # teks gelap agar terbaca di latar hijau
                    else:
                        label = f"{class_name} {percent}%"
                        text_color = (20, 20, 20)

                    # Ukuran garis & teks mengikuti resolusi frame supaya tetap
                    # jelas walau video di GUI ditampilkan lebih kecil dari aslinya.
                    frame_w = annotated.shape[1]
                    box_thickness = max(3, round(frame_w / 260))
                    font = cv2.FONT_HERSHEY_DUPLEX
                    font_scale = max(0.9, frame_w / 1280 * 1.7)
                    thickness = max(2, round(font_scale * 1.4))
                    pad = max(6, round(font_scale * 5))
                    cv2.rectangle(annotated, (x1, y1), (x2, y2), color, box_thickness)

                    (text_w, text_h), baseline = cv2.getTextSize(label, font, font_scale, thickness)
                    box_h = text_h + baseline + pad * 2
                    box_w = text_w + pad * 2
                    # Label di atas kotak; kalau tidak muat, taruh di dalam kotak.
                    label_top = y1 - box_h
                    if label_top < 0:
                        label_top = y1
                    label_left = min(max(0, x1), max(0, annotated.shape[1] - box_w))
                    cv2.rectangle(
                        annotated,
                        (label_left, label_top),
                        (label_left + box_w, label_top + box_h),
                        color,
                        -1,
                    )
                    cv2.putText(
                        annotated,
                        label,
                        (label_left + pad, label_top + pad + text_h),
                        font,
                        font_scale,
                        text_color,
                        thickness,
                        cv2.LINE_AA,
                    )

        stats = {
            "red": red_count,
            "green": green_count,
            "total": total_count,
            "classes": labels,
            "device": self.device_label,
        }
        return annotated, stats