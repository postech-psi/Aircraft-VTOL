from __future__ import annotations

import math
import time
from typing import Any

from PySide6.QtCore import Qt
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import QComboBox, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget

from drone_dashboard.telemetry.camera_frame import CameraFrame

try:
    import numpy as np
except ImportError:  # pragma: no cover - depth preview remains optional.
    np = None


class CameraPanel(QWidget):
    """Collapsible color/depth preview for Gazebo or a RealSense camera."""

    def __init__(self, dashboard_config: dict[str, Any], mode: str, collapsed: bool = False) -> None:
        super().__init__()
        self._collapsed = False
        self._source_pixmap: QPixmap | None = None
        self._last_received: dict[str, float] = {"color": -1.0, "depth": -1.0}
        self._frames: dict[str, CameraFrame | None] = {"color": None, "depth": None}
        self._topics = self._configured_topics(dashboard_config, mode)
        self._stale_after_s = float(dashboard_config.get("camera", {}).get("stale_after_s", 2.0))

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(6)

        toolbar = QHBoxLayout()
        self.toggle_button = QPushButton("Hide Camera")
        self.stream_combo = QComboBox()
        self.stream_combo.addItem("Color", "color")
        self.stream_combo.addItem("Depth", "depth")
        self.status_label = QLabel("Waiting for camera")
        self.status_label.setObjectName("cameraStatus")
        toolbar.addWidget(self.toggle_button)
        toolbar.addWidget(self.stream_combo)
        toolbar.addWidget(self.status_label, 1)
        root.addLayout(toolbar)

        self.preview = QLabel("Waiting for image data")
        self.preview.setObjectName("cameraPreview")
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setMinimumHeight(190)
        self.preview.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        root.addWidget(self.preview, 1)

        self.toggle_button.clicked.connect(self.toggle)
        self.stream_combo.currentIndexChanged.connect(self._refresh_selected)
        if collapsed:
            self.toggle()

    @staticmethod
    def _configured_topics(config: dict[str, Any], mode: str) -> dict[str, str]:
        camera_cfg = config.get("camera", {})
        selected = camera_cfg.get("simulation" if mode == "sim" else "real", {})
        return {
            "color": str(selected.get("color_topic", "/vtol/camera" if mode == "sim" else "/camera/camera/color/image_raw")),
            "depth": str(selected.get("depth_topic", "/vtol/depth" if mode == "sim" else "/camera/camera/depth/image_rect_raw")),
        }

    def update_frames(self, frames: dict[str, CameraFrame | None]) -> None:
        self._frames = frames
        selected = str(self.stream_combo.currentData())
        frame = frames.get(selected)
        if frame is None:
            self.status_label.setText(f"Waiting: {self._topics[selected]}")
            return
        age = max(0.0, time.monotonic() - frame.received_at)
        prefix = "STALE  " if age > self._stale_after_s else ""
        self.status_label.setText(f"{prefix}{frame.width} x {frame.height}  {frame.encoding}  {frame.topic}")
        if self._last_received[selected] == frame.received_at:
            return
        self._last_received[selected] = frame.received_at
        self._show_frame(frame)

    def toggle(self) -> None:
        self._collapsed = not self._collapsed
        self.preview.setVisible(not self._collapsed)
        self.stream_combo.setVisible(not self._collapsed)
        self.toggle_button.setText("Show Camera" if self._collapsed else "Hide Camera")

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt override
        super().resizeEvent(event)
        self._scale_pixmap()

    def _refresh_selected(self) -> None:
        selected = str(self.stream_combo.currentData())
        self._last_received[selected] = -1.0
        frame = self._frames.get(selected)
        if frame is None:
            self._source_pixmap = None
            self.preview.setPixmap(QPixmap())
            self.preview.setText("Waiting for image data")
            self.status_label.setText(f"Waiting: {self._topics[selected]}")
            return
        self._show_frame(frame)

    def _show_frame(self, frame: CameraFrame) -> None:
        image = self._to_qimage(frame)
        if image is None or image.isNull():
            self._source_pixmap = None
            self.preview.setPixmap(QPixmap())
            self.preview.setText(f"Unsupported image encoding: {frame.encoding}")
            return
        self.preview.setText("")
        self._source_pixmap = QPixmap.fromImage(image)
        self._scale_pixmap()

    def _scale_pixmap(self) -> None:
        if self._source_pixmap is None or self._source_pixmap.isNull() or self._collapsed:
            return
        target = self.preview.size()
        self.preview.setPixmap(self._source_pixmap.scaled(target, Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def _to_qimage(self, frame: CameraFrame) -> QImage | None:
        encoding = frame.encoding.lower()
        formats = {
            "rgb8": QImage.Format_RGB888,
            "bgr8": QImage.Format_BGR888,
            "rgba8": QImage.Format_RGBA8888,
            "bgra8": QImage.Format_ARGB32,
            "mono8": QImage.Format_Grayscale8,
            "8uc1": QImage.Format_Grayscale8,
        }
        if encoding in formats:
            image = QImage(frame.data, frame.width, frame.height, frame.step, formats[encoding])
            return image.copy()
        if encoding in {"16uc1", "mono16", "32fc1"}:
            return self._depth_image(frame, encoding)
        return None

    def _depth_image(self, frame: CameraFrame, encoding: str) -> QImage | None:
        if np is None:
            return None
        dtype = np.float32 if encoding == "32fc1" else np.uint16
        item_size = np.dtype(dtype).itemsize
        row_items = frame.step // item_size
        expected = row_items * frame.height
        values = np.frombuffer(frame.data, dtype=dtype, count=expected).reshape(frame.height, row_items)
        values = values[:, : frame.width].astype(np.float32, copy=False)
        valid = np.isfinite(values) & (values > 0)
        if not np.any(valid):
            normalized = np.zeros((frame.height, frame.width), dtype=np.uint8)
        else:
            low, high = np.percentile(values[valid], [2.0, 98.0])
            if not math.isfinite(float(high)) or high <= low:
                high = low + 1.0
            clipped = np.clip(values, low, high)
            normalized = ((high - clipped) * 255.0 / (high - low)).astype(np.uint8)
            normalized[~valid] = 0
        red = normalized
        green = np.minimum(normalized.astype(np.uint16) * 2, 255).astype(np.uint8)
        blue = (255 - normalized) // 2
        rgb = np.dstack((red, green, blue))
        image = QImage(rgb.data, frame.width, frame.height, frame.width * 3, QImage.Format_RGB888)
        return image.copy()
