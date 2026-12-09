from __future__ import annotations

import math
from collections import deque
from pathlib import Path

import numpy as np
from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QColor, QMouseEvent, QPainter, QPen, QPolygonF, QWheelEvent
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget

from drone_dashboard.models import SdfModelError, load_sdf_scene
from drone_dashboard.telemetry.vehicle_state import VehicleState


def _rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Body FRD to local NED rotation using aerospace yaw-pitch-roll."""
    roll = math.radians(float(roll_deg or 0.0))
    pitch = math.radians(float(pitch_deg or 0.0))
    yaw = math.radians(float(yaw_deg or 0.0))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
         [-sp, cp * sr, cp * cr]],
        dtype=float,
    )


class Vtol3DView(QWidget):
    """Qt-native projected 3D VTOL view without QtWebEngine or OpenGL."""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(420, 240)
        self._position = np.zeros(3, dtype=float)
        self._rotation = np.eye(3, dtype=float)
        self._target_position = np.zeros(3, dtype=float)
        self._target_valid = False
        self._trail: deque[np.ndarray] = deque(maxlen=2000)
        self._last_trail_position: np.ndarray | None = None
        self._azimuth_deg = -42.0
        self._elevation_deg = 27.0
        self._distance = 25.0
        self._last_mouse = None
        self._body_segments = [
            (np.array([[-2.0, 0.0, 0.0], [2.4, 0.0, 0.0]]), QColor("#1746b0"), 4),
            (np.array([[0.0, -3.2, 0.0], [0.0, 3.2, 0.0]]), QColor("#1746b0"), 4),
            (np.array([[-1.7, -1.2, 0.0], [-1.7, 1.2, 0.0]]), QColor("#1746b0"), 4),
            (np.array([[1.7, -0.55, 0.0], [2.4, 0.0, 0.0], [1.7, 0.55, 0.0]]), QColor("#dc321e"), 4),
            (np.array([[-1.7, 0.0, 0.0], [-2.15, 0.0, -0.8]]), QColor("#1746b0"), 4),
        ]
        # Filled geometry approximates PX4 gz_standard_vtol (X8 wing + 4 lift rotors).
        self._body_polygons = [
            (np.array([[2.35, 0.0, 0.00], [0.55, -3.15, 0.02],
                       [-1.85, -1.45, 0.03], [-1.15, 0.0, 0.04],
                       [-1.85, 1.45, 0.03], [0.55, 3.15, 0.02]]),
             QColor("#334f78")),
            (np.array([[2.55, 0.0, -0.02], [0.45, -0.28, -0.18],
                       [-2.15, -0.18, -0.12], [-2.15, 0.18, -0.12],
                       [0.45, 0.28, -0.18]]),
             QColor("#d8e0eb")),
            (np.array([[-1.45, -1.55, 0.01], [-2.10, -1.35, 0.00],
                       [-2.10, -0.25, 0.00], [-1.35, -0.35, 0.01]]),
             QColor("#f0a12a")),
            (np.array([[-1.45, 1.55, 0.01], [-2.10, 1.35, 0.00],
                       [-2.10, 0.25, 0.00], [-1.35, 0.35, 0.01]]),
             QColor("#f0a12a")),
        ]
        self._rotor_centers = [
            np.array([0.65, -2.15, -0.18]),
            np.array([0.65, 2.15, -0.18]),
            np.array([-0.75, -1.65, -0.18]),
            np.array([-0.75, 1.65, -0.18]),
        ]
        self._puller_center = np.array([2.55, 0.0, 0.0])
        self._axis_segments = [
            (np.array([[0, 0, 0], [2.0, 0, 0]], dtype=float), QColor("#e22f2f")),
            (np.array([[0, 0, 0], [0, 2.0, 0]], dtype=float), QColor("#20a346")),
            (np.array([[0, 0, 0], [0, 0, 2.0]], dtype=float), QColor("#2769db")),
        ]

    @staticmethod
    def _display_position(state: VehicleState) -> np.ndarray:
        return np.array([
            float(state.local_y_m or 0.0),
            float(state.local_x_m or 0.0),
            -float(state.local_z_m or 0.0),
        ], dtype=float)

    @staticmethod
    def _display_points(points_frd: np.ndarray, rotation_ned: np.ndarray) -> np.ndarray:
        ned = (rotation_ned @ points_frd.T).T
        return np.column_stack((ned[:, 1], ned[:, 0], -ned[:, 2]))

    def update_vehicle(self, state: VehicleState) -> None:
        self._position = self._display_position(state)
        self._rotation = _rotation_matrix(state.roll_deg, state.pitch_deg, state.yaw_deg)
        self._target_valid = bool(state.target_valid)
        if self._target_valid:
            self._target_position = np.array([
                float(state.target_e_m),
                float(state.target_n_m),
                -float(state.target_d_m),
            ], dtype=float)
        if self._last_trail_position is None or np.linalg.norm(
            self._position - self._last_trail_position
        ) >= 0.10:
            self._trail.append(self._position.copy())
            self._last_trail_position = self._position.copy()
        self.update()

    def _camera_coordinates(self, points: np.ndarray) -> np.ndarray:
        relative = points - self._position
        az = math.radians(self._azimuth_deg)
        el = math.radians(self._elevation_deg)
        right = np.array([math.cos(az), -math.sin(az), 0.0])
        forward = np.array([math.sin(az) * math.cos(el),
                            math.cos(az) * math.cos(el), math.sin(el)])
        up = np.cross(right, forward)
        return np.column_stack((relative @ right, relative @ up, relative @ forward))

    def _project(self, points: np.ndarray) -> list[QPointF]:
        camera = self._camera_coordinates(points)
        scale = min(self.width(), self.height()) * 0.72
        depth = np.maximum(5.0, self._distance - camera[:, 2])
        x = self.width() * 0.5 + scale * camera[:, 0] / depth
        y = self.height() * 0.52 - scale * camera[:, 1] / depth
        return [QPointF(float(px), float(py)) for px, py in zip(x, y)]

    @staticmethod
    def _circle_points(center: np.ndarray, radius: float, vertical: bool = False) -> np.ndarray:
        angles = np.linspace(0.0, 2.0 * math.pi, 33)
        if vertical:
            return np.column_stack((
                np.full_like(angles, center[0]),
                center[1] + radius * np.cos(angles),
                center[2] + radius * np.sin(angles),
            ))
        return np.column_stack((
            center[0] + radius * np.cos(angles),
            center[1] + radius * np.sin(angles),
            np.full_like(angles, center[2]),
        ))

    def _draw_polygon(self, painter: QPainter, points: np.ndarray,
                      fill: QColor, outline: QColor = QColor("#16243a")) -> None:
        polygon = QPolygonF(self._project(points))
        painter.setPen(QPen(outline, 2, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.setBrush(fill)
        painter.drawPolygon(polygon)
        painter.setBrush(Qt.NoBrush)

    def _draw_polyline(self, painter: QPainter, points: np.ndarray,
                       color: QColor, width: int) -> None:
        if len(points) < 2:
            return
        painter.setPen(QPen(color, width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.drawPolyline(QPolygonF(self._project(points)))

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#eef2f7"))
        center_e = math.floor(self._position[0] / 2.0) * 2.0
        center_n = math.floor(self._position[1] / 2.0) * 2.0
        extent = 20
        grid_color = QColor(112, 128, 148, 95)
        for offset in range(-extent, extent + 1, 2):
            self._draw_polyline(
                painter,
                np.array([[center_e - extent, center_n + offset, 0.0],
                          [center_e + extent, center_n + offset, 0.0]]),
                grid_color, 1,
            )
            self._draw_polyline(
                painter,
                np.array([[center_e + offset, center_n - extent, 0.0],
                          [center_e + offset, center_n + extent, 0.0]]),
                grid_color, 1,
            )
        if len(self._trail) >= 2:
            self._draw_polyline(painter, np.asarray(self._trail), QColor("#f28c18"), 2)

        if self._target_valid:
            target_color = QColor("#d414d4")
            self._draw_polyline(
                painter,
                np.vstack((self._position, self._target_position)),
                QColor(212, 20, 212, 145),
                2,
            )
            target_ring = self._circle_points(self._target_position, 0.75)
            self._draw_polyline(painter, target_ring, target_color, 3)
            target_screen = self._project(np.asarray([self._target_position]))[0]
            painter.setPen(QPen(target_color, 2))
            painter.setBrush(target_color)
            painter.drawEllipse(target_screen, 5.0, 5.0)
            painter.setBrush(Qt.NoBrush)
            painter.drawText(target_screen + QPointF(8.0, -8.0), "TARGET /target/ned")

        # Paint the VTOL from broad surfaces to details.
        for source, color in self._body_polygons:
            world = self._display_points(source, self._rotation) + self._position
            self._draw_polygon(painter, world, color)
        for center in self._rotor_centers:
            rotor = self._circle_points(center, 0.48)
            world = self._display_points(rotor, self._rotation) + self._position
            self._draw_polygon(painter, world, QColor(35, 42, 52, 95), QColor("#202936"))
        puller = self._circle_points(self._puller_center, 0.58, vertical=True)
        world = self._display_points(puller, self._rotation) + self._position
        self._draw_polygon(painter, world, QColor(35, 42, 52, 70), QColor("#202936"))

        for source, color, width in self._body_segments:
            world = self._display_points(source, self._rotation) + self._position
            self._draw_polyline(painter, world, color, width)
        for source, color in self._axis_segments:
            world = self._display_points(source, self._rotation) + self._position
            self._draw_polyline(painter, world, color, 2)
        painter.setPen(QColor("#334155"))
        painter.drawText(12, 22, "Drag: rotate view   Wheel: zoom")
        painter.drawText(
            12, 42,
            f"E {self._position[0]:.1f} m   N {self._position[1]:.1f} m   U {self._position[2]:.1f} m",
        )

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.LeftButton:
            self._last_mouse = event.position()

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self._last_mouse is None or not (event.buttons() & Qt.LeftButton):
            return
        delta = event.position() - self._last_mouse
        self._last_mouse = event.position()
        self._azimuth_deg += delta.x() * 0.5
        self._elevation_deg = max(-80.0, min(80.0, self._elevation_deg + delta.y() * 0.35))
        self.update()

    def mouseReleaseEvent(self, _event: QMouseEvent) -> None:
        self._last_mouse = None

    def wheelEvent(self, event: QWheelEvent) -> None:
        self._distance = max(8.0, min(80.0, self._distance - event.angleDelta().y() / 120.0))
        self.update()


class DigitalTwinWidget(QWidget):
    """Native Qt 3D digital twin driven by PX4 odometry and attitude."""

    message = Signal(str, str)

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(620, 300)
        self.model_path: Path | None = None
        self.model_name = "Native VTOL model"
        self.state = VehicleState()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.view3d = Vtol3DView()
        layout.addWidget(self.view3d, 1)
        self.status = QLabel("Qt-native 3D: PX4 NED vehicle, /target/ned marker, attitude, and trail")
        self.status.setStyleSheet("padding: 4px; color: #334155; background: #e2e8f0;")
        layout.addWidget(self.status)

    def load_sdf(self, path: str | Path) -> bool:
        self.model_path = Path(path).expanduser()
        try:
            scene = load_sdf_scene(self.model_path)
        except SdfModelError as exc:
            self.model_name = self.model_path.stem
            self.message.emit("ERROR", str(exc))
            return False
        self.model_path = Path(scene["path"])
        self.model_name = str(scene["name"])
        self.status.setText(
            f"Qt-native 3D model: {self.model_name} | position, attitude, and trail active"
        )
        self.message.emit(
            "INFO",
            f"SDF metadata loaded: {self.model_name}; native VTOL geometry is used for rendering.",
        )
        return True

    def update_state(self, state: VehicleState) -> None:
        self.state = state
        self.view3d.update_vehicle(state)
