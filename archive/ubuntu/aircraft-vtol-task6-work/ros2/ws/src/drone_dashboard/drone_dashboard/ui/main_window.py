from __future__ import annotations

from pathlib import Path
from typing import Any, Callable, Dict

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from drone_dashboard.launcher.process_launcher import LaunchCommand, ProcessLauncherPool
from drone_dashboard.telemetry.camera_frame import CameraFrame
from drone_dashboard.telemetry.vehicle_state import VehicleState
from drone_dashboard.ui.camera_panel import CameraPanel
from drone_dashboard.ui.console_panel import ConsolePanel
from drone_dashboard.ui.digital_twin import DigitalTwinWidget
from drone_dashboard.ui.state_panel import StatePanel


class DashboardMainWindow(QMainWindow):
    def __init__(
        self,
        vehicle_config: Dict[str, Any],
        dashboard_config: Dict[str, Any],
        mode: str,
        start_recording: Callable[[], None] | None = None,
        stop_recording: Callable[[], None] | None = None,
    ) -> None:
        super().__init__()
        self.vehicle_config = vehicle_config
        self.dashboard_config = dashboard_config
        self.start_recording_callback = start_recording
        self.stop_recording_callback = stop_recording

        ui_cfg = dashboard_config.get("ui", {})
        self.setWindowTitle(ui_cfg.get("window_title", "PSI Drone Dashboard"))
        min_width = int(ui_cfg.get("min_width", 1024))
        min_height = int(ui_cfg.get("min_height", 650))
        self.setMinimumSize(min_width, min_height)
        screen = QApplication.primaryScreen()
        if screen is not None:
            available = screen.availableGeometry()
            preferred_width = int(ui_cfg.get("initial_width", 1360))
            preferred_height = int(ui_cfg.get("initial_height", 820))
            self.resize(
                max(min_width, min(preferred_width, int(available.width() * 0.96))),
                max(min_height, min(preferred_height, int(available.height() * 0.92))),
            )

        self.launchers = ProcessLauncherPool(log_callback=self.append_console)

        central = QWidget()
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)
        root.addLayout(self._build_toolbar(mode))

        horizontal = QSplitter(Qt.Horizontal)
        self.state_panel = StatePanel()
        self.twin = DigitalTwinWidget()
        self.camera = CameraPanel(
            dashboard_config,
            mode,
            collapsed=bool(ui_cfg.get("start_camera_collapsed", False)),
        )
        right = QSplitter(Qt.Vertical)
        right.addWidget(self.twin)
        right.addWidget(self.camera)
        right.setStretchFactor(0, 3)
        right.setStretchFactor(1, 2)
        right.setSizes([470, 260])
        horizontal.addWidget(self.state_panel)
        horizontal.addWidget(right)
        horizontal.setStretchFactor(0, 0)
        horizontal.setStretchFactor(1, 1)
        root.addWidget(horizontal, 1)

        self.console = ConsolePanel(
            max_lines=int(ui_cfg.get("console_max_lines", 1200)),
            collapsed=bool(ui_cfg.get("start_console_collapsed", False)),
        )
        root.addWidget(self.console, 0)

        self.twin.message.connect(self.append_console)

        self.setCentralWidget(central)
        self._apply_style()
        self._load_default_sdf()

    def _build_toolbar(self, mode: str) -> QHBoxLayout:
        toolbar = QHBoxLayout()
        self.mode_label = QLabel(f"Mode: {mode}")
        self.mode_label.setObjectName("modeLabel")
        toolbar.addWidget(self.mode_label)

        self.command_combo = QComboBox()
        self._commands: dict[str, LaunchCommand] = {}
        for key, value in self.dashboard_config.get("process_commands", {}).items():
            label = value.get("label", key)
            command = LaunchCommand(key=key, label=label, command=value.get("command", ""), cwd=value.get("cwd"))
            self._commands[label] = command
            self.command_combo.addItem(label)

        self.start_command_button = QPushButton("Start Command")
        self.stop_command_button = QPushButton("Stop Processes")
        self.load_sdf_button = QPushButton("Load SDF")
        self.record_button = QPushButton("Start Recording")
        self.stop_record_button = QPushButton("Stop Recording")

        toolbar.addWidget(self.command_combo, 1)
        toolbar.addWidget(self.start_command_button)
        toolbar.addWidget(self.stop_command_button)
        toolbar.addWidget(self.load_sdf_button)
        toolbar.addWidget(self.record_button)
        toolbar.addWidget(self.stop_record_button)

        self.start_command_button.clicked.connect(self._start_selected_command)
        self.stop_command_button.clicked.connect(self.launchers.stop_all)
        self.load_sdf_button.clicked.connect(self._open_sdf_dialog)
        self.record_button.clicked.connect(lambda: self.start_recording_callback and self.start_recording_callback())
        self.stop_record_button.clicked.connect(lambda: self.stop_recording_callback and self.stop_recording_callback())
        return toolbar

    def append_console(self, level: str, message: str) -> None:
        self.console.append_line(level, message)

    def update_state(self, state: VehicleState) -> None:
        self.state_panel.update_state(state)
        self.twin.update_state(state)

    def update_camera_frames(self, frames: dict[str, CameraFrame | None]) -> None:
        self.camera.update_frames(frames)

    def _start_selected_command(self) -> None:
        command = self._commands.get(self.command_combo.currentText())
        if command is None or not command.command:
            self.append_console("WARN", "No process command is selected.")
            return
        self.launchers.start(command)

    def _open_sdf_dialog(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Load SDF Model", "", "SDF Files (*.sdf);;All Files (*)")
        if path:
            self.twin.load_sdf(path)

    def _load_default_sdf(self) -> None:
        sdf_path = self.vehicle_config.get("sdf", {}).get("default_model_path")
        if not sdf_path:
            return
        try:
            from ament_index_python.packages import get_package_share_directory

            package_root = Path(get_package_share_directory("drone_dashboard"))
        except (ImportError, LookupError):
            package_root = Path(__file__).resolve().parents[2]
        path = Path(sdf_path)
        if not path.is_absolute():
            path = package_root / path
        self.twin.load_sdf(path)

    def _apply_style(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow, QWidget {
                background: #eef2f7;
                color: #111827;
                font-size: 13px;
            }
            QPushButton, QComboBox {
                background: #ffffff;
                border: 1px solid #cbd5e1;
                border-radius: 6px;
                padding: 7px 10px;
            }
            QPushButton:hover {
                background: #f8fafc;
                border-color: #94a3b8;
            }
            #modeLabel {
                font-weight: 700;
                padding: 7px 12px;
                border-radius: 6px;
                background: #dbeafe;
                color: #1e3a8a;
            }
            #sectionFrame {
                background: #ffffff;
                border: 1px solid #d7dde6;
                border-radius: 8px;
            }
            #sectionHeading {
                font-weight: 700;
                font-size: 14px;
                color: #0f172a;
                padding-bottom: 4px;
            }
            #fieldLabel {
                color: #475569;
            }
            #fieldValue {
                color: #111827;
                font-weight: 600;
            }
            #consoleOutput {
                background: #0f172a;
                color: #e5e7eb;
                border: 1px solid #334155;
                border-radius: 6px;
                font-family: Consolas, Menlo, monospace;
                font-size: 12px;
            }
            #cameraPreview {
                background: #0b1220;
                color: #cbd5e1;
                border: 1px solid #334155;
                border-radius: 6px;
            }
            #cameraStatus {
                color: #475569;
                padding-left: 6px;
            }
            #digitalTwinError {
                background: #fff7ed;
                color: #9a3412;
                border: 1px solid #fdba74;
                padding: 16px;
            }
            """
        )
