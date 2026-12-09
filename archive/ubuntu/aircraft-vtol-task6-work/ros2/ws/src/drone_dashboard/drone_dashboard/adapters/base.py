from __future__ import annotations

from typing import Any, Callable, Dict

from drone_dashboard.telemetry.vehicle_state import VehicleState
from drone_dashboard.telemetry.camera_frame import CameraFrame

LogCallback = Callable[[str, str], None]


class DashboardAdapter:
    """Base adapter interface for telemetry sources."""

    name = "base"

    def __init__(
        self,
        vehicle_config: Dict[str, Any],
        dashboard_config: Dict[str, Any],
        warnings_config: Dict[str, Any],
        log_callback: LogCallback | None = None,
        operating_mode: str = "real",
    ) -> None:
        self.vehicle_config = vehicle_config
        self.dashboard_config = dashboard_config
        self.warnings_config = warnings_config
        self.log_callback = log_callback
        self.operating_mode = operating_mode
        self.state = VehicleState(source=self.name)
        self.camera_frames: dict[str, CameraFrame | None] = {"color": None, "depth": None}

    def start(self) -> None:
        self.log("INFO", f"{self.name} adapter started")

    def stop(self) -> None:
        self.log("INFO", f"{self.name} adapter stopped")

    def spin_once(self) -> None:
        return None

    def log(self, level: str, message: str) -> None:
        if self.log_callback:
            self.log_callback(level, message)
