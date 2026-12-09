from __future__ import annotations

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Any, Dict, List


@dataclass
class HealthItem:
    name: str
    level: str
    message: str


@dataclass
class VehicleState:
    timestamp: str = ""
    connected: bool = False
    source: str = "none"

    latitude_deg: float | None = None
    longitude_deg: float | None = None
    altitude_m: float | None = None
    relative_altitude_m: float | None = None
    local_x_m: float | None = None
    local_y_m: float | None = None
    local_z_m: float | None = None

    target_n_m: float | None = None
    target_e_m: float | None = None
    target_d_m: float | None = None
    target_yaw_rad: float | None = None
    target_valid: bool = False

    speed_m_s: float | None = None
    ground_speed_m_s: float | None = None
    vertical_speed_m_s: float | None = None

    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    angular_velocity_x_deg_s: float = 0.0
    angular_velocity_y_deg_s: float = 0.0
    angular_velocity_z_deg_s: float = 0.0
    linear_acceleration_x_m_s2: float = 0.0
    linear_acceleration_y_m_s2: float = 0.0
    linear_acceleration_z_m_s2: float = 0.0

    battery_percent: float | None = None
    battery_voltage_v: float | None = None
    battery_current_a: float | None = None

    flight_mode: str = "UNKNOWN"
    nav_state: str = "UNKNOWN"
    armed: bool = False
    arming_state: str = "UNKNOWN"

    gps_fix_type: int = 0
    gps_fix: str = "NO FIX"
    gps_satellites: int | None = None
    gps_horizontal_accuracy_m: float | None = None
    gps_vertical_accuracy_m: float | None = None
    rtk_status: str = "UNKNOWN"

    ekf_ok: bool = False
    ekf_flags: List[str] = field(default_factory=list)
    failsafe_active: bool = False
    failsafe_flags: List[str] = field(default_factory=list)

    flight_time_s: float = 0.0
    mission_state: str = "UNKNOWN"
    mission_current: int = 0
    mission_total: int = 0
    health_status: str = "WAITING"
    health_items: List[HealthItem] = field(default_factory=list)

    def touch(self, source: str) -> None:
        self.connected = True
        self.source = source
        self.timestamp = datetime.now(timezone.utc).isoformat()

    @property
    def mission_progress_text(self) -> str:
        state = "" if self.mission_state == "UNKNOWN" else f"  {self.mission_state}"
        if self.mission_total <= 0:
            return f"0 / 0{state}"
        return f"{self.mission_current} / {self.mission_total}{state}"

    def to_dict(self) -> Dict[str, Any]:
        data = asdict(self)
        data["health_items"] = [asdict(item) for item in self.health_items]
        return data

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "VehicleState":
        copied = dict(data)
        copied["health_items"] = [
            HealthItem(**item) if isinstance(item, dict) else item
            for item in copied.get("health_items", [])
        ]
        return cls(**copied)


GPS_FIX_LABELS = {
    0: "NO FIX",
    1: "NO FIX",
    2: "2D FIX",
    3: "3D FIX",
    4: "DGPS",
    5: "RTK FLOAT",
    6: "RTK FIXED",
}


def gps_fix_label(fix_type: int | None) -> str:
    if fix_type is None:
        return "UNKNOWN"
    return GPS_FIX_LABELS.get(int(fix_type), f"FIX {fix_type}")


def compute_health(state: VehicleState, warning_config: Dict[str, Any]) -> List[HealthItem]:
    thresholds = warning_config.get("health_thresholds", {})
    messages = warning_config.get("messages", {})
    items: List[HealthItem] = []

    if not state.connected:
        items.append(HealthItem("Link", "WARN", messages.get("not_connected", "Telemetry is not connected.")))

    battery_cfg = thresholds.get("battery", {})
    if state.battery_percent is not None:
        if state.battery_percent <= float(battery_cfg.get("critical_percent", 15)):
            items.append(HealthItem("Battery", "CRITICAL", messages.get("battery_critical", "Battery is critical.")))
        elif state.battery_percent <= float(battery_cfg.get("low_percent", 25)):
            items.append(HealthItem("Battery", "WARN", messages.get("battery_low", "Battery is low.")))

    if state.battery_voltage_v is not None:
        if state.battery_voltage_v <= float(battery_cfg.get("critical_voltage_v", 0)):
            items.append(HealthItem("Voltage", "CRITICAL", messages.get("battery_critical", "Battery is critical.")))
        elif state.battery_voltage_v <= float(battery_cfg.get("low_voltage_v", 0)):
            items.append(HealthItem("Voltage", "WARN", messages.get("battery_low", "Battery is low.")))

    gps_cfg = thresholds.get("gps", {})
    min_fix = int(gps_cfg.get("min_fix_type_for_position", 3))
    min_sats = int(gps_cfg.get("min_satellites", 8))
    max_hacc = float(gps_cfg.get("max_horizontal_accuracy_m", 1.5))
    max_vacc = float(gps_cfg.get("max_vertical_accuracy_m", 2.5))
    gps_bad = state.gps_fix_type < min_fix
    if state.gps_satellites is not None and state.gps_satellites < min_sats:
        gps_bad = True
    if state.gps_horizontal_accuracy_m is not None and state.gps_horizontal_accuracy_m > max_hacc:
        gps_bad = True
    if state.gps_vertical_accuracy_m is not None and state.gps_vertical_accuracy_m > max_vacc:
        gps_bad = True
    if gps_bad:
        items.append(HealthItem("GPS", "WARN", messages.get("gps_not_ready", "GPS is not ready.")))

    rtk_cfg = thresholds.get("rtk", {})
    if bool(rtk_cfg.get("warn_if_not_rtk", False)) and state.rtk_status != rtk_cfg.get("preferred_fix", "RTK FIXED"):
        items.append(HealthItem("RTK", "WARN", messages.get("rtk_not_fixed", "RTK is not fixed.")))

    ekf_cfg = thresholds.get("ekf", {})
    if bool(ekf_cfg.get("require_ok", True)) and not state.ekf_ok:
        items.append(HealthItem("EKF", "WARN", messages.get("ekf_warning", "EKF health check needs attention.")))

    failsafe_cfg = thresholds.get("failsafe", {})
    if bool(failsafe_cfg.get("warn_on_any_active_flag", True)) and state.failsafe_active:
        items.append(HealthItem("Failsafe", "CRITICAL", messages.get("failsafe_active", "Failsafe is active.")))

    if not items:
        items.append(HealthItem("System", "OK", "Monitoring checks are green. Use QGC for final arming details."))

    return items
