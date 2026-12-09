from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QFrame,
    QGridLayout,
    QLabel,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from drone_dashboard.telemetry.vehicle_state import VehicleState
from drone_dashboard.ui.formatters import fmt_bool, fmt_float, fmt_time


class StatePanel(QScrollArea):
    """Scrollable telemetry panel sized for laptop screens."""

    def __init__(self) -> None:
        super().__init__()
        self.setWidgetResizable(True)
        self.setMinimumWidth(330)
        self.setMaximumWidth(470)
        self._labels: dict[str, QLabel] = {}

        root = QWidget()
        layout = QVBoxLayout(root)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(12)

        self._add_section(
            layout,
            "Position",
            [
                ("Latitude", "latitude"),
                ("Longitude", "longitude"),
                ("Altitude", "altitude"),
                ("Relative Altitude", "relative_altitude"),
                ("Local XYZ", "local_xyz"),
                ("Landing Target NED", "target_ned"),
            ],
        )
        self._add_section(
            layout,
            "Motion",
            [
                ("Speed", "speed"),
                ("Ground Speed", "ground_speed"),
                ("Vertical Speed", "vertical_speed"),
                ("Roll Pitch Yaw", "rpy"),
                ("Body Rate P Q R", "body_rates"),
                ("Acceleration XYZ", "acceleration"),
            ],
        )
        self._add_section(
            layout,
            "Vehicle",
            [
                ("Battery", "battery"),
                ("Flight Mode", "flight_mode"),
                ("Arming", "arming"),
                ("Flight Time", "flight_time"),
                ("Mission", "mission"),
            ],
        )
        self._add_section(
            layout,
            "Navigation Health",
            [
                ("GPS", "gps"),
                ("RTK", "rtk"),
                ("EKF", "ekf"),
                ("Failsafe", "failsafe"),
                ("Health", "health"),
            ],
        )
        layout.addStretch(1)
        self.setWidget(root)

    def _add_section(self, parent: QVBoxLayout, title: str, rows: list[tuple[str, str]]) -> None:
        frame = QFrame()
        frame.setObjectName("sectionFrame")
        grid = QGridLayout(frame)
        grid.setContentsMargins(12, 10, 12, 10)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(8)

        heading = QLabel(title)
        heading.setObjectName("sectionHeading")
        grid.addWidget(heading, 0, 0, 1, 2)

        for index, (label_text, key) in enumerate(rows, start=1):
            label = QLabel(label_text)
            label.setObjectName("fieldLabel")
            value = QLabel("--")
            value.setObjectName("fieldValue")
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setWordWrap(True)
            value.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            grid.addWidget(label, index, 0)
            grid.addWidget(value, index, 1)
            self._labels[key] = value

        parent.addWidget(frame)

    def update_state(self, state: VehicleState) -> None:
        self._labels["latitude"].setText(fmt_float(state.latitude_deg, 7, " deg"))
        self._labels["longitude"].setText(fmt_float(state.longitude_deg, 7, " deg"))
        self._labels["altitude"].setText(fmt_float(state.altitude_m, 2, " m"))
        self._labels["relative_altitude"].setText(fmt_float(state.relative_altitude_m, 2, " m"))
        self._labels["local_xyz"].setText(
            f"{fmt_float(state.local_x_m, 2)}, {fmt_float(state.local_y_m, 2)}, {fmt_float(state.local_z_m, 2)} m"
        )
        if state.target_valid:
            self._labels["target_ned"].setText(
                f"{fmt_float(state.target_n_m, 2)}, {fmt_float(state.target_e_m, 2)}, "
                f"{fmt_float(state.target_d_m, 2)} m"
            )
        else:
            self._labels["target_ned"].setText("INVALID / NOT RECEIVED")
        self._labels["speed"].setText(fmt_float(state.speed_m_s, 2, " m/s"))
        self._labels["ground_speed"].setText(fmt_float(state.ground_speed_m_s, 2, " m/s"))
        self._labels["vertical_speed"].setText(fmt_float(state.vertical_speed_m_s, 2, " m/s"))
        self._labels["rpy"].setText(
            f"{state.roll_deg:.1f}, {state.pitch_deg:.1f}, {state.yaw_deg:.1f} deg"
        )
        self._labels["body_rates"].setText(
            f"{state.angular_velocity_x_deg_s:.1f}, "
            f"{state.angular_velocity_y_deg_s:.1f}, "
            f"{state.angular_velocity_z_deg_s:.1f} deg/s"
        )
        self._labels["acceleration"].setText(
            f"{state.linear_acceleration_x_m_s2:.2f}, "
            f"{state.linear_acceleration_y_m_s2:.2f}, "
            f"{state.linear_acceleration_z_m_s2:.2f} m/s2"
        )
        battery = fmt_float(state.battery_percent, 1, " %")
        voltage = fmt_float(state.battery_voltage_v, 2, " V")
        current = fmt_float(state.battery_current_a, 1, " A")
        self._labels["battery"].setText(f"{battery}  {voltage}  {current}")
        self._labels["flight_mode"].setText(f"{state.flight_mode} / {state.nav_state}")
        self._labels["arming"].setText(f"{state.arming_state} ({fmt_bool(state.armed)})")
        self._labels["flight_time"].setText(fmt_time(state.flight_time_s))
        self._labels["mission"].setText(state.mission_progress_text)
        gps_text = (
            f"{state.gps_fix}, sats {state.gps_satellites or '--'}, "
            f"h {fmt_float(state.gps_horizontal_accuracy_m, 2, ' m')}"
        )
        self._labels["gps"].setText(gps_text)
        self._labels["rtk"].setText(state.rtk_status)
        ekf = "OK" if state.ekf_ok else ", ".join(state.ekf_flags) or "WAITING"
        self._labels["ekf"].setText(ekf)
        failsafe = ", ".join(state.failsafe_flags) if state.failsafe_flags else "NONE"
        self._labels["failsafe"].setText(failsafe)
        health = "; ".join(f"{item.level}: {item.message}" for item in state.health_items)
        self._labels["health"].setText(health or state.health_status)
