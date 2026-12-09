from __future__ import annotations

import math
import time

from drone_dashboard.adapters.base import DashboardAdapter
from drone_dashboard.telemetry.vehicle_state import gps_fix_label


class SimulatedAdapter(DashboardAdapter):
    """Small self-contained telemetry source for GUI development."""

    name = "simulated"

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._start = time.monotonic()

    def start(self) -> None:
        super().start()
        self.log("INFO", "Using simulated telemetry. Start ROS2/PX4 or MAVLink for real data.")

    def spin_once(self) -> None:
        t = time.monotonic() - self._start
        state = self.state
        state.touch(self.name)
        state.latitude_deg = 36.3500 + math.sin(t / 45.0) * 0.0003
        state.longitude_deg = 127.3845 + math.cos(t / 45.0) * 0.0003
        state.altitude_m = 42.0 + math.sin(t / 10.0) * 2.0
        state.relative_altitude_m = 12.0 + math.sin(t / 9.0)
        state.local_x_m = math.cos(t / 6.0) * 4.0
        state.local_y_m = math.sin(t / 6.0) * 4.0
        state.local_z_m = -state.relative_altitude_m
        state.speed_m_s = 2.2 + math.sin(t / 5.0) * 0.4
        state.ground_speed_m_s = state.speed_m_s
        state.vertical_speed_m_s = math.cos(t / 9.0) * 0.2
        state.roll_deg = math.sin(t / 2.5) * 8.0
        state.pitch_deg = math.cos(t / 3.0) * 6.0
        state.yaw_deg = (t * 8.0) % 360.0
        state.angular_velocity_x_deg_s = math.cos(t / 2.5) * 3.2
        state.angular_velocity_y_deg_s = -math.sin(t / 3.0) * 2.0
        state.angular_velocity_z_deg_s = 8.0
        state.linear_acceleration_x_m_s2 = math.sin(t / 2.0) * 0.3
        state.linear_acceleration_y_m_s2 = math.cos(t / 2.3) * 0.25
        state.linear_acceleration_z_m_s2 = -9.80665 + math.sin(t) * 0.08
        state.battery_percent = max(0.0, 91.0 - t * 0.01)
        state.battery_voltage_v = 16.3 - t * 0.0005
        state.battery_current_a = 5.5 + math.sin(t / 4.0)
        state.flight_mode = "POSCTL"
        state.nav_state = "POSITION"
        state.armed = t > 2.0
        state.arming_state = "ARMED" if state.armed else "STANDBY"
        state.gps_fix_type = 6
        state.gps_fix = gps_fix_label(state.gps_fix_type)
        state.gps_satellites = 18
        state.gps_horizontal_accuracy_m = 0.03
        state.gps_vertical_accuracy_m = 0.05
        state.rtk_status = "RTK FIXED"
        state.ekf_ok = True
        state.ekf_flags = []
        state.failsafe_active = False
        state.failsafe_flags = []
        state.flight_time_s = t if state.armed else 0.0
        state.mission_current = int(t // 12) % 5
        state.mission_total = 5
