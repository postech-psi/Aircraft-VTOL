from __future__ import annotations

import math
from typing import Any

from drone_dashboard.adapters.base import DashboardAdapter
from drone_dashboard.telemetry.vehicle_state import gps_fix_label


class MavlinkAdapter(DashboardAdapter):
    """Minimal MAVLink telemetry adapter.

    This adapter is intentionally read-only. It can run next to QGroundControl
    when the autopilot or router broadcasts to a separate UDP endpoint.
    """

    name = "mavlink"

    MODE_MAP = {
        0: "STABILIZE",
        2: "ALT_HOLD",
        3: "AUTO",
        4: "GUIDED",
        5: "LOITER",
        6: "RTL",
        9: "LAND",
        16: "POSHOLD",
    }

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._connection = None

    def start(self) -> None:
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise RuntimeError("pymavlink is not installed. Install it to use --mode mavlink.") from exc

        mav_cfg = self.vehicle_config.get("adapters", {}).get("mavlink", {})
        url = mav_cfg.get("connection_url", "udp:0.0.0.0:14551")
        self._connection = mavutil.mavlink_connection(url, autoreconnect=True)
        self.log("INFO", f"MAVLink adapter listening on {url}")

    def stop(self) -> None:
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        super().stop()

    def spin_once(self) -> None:
        if self._connection is None:
            return
        msg = self._connection.recv_match(blocking=False)
        if msg is None:
            return
        self._handle_message(msg)

    def _handle_message(self, msg: Any) -> None:
        msg_type = msg.get_type()
        self.state.touch(self.name)

        if msg_type == "HEARTBEAT":
            self.state.armed = bool(getattr(msg, "base_mode", 0) & 128)
            custom_mode = int(getattr(msg, "custom_mode", -1))
            self.state.flight_mode = self.MODE_MAP.get(custom_mode, str(custom_mode))
            self.state.nav_state = self.state.flight_mode
            self.state.arming_state = "ARMED" if self.state.armed else "STANDBY"
        elif msg_type == "GLOBAL_POSITION_INT":
            self.state.latitude_deg = float(msg.lat) / 1e7
            self.state.longitude_deg = float(msg.lon) / 1e7
            self.state.altitude_m = float(msg.alt) / 1000.0
            self.state.relative_altitude_m = float(msg.relative_alt) / 1000.0
            vx = float(getattr(msg, "vx", 0.0)) / 100.0
            vy = float(getattr(msg, "vy", 0.0)) / 100.0
            vz = float(getattr(msg, "vz", 0.0)) / 100.0
            self.state.ground_speed_m_s = math.hypot(vx, vy)
            self.state.vertical_speed_m_s = -vz
            self.state.speed_m_s = math.sqrt(vx * vx + vy * vy + vz * vz)
        elif msg_type == "ATTITUDE":
            self.state.roll_deg = math.degrees(float(msg.roll))
            self.state.pitch_deg = math.degrees(float(msg.pitch))
            self.state.yaw_deg = math.degrees(float(msg.yaw))
            self.state.angular_velocity_x_deg_s = math.degrees(float(getattr(msg, "rollspeed", 0.0)))
            self.state.angular_velocity_y_deg_s = math.degrees(float(getattr(msg, "pitchspeed", 0.0)))
            self.state.angular_velocity_z_deg_s = math.degrees(float(getattr(msg, "yawspeed", 0.0)))
        elif msg_type == "HIGHRES_IMU":
            self.state.linear_acceleration_x_m_s2 = float(getattr(msg, "xacc", 0.0))
            self.state.linear_acceleration_y_m_s2 = float(getattr(msg, "yacc", 0.0))
            self.state.linear_acceleration_z_m_s2 = float(getattr(msg, "zacc", 0.0))
        elif msg_type == "SYS_STATUS":
            voltage = getattr(msg, "voltage_battery", -1)
            current = getattr(msg, "current_battery", -1)
            remaining = getattr(msg, "battery_remaining", -1)
            self.state.battery_voltage_v = None if voltage < 0 else float(voltage) / 1000.0
            self.state.battery_current_a = None if current < 0 else float(current) / 100.0
            self.state.battery_percent = None if remaining < 0 else float(remaining)
        elif msg_type == "GPS_RAW_INT":
            self.state.gps_fix_type = int(getattr(msg, "fix_type", 0))
            self.state.gps_fix = gps_fix_label(self.state.gps_fix_type)
            self.state.gps_satellites = getattr(msg, "satellites_visible", None)
            eph = getattr(msg, "eph", None)
            epv = getattr(msg, "epv", None)
            self.state.gps_horizontal_accuracy_m = None if eph is None or eph == 65535 else float(eph) / 100.0
            self.state.gps_vertical_accuracy_m = None if epv is None or epv == 65535 else float(epv) / 100.0
            self.state.rtk_status = self.state.gps_fix if self.state.gps_fix.startswith("RTK") else "NONE"
        elif msg_type == "EKF_STATUS_REPORT":
            flags = int(getattr(msg, "flags", 0))
            self.state.ekf_ok = flags != 0
            self.state.ekf_flags = [] if self.state.ekf_ok else ["ekf_flags_zero"]
        elif msg_type == "MISSION_COUNT":
            self.state.mission_total = max(0, int(getattr(msg, "count", 0)))
            self.state.mission_state = "MISSION_LOADED"
        elif msg_type == "MISSION_CURRENT":
            sequence = max(0, int(getattr(msg, "seq", 0)))
            self.state.mission_current = min(sequence + 1, self.state.mission_total or sequence + 1)
            self.state.mission_state = "MISSION_ACTIVE"
        elif msg_type == "MISSION_ITEM_REACHED":
            sequence = max(0, int(getattr(msg, "seq", 0)))
            self.state.mission_current = min(sequence + 1, self.state.mission_total or sequence + 1)
            self.state.mission_state = "ITEM_REACHED"
        elif msg_type == "STATUSTEXT":
            severity = getattr(msg, "severity", "INFO")
            text = getattr(msg, "text", "")
            self.log(str(severity), f"[mavlink] {text}")
