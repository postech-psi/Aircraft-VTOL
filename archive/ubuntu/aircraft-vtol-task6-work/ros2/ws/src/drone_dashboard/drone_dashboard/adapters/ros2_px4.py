from __future__ import annotations

import importlib
import math
import time
from typing import Any, Dict

from drone_dashboard.adapters.base import DashboardAdapter
from drone_dashboard.telemetry.camera_frame import CameraFrame
from drone_dashboard.telemetry.vehicle_state import gps_fix_label


def _message_class(module_name: str, class_name: str):
    try:
        module = importlib.import_module(module_name)
        return getattr(module, class_name)
    except (ImportError, AttributeError):
        return None


def _scaled_degrees(value: Any) -> float | None:
    if value is None:
        return None
    number = float(value)
    if abs(number) > 180.0:
        number /= 1e7
    return number


def _scaled_altitude(value: Any) -> float | None:
    if value is None:
        return None
    number = float(value)
    if abs(number) > 10000.0:
        number /= 1000.0
    return number


def _quat_to_euler_deg(q: Any) -> tuple[float, float, float]:
    if q is None or len(q) < 4:
        return 0.0, 0.0, 0.0
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class Ros2Px4Adapter(DashboardAdapter):
    """PX4 uXRCE-DDS adapter using rclpy subscriptions."""

    name = "ros2_px4"

    ARMING_MAP = {
        1: "INIT",
        2: "STANDBY",
        3: "ARMED",
        4: "STANDBY_ERROR",
        5: "SHUTDOWN",
        6: "IN_AIR_RESTORE",
        7: "MAX",
    }

    NAV_MAP = {
        0: "MANUAL",
        1: "ALTCTL",
        2: "POSCTL",
        3: "AUTO_MISSION",
        4: "AUTO_LOITER",
        5: "AUTO_RTL",
        6: "ACRO",
        10: "OFFBOARD",
        14: "AUTO_TAKEOFF",
        15: "AUTO_LAND",
    }

    MISSION_PROGRESS = {
        "WAIT_START": 0,
        "GENERATOR_OUTBOUND_ACTIVE": 1,
        "RESCUE_TRACKING_ACTIVE": 2,
        "GENERATOR_RETURN_ACTIVE": 3,
        "VERTIPORT_TRACKING_ACTIVE": 4,
        "MISSION_DONE": 5,
    }
    MISSION_TOTAL = 5
    LANDING_TARGET_STATES = {
        "VERTIPORT_TRACKING_ACTIVE",
        "PRECISION_LANDING_ACTIVE",
        "LANDING_ACTIVE",
        "AUTO_LAND",
    }

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._rclpy = None
        self._node = None
        self._owns_context = False
        self._subscriptions = []
        self._px4_qos = 10
        self._armed_since: float | None = None
        self._position_invalid_warned = False
        self._last_target_time = 0.0
        self._target_timeout_s = float(
            self.dashboard_config.get("ui", {}).get("target_timeout_s", 1.0)
        )

    def start(self) -> None:
        try:
            import rclpy
        except ImportError as exc:
            raise RuntimeError("rclpy is not available. Source ROS2 before running this adapter.") from exc

        self._rclpy = rclpy
        if not rclpy.ok():
            from rclpy.signals import SignalHandlerOptions

            rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
            self._owns_context = True
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        self._px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._node = rclpy.create_node("drone_dashboard_adapter")
        self._create_subscriptions()
        self.log("INFO", "ROS2 PX4 adapter subscribed to configured topics.")

    def stop(self) -> None:
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        if self._owns_context and self._rclpy is not None and self._rclpy.ok():
            self._rclpy.shutdown()
        self._owns_context = False
        super().stop()

    def spin_once(self) -> None:
        if self._rclpy is not None and self._node is not None and self._rclpy.ok():
            callback_limit = int(self.dashboard_config.get("ui", {}).get("ros_callbacks_per_tick", 8))
            for _ in range(max(1, callback_limit)):
                self._rclpy.spin_once(self._node, timeout_sec=0.0)
            if (
                self.state.target_valid
                and self._last_target_time > 0.0
                and time.monotonic() - self._last_target_time > self._target_timeout_s
            ):
                self.state.target_valid = False
            if self.state.armed and self._armed_since is not None:
                self.state.flight_time_s = time.monotonic() - self._armed_since

    def _topic(self, key: str, default: str) -> str:
        return self.dashboard_config.get("topics", {}).get(key, default)

    def _topic_candidates(self, key: str, default: str) -> list[str]:
        configured = self._topic(key, default)
        aliases = self.dashboard_config.get("topic_aliases", {}).get(key, [])
        raw_topics = [configured] if isinstance(configured, str) else list(configured)
        raw_topics.extend([aliases] if isinstance(aliases, str) else aliases)

        topics: list[str] = []
        for topic in raw_topics:
            normalized = str(topic).strip()
            if normalized and normalized not in topics:
                topics.append(normalized)
        return topics

    def _subscribe(
        self,
        module_name: str,
        class_name: str,
        topic_key: str,
        default_topic: str,
        callback,
        qos: Any = None,
    ) -> None:
        msg_class = _message_class(module_name, class_name)
        if msg_class is None:
            self.log("WARN", f"Message {module_name}.{class_name} is not available; skipping {topic_key}.")
            return
        selected_qos = qos if qos is not None else (self._px4_qos if module_name == "px4_msgs.msg" else 10)
        topics = self._topic_candidates(topic_key, default_topic)
        for topic in topics:
            self._subscriptions.append(self._node.create_subscription(msg_class, topic, callback, selected_qos))
        self.log("INFO", f"Subscribed {topic_key}: {', '.join(topics)}")

    def _camera_topic(self, stream: str) -> str:
        camera_cfg = self.dashboard_config.get("camera", {})
        mode_cfg = camera_cfg.get("simulation" if self.operating_mode == "sim" else "real", {})
        defaults = {
            ("sim", "color"): "/vtol/camera",
            ("sim", "depth"): "/vtol/depth",
            ("real", "color"): "/camera/camera/color/image_raw",
            ("real", "depth"): "/camera/camera/depth/image_rect_raw",
        }
        mode_key = "sim" if self.operating_mode == "sim" else "real"
        return str(mode_cfg.get(f"{stream}_topic", defaults[(mode_key, stream)]))

    def _subscribe_camera(self, stream: str) -> None:
        image_class = _message_class("sensor_msgs.msg", "Image")
        if image_class is None:
            self.log("WARN", "sensor_msgs.msg.Image is unavailable; camera preview is disabled.")
            return
        try:
            from rclpy.qos import qos_profile_sensor_data
        except ImportError:
            qos_profile_sensor_data = 1
        topic = self._camera_topic(stream)
        callback = lambda msg, selected=stream, source_topic=topic: self._on_camera_image(
            msg, selected, source_topic
        )
        self._subscriptions.append(
            self._node.create_subscription(image_class, topic, callback, qos_profile_sensor_data)
        )
        self.log("INFO", f"Subscribed {stream} camera: {topic}")

    def _create_subscriptions(self) -> None:
        self._subscribe("px4_msgs.msg", "VehicleStatus", "vehicle_status", "/fmu/out/vehicle_status", self._on_status)
        self._subscribe("px4_msgs.msg", "SensorGps", "vehicle_gps_position", "/fmu/out/vehicle_gps_position", self._on_gps)
        self._subscribe(
            "px4_msgs.msg",
            "VehicleLocalPosition",
            "vehicle_local_position",
            "/fmu/out/vehicle_local_position",
            self._on_local_position,
        )
        self._subscribe(
            "std_msgs.msg",
            "Float32MultiArray",
            "target_ned",
            "/target/ned",
            self._on_target_ned,
            qos=10,
        )
        self._subscribe("px4_msgs.msg", "VehicleAttitude", "vehicle_attitude", "/fmu/out/vehicle_attitude", self._on_attitude)
        self._subscribe(
            "px4_msgs.msg",
            "SensorCombined",
            "sensor_combined",
            "/fmu/out/sensor_combined",
            self._on_sensor_combined,
        )
        self._subscribe("px4_msgs.msg", "BatteryStatus", "battery_status", "/fmu/out/battery_status", self._on_battery)
        self._subscribe("px4_msgs.msg", "FailsafeFlags", "failsafe_flags", "/fmu/out/failsafe_flags", self._on_failsafe)
        self._subscribe("px4_msgs.msg", "EstimatorStatusFlags", "estimator_status_flags", "/fmu/out/estimator_status_flags", self._on_estimator)
        self._subscribe("std_msgs.msg", "String", "mission_status", "/mission/status", self._on_mission_status)
        self._subscribe("rcl_interfaces.msg", "Log", "rosout", "/rosout", self._on_rosout)
        self._subscribe_camera("color")
        self._subscribe_camera("depth")

    def _mark(self) -> None:
        self.state.touch(self.name)

    def _on_status(self, msg: Any) -> None:
        self._mark()
        arming_state = int(getattr(msg, "arming_state", 0))
        nav_state = int(getattr(msg, "nav_state", -1))
        armed_value = int(getattr(msg, "ARMING_STATE_ARMED", 2))
        disarmed_value = int(getattr(msg, "ARMING_STATE_DISARMED", 1))
        if arming_state == armed_value:
            self.state.arming_state = "ARMED"
        elif arming_state == disarmed_value:
            self.state.arming_state = "DISARMED"
        else:
            self.state.arming_state = f"STATE_{arming_state}"
        self.state.armed = arming_state == armed_value
        self.state.failsafe_active = bool(getattr(msg, "failsafe", False))
        if self.state.armed and self._armed_since is None:
            self._armed_since = time.monotonic()
        elif not self.state.armed:
            self._armed_since = None
            self.state.flight_time_s = 0.0

        nav_map: dict[int, str] = {}
        for name in dir(msg):
            if name.startswith("NAVIGATION_STATE_") and name != "NAVIGATION_STATE_MAX":
                value = getattr(msg, name)
                if isinstance(value, int):
                    nav_map[int(value)] = name.removeprefix("NAVIGATION_STATE_")
        self.state.nav_state = nav_map.get(nav_state, f"NAV_{nav_state}")
        self.state.flight_mode = self.state.nav_state

    def _on_gps(self, msg: Any) -> None:
        """Use GPS for absolute coordinates and receiver-quality information."""
        self._mark()
        self.state.latitude_deg = _scaled_degrees(
            getattr(msg, "latitude_deg", getattr(msg, "lat", None))
        )
        self.state.longitude_deg = _scaled_degrees(
            getattr(msg, "longitude_deg", getattr(msg, "lon", None))
        )
        self.state.altitude_m = _scaled_altitude(
            getattr(msg, "altitude_msl_m", getattr(msg, "altitude_ellipsoid_m", None))
        )
        self.state.gps_fix_type = int(getattr(msg, "fix_type", 0))
        self.state.gps_fix = gps_fix_label(self.state.gps_fix_type)
        self.state.gps_satellites = getattr(msg, "satellites_used", getattr(msg, "satellites_visible", None))
        self.state.gps_horizontal_accuracy_m = getattr(msg, "eph", getattr(msg, "horizontal_accuracy_m", None))
        self.state.gps_vertical_accuracy_m = getattr(msg, "epv", getattr(msg, "vertical_accuracy_m", None))
        self.state.rtk_status = self.state.gps_fix if self.state.gps_fix.startswith("RTK") else "NONE"

    def _on_attitude(self, msg: Any) -> None:
        self._mark()
        q = getattr(msg, "q", None)
        self.state.roll_deg, self.state.pitch_deg, self.state.yaw_deg = _quat_to_euler_deg(q)

    def _on_local_position(self, msg: Any) -> None:
        """Use PX4 EKF local NED position and velocity for the GUI vehicle."""
        self._mark()
        xy_valid = bool(getattr(msg, "xy_valid", False))
        z_valid = bool(getattr(msg, "z_valid", False))
        v_xy_valid = bool(getattr(msg, "v_xy_valid", False))
        v_z_valid = bool(getattr(msg, "v_z_valid", False))
        if xy_valid:
            self.state.local_x_m = float(getattr(msg, "x", 0.0))
            self.state.local_y_m = float(getattr(msg, "y", 0.0))
        if z_valid:
            down = float(getattr(msg, "z", 0.0))
            self.state.local_z_m = down
            self.state.relative_altitude_m = -down
        if v_xy_valid or v_z_valid:
            vx = float(getattr(msg, "vx", 0.0)) if v_xy_valid else 0.0
            vy = float(getattr(msg, "vy", 0.0)) if v_xy_valid else 0.0
            vz = float(getattr(msg, "vz", 0.0)) if v_z_valid else 0.0
            if v_xy_valid:
                self.state.ground_speed_m_s = math.hypot(vx, vy)
            if v_z_valid:
                self.state.vertical_speed_m_s = -vz
            self.state.speed_m_s = math.sqrt(vx * vx + vy * vy + vz * vz)
        if not xy_valid and not self._position_invalid_warned:
            self.log("WARN", "PX4 local XY position is invalid; keeping the last valid GUI position.")
            self._position_invalid_warned = True
        elif xy_valid:
            self._position_invalid_warned = False

    def _on_target_ned(self, msg: Any) -> None:
        """Display /target/ned only during a precision-landing mission state."""
        self._mark()
        if self.state.mission_state not in self.LANDING_TARGET_STATES:
            self.state.target_valid = False
            return
        data = list(getattr(msg, "data", []))
        if len(data) < 3:
            self.state.target_valid = False
            return
        coordinates = [float(data[0]), float(data[1]), float(data[2])]
        valid_flag = bool(data[4]) if len(data) >= 5 else True
        valid = valid_flag and all(math.isfinite(value) for value in coordinates)
        self.state.target_valid = valid
        if valid:
            self._last_target_time = time.monotonic()
        if not valid:
            return
        self.state.target_n_m, self.state.target_e_m, self.state.target_d_m = coordinates
        yaw = float(data[3]) if len(data) >= 4 else math.nan
        self.state.target_yaw_rad = yaw if math.isfinite(yaw) else None

    def _set_angular_velocity(self, xyz: Any) -> None:
        self.state.angular_velocity_x_deg_s = math.degrees(float(xyz[0]))
        self.state.angular_velocity_y_deg_s = math.degrees(float(xyz[1]))
        self.state.angular_velocity_z_deg_s = math.degrees(float(xyz[2]))

    def _on_sensor_combined(self, msg: Any) -> None:
        self._mark()
        gyro = getattr(msg, "gyro_rad", None)
        if gyro is not None and len(gyro) >= 3:
            self._set_angular_velocity(gyro)
        acceleration = getattr(msg, "accelerometer_m_s2", None)
        if acceleration is not None and len(acceleration) >= 3:
            self.state.linear_acceleration_x_m_s2 = float(acceleration[0])
            self.state.linear_acceleration_y_m_s2 = float(acceleration[1])
            self.state.linear_acceleration_z_m_s2 = float(acceleration[2])

    def _on_camera_image(self, msg: Any, stream: str, topic: str) -> None:
        frame = CameraFrame.from_ros_image(msg, topic=topic, stream=stream)
        if frame.width <= 0 or frame.height <= 0 or not frame.data:
            return
        self.camera_frames[stream] = frame

    def _on_battery(self, msg: Any) -> None:
        self._mark()
        remaining = getattr(msg, "remaining", None)
        if remaining is not None:
            remaining = float(remaining)
            self.state.battery_percent = remaining * 100.0 if remaining <= 1.0 else remaining
        self.state.battery_voltage_v = getattr(msg, "voltage_v", getattr(msg, "voltage_filtered_v", None))
        self.state.battery_current_a = getattr(msg, "current_a", getattr(msg, "current_filtered_a", None))

    def _on_failsafe(self, msg: Any) -> None:
        self._mark()
        active_flags = []
        for name in dir(msg):
            if name.startswith("_") or name.startswith("MESSAGE_"):
                continue
            value = getattr(msg, name)
            if isinstance(value, bool) and value:
                active_flags.append(name)
        self.state.failsafe_flags = sorted(active_flags)

    def _on_estimator(self, msg: Any) -> None:
        self._mark()
        bad_flags = []
        for name in dir(msg):
            if name.startswith("_") or name.startswith("MESSAGE_"):
                continue
            value = getattr(msg, name)
            if isinstance(value, bool) and value and ("fault" in name or "invalid" in name or "timeout" in name):
                bad_flags.append(name)
        self.state.ekf_flags = sorted(bad_flags)
        self.state.ekf_ok = not bad_flags

    def _on_mission_status(self, msg: Any) -> None:
        status = str(getattr(msg, "data", "")).strip().upper()
        if not status:
            return
        self.state.touch(self.name)
        self.state.mission_state = status
        self.state.mission_total = self.MISSION_TOTAL
        if status not in self.LANDING_TARGET_STATES:
            self.state.target_valid = False
        if status in self.MISSION_PROGRESS:
            self.state.mission_current = self.MISSION_PROGRESS[status]
        elif status.startswith("FAILSAFE"):
            self.state.failsafe_active = True
            if "mission_failsafe" not in self.state.failsafe_flags:
                self.state.failsafe_flags.append("mission_failsafe")

    def _on_rosout(self, msg: Any) -> None:
        level = str(getattr(msg, "level", "INFO"))
        name = getattr(msg, "name", "rosout")
        text = getattr(msg, "msg", "")
        self.log(level, f"[{name}] {text}")
