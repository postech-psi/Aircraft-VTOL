from __future__ import annotations

import math
import time
from enum import Enum, auto
from typing import Optional

import numpy as np
import rclpy
from px4_msgs.msg import (
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String

from drone_control.q_quadrotor_path_generator import (
    MotionProfilePathFollower,
    generate_quadrotor_path,
)


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class TestState(Enum):
    IDLE = auto()
    PREPARE_OFFBOARD = auto()
    TAKEOFF_TO_WP1 = auto()
    HOVER_AT_WP1 = auto()
    ALIGN_YAW_TO_WP2 = auto()
    FOLLOW_WP1_TO_WP2 = auto()
    SETTLE_AT_WP2 = auto()
    ALIGN_YAW_TO_WP3 = auto()
    FOLLOW_WP2_TO_WP3 = auto()
    SETTLE_AT_WP3 = auto()
    DESCEND_AT_WP3 = auto()
    DISARMING = auto()
    COMPLETE = auto()
    ABORTED = auto()


class WP2StopTest(Node):
    ACTIVE_MISSION_STATE = "WP2_STOP"
    LANDED_CONFIRM_S = 0.60
    LANDED_MAX_XY_SPEED_MPS = 0.35
    LANDED_MAX_VZ_MPS = 0.25
    LANDING_SETTLE_MAX_WAIT_S = 15.0
    LANDING_SETTLE_MAX_VZ_MPS = 0.25
    PX4_LAND_HANDOFF_DELAY_S = 0.15
    PX4_LAND_CONFIRM_TIMEOUT_S = 5.0

    def __init__(self) -> None:
        super().__init__("wp2_stop")

        # Mission geometry relative to the test start.
        self.declare_parameter("flight_altitude_m", 3.0)
        self.declare_parameter("wp2_north_m", 5.0)
        self.declare_parameter("wp2_east_m", 10.0)
        self.declare_parameter("wp3_north_m", 18.0)
        self.declare_parameter("wp3_east_m", 8.0)
        self.declare_parameter("hover_duration_s", 10.0)
        self.declare_parameter("waypoint_settle_time_s", 1.5)

        # Conservative horizontal motion profile.
        self.declare_parameter("path_spacing_m", 0.25)
        self.declare_parameter("max_speed_xy_mps", 1.0)
        self.declare_parameter("max_accel_mps2", 0.4)
        self.declare_parameter("max_decel_mps2", 0.35)
        self.declare_parameter("max_target_lead_m", 1.2)
        self.declare_parameter("max_cross_track_error_m", 1.0)
        self.declare_parameter("path_error_abort_m", 2.0)
        self.declare_parameter("finish_radius_m", 0.45)
        self.declare_parameter("finish_speed_mps", 0.30)
        self.declare_parameter("velocity_feedforward_scale", 0.25)

        self.declare_parameter(
            "waypoint_settle_speed_mps",
            0.15,
        )

        # Yaw is changed slowly and only while holding a waypoint.
        self.declare_parameter("yaw_tolerance_deg", 5.0)
        self.declare_parameter("yaw_align_min_time_s", 1.0)
        self.declare_parameter("max_yaw_rate_deg_s", 20.0)

        # Vertical profile.
        self.declare_parameter("takeoff_speed_mps", 0.30)
        self.declare_parameter("takeoff_z_tolerance_m", 0.15)
        self.declare_parameter("takeoff_max_vz_mps", 0.15)
        self.declare_parameter("descent_speed_max_mps", 0.20)
        self.declare_parameter("descent_speed_min_mps", 0.05)
        self.declare_parameter("descent_slow_zone_m", 2.0)
        self.declare_parameter("max_z_accel_mps2", 0.12)

        # Legacy landing parameters (not used for forced disarm).
        self.declare_parameter("disarm_z_error_m", 0.20)
        self.declare_parameter("disarm_max_vz_mps", 0.15)
        self.declare_parameter("disarm_max_xy_error_m", 0.40)

        self.declare_parameter("touchdown_commit_height_m", 0.50)
        self.declare_parameter("touchdown_descent_speed_mps", 0.15)
        self.declare_parameter("land_status_timeout_s", 2.00)

        # Communication, command retries and state timeouts.
        self.declare_parameter("local_position_timeout_s", 1.50)
        self.declare_parameter("offboard_prestream_s", 1.20)
        self.declare_parameter("command_retry_s", 1.00)
        self.declare_parameter("disarm_retry_s", 0.50)
        self.declare_parameter("land_retry_s", 0.50)
        self.declare_parameter("takeoff_timeout_s", 60.0)
        self.declare_parameter("yaw_align_timeout_s", 20.0)
        self.declare_parameter("path_timeout_s", 90.0)
        self.declare_parameter("descent_timeout_s", 60.0)

        self.flight_altitude_m = self._float_param("flight_altitude_m")
        self.wp2_north_m = self._float_param("wp2_north_m")
        self.wp2_east_m = self._float_param("wp2_east_m")
        self.wp3_north_m = self._float_param("wp3_north_m")
        self.wp3_east_m = self._float_param("wp3_east_m")
        self.hover_duration_s = self._float_param("hover_duration_s")
        self.waypoint_settle_time_s = self._float_param(
            "waypoint_settle_time_s"
        )

        self.path_spacing_m = self._float_param("path_spacing_m")
        self.max_speed_xy_mps = self._float_param("max_speed_xy_mps")
        self.max_accel_mps2 = self._float_param("max_accel_mps2")
        self.max_decel_mps2 = self._float_param("max_decel_mps2")
        self.max_target_lead_m = self._float_param("max_target_lead_m")
        self.max_cross_track_error_m = self._float_param(
            "max_cross_track_error_m"
        )
        self.path_error_abort_m = self._float_param("path_error_abort_m")
        self.finish_radius_m = self._float_param("finish_radius_m")
        self.finish_speed_mps = self._float_param("finish_speed_mps")
        self.velocity_feedforward_scale = self._float_param(
            "velocity_feedforward_scale"
        )

        self.waypoint_settle_speed_mps = (
            self._float_param(
                "waypoint_settle_speed_mps"
            )
        )

        self.yaw_tolerance_rad = math.radians(
            self._float_param("yaw_tolerance_deg")
        )
        self.yaw_align_min_time_s = self._float_param(
            "yaw_align_min_time_s"
        )
        self.max_yaw_rate_rad_s = math.radians(
            self._float_param("max_yaw_rate_deg_s")
        )

        self.takeoff_speed_mps = self._float_param("takeoff_speed_mps")
        self.takeoff_z_tolerance_m = self._float_param(
            "takeoff_z_tolerance_m"
        )
        self.takeoff_max_vz_mps = self._float_param("takeoff_max_vz_mps")
        self.descent_speed_max_mps = self._float_param(
            "descent_speed_max_mps"
        )
        self.descent_speed_min_mps = self._float_param(
            "descent_speed_min_mps"
        )
        self.descent_slow_zone_m = self._float_param("descent_slow_zone_m")
        self.max_z_accel_mps2 = self._float_param("max_z_accel_mps2")

        self.disarm_z_error_m = self._float_param("disarm_z_error_m")
        self.disarm_max_vz_mps = self._float_param("disarm_max_vz_mps")
        self.disarm_max_xy_error_m = self._float_param(
            "disarm_max_xy_error_m"
        )
        self.touchdown_commit_height_m = self._float_param(
            "touchdown_commit_height_m"
        )
        self.touchdown_descent_speed_mps = self._float_param(
            "touchdown_descent_speed_mps"
        )
        self.land_status_timeout_s = self._float_param(
            "land_status_timeout_s"
        )

        self.local_position_timeout_s = self._float_param(
            "local_position_timeout_s"
        )
        self.offboard_prestream_s = self._float_param("offboard_prestream_s")
        self.command_retry_s = self._float_param("command_retry_s")
        self.disarm_retry_s = self._float_param("disarm_retry_s")
        self.land_retry_s = self._float_param("land_retry_s")
        self.takeoff_timeout_s = self._float_param("takeoff_timeout_s")
        self.yaw_align_timeout_s = self._float_param("yaw_align_timeout_s")
        self.path_timeout_s = self._float_param("path_timeout_s")
        self.descent_timeout_s = self._float_param("descent_timeout_s")

        self._validate_parameters()

        self.mission_state = "INACTIVE"
        self.state = TestState.IDLE
        self.state_start_time = time.monotonic()

        self.current_pos: Optional[np.ndarray] = None
        self.current_vel = np.zeros(3, dtype=float)
        self.current_yaw = 0.0
        self.last_local_position_time = 0.0

        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.vehicle_landed = False
        self.last_land_detected_time = 0.0
        self.landed_true_since: Optional[float] = None
        self.touchdown_committed = False

        self.ground_z_ned = 0.0
        self.wp1: Optional[np.ndarray] = None
        self.wp2: Optional[np.ndarray] = None
        self.wp3: Optional[np.ndarray] = None
        self.leg1_follower: Optional[MotionProfilePathFollower] = None
        self.leg2_follower: Optional[MotionProfilePathFollower] = None

        self.initial_yaw = 0.0
        self.commanded_yaw: Optional[float] = None
        self.hover_start_time: Optional[float] = None

        self.commanded_z = 0.0
        self.commanded_z_speed = 0.0
        self.prepare_start_time = 0.0
        self.last_command_time = 0.0
        self.last_disarm_time = 0.0
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_control_time = time.monotonic()
        self.abort_sent = False

        qos_pub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_sub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            "/wp2_stop/trajectory_setpoint",
            qos_pub,
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_pub,
        )
        self.status_pub = self.create_publisher(
            String,
            "/wp2_stop/status",
            10,
        )
        self.mux_source_pub = self.create_publisher(
            String,
            "/setpoint_mux/source",
            10,
        )
        self.abort_pub = self.create_publisher(String, "/mission/abort", 10)
        self.emergency_pub = self.create_publisher(
            String,
            "/mission/emergency",
            10,
        )

        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.local_position_callback,
            qos_sub,
        )
        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self.vehicle_status_callback,
            qos_sub,
        )
        self.create_subscription(
            VehicleLandDetected,
            "/fmu/out/vehicle_land_detected",
            self.land_detected_callback,
            qos_sub,
        )
        self.create_subscription(
            String,
            "/mission/state",
            self.mission_state_callback,
            10,
        )
        self.create_subscription(
            String,
            "/mission/emergency",
            self.emergency_command_callback,
            10,
        )

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            "WP2 STOP test ready. Publish 'WP2 STOP' to /mission/start."
        )

    def _float_param(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _validate_parameters(self) -> None:
        positive_values = {
            "flight_altitude_m": self.flight_altitude_m,
            "hover_duration_s": self.hover_duration_s,
            "waypoint_settle_time_s": self.waypoint_settle_time_s,
            "path_spacing_m": self.path_spacing_m,
            "max_speed_xy_mps": self.max_speed_xy_mps,
            "max_accel_mps2": self.max_accel_mps2,
            "max_decel_mps2": self.max_decel_mps2,
            "max_target_lead_m": self.max_target_lead_m,
            "max_cross_track_error_m": self.max_cross_track_error_m,
            "path_error_abort_m": self.path_error_abort_m,
            "finish_radius_m": self.finish_radius_m,
            "finish_speed_mps": self.finish_speed_mps,
            "yaw_tolerance_deg": math.degrees(self.yaw_tolerance_rad),
            "yaw_align_min_time_s": self.yaw_align_min_time_s,
            "max_yaw_rate_deg_s": math.degrees(self.max_yaw_rate_rad_s),
            "takeoff_speed_mps": self.takeoff_speed_mps,
            "takeoff_z_tolerance_m": self.takeoff_z_tolerance_m,
            "takeoff_max_vz_mps": self.takeoff_max_vz_mps,
            "descent_speed_max_mps": self.descent_speed_max_mps,
            "descent_speed_min_mps": self.descent_speed_min_mps,
            "descent_slow_zone_m": self.descent_slow_zone_m,
            "max_z_accel_mps2": self.max_z_accel_mps2,
            "disarm_z_error_m": self.disarm_z_error_m,
            "disarm_max_vz_mps": self.disarm_max_vz_mps,
            "disarm_max_xy_error_m": self.disarm_max_xy_error_m,
            "touchdown_commit_height_m": self.touchdown_commit_height_m,
            "touchdown_descent_speed_mps": self.touchdown_descent_speed_mps,
            "land_status_timeout_s": self.land_status_timeout_s,
            "local_position_timeout_s": self.local_position_timeout_s,
            "offboard_prestream_s": self.offboard_prestream_s,
            "command_retry_s": self.command_retry_s,
            "disarm_retry_s": self.disarm_retry_s,
            "land_retry_s": self.land_retry_s,
            "takeoff_timeout_s": self.takeoff_timeout_s,
            "yaw_align_timeout_s": self.yaw_align_timeout_s,
            "path_timeout_s": self.path_timeout_s,
            "descent_timeout_s": self.descent_timeout_s,
        }
        for name, value in positive_values.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")

        if self.descent_speed_min_mps > self.descent_speed_max_mps:
            raise ValueError(
                "descent_speed_min_mps must be <= descent_speed_max_mps"
            )
        if not 0.0 <= self.velocity_feedforward_scale <= 1.0:
            raise ValueError("velocity_feedforward_scale must be in [0, 1]")
        if self.path_error_abort_m <= self.max_cross_track_error_m:
            raise ValueError(
                "path_error_abort_m must be greater than max_cross_track_error_m"
            )

    # ROS callbacks -------------------------------------------------
    def local_position_callback(self, msg: VehicleLocalPosition) -> None:
        position = np.array([msg.x, msg.y, msg.z], dtype=float)
        velocity = np.array([msg.vx, msg.vy, msg.vz], dtype=float)

        if np.all(np.isfinite(position)):
            self.current_pos = position
            self.last_local_position_time = time.monotonic()
        if np.all(np.isfinite(velocity)):
            self.current_vel = velocity
        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def vehicle_status_callback(self, msg: VehicleStatus) -> None:
        self.nav_state = int(msg.nav_state)
        self.arming_state = int(msg.arming_state)

    def land_detected_callback(
        self,
        msg: VehicleLandDetected,
    ) -> None:
        now = time.monotonic()
        previous_landed = self.vehicle_landed

        self.vehicle_landed = bool(msg.landed)
        self.last_land_detected_time = now

        if self.vehicle_landed:
            if not previous_landed:
                self.landed_true_since = now
                self.get_logger().info(
                    "PX4 landed candidate started."
                )
        else:
            if previous_landed:
                self.get_logger().warn(
                    "PX4 landed candidate cleared."
                )
            self.landed_true_since = None
    def mission_state_callback(self, msg: String) -> None:
        new_state = msg.data.strip().upper()
        if new_state == self.mission_state:
            return

        previous = self.mission_state
        self.mission_state = new_state
        self.get_logger().info(
            f"Mission state changed: {previous} -> {new_state}"
        )
        self.reset_runtime()
        self.state = TestState.IDLE
        self.state_start_time = time.monotonic()

    @staticmethod
    def body_offset_to_ned(
        forward_m: float,
        right_m: float,
        yaw: float,
    ) -> np.ndarray:
        return np.array(
            [
                math.cos(yaw) * forward_m
                - math.sin(yaw) * right_m,

                math.sin(yaw) * forward_m
                + math.cos(yaw) * right_m,
            ],
            dtype=float,
        )

    @staticmethod
    def normalize_command(text: str) -> str:
        normalized = text.strip().upper().replace("_", " ").replace("-", " ")
        return " ".join(normalized.split())

    def emergency_command_callback(self, msg: String) -> None:
        command = self.normalize_command(msg.data)
        accepted = {
            "EMERGENCY LANDING",
            "EMERGENCY LAND",
            "LAND NOW",
            "비상 착륙",
            "비상착륙",
        }
        if command not in accepted:
            return
        if self.mission_state != self.ACTIVE_MISSION_STATE:
            return
        if self.state in {TestState.COMPLETE, TestState.ABORTED}:
            return

        self.commanded_z_speed = 0.0
        self.state = TestState.ABORTED
        self.publish_status("WP2_STOP_ABORTED|EMERGENCY_LANDING")
        self.get_logger().fatal(
            "Emergency landing received during WP2 STOP. Normal setpoints "
            "stopped; q_safety is taking over with NAV_LAND."
        )

    # Runtime initialization ---------------------------------------
    def reset_runtime(self) -> None:
        self.wp1 = None
        self.wp2 = None
        self.wp3 = None
        self.leg1_follower = None
        self.leg2_follower = None
        self.initial_yaw = float(self.current_yaw)
        self.commanded_yaw = float(self.current_yaw)
        self.hover_start_time = None
        self.commanded_z = (
            float(self.current_pos[2]) if self.current_pos is not None else 0.0
        )
        self.commanded_z_speed = 0.0
        self.touchdown_committed = False
        self.landed_true_since = None
        self.prepare_start_time = 0.0
        self.last_command_time = 0.0
        self.last_disarm_time = 0.0
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_control_time = time.monotonic()
        self.abort_sent = False

    def begin_test(self) -> None:
        if self.current_pos is None:
            return

        origin_n = float(
            self.current_pos[0]
        )
        origin_e = float(
            self.current_pos[1]
        )

        # 현재 z를 출발 지면 z로 사용한다.
        self.ground_z_ned = float(
            self.current_pos[2]
        )

        # 현재 지면에서 flight_altitude_m만큼 상승
        flight_z = (
            self.ground_z_ned
            - abs(self.flight_altitude_m)
        )
        self.initial_yaw = float(
            self.current_yaw
        )

        self.commanded_yaw = float(
            self.current_yaw
        )
        wp2_offset = self.body_offset_to_ned(
            forward_m=self.wp2_north_m,
            right_m=self.wp2_east_m,
            yaw=self.initial_yaw,
        )

        wp3_offset = self.body_offset_to_ned(
            forward_m=self.wp3_north_m,
            right_m=self.wp3_east_m,
            yaw=self.initial_yaw,
        )

        self.initial_yaw = float(
            self.current_yaw
        )

        self.commanded_yaw = float(
            self.current_yaw
        )

        wp2_offset = self.body_offset_to_ned(
            forward_m=self.wp2_north_m,
            right_m=self.wp2_east_m,
            yaw=self.initial_yaw,
        )

        wp3_offset = self.body_offset_to_ned(
            forward_m=self.wp3_north_m,
            right_m=self.wp3_east_m,
            yaw=self.initial_yaw,
        )

        self.wp1 = np.array(
            [
                origin_n,
                origin_e,
                flight_z,
            ],
            dtype=float,
        )

        self.wp2 = np.array(
            [
                origin_n
                + float(wp2_offset[0]),

                origin_e
                + float(wp2_offset[1]),

                flight_z,
            ],
            dtype=float,
        )

        self.wp3 = np.array(
            [
                origin_n
                + float(wp3_offset[0]),

                origin_e
                + float(wp3_offset[1]),

                flight_z,
            ],
            dtype=float,
        )
        leg1_path = generate_quadrotor_path(
            np.vstack([self.wp1, self.wp2]),
            spacing_m=self.path_spacing_m,
            corner_radius_m=0.0,
        )
        leg2_path = generate_quadrotor_path(
            np.vstack([self.wp2, self.wp3]),
            spacing_m=self.path_spacing_m,
            corner_radius_m=0.0,
        )

        follower_kwargs = dict(
            max_speed_xy_mps=self.max_speed_xy_mps,
            max_speed_z_mps=0.40,
            max_accel_mps2=self.max_accel_mps2,
            max_decel_mps2=self.max_decel_mps2,
            max_lateral_accel_mps2=self.max_accel_mps2,
            max_target_lead_m=self.max_target_lead_m,
            max_cross_track_error_m=self.max_cross_track_error_m,
            turn_preview_m=1.0,
            turn_slowdown_gain=0.0,
            finish_radius_m=self.finish_radius_m,
            finish_speed_mps=self.finish_speed_mps,
            projection_search_back_m=0.75,
            projection_search_forward_m=12.0,
            initial_yaw=self.current_yaw,
        )
        self.leg1_follower = MotionProfilePathFollower(
            leg1_path,
            **follower_kwargs,
        )
        self.leg2_follower = MotionProfilePathFollower(
            leg2_path,
            **follower_kwargs,
        )

        self.initial_yaw = float(self.current_yaw)
        self.commanded_yaw = float(self.current_yaw)
        self.commanded_z = float(self.current_pos[2])
        self.commanded_z_speed = 0.0
        self.prepare_start_time = time.monotonic()
        self.last_command_time = 0.0
        self.last_disarm_time = 0.0
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.state = TestState.PREPARE_OFFBOARD
        self.state_start_time = time.monotonic()

        self.get_logger().warn(
            "WP2 STOP initialized with start-relative waypoints: "
            f"WP1=(0.00,0.00,{self.flight_altitude_m:.2f}), "
            f"WP2=({self.wp2_north_m:.2f},{self.wp2_east_m:.2f},"
            f"{self.flight_altitude_m:.2f}), "
            f"WP3=({self.wp3_north_m:.2f},{self.wp3_east_m:.2f},"
            f"{self.flight_altitude_m:.2f}), ground_z={self.ground_z_ned:.3f}"
        )

    def rebuild_geometry_from_armed_pose(self) -> None:
        """Rebuild all waypoints and followers from the post-ARM pose."""
        assert self.current_pos is not None

        origin_n = float(self.current_pos[0])
        origin_e = float(self.current_pos[1])
        self.ground_z_ned = float(self.current_pos[2])
        flight_z = self.ground_z_ned - abs(self.flight_altitude_m)

        self.initial_yaw = float(
            self.current_yaw
        )

        self.commanded_yaw = float(
            self.current_yaw
        )

        wp2_offset = self.body_offset_to_ned(
            forward_m=self.wp2_north_m,
            right_m=self.wp2_east_m,
            yaw=self.initial_yaw,
        )

        wp3_offset = self.body_offset_to_ned(
            forward_m=self.wp3_north_m,
            right_m=self.wp3_east_m,
            yaw=self.initial_yaw,
        )

        self.wp1 = np.array(
            [
                origin_n,
                origin_e,
                flight_z,
            ],
            dtype=float,
        )

        self.wp2 = np.array(
            [
                origin_n
                + float(wp2_offset[0]),

                origin_e
                + float(wp2_offset[1]),

                flight_z,
            ],
            dtype=float,
        )

        self.wp3 = np.array(
            [
                origin_n
                + float(wp3_offset[0]),

                origin_e
                + float(wp3_offset[1]),

                flight_z,
            ],
            dtype=float,
        )
        leg1_path = generate_quadrotor_path(
            np.vstack([self.wp1, self.wp2]),
            spacing_m=self.path_spacing_m,
            corner_radius_m=0.0,
        )
        leg2_path = generate_quadrotor_path(
            np.vstack([self.wp2, self.wp3]),
            spacing_m=self.path_spacing_m,
            corner_radius_m=0.0,
        )
        follower_kwargs = dict(
            max_speed_xy_mps=self.max_speed_xy_mps,
            max_speed_z_mps=0.40,
            max_accel_mps2=self.max_accel_mps2,
            max_decel_mps2=self.max_decel_mps2,
            max_lateral_accel_mps2=self.max_accel_mps2,
            max_target_lead_m=self.max_target_lead_m,
            max_cross_track_error_m=self.max_cross_track_error_m,
            turn_preview_m=1.0,
            turn_slowdown_gain=0.0,
            finish_radius_m=self.finish_radius_m,
            finish_speed_mps=self.finish_speed_mps,
            projection_search_back_m=0.75,
            projection_search_forward_m=12.0,
            initial_yaw=self.current_yaw,
        )
        self.leg1_follower = MotionProfilePathFollower(leg1_path, **follower_kwargs)
        self.leg2_follower = MotionProfilePathFollower(leg2_path, **follower_kwargs)
        self.initial_yaw = float(self.current_yaw)
        self.commanded_yaw = float(self.current_yaw)

    # Message helpers ----------------------------------------------
    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def publish_mux_source(self, source: str) -> None:
        msg = String()
        msg.data = source
        self.mux_source_pub.publish(msg)

    def begin_px4_land_handoff(self) -> None:
        """Stop Offboard output before handing control to PX4 LAND."""
        self.touchdown_committed = True
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = time.monotonic()
        self.publish_mux_source("PX4_LAND")

    def _limit_yaw(self, desired_yaw: float, dt: float) -> float:
        if self.commanded_yaw is None or not math.isfinite(self.commanded_yaw):
            self.commanded_yaw = float(desired_yaw)
            return self.commanded_yaw

        error = wrap_pi(desired_yaw - self.commanded_yaw)
        max_delta = self.max_yaw_rate_rad_s * max(dt, 1.0e-3)
        self.commanded_yaw = wrap_pi(
            self.commanded_yaw + float(np.clip(error, -max_delta, max_delta))
        )
        return self.commanded_yaw

    def publish_velocity_hover(
        self,
        target_z: float,
        yaw: float,
        dt: float,
    ) -> None:
        """
        XY 속도는 0으로 유지하고,
        Z는 목표 고도 오차로 수직속도를 계산한다.
        """

        if self.current_pos is None:
            return

        # PX4 Local NED에서는 위로 올라갈수록 z가 작아진다.
        z_error = float(
            target_z - self.current_pos[2]
        )

        # 작은 Z 오차에서는 불필요한 진동을 줄인다.
        if abs(z_error) < 0.03:
            z_error = 0.0

        current_vz = float(
            self.current_vel[2]
        )

        # Z 위치오차와 현재 수직속도를 사용한 PD 형태
        vz_command = (
            0.60 * z_error
            - 0.25 * current_vz
        )

        # 급격한 상승·하강을 막는다.
        vz_command = float(
            np.clip(
                vz_command,
                -0.20,
                0.20,
            )
        )

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()

        # position을 모두 NaN으로 두어
        # mux가 velocity mode를 선택하게 한다.
        msg.position = [
            math.nan,
            math.nan,
            math.nan,
        ]

        msg.velocity = [
            0.0,
            0.0,
            vz_command,
        ]

        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan,
        ]

        msg.yaw = float(
            self._limit_yaw(
                yaw,
                dt,
            )
        )

        msg.yawspeed = math.nan

        self.trajectory_pub.publish(msg)

    def publish_position_setpoint(
        self,
        target: np.ndarray,
        yaw: float,
        dt: float,
        velocity_ff: Optional[np.ndarray] = None,
    ) -> None:
        target = np.asarray(target, dtype=float).reshape(3)
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(target[0]), float(target[1]), float(target[2])]

        if velocity_ff is None:
            msg.velocity = [math.nan, math.nan, math.nan]
        else:
            velocity = np.asarray(velocity_ff, dtype=float).reshape(3)
            msg.velocity = [
                float(velocity[0]),
                float(velocity[1]),
                float(velocity[2]),
            ]

        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self._limit_yaw(yaw, dt))
        msg.yawspeed = math.nan
        self.trajectory_pub.publish(msg)

    def land_detected_is_fresh(self) -> bool:
        return (
            self.last_land_detected_time > 0.0
            and (
                time.monotonic() - self.last_land_detected_time
                <= self.land_status_timeout_s
            )
        )

    def landed_is_confirmed(self) -> bool:
        if (
            not self.land_detected_is_fresh()
            or not self.vehicle_landed
            or self.landed_true_since is None
        ):
            return False

        speed_xy = float(
            np.linalg.norm(self.current_vel[:2])
        )
        vz = abs(float(self.current_vel[2]))

        return (
            time.monotonic() - self.landed_true_since
            >= self.LANDED_CONFIRM_S
            and speed_xy
            <= self.LANDED_MAX_XY_SPEED_MPS
            and vz
            <= self.LANDED_MAX_VZ_MPS
        )

    def publish_touchdown_velocity(
        self,
        yaw: float,
        descent_speed: float,
    ) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [math.nan, math.nan, math.nan]
        msg.velocity = [0.0, 0.0, float(descent_speed)]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self._limit_yaw(yaw, 0.05))
        msg.yawspeed = math.nan
        self.trajectory_pub.publish(msg)

    def publish_vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
    ) -> None:
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def request_offboard_and_arm(self) -> None:
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=6.0,
        )
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
            param2=0.0,
        )

    def request_px4_land(self) -> None:
        """Final 0.5 m landing is handed to PX4 LAND mode."""
        now = time.monotonic()

        if (
            now - self.last_land_command_time
            < self.land_retry_s
        ):
            return

        self.last_land_command_time = now

        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = VehicleCommand.VEHICLE_CMD_NAV_LAND
        msg.param1 = math.nan
        msg.param2 = math.nan
        msg.param3 = math.nan
        msg.param4 = math.nan
        msg.param5 = math.nan
        msg.param6 = math.nan
        msg.param7 = math.nan
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

        self.get_logger().warn(
            "PX4 NAV_LAND requested for final touchdown."
        )

    def request_abort(self, reason: str) -> None:
        if self.abort_sent:
            return
        self.abort_sent = True

        abort_msg = String()
        abort_msg.data = f"FAILSAFE|{reason}"
        self.abort_pub.publish(abort_msg)

        emergency_msg = String()
        emergency_msg.data = "EMERGENCY LANDING"
        self.emergency_pub.publish(emergency_msg)

        self.get_logger().fatal(f"WP2 STOP requested FAILSAFE: {reason}")

    # State helpers -------------------------------------------------
    def local_position_is_fresh(self) -> bool:
        return (
            self.current_pos is not None
            and self.last_local_position_time > 0.0
            and time.monotonic() - self.last_local_position_time
            <= self.local_position_timeout_s
        )

    def is_offboard_and_armed(self) -> bool:
        return (
            self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

    def px4_auto_land_active(self) -> bool:
        auto_land_state = int(
            getattr(
                VehicleStatus,
                "NAVIGATION_STATE_AUTO_LAND",
                18,
            )
        )
        return self.nav_state == auto_land_state

    @staticmethod
    def yaw_to_point(start: np.ndarray, end: np.ndarray) -> float:
        delta = np.asarray(end[:2] - start[:2], dtype=float)
        return math.atan2(float(delta[1]), float(delta[0]))

    def move_z_setpoint(
        self,
        target_z: float,
        target_speed: float,
        dt: float,
    ) -> None:
        direction = 1.0 if target_z > self.commanded_z else -1.0
        target_speed = max(0.0, float(target_speed))
        max_speed_change = self.max_z_accel_mps2 * dt

        if self.commanded_z_speed < target_speed:
            self.commanded_z_speed = min(
                target_speed,
                self.commanded_z_speed + max_speed_change,
            )
        else:
            self.commanded_z_speed = max(
                target_speed,
                self.commanded_z_speed - max_speed_change,
            )

        next_z = self.commanded_z + direction * self.commanded_z_speed * dt
        if (
            direction > 0.0 and next_z > target_z
        ) or (
            direction < 0.0 and next_z < target_z
        ):
            next_z = target_z
            self.commanded_z_speed = 0.0
        self.commanded_z = float(next_z)

    def descent_speed(self, z_error: float) -> float:
        z_error = abs(float(z_error))
        if z_error <= self.touchdown_commit_height_m:
            return self.touchdown_descent_speed_mps
        if z_error >= self.descent_slow_zone_m:
            return self.descent_speed_max_mps
        denominator = max(
            1.0e-6,
            self.descent_slow_zone_m - self.touchdown_commit_height_m,
        )
        ratio = (
            z_error - self.touchdown_commit_height_m
        ) / denominator
        ratio = float(np.clip(ratio, 0.0, 1.0))
        return float(
            self.touchdown_descent_speed_mps
            + ratio * (
                self.descent_speed_max_mps
                - self.touchdown_descent_speed_mps
            )
        )

    def _set_state(self, new_state: TestState) -> None:
        if new_state == self.state:
            return
        self.get_logger().info(
            f"WP2 STOP state: {self.state.name} -> {new_state.name}"
        )
        self.state = new_state
        self.state_start_time = time.monotonic()

    def state_elapsed(self) -> float:
        return time.monotonic() - self.state_start_time

    def _abort_for_timeout(self, limit_s: float, label: str) -> bool:
        if self.state_elapsed() <= limit_s:
            return False
        self.request_abort(f"{label} timeout after {self.state_elapsed():.1f} s")
        self.state = TestState.ABORTED
        return True

    def _flight_mode_is_valid(self) -> bool:
        if (
            self.land_detected_is_fresh()
            and self.vehicle_landed
        ):
            return True

        if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.publish_status("WP2_STOP_UNEXPECTED_DISARM")
            self.state = TestState.ABORTED
            return False
        if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.request_abort("WP2 STOP lost OFFBOARD mode")
            self.state = TestState.ABORTED
            return False
        return True

    # Main control loop --------------------------------------------
    def control_loop(self) -> None:
        now = time.monotonic()
        dt = float(np.clip(now - self.last_control_time, 0.001, 0.25))
        self.last_control_time = now

        if self.mission_state != self.ACTIVE_MISSION_STATE:
            return

        if self.state == TestState.IDLE:
            if not self.local_position_is_fresh():
                self.publish_status("WP2_STOP_WAITING_FOR_LOCAL_POSITION")
                return
            self.begin_test()
            return

        if self.state == TestState.COMPLETE:
            self.publish_status("WP2_STOP_COMPLETE")
            return

        if self.state == TestState.ABORTED:
            self.publish_status("WP2_STOP_ABORTED")
            return

        if self.state == TestState.DISARMING:
            # Keep q_setpoint_mux from publishing Offboard heartbeat/HOLD
            # while PX4 LAND owns the vehicle.
            self.publish_mux_source("PX4_LAND")

            if (
                self.arming_state
                == VehicleStatus.ARMING_STATE_DISARMED
            ):
                self._set_state(TestState.COMPLETE)
                self.publish_status("WP2_STOP_COMPLETE")
                self.get_logger().info(
                    "PX4 auto-disarm confirmed. WP2 STOP complete."
                )
                return

            if (
                not self.px4_auto_land_active()
                and time.monotonic() - self.land_handoff_start_time
                >= self.PX4_LAND_HANDOFF_DELAY_S
            ):
                self.request_px4_land()

            if (
                not self.px4_auto_land_active()
                and not (
                    self.land_detected_is_fresh()
                    and self.vehicle_landed
                )
                and time.monotonic() - self.land_handoff_start_time
                >= self.PX4_LAND_CONFIRM_TIMEOUT_S
            ):
                self.request_abort(
                    "PX4 AUTO_LAND mode was not confirmed within "
                    f"{self.PX4_LAND_CONFIRM_TIMEOUT_S:.1f} s"
                )
                self.state = TestState.ABORTED
                return

            if (
                self.land_detected_is_fresh()
                and self.vehicle_landed
            ):
                self.publish_status(
                    "WP2_STOP_LANDED_WAITING_AUTO_DISARM"
                )
            else:
                self.publish_status(
                    "WP2_STOP_PX4_LAND_ACTIVE|"
                    f"nav_state={self.nav_state}"
                )
            return

        if not self.local_position_is_fresh():
            self.publish_status("WP2_STOP_LOCAL_POSITION_STALE")
            if self.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                self.request_abort("WP2 STOP vehicle local position stale")
            self.state = TestState.ABORTED
            return

        assert self.current_pos is not None
        assert self.wp1 is not None
        assert self.wp2 is not None
        assert self.wp3 is not None

        if self.state == TestState.PREPARE_OFFBOARD:
            self.publish_position_setpoint(
                self.current_pos,
                self.initial_yaw,
                dt,
            )
            self.publish_status("WP2_STOP_PREPARE_OFFBOARD")

            if (
                now - self.prepare_start_time >= self.offboard_prestream_s
                and now - self.last_command_time >= self.command_retry_s
            ):
                self.request_offboard_and_arm()
                self.last_command_time = now

            if self.is_offboard_and_armed():
                self.rebuild_geometry_from_armed_pose()
                self.commanded_z = self.ground_z_ned
                self.commanded_z_speed = 0.0
                self._set_state(TestState.TAKEOFF_TO_WP1)
                self.get_logger().info(
                    "WP2 STOP geometry rebuilt from the armed pose."
                )
            return

        # Never attempt to re-arm after flight has started.
        if not self._flight_mode_is_valid():
            return

        if self.state == TestState.TAKEOFF_TO_WP1:
            if self._abort_for_timeout(self.takeoff_timeout_s, "takeoff"):
                return
            self.move_z_setpoint(self.wp1[2], self.takeoff_speed_mps, dt)
            target = self.wp1.copy()
            target[2] = self.commanded_z
            self.publish_position_setpoint(target, self.initial_yaw, dt)

            z_error = abs(float(self.current_pos[2] - self.wp1[2]))
            xy_error = float(np.linalg.norm(self.current_pos[:2] - self.wp1[:2]))
            vz = abs(float(self.current_vel[2]))
            self.publish_status(
                "WP2_STOP_TAKEOFF|"
                f"xy_error={xy_error:.3f}|z_error={z_error:.3f}|"
                f"vz={vz:.3f}|sp_z={self.commanded_z:.3f}"
            )
            if (
                z_error <= self.takeoff_z_tolerance_m
                and xy_error <= self.finish_radius_m
                and vz <= self.takeoff_max_vz_mps
            ):
                self.commanded_z = float(self.wp1[2])
                self.commanded_z_speed = 0.0
                self.hover_start_time = now
                self._set_state(TestState.HOVER_AT_WP1)
            return

        if self.state == TestState.HOVER_AT_WP1:
            self.publish_position_setpoint(
                self.wp1,
                self.initial_yaw,
                dt,
            )
            if self.hover_start_time is None:
                self.hover_start_time = now
            elapsed = now - self.hover_start_time
            self.publish_status(
                "WP2_STOP_HOVER_WP1|"
                f"elapsed={elapsed:.1f}|"
                f"remaining={max(0.0, self.hover_duration_s - elapsed):.1f}"
            )
            if elapsed >= self.hover_duration_s:
                self._set_state(TestState.ALIGN_YAW_TO_WP2)
            return

        if self.state == TestState.ALIGN_YAW_TO_WP2:
            if self._abort_for_timeout(self.yaw_align_timeout_s, "WP2 yaw align"):
                return
            target_yaw = self.yaw_to_point(self.wp1, self.wp2)
            self.publish_position_setpoint(
                self.wp1,
                target_yaw,
                dt,
            )
            yaw_error = abs(wrap_pi(target_yaw - self.current_yaw))
            self.publish_status(
                "WP2_STOP_ALIGN_WP2|"
                f"yaw_error_deg={math.degrees(yaw_error):.1f}|"
                f"elapsed={self.state_elapsed():.1f}"
            )
            if (
                self.state_elapsed() >= self.yaw_align_min_time_s
                and yaw_error <= self.yaw_tolerance_rad
            ):
                assert self.leg1_follower is not None
                self.leg1_follower.reset(self.current_pos)
                self._set_state(TestState.FOLLOW_WP1_TO_WP2)
            return

        if self.state == TestState.FOLLOW_WP1_TO_WP2:
            if self._abort_for_timeout(self.path_timeout_s, "WP1-to-WP2 path"):
                return
            assert self.leg1_follower is not None
            result = self.leg1_follower.update(
                self.current_pos,
                dt,
                self.current_vel,
            )
            if result.cross_track_error_m > self.path_error_abort_m:
                self.request_abort(
                    "WP1-to-WP2 cross-track error "
                    f"{result.cross_track_error_m:.2f} m"
                )
                self.state = TestState.ABORTED
                return
            self.publish_position_setpoint(
                result.target,
                self.yaw_to_point(self.wp1, self.wp2),
                dt,
                self.velocity_feedforward_scale * result.target_velocity,
            )
            self.publish_status(
                "WP2_STOP_FOLLOW_WP2|"
                f"remaining={result.remaining_distance_m:.2f}|"
                f"speed={result.target_speed_mps:.2f}|"
                f"cte={result.cross_track_error_m:.2f}"
            )
            if result.finished:
                self._set_state(TestState.SETTLE_AT_WP2)
            return

        if self.state == TestState.SETTLE_AT_WP2:
            yaw = self.yaw_to_point(self.wp1, self.wp2)
            self.publish_position_setpoint(
                self.wp2,
                yaw,
                dt,
            )
            speed_xy = float(np.linalg.norm(self.current_vel[:2]))
            self.publish_status(
                "WP2_STOP_SETTLE_WP2|"
                f"elapsed={self.state_elapsed():.1f}|speed_xy={speed_xy:.2f}"
            )
            xy_error = float(np.linalg.norm(self.current_pos[:2]-self.wp2[:2]))
            if (
                self.state_elapsed() >= self.waypoint_settle_time_s
                and xy_error <= self.finish_radius_m
                and speed_xy <= self.waypoint_settle_speed_mps
            ):
                self._set_state(TestState.ALIGN_YAW_TO_WP3)
            return

        if self.state == TestState.ALIGN_YAW_TO_WP3:
            if self._abort_for_timeout(self.yaw_align_timeout_s, "WP3 yaw align"):
                return
            target_yaw = self.yaw_to_point(self.wp2, self.wp3)
            self.publish_position_setpoint(
                self.wp2,
                target_yaw,
                dt,
            )
            yaw_error = abs(wrap_pi(target_yaw - self.current_yaw))
            self.publish_status(
                "WP2_STOP_ALIGN_WP3|"
                f"yaw_error_deg={math.degrees(yaw_error):.1f}|"
                f"elapsed={self.state_elapsed():.1f}"
            )
            if (
                self.state_elapsed() >= self.yaw_align_min_time_s
                and yaw_error <= self.yaw_tolerance_rad
            ):
                assert self.leg2_follower is not None
                self.leg2_follower.reset(self.current_pos)
                self._set_state(TestState.FOLLOW_WP2_TO_WP3)
            return

        if self.state == TestState.FOLLOW_WP2_TO_WP3:
            if self._abort_for_timeout(self.path_timeout_s, "WP2-to-WP3 path"):
                return
            assert self.leg2_follower is not None
            result = self.leg2_follower.update(
                self.current_pos,
                dt,
                self.current_vel,
            )
            if result.cross_track_error_m > self.path_error_abort_m:
                self.request_abort(
                    "WP2-to-WP3 cross-track error "
                    f"{result.cross_track_error_m:.2f} m"
                )
                self.state = TestState.ABORTED
                return
            self.publish_position_setpoint(
                result.target,
                self.yaw_to_point(self.wp2, self.wp3),
                dt,
                self.velocity_feedforward_scale * result.target_velocity,
            )
            self.publish_status(
                "WP2_STOP_FOLLOW_WP3|"
                f"remaining={result.remaining_distance_m:.2f}|"
                f"speed={result.target_speed_mps:.2f}|"
                f"cte={result.cross_track_error_m:.2f}"
            )
            if result.finished:
                self._set_state(TestState.SETTLE_AT_WP3)
            return

        if self.state == TestState.SETTLE_AT_WP3:
            final_yaw = self.yaw_to_point(
                self.wp2,
                self.wp3,
            )

            # Hold the exact final waypoint until position and velocity settle.
            self.publish_position_setpoint(
                self.wp3,
                final_yaw,
                dt,
            )

            elapsed = self.state_elapsed()
            speed_xy = float(
                np.linalg.norm(
                    self.current_vel[:2]
                )
            )
            vz = abs(float(self.current_vel[2]))

            settled = (
                elapsed
                >= self.waypoint_settle_time_s
                and speed_xy
                <= self.waypoint_settle_speed_mps
                and vz
                <= self.LANDING_SETTLE_MAX_VZ_MPS
            )

            max_wait_reached = (
                elapsed
                >= self.LANDING_SETTLE_MAX_WAIT_S
            )

            self.publish_status(
                "WP2_STOP_SETTLE_WP3|"
                f"elapsed={elapsed:.1f}|"
                f"speed_xy={speed_xy:.3f}|"
                f"vz={vz:.3f}|"
                f"max_wait={int(max_wait_reached)}"
            )

            if settled:
                self.wp3[0] = float(self.current_pos[0])
                self.wp3[1] = float(self.current_pos[1])
                self.commanded_z_speed = 0.0
                self.begin_px4_land_handoff()
                self._set_state(TestState.DISARMING)
                self.publish_status(
                    "WP2_STOP_PX4_LAND_ACTIVE|phase=HANDOFF"
                )
                self.get_logger().warn(
                    "WP3 reached and settled. Entire descent handed to "
                    "PX4 LAND; Local Z is not used as AGL."
                )
            elif max_wait_reached:
                self.request_abort(
                    "WP3 did not settle before PX4 LAND handoff"
                )
                self.state = TestState.ABORTED

            return

        # 주의:
        # 이 if는 SETTLE_AT_WP3 내부가 아니라
        # 위 if와 동일한 들여쓰기여야 한다.
        if self.state == TestState.DESCEND_AT_WP3:
            if self._abort_for_timeout(
                self.descent_timeout_s,
                "WP3 descent",
            ):
                return

            z_error = abs(float(self.current_pos[2] - self.ground_z_ned))
            xy_error = float(
                np.linalg.norm(self.current_pos[:2] - self.wp3[:2])
            )
            vz = abs(float(self.current_vel[2]))
            final_yaw = self.yaw_to_point(self.wp2, self.wp3)

            if (
                self.land_detected_is_fresh()
                and self.vehicle_landed
            ):
                self.touchdown_committed = True
                self.commanded_z_speed = 0.0
                self._set_state(TestState.DISARMING)
                self.begin_px4_land_handoff()
                self.publish_status(
                    "WP2_STOP_LANDED_WAITING_AUTO_DISARM"
                )
                return

            if (
                not self.touchdown_committed
                and z_error <= self.touchdown_commit_height_m
            ):
                self.touchdown_committed = True
                self.commanded_z_speed = 0.0
                self._set_state(TestState.DISARMING)
                self.begin_px4_land_handoff()
                self.get_logger().warn(
                    "WP2 STOP final landing handed to PX4 LAND: "
                    f"estimated_z_error={z_error:.3f}"
                )
                self.publish_status(
                    "WP2_STOP_PX4_LAND_ACTIVE"
                )
                return

            descent_speed = self.descent_speed(z_error)
            self.move_z_setpoint(
                self.ground_z_ned,
                descent_speed,
                dt,
            )
            target = self.wp3.copy()
            target[2] = float(self.commanded_z)
            self.publish_position_setpoint(target, final_yaw, dt)
            self.publish_status(
                "WP2_STOP_DESCEND_WP3|"
                f"z_error={z_error:.3f}|"
                f"xy_error={xy_error:.3f}|"
                f"vz={vz:.3f}|"
                f"descent_speed={descent_speed:.3f}|"
                f"sp_z={self.commanded_z:.3f}"
            )
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WP2StopTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
