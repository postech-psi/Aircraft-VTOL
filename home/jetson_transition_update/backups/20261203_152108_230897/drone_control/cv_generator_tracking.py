"""Straight-line vision landing approach mission.

Mission:
    take off vertically -> fly one straight horizontal segment -> hold above
    the ArUco marker -> keep the legacy landing handoff status.

The horizontal distance is controlled with the ROS parameter
``straight_distance_m``.  ``straight_bearing_deg`` is measured in the mission
body frame: 0 deg = initial forward, +90 deg = initial right.

For vision validation this node also publishes the known marker ground position
in PX4 Local NED on /vision_validation/marker_truth_ned.  The published D
coordinate is the mission-start ground z, not the drone's cruise-altitude z.

Existing /generator_tracking/trajectory_setpoint, /generator_tracking/status,
GENERATOR_NEW_HALF mission-state handling, and GENERATOR_NEW_HALF_WP5_REACHED
status are intentionally preserved for compatibility with the current
supervision/landing handoff.
"""

from __future__ import annotations

import math
import time
from enum import Enum, auto
from typing import Optional

import numpy as np
import rclpy
from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import Float32MultiArray, String

from drone_control.q_quadrotor_path_generator import (
    MotionProfilePathFollower,
    generate_quadrotor_path,
)


class InternalState(Enum):
    IDLE = auto()
    PREPARE_OFFBOARD = auto()
    TAKEOFF_TO_CRUISE = auto()
    FOLLOW_OUTBOUND = auto()
    HOLD_OUTBOUND_END = auto()
    FOLLOW_RETURN = auto()
    HOLD_RETURN_END = auto()


class QuadrotorHalfMissionManager(Node):
    def __init__(self) -> None:
        super().__init__("q_generator_tracking_new_half")

        # ----------------------------
        # Configurable mission values
        # ----------------------------
        self.declare_parameter("cruise_altitude_m", 5.0)
        self.declare_parameter("approach_altitude_m", 5.0)
        self.declare_parameter("path_spacing_m", 0.30)
        self.declare_parameter("corner_radius_m", 2.0)
        self.declare_parameter("max_speed_xy_mps", 2.0)
        self.declare_parameter("max_speed_z_mps", 1.0)
        self.declare_parameter("max_accel_mps2", 0.50)
        self.declare_parameter("max_decel_mps2", 0.70)
        self.declare_parameter("finish_radius_m", 0.40)
        self.declare_parameter("takeoff_xy_tolerance_m", 0.50)
        self.declare_parameter("takeoff_z_tolerance_m", 0.25)
        self.declare_parameter("finish_speed_mps", 0.35)
        self.declare_parameter("max_yaw_rate_deg_s", 20.0)
        self.declare_parameter("local_position_timeout_s", 0.5)
        self.declare_parameter("rep_hover_duration_s", 10.0)

        # Straight segment geometry (body-relative at post-ARM mission start).
        # 0 deg = initial forward, +90 deg = initial right.
        self.declare_parameter("straight_distance_m", 8.0)
        self.declare_parameter("straight_bearing_deg", 0.0)


        self.cruise_altitude_m = float(self.get_parameter("cruise_altitude_m").value)
        self.approach_altitude_m = float(self.get_parameter("approach_altitude_m").value)
        self.path_spacing_m = float(self.get_parameter("path_spacing_m").value)
        self.corner_radius_m = float(self.get_parameter("corner_radius_m").value)
        self.max_speed_xy_mps = float(self.get_parameter("max_speed_xy_mps").value)
        self.max_speed_z_mps = float(self.get_parameter("max_speed_z_mps").value)
        self.max_accel_mps2 = float(self.get_parameter("max_accel_mps2").value)
        self.max_decel_mps2 = float(self.get_parameter("max_decel_mps2").value)
        self.finish_radius_m = float(self.get_parameter("finish_radius_m").value)
        self.takeoff_xy_tolerance_m = float(self.get_parameter("takeoff_xy_tolerance_m").value)
        self.takeoff_z_tolerance_m = float(self.get_parameter("takeoff_z_tolerance_m").value)
        self.finish_speed_mps = float(self.get_parameter("finish_speed_mps").value)
        self.max_yaw_rate_rad_s = math.radians(
            float(self.get_parameter("max_yaw_rate_deg_s").value)
        )
        self.local_position_timeout_s = float(
            self.get_parameter("local_position_timeout_s").value
        )
        self.rep_hover_duration_s = float(
            self.get_parameter("rep_hover_duration_s").value
        )
        self.straight_distance_m = float(
            self.get_parameter("straight_distance_m").value
        )
        self.straight_bearing_rad = math.radians(
            float(self.get_parameter("straight_bearing_deg").value)
        )

        positive_parameters = {
            "cruise_altitude_m": self.cruise_altitude_m,
            "approach_altitude_m": self.approach_altitude_m,
            "path_spacing_m": self.path_spacing_m,
            "max_speed_xy_mps": self.max_speed_xy_mps,
            "max_speed_z_mps": self.max_speed_z_mps,
            "max_accel_mps2": self.max_accel_mps2,
            "max_decel_mps2": self.max_decel_mps2,
            "finish_radius_m": self.finish_radius_m,
            "finish_speed_mps": self.finish_speed_mps,
            "max_yaw_rate_deg_s": math.degrees(self.max_yaw_rate_rad_s),
            "local_position_timeout_s": self.local_position_timeout_s,
            "rep_hover_duration_s": self.rep_hover_duration_s,
            "straight_distance_m": self.straight_distance_m,
        }
        for name, value in positive_parameters.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")
        if self.corner_radius_m < 0.0:
            raise ValueError("corner_radius_m must be non-negative")

        # ----------------------------
        # Runtime state
        # ----------------------------
        self.state = InternalState.IDLE
        self.requested_mission_state = "INACTIVE"
        self.pending_leg: Optional[str] = None
        self.current_pos: Optional[np.ndarray] = None
        self.current_vel: Optional[np.ndarray] = None
        self.current_yaw = 0.0
        self.commanded_yaw: Optional[float] = None
        self.last_local_position_time = 0.0
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.prepare_counter = 0
        self.last_command_request_time = 0.0
        self.last_control_time = time.monotonic()
        self.last_log_time = 0.0
        self.rep_hover_start_time: Optional[float] = None
        self.hover_hold_z: Optional[float] = None
        self.mission_origin_yaw: Optional[float] = None
        self.mission_frame_locked = False
        self.mission_origin_ned: Optional[
            np.ndarray
        ] = None

        # 출발 지면의 Local NED z
        self.ground_z_ned: Optional[float] = None

        # 상대좌표 원점이 정해진 뒤 생성된다.
        self.wp1_cruise: Optional[np.ndarray] = None
        self.wp1_approach: Optional[np.ndarray] = None
        self.wp2: Optional[np.ndarray] = None
        self.wp3: Optional[np.ndarray] = None
        self.wp4: Optional[np.ndarray] = None
        self.wp5: Optional[np.ndarray] = None
        self.rep: Optional[np.ndarray] = None
        self.rep_above: Optional[np.ndarray] = None
        self.marker_truth_ned: Optional[np.ndarray] = None

        self.outbound_path: Optional[np.ndarray] = None
        self.return_path: Optional[np.ndarray] = None

        self.outbound_follower: Optional[
            MotionProfilePathFollower
        ] = None

        self.return_follower: Optional[
            MotionProfilePathFollower
        ] = None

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

        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            "/generator_tracking/trajectory_setpoint",
            qos_pub,
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_pub,
        )
        self.status_pub = self.create_publisher(String, "/generator_tracking/status", 10)
        self.marker_truth_pub = self.create_publisher(
            Float32MultiArray,
            "/vision_validation/marker_truth_ned",
            qos_pub,
        )

        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.local_position_callback,
            qos_sub,
        )
        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self.vehicle_status_callback,
            qos_sub,
        )
        self.mission_state_sub = self.create_subscription(
            String,
            "/mission/state",
            self.mission_state_callback,
            10,
        )

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Straight generator_tracking_new_half started (20 Hz).")
        self.get_logger().info("Dubins and VTOL transition commands are not used.")

    # ------------------------------------------------------------------
    # Straight mission geometry.
    # ------------------------------------------------------------------
    def _load_waypoints_and_paths(self) -> None:
        if self.mission_origin_ned is None or self.mission_origin_yaw is None:
            raise RuntimeError("Mission origin position or yaw is not initialized")

        origin_yaw = float(self.mission_origin_yaw)
        origin = self.mission_origin_ned.copy()
        origin_n = float(origin[0])
        origin_e = float(origin[1])
        origin_z = float(origin[2])
        self.ground_z_ned = origin_z

        # Horizontal endpoint in the mission BODY frame.
        # bearing 0 deg = forward, +90 deg = right.
        forward_m = self.straight_distance_m * math.cos(self.straight_bearing_rad)
        right_m = self.straight_distance_m * math.sin(self.straight_bearing_rad)

        wp1_body = np.array([0.0, 0.0, self.cruise_altitude_m], dtype=float)
        endpoint_body = np.array(
            [forward_m, right_m, self.cruise_altitude_m],
            dtype=float,
        )

        def body_waypoint_to_local_ned(body_wp: np.ndarray) -> np.ndarray:
            xy_offset = self.body_offset_to_ned(
                float(body_wp[0]),
                float(body_wp[1]),
                origin_yaw,
            )
            return np.array(
                [
                    origin_n + float(xy_offset[0]),
                    origin_e + float(xy_offset[1]),
                    origin_z - abs(float(body_wp[2])),
                ],
                dtype=float,
            )

        # WP1 = takeoff point, WP2/WP5 = same straight-line endpoint.
        # WP3/WP4 aliases are retained only so legacy attributes remain valid.
        self.wp1_cruise = body_waypoint_to_local_ned(wp1_body)
        endpoint = body_waypoint_to_local_ned(endpoint_body)
        self.wp2 = endpoint.copy()
        self.wp3 = endpoint.copy()
        self.wp4 = endpoint.copy()
        self.wp5 = endpoint.copy()
        self.rep = endpoint.copy()
        self.rep_above = endpoint.copy()

        # The physical ArUco marker is on the ground.  Its truth XY is the
        # straight endpoint XY, but its D is the mission-start ground z.
        self.marker_truth_ned = np.array(
            [float(endpoint[0]), float(endpoint[1]), origin_z],
            dtype=float,
        )

        approach_z = origin_z - abs(self.approach_altitude_m)
        self.wp1_approach = np.array([origin_n, origin_e, approach_z], dtype=float)

        # Exactly one horizontal segment after takeoff.
        self.outbound_path = generate_quadrotor_path(
            np.vstack([self.wp1_cruise, self.wp2]),
            spacing_m=self.path_spacing_m,
            corner_radius_m=0.0,
        )

        # Not used by NEW_HALF, retained only for class compatibility.
        self.return_path = generate_quadrotor_path(
            np.vstack([self.wp2, self.wp1_approach]),
            spacing_m=self.path_spacing_m,
            corner_radius_m=0.0,
        )

        follower_kwargs = dict(
            max_speed_xy_mps=self.max_speed_xy_mps,
            max_corner_speed_mps=0.65,
            max_speed_z_mps=self.max_speed_z_mps,
            max_accel_mps2=self.max_accel_mps2,
            max_decel_mps2=self.max_decel_mps2,
            max_lateral_accel_mps2=0.30,
            max_target_lead_m=1.80,
            max_cross_track_error_m=1.50,
            turn_preview_m=2.50,
            turn_slowdown_gain=0.85,
            finish_radius_m=self.finish_radius_m,
            finish_speed_mps=self.finish_speed_mps,
            projection_search_back_m=1.00,
            projection_search_forward_m=6.00,
        )

        self.outbound_follower = MotionProfilePathFollower(
            self.outbound_path,
            **follower_kwargs,
        )
        self.return_follower = MotionProfilePathFollower(
            self.return_path,
            **follower_kwargs,
        )

        self.publish_marker_truth()

        self.get_logger().warn(
            "Straight HALF mission generated: "
            f"distance={self.straight_distance_m:.2f} m, "
            f"bearing_body_deg={math.degrees(self.straight_bearing_rad):.1f}, "
            f"origin_local=({origin_n:.2f},{origin_e:.2f},{origin_z:.2f}), "
            f"endpoint_drone={self.wp2}, marker_truth={self.marker_truth_ned}, "
            f"path_points={len(self.outbound_path)}"
        )

    # ----------------------------
    # ROS callbacks
    # ----------------------------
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

    def mission_state_callback(
        self,
        msg: String,
    ) -> None:
        raw_state = msg.data.strip().upper()
        new_state = raw_state.split("|", 1)[0]

        if new_state == self.requested_mission_state:
            return

        self.get_logger().info(
            "Mission state changed: "
            f"{self.requested_mission_state} "
            f"-> {new_state}"
        )

        self.requested_mission_state = new_state

        if new_state == "GENERATOR_NEW_HALF":
            # WP1 HALF 전용 노드는 출발 경로만 실행한다.
            self._begin_leg("outbound")

        else:
            # WP1_LANDING으로 전환되면 즉시 setpoint 발행을 중단한다.
            self.state = InternalState.IDLE
            self.pending_leg = None

    def _begin_leg(
        self,
        leg: str,
    ) -> None:
        self.pending_leg = leg
        self.prepare_counter = 0
        self.last_command_request_time = 0.0
        self.last_control_time = (
            time.monotonic()
        )

        self.commanded_yaw = float(
            self.current_yaw
        )

        self.hover_hold_z = None

        self.state = (
            InternalState.PREPARE_OFFBOARD
        )

        if leg == "outbound":
            # 새로운 출발 미션일 때만
            # 원점, 기준 yaw, 기존 경로를 초기화한다.
            self.mission_origin_ned = None
            self.mission_origin_yaw = None
            self.mission_frame_locked = False

            self.ground_z_ned = None
            self.rep_hover_start_time = None

            self.wp1_cruise = None
            self.wp1_approach = None
            self.wp2 = None
            self.wp3 = None
            self.wp4 = None
            self.wp5 = None
            self.rep = None
            self.rep_above = None
            self.marker_truth_ned = None

            self.outbound_path = None
            self.return_path = None

            self.outbound_follower = None
            self.return_follower = None

            self.get_logger().info(
                "Starting a new WP1 HALF outbound mission. "
                "Body-relative mission frame will be "
                "locked after ARM."
            )

        elif leg == "return":
            # 귀환에서는 출발 당시 원점, yaw, 경로를
            # 절대 초기화하면 안 된다.
            if (
                self.mission_origin_ned is None
                or self.mission_origin_yaw is None
                or self.return_path is None
                or self.return_follower is None
            ):
                self.publish_status(
                    "GENERATOR_RETURN_ORIGIN_MISSING"
                )

                self.get_logger().error(
                    "Return mission rejected: "
                    "outbound mission origin, yaw, "
                    "or return path is missing."
                )

                self.pending_leg = None
                self.state = InternalState.IDLE
                return

            self.get_logger().info(
                "Starting return mission with the "
                "original outbound Body-relative frame."
            )

        else:
            self.get_logger().error(
                f"Unknown generator leg: {leg}"
            )

            self.pending_leg = None
            self.state = InternalState.IDLE

    # ----------------------------
    # PX4 messages
    # ----------------------------
    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _limit_yaw(self, desired_yaw: float, dt: float) -> float:
        if not math.isfinite(desired_yaw):
            return math.nan
        if self.commanded_yaw is None or not math.isfinite(self.commanded_yaw):
            self.commanded_yaw = float(desired_yaw)
            return self.commanded_yaw

        error = math.atan2(
            math.sin(desired_yaw - self.commanded_yaw),
            math.cos(desired_yaw - self.commanded_yaw),
        )
        max_delta = self.max_yaw_rate_rad_s * max(dt, 1.0e-3)
        self.commanded_yaw += float(np.clip(error, -max_delta, max_delta))
        self.commanded_yaw = math.atan2(math.sin(self.commanded_yaw), math.cos(self.commanded_yaw))
        return self.commanded_yaw

    def publish_position_setpoint(
        self,
        target: np.ndarray,
        yaw: float = math.nan,
        velocity_ff: Optional[np.ndarray] = None,
        dt: float = 0.05,
    ) -> None:
        target = np.asarray(target, dtype=float).reshape(3)
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(target[0]), float(target[1]), float(target[2])]

        if velocity_ff is None:
            msg.velocity = [math.nan, math.nan, math.nan]
        else:
            velocity = np.asarray(velocity_ff, dtype=float).reshape(3)
            msg.velocity = [float(velocity[0]), float(velocity[1]), float(velocity[2])]

        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan,
        ]

        if math.isfinite(float(yaw)):
            yaw_command = self._limit_yaw(
                float(yaw),
                dt,
            )
        else:
            yaw_command = self.commanded_yaw

        if (
            yaw_command is not None
            and math.isfinite(float(yaw_command))
        ):
            msg.yaw = float(yaw_command)
        else:
            msg.yaw = math.nan

        msg.yawspeed = math.nan

        self.trajectory_setpoint_pub.publish(msg)

    def publish_xy_zero_hold_z(
        self,
        z_target: float,
        yaw: float = math.nan,
        dt: float = 0.05,
    ) -> None:
        """XY 속도는 0으로 두고 Z 위치는 고정한다."""

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()

        # X/Y 위치는 사용하지 않고 Z 위치만 유지한다.
        msg.position = [
            math.nan,
            math.nan,
            float(z_target),
        ]

        # XY 속도는 0. Z 속도는 위치제어가 담당한다.
        msg.velocity = [
            0.0,
            0.0,
            math.nan,
        ]

        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan,
        ]

        if math.isfinite(float(yaw)):
            yaw_command = self._limit_yaw(
                float(yaw),
                dt,
            )
        else:
            yaw_command = self.commanded_yaw

        if (
            yaw_command is not None
            and math.isfinite(float(yaw_command))
        ):
            msg.yaw = float(yaw_command)
        else:
            msg.yaw = math.nan

        msg.yawspeed = math.nan

        self.trajectory_setpoint_pub.publish(msg)

    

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
            1.0,
            6.0,
        )
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            1.0,
            0.0,
        )

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def publish_marker_truth(self) -> None:
        if self.marker_truth_ned is None:
            return
        msg = Float32MultiArray()
        msg.data = [
            float(self.marker_truth_ned[0]),
            float(self.marker_truth_ned[1]),
            float(self.marker_truth_ned[2]),
        ]
        self.marker_truth_pub.publish(msg)

    # ----------------------------
    # Main state machine
    # ----------------------------
    def control_loop(self) -> None:
        if self.current_pos is None:
            return

        if (
            self.last_local_position_time <= 0.0
            or time.monotonic() - self.last_local_position_time > self.local_position_timeout_s
        ):
            self.publish_status("GENERATOR_NEW_HALF_LOCAL_POSITION_STALE")
            return

        if self.requested_mission_state == "GENERATOR_NEW_HALF":
            self.publish_status("GENERATOR_NEW_HALF_ACTIVE")
            # Keep publishing marker truth while the mission is active so a
            # logger started after takeoff can still receive it.
            self.publish_marker_truth()
        else:
            return

        now = time.monotonic()
        dt = float(np.clip(now - self.last_control_time, 0.001, 0.25))
        self.last_control_time = now

        if self.state not in (
            InternalState.PREPARE_OFFBOARD,
            InternalState.IDLE,
        ):
            is_offboard = (
                self.nav_state
                == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            )

            is_armed = (
                self.arming_state
                == VehicleStatus.ARMING_STATE_ARMED
            )

            if not is_armed:
                self.publish_status(
                    "GENERATOR_DISARMED_STOP"
                )
                self.state = InternalState.IDLE
                self.pending_leg = None
                return

            if not is_offboard:
                # 여기서 다시 OFFBOARD나 ARM을 요청하면
                # q_safety의 LAND를 취소할 수 있다.
                self.publish_status(
                    "GENERATOR_OFFBOARD_LOST_STOP"
                )
                self.state = InternalState.IDLE
                self.pending_leg = None
                return

        if self.state == InternalState.PREPARE_OFFBOARD:
            self._handle_prepare_offboard(now)
        elif self.state == InternalState.TAKEOFF_TO_CRUISE:
            self._handle_takeoff()
        elif self.state == InternalState.FOLLOW_OUTBOUND:
            self._handle_follow(self.outbound_follower, outbound=True, dt=dt)
        elif self.state == InternalState.FOLLOW_RETURN:
            self._handle_follow(self.return_follower, outbound=False, dt=dt)
        elif self.state == InternalState.HOLD_OUTBOUND_END:
            if self.rep is None:
                self.publish_status(
                    "GENERATOR_HALF_REP_TARGET_MISSING"
                )
                return

            # WP5에서 귀환하지 않고 정확한 WP5 위치를 유지한다.
            # supervision이 이 상태를 확인하면 WP1_LANDING으로 전환하고,
            # q_vertiport_tracking이 현재 위치에서 PX4 NAV_LAND를 실행한다.
            self.publish_position_setpoint(
                self.rep,
                yaw=math.nan,
                dt=dt,
            )

            self.publish_status(
                "GENERATOR_NEW_HALF_WP5_REACHED"
            )

        elif self.state == InternalState.HOLD_RETURN_END:
            if self.wp1_approach is None:
                self.publish_status(
                    "GENERATOR_RETURN_HOVER_TARGET_MISSING"
                )
                return

            # 귀환 마지막 waypoint에 설정된 Z를 유지한다.
            self.hover_hold_z = float(
                self.wp1_approach[2]
            )

            self.publish_xy_zero_hold_z(
                z_target=self.hover_hold_z,
                yaw=math.nan,
                dt=dt,
            )

            self.publish_status(
                "GENERATOR_RETURN_DONE"
            )

    def _handle_prepare_offboard(
        self,
        now: float,
    ) -> None:
        if self.current_pos is None:
            self.publish_status(
                "GENERATOR_WAITING_FOR_LOCAL_POSITION"
            )
            return

        # ARM 전에는 현재 위치와 현재 yaw를 계속 보내며
        # Offboard setpoint를 pre-stream 한다.
        self.publish_position_setpoint(
            self.current_pos,
            self.current_yaw,
            dt=0.05,
        )

        self.prepare_counter += 1

        if (
            self.prepare_counter >= 10
            and (
                now
                - self.last_command_request_time
                >= 1.0
            )
        ):
            self.request_offboard_and_arm()
            self.last_command_request_time = now

        is_offboard = (
            self.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

        is_armed = (
            self.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

        if not (
            is_offboard
            and is_armed
        ):
            return

        # ==================================================
        # Outbound: ARM 직후 위치와 yaw로
        # Body-relative 미션 좌표계를 한 번만 고정
        # ==================================================
        if self.pending_leg == "outbound":
            if not self.mission_frame_locked:
                self.mission_origin_ned = (
                    self.current_pos.copy()
                )

                self.mission_origin_yaw = float(
                    self.current_yaw
                )

                self.ground_z_ned = float(
                    self.current_pos[2]
                )

                self._load_waypoints_and_paths()

                self.mission_frame_locked = True

                self.get_logger().warn(
                    "Body-relative mission frame locked "
                    "from post-ARM pose: "
                    f"origin=("
                    f"{self.mission_origin_ned[0]:.2f},"
                    f"{self.mission_origin_ned[1]:.2f},"
                    f"{self.mission_origin_ned[2]:.2f}), "
                    f"yaw_deg="
                    f"{math.degrees(self.mission_origin_yaw):.1f}"
                )

            if (
                self.outbound_follower is None
                or self.wp1_cruise is None
                or self.wp2 is None
            ):
                self.publish_status(
                    "GENERATOR_PATH_NOT_READY"
                )
                return

            self.state = (
                InternalState.TAKEOFF_TO_CRUISE
            )

            self.get_logger().info(
                "Generator outbound geometry ready. "
                "Starting takeoff."
            )
            return

        # ==================================================
        # Return: outbound 때 만든 원점과 경로 재사용
        # ==================================================
        if self.pending_leg == "return":
            if (
                self.mission_origin_ned is None
                or self.mission_origin_yaw is None
                or self.return_follower is None
            ):
                self.publish_status(
                    "GENERATOR_RETURN_PATH_NOT_READY"
                )

                self.get_logger().error(
                    "Return path is not available."
                )

                self.pending_leg = None
                self.state = InternalState.IDLE
                return

            self.return_follower.reset(
                self.current_pos
            )

            self.state = (
                InternalState.FOLLOW_RETURN
            )

            self.get_logger().info(
                "Return follower reset from current "
                "REP position. Starting return path."
            )
            return
    def _handle_takeoff(self) -> None:

        if (
            self.wp1_cruise is None
            or self.wp2 is None
            or self.outbound_follower is None
        ):
            self.publish_status(
                "GENERATOR_TAKEOFF_PATH_NOT_READY"
            )
            return
        yaw = math.atan2(
            float(self.wp2[1] - self.wp1_cruise[1]),
            float(self.wp2[0] - self.wp1_cruise[0]),
        )
        self.publish_position_setpoint(self.wp1_cruise, yaw, dt=0.05)

        xy_error = float(np.linalg.norm(self.current_pos[:2] - self.wp1_cruise[:2]))
        z_error = abs(float(self.current_pos[2] - self.wp1_cruise[2]))
        if xy_error <= self.takeoff_xy_tolerance_m and z_error <= self.takeoff_z_tolerance_m:
            self.outbound_follower.reset(self.current_pos)
            self.state = InternalState.FOLLOW_OUTBOUND
            self.get_logger().info("Takeoff point reached. Starting outbound path.")

    def _handle_follow(
        self,
        follower: MotionProfilePathFollower,
        outbound: bool,
        dt: float,
    ) -> None:
        result = follower.update(self.current_pos, dt, self.current_vel)
        self.publish_position_setpoint(
            result.target,
            result.yaw,
            velocity_ff=0.60 * result.target_velocity,
            dt=dt,
        )

        now = time.monotonic()
        if now - self.last_log_time >= 1.0:
            self.last_log_time = now
            self.get_logger().info(
                f"{'OUT' if outbound else 'RET'} path: "
                f"remaining={result.remaining_distance_m:.1f} m, "
                f"target_speed={result.target_speed_mps:.2f} m/s, "
                f"cross_track={result.cross_track_error_m:.2f} m"
            )

        if not result.finished:
            return

        if outbound:
            # 절반 비행은 REP에서 종료한다. 귀환 경로는 실행하지 않는다.
            self.state = InternalState.HOLD_OUTBOUND_END
            self.rep_hover_start_time = None

            self.publish_status(
                "GENERATOR_NEW_HALF_WP5_REACHED"
            )

            self.get_logger().warn(
                "Straight mission reached the marker-overhead endpoint. "
                "Waiting for the existing supervision landing handoff."
            )
        else:
            self.state = InternalState.HOLD_RETURN_END
            if self.wp1_approach is not None:
                self.hover_hold_z = float(self.wp1_approach[2])
            self.publish_status("ARRIVED_WP1")
            self.get_logger().info(
                "Return quadrotor path complete at WP1 approach."
            )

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


def main(args=None) -> None:
    rclpy.init(args=args)
    node = QuadrotorHalfMissionManager()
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
