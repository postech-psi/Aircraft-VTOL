"""Short integrated CV landing test for the quadrotor stack.

Sequence
--------
1. Receive ``CV TEST`` on /mission/start.
2. Pre-stream an Offboard position setpoint, request OFFBOARD + ARM.
3. Take off to 5 m relative to the armed pose.
4. Hover briefly, then fly 8 m forward in the takeoff-yaw body frame.
5. Wait for a fresh /target/body = [Forward,Right,Down,valid].
6. Hand control to q_cv_vertiport_tracking for normal CV alignment/descent.
7. When the tracker reports VERTIPORT_PX4_LAND_READY at about 1 m AGL,
   switch q_setpoint_mux to PX4_LAND, stop Offboard output, request NAV_LAND.
8. Wait for PX4 automatic disarm, then publish MISSION_DONE.

The takeoff/move/PX4-LAND handoff pattern intentionally follows q_wp2_test.
q_generator_tracking and q_supervision must NOT run at the same time as this
standalone test.
"""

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
from std_msgs.msg import Float32MultiArray, String


class TestState(Enum):
    IDLE = auto()
    PREPARE_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER_AT_5M = auto()
    MOVE_FORWARD = auto()
    WAIT_VISION = auto()
    PRECISION_LANDING = auto()
    PX4_LAND = auto()
    COMPLETE = auto()
    ABORTED = auto()


def status_code(text: str) -> str:
    return text.split("|", 1)[0].strip()


class CVLandingTest(Node):
    """5 m takeoff -> 8 m forward -> CV descent -> PX4 final LAND."""

    START_COMMANDS = {"CV TEST", "VISION TEST"}
    PX4_LAND_HANDOFF_DELAY_S = 0.15

    def __init__(self) -> None:
        super().__init__("q_cv_landing_test")

        # --------------------------------------------------
        # Mission geometry and motion limits
        # --------------------------------------------------
        self.declare_parameter("takeoff_altitude_m", 5.0)
        self.declare_parameter("forward_distance_m", 8.0)
        self.declare_parameter("right_distance_m", 0.0)
        self.declare_parameter("hover_after_takeoff_s", 2.0)

        self.declare_parameter("takeoff_speed_mps", 0.40)
        self.declare_parameter("max_speed_xy_mps", 1.00)
        self.declare_parameter("max_accel_xy_mps2", 0.40)
        self.declare_parameter("max_decel_xy_mps2", 0.50)
        self.declare_parameter("max_z_accel_mps2", 0.20)

        self.declare_parameter("takeoff_z_tolerance_m", 0.25)
        self.declare_parameter("takeoff_max_vz_mps", 0.25)
        self.declare_parameter("approach_xy_tolerance_m", 0.35)
        self.declare_parameter("approach_z_tolerance_m", 0.25)
        self.declare_parameter("approach_speed_mps", 0.20)

        # A fresh target must be visible before q_cv_vertiport_tracking owns
        # the vehicle.  The tracker itself keeps its original stale-target
        # handling once control has been handed over.
        self.declare_parameter("vision_target_timeout_s", 1.50)
        self.declare_parameter("vision_confirm_s", 0.50)
        self.declare_parameter("vision_handoff_max_xy_error_m", 3.0)
        self.declare_parameter("vision_handoff_min_down_m", 0.30)
        self.declare_parameter("vision_handoff_max_down_m", 8.0)

        # Timeouts are deliberately more tolerant than the original WP tests
        # because Gazebo + YOLO can run substantially slower than real time on
        # a CPU-only WSL laptop.  Safety thresholds remain owned by q_safety.
        self.declare_parameter("local_position_timeout_s", 0.5)
        self.declare_parameter("offboard_prestream_s", 1.0)
        self.declare_parameter("command_retry_s", 1.0)
        self.declare_parameter("offboard_recovery_timeout_s", 15.0)
        self.declare_parameter("offboard_retry_s", 1.0)
        self.declare_parameter("takeoff_timeout_s", 180.0)
        self.declare_parameter("move_timeout_s", 240.0)
        self.declare_parameter("vision_wait_timeout_s", 180.0)
        self.declare_parameter("landing_timeout_s", 360.0)
        self.declare_parameter("vertiport_status_timeout_s", 15.0)
        self.declare_parameter("px4_land_retry_s", 0.50)
        self.declare_parameter("px4_land_mode_confirm_timeout_s", 15.0)
        self.declare_parameter("abort_land_retry_s", 1.0)

        self.takeoff_altitude_m = float(self.get_parameter("takeoff_altitude_m").value)
        self.forward_distance_m = float(self.get_parameter("forward_distance_m").value)
        self.right_distance_m = float(self.get_parameter("right_distance_m").value)
        self.hover_after_takeoff_s = float(
            self.get_parameter("hover_after_takeoff_s").value
        )
        self.takeoff_speed_mps = float(self.get_parameter("takeoff_speed_mps").value)
        self.max_speed_xy_mps = float(self.get_parameter("max_speed_xy_mps").value)
        self.max_accel_xy_mps2 = float(
            self.get_parameter("max_accel_xy_mps2").value
        )
        self.max_decel_xy_mps2 = float(
            self.get_parameter("max_decel_xy_mps2").value
        )
        self.max_z_accel_mps2 = float(self.get_parameter("max_z_accel_mps2").value)
        self.takeoff_z_tolerance_m = float(
            self.get_parameter("takeoff_z_tolerance_m").value
        )
        self.takeoff_max_vz_mps = float(
            self.get_parameter("takeoff_max_vz_mps").value
        )
        self.approach_xy_tolerance_m = float(
            self.get_parameter("approach_xy_tolerance_m").value
        )
        self.approach_z_tolerance_m = float(
            self.get_parameter("approach_z_tolerance_m").value
        )
        self.approach_speed_mps = float(
            self.get_parameter("approach_speed_mps").value
        )
        self.vision_target_timeout_s = float(
            self.get_parameter("vision_target_timeout_s").value
        )
        self.vision_confirm_s = float(self.get_parameter("vision_confirm_s").value)
        self.vision_handoff_max_xy_error_m = float(
            self.get_parameter("vision_handoff_max_xy_error_m").value
        )
        self.vision_handoff_min_down_m = float(
            self.get_parameter("vision_handoff_min_down_m").value
        )
        self.vision_handoff_max_down_m = float(
            self.get_parameter("vision_handoff_max_down_m").value
        )
        self.local_position_timeout_s = float(
            self.get_parameter("local_position_timeout_s").value
        )
        self.offboard_prestream_s = float(
            self.get_parameter("offboard_prestream_s").value
        )
        self.command_retry_s = float(self.get_parameter("command_retry_s").value)
        self.offboard_recovery_timeout_s = float(
            self.get_parameter("offboard_recovery_timeout_s").value
        )
        self.offboard_retry_s = float(self.get_parameter("offboard_retry_s").value)
        self.takeoff_timeout_s = float(self.get_parameter("takeoff_timeout_s").value)
        self.move_timeout_s = float(self.get_parameter("move_timeout_s").value)
        self.vision_wait_timeout_s = float(
            self.get_parameter("vision_wait_timeout_s").value
        )
        self.landing_timeout_s = float(self.get_parameter("landing_timeout_s").value)
        self.vertiport_status_timeout_s = float(
            self.get_parameter("vertiport_status_timeout_s").value
        )
        self.px4_land_retry_s = float(self.get_parameter("px4_land_retry_s").value)
        self.px4_land_mode_confirm_timeout_s = float(
            self.get_parameter("px4_land_mode_confirm_timeout_s").value
        )
        self.abort_land_retry_s = float(
            self.get_parameter("abort_land_retry_s").value
        )

        for name, value in {
            "takeoff_altitude_m": self.takeoff_altitude_m,
            "forward_distance_m": self.forward_distance_m,
            "takeoff_speed_mps": self.takeoff_speed_mps,
            "max_speed_xy_mps": self.max_speed_xy_mps,
            "max_accel_xy_mps2": self.max_accel_xy_mps2,
            "max_decel_xy_mps2": self.max_decel_xy_mps2,
            "max_z_accel_mps2": self.max_z_accel_mps2,
            "takeoff_z_tolerance_m": self.takeoff_z_tolerance_m,
            "takeoff_max_vz_mps": self.takeoff_max_vz_mps,
            "approach_xy_tolerance_m": self.approach_xy_tolerance_m,
            "approach_z_tolerance_m": self.approach_z_tolerance_m,
            "approach_speed_mps": self.approach_speed_mps,
            "vision_target_timeout_s": self.vision_target_timeout_s,
            "vision_confirm_s": self.vision_confirm_s,
            "vision_handoff_max_xy_error_m": self.vision_handoff_max_xy_error_m,
            "vision_handoff_min_down_m": self.vision_handoff_min_down_m,
            "vision_handoff_max_down_m": self.vision_handoff_max_down_m,
            "local_position_timeout_s": self.local_position_timeout_s,
            "offboard_prestream_s": self.offboard_prestream_s,
            "command_retry_s": self.command_retry_s,
            "offboard_recovery_timeout_s": self.offboard_recovery_timeout_s,
            "offboard_retry_s": self.offboard_retry_s,
            "takeoff_timeout_s": self.takeoff_timeout_s,
            "move_timeout_s": self.move_timeout_s,
            "vision_wait_timeout_s": self.vision_wait_timeout_s,
            "landing_timeout_s": self.landing_timeout_s,
            "vertiport_status_timeout_s": self.vertiport_status_timeout_s,
            "px4_land_retry_s": self.px4_land_retry_s,
            "px4_land_mode_confirm_timeout_s": self.px4_land_mode_confirm_timeout_s,
            "abort_land_retry_s": self.abort_land_retry_s,
        }.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")

        if self.hover_after_takeoff_s < 0.0:
            raise ValueError("hover_after_takeoff_s must be non-negative")
        if self.vision_handoff_min_down_m >= self.vision_handoff_max_down_m:
            raise ValueError("vision_handoff_min_down_m must be < max_down")

        # --------------------------------------------------
        # Runtime state
        # --------------------------------------------------
        self.state = TestState.IDLE
        self.start_requested = False
        self.abort_sent = False
        self.abort_reason = ""

        self.current_pos: Optional[np.ndarray] = None
        self.current_vel = np.zeros(3, dtype=float)
        self.current_yaw = 0.0
        self.last_local_position_time = 0.0

        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.pre_flight_checks_pass = False
        self.vehicle_landed = False
        self.last_land_detected_time = 0.0

        self.origin_xy: Optional[np.ndarray] = None
        self.ground_z_ned = 0.0
        self.hold_yaw = 0.0
        self.takeoff_target_z = -self.takeoff_altitude_m
        self.approach_target: Optional[np.ndarray] = None

        self.commanded_z = 0.0
        self.commanded_z_speed = 0.0
        self.commanded_xy: Optional[np.ndarray] = None
        self.commanded_xy_speed = 0.0

        self.latest_target_body: Optional[np.ndarray] = None
        self.latest_target_valid = False
        self.last_target_time = 0.0
        self.vision_ready_since: Optional[float] = None

        self.vertiport_status = ""
        self.last_vertiport_status_time = 0.0

        self.state_start_time = time.monotonic()
        self.last_control_time = time.monotonic()
        self.last_command_time = 0.0
        self.offboard_loss_start_time: Optional[float] = None
        self.last_offboard_retry_time = 0.0
        self.last_px4_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_abort_land_time = 0.0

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

        # Reuse q_setpoint_mux's GENERATOR input while q_generator_tracking is
        # intentionally absent from the standalone test launch.
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            "/generator_tracking/trajectory_setpoint",
            qos_pub,
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_pub,
        )
        self.status_pub = self.create_publisher(String, "/cv_landing_test/status", 10)
        self.abort_reason_pub = self.create_publisher(
            String, "/cv_landing_test/abort_reason", 10
        )
        self.mission_state_pub = self.create_publisher(String, "/mission/state", 10)
        self.mux_source_pub = self.create_publisher(String, "/setpoint_mux/source", 10)
        self.abort_pub = self.create_publisher(String, "/mission/abort", 10)
        self.emergency_pub = self.create_publisher(String, "/mission/emergency", 10)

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
        self.create_subscription(String, "/mission/start", self.start_callback, 10)
        self.create_subscription(Float32MultiArray, "/target/body", self.target_callback, 10)
        self.create_subscription(
            String,
            "/vertiport_tracking/status",
            self.vertiport_status_callback,
            10,
        )
        self.create_subscription(String, "/mission/abort", self.abort_callback, 10)

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            "CV landing test ready. Publish 'CV TEST' to /mission/start."
        )
        self.get_logger().info(
            "Sequence: 5 m takeoff -> 8 m forward -> CV align/descent -> "
            "~1 m PX4 NAV_LAND -> auto-disarm -> MISSION_DONE."
        )

    # --------------------------------------------------
    # ROS callbacks
    # --------------------------------------------------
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
        self.pre_flight_checks_pass = bool(
            getattr(msg, "pre_flight_checks_pass", False)
        )

    def land_detected_callback(self, msg: VehicleLandDetected) -> None:
        self.vehicle_landed = bool(msg.landed)
        self.last_land_detected_time = time.monotonic()

    @staticmethod
    def normalize_command(text: str) -> str:
        normalized = text.strip().upper().replace("_", " ").replace("-", " ")
        return " ".join(normalized.split())

    def start_callback(self, msg: String) -> None:
        command = self.normalize_command(msg.data)
        if command not in self.START_COMMANDS:
            return

        if self.state not in {TestState.IDLE, TestState.COMPLETE, TestState.ABORTED}:
            self.get_logger().warn("CV landing test is already active.")
            return

        self.reset_runtime_for_new_test()
        self.start_requested = True
        self.state = TestState.IDLE
        self.get_logger().warn("CV landing test start requested.")

    def target_callback(self, msg: Float32MultiArray) -> None:
        """Receive /target/body = [Forward, Right, Down, valid]."""
        data = list(msg.data)

        if len(data) < 3:
            self.latest_target_valid = False
            return

        valid = (
            bool(float(data[3]) > 0.5)
            if len(data) >= 4
            else True
        )

        target_body = np.array(
            [data[0], data[1], data[2]],
            dtype=float,
        )

        if not valid or not np.all(np.isfinite(target_body)):
            self.latest_target_valid = False
            return

        self.latest_target_body = target_body
        self.latest_target_valid = True
        self.last_target_time = time.monotonic()

    def vertiport_status_callback(self, msg: String) -> None:
        self.vertiport_status = msg.data.strip()
        self.last_vertiport_status_time = time.monotonic()

    def abort_callback(self, msg: String) -> None:
        if self.state in {TestState.IDLE, TestState.COMPLETE, TestState.ABORTED}:
            return
        self.enter_abort(f"external abort: {msg.data.strip()}", publish_abort=False)

    # --------------------------------------------------
    # Utility
    # --------------------------------------------------
    def reset_runtime_for_new_test(self) -> None:
        self.abort_sent = False
        self.abort_reason = ""
        self.origin_xy = None
        self.approach_target = None
        self.commanded_xy = None
        self.commanded_xy_speed = 0.0
        self.commanded_z_speed = 0.0
        self.latest_target_body = None
        self.latest_target_valid = False
        self.last_target_time = 0.0
        self.vision_ready_since = None
        self.vertiport_status = ""
        self.last_vertiport_status_time = 0.0
        self.state_start_time = time.monotonic()
        self.last_control_time = time.monotonic()
        self.last_command_time = 0.0
        self.offboard_loss_start_time = None
        self.last_offboard_retry_time = 0.0
        self.last_px4_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_abort_land_time = 0.0

    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    @staticmethod
    def publish_string(pub, text: str) -> None:
        msg = String()
        msg.data = text
        pub.publish(msg)

    def publish_status(self, text: str) -> None:
        self.publish_string(self.status_pub, text)

    def publish_mission_state(self, text: str) -> None:
        self.publish_string(self.mission_state_pub, text)

    def publish_mux_source(self, text: str) -> None:
        self.publish_string(self.mux_source_pub, text)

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
            getattr(VehicleStatus, "NAVIGATION_STATE_AUTO_LAND", 18)
        )
        return self.nav_state == auto_land_state

    @staticmethod
    def body_offset_to_ned(forward_m: float, right_m: float, yaw: float) -> np.ndarray:
        return np.array(
            [
                math.cos(yaw) * forward_m - math.sin(yaw) * right_m,
                math.sin(yaw) * forward_m + math.cos(yaw) * right_m,
            ],
            dtype=float,
        )

    def build_targets_from_current_pose(self) -> None:
        assert self.current_pos is not None

        self.origin_xy = self.current_pos[:2].copy()
        self.ground_z_ned = float(self.current_pos[2])
        self.hold_yaw = float(self.current_yaw)
        self.takeoff_target_z = self.ground_z_ned - abs(self.takeoff_altitude_m)

        # Mission intent is BODY-FRAME relative, not geographic.
        # Convert [Forward, Right] once into PX4 Local-NED only because
        # TrajectorySetpoint.position itself is expressed in Local NED.
        body_offset_ned = self.body_offset_to_ned(
            self.forward_distance_m,
            self.right_distance_m,
            self.hold_yaw,
        )
        self.approach_target = np.array(
            [
                float(self.origin_xy[0] + body_offset_ned[0]),
                float(self.origin_xy[1] + body_offset_ned[1]),
                float(self.takeoff_target_z),
            ],
            dtype=float,
        )

        self.commanded_xy = self.origin_xy.copy()
        self.commanded_xy_speed = 0.0
        self.commanded_z = self.ground_z_ned
        self.commanded_z_speed = 0.0

        self.get_logger().warn(
            "CV test geometry anchored from current pose: "
            f"origin=({self.origin_xy[0]:.2f},{self.origin_xy[1]:.2f},"
            f"{self.ground_z_ned:.2f}), "
            f"approach=({self.approach_target[0]:.2f},"
            f"{self.approach_target[1]:.2f},{self.approach_target[2]:.2f}), "
            f"yaw={math.degrees(self.hold_yaw):.1f} deg"
        )

    def publish_position_setpoint(self, target: np.ndarray) -> None:
        target = np.asarray(target, dtype=float).reshape(3)
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(target[0]), float(target[1]), float(target[2])]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self.hold_yaw)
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

    def request_offboard_only(self) -> None:
        """Request OFFBOARD again without re-arming the vehicle."""
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=6.0,
        )

    def request_nav_land(self) -> None:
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

    def begin_px4_land_handoff(self) -> None:
        """Release Offboard first; PX4 owns the final touchdown afterward."""
        self.state = TestState.PX4_LAND
        self.state_start_time = time.monotonic()
        self.land_handoff_start_time = self.state_start_time
        self.last_px4_land_command_time = 0.0
        self.publish_mission_state("PX4_LAND")
        self.publish_mux_source("PX4_LAND")
        self.publish_status("CV_TEST_PX4_LAND_HANDOFF")
        self.get_logger().warn(
            "~1 m CV handoff reached. Offboard output released; "
            "PX4 NAV_LAND will own final touchdown."
        )

    def move_z_setpoint(self, target_z: float, target_speed: float, dt: float) -> None:
        direction = 1.0 if target_z > self.commanded_z else -1.0
        max_delta = self.max_z_accel_mps2 * max(dt, 1.0e-3)
        if self.commanded_z_speed < target_speed:
            self.commanded_z_speed = min(
                target_speed,
                self.commanded_z_speed + max_delta,
            )
        else:
            self.commanded_z_speed = max(
                target_speed,
                self.commanded_z_speed - max_delta,
            )

        next_z = self.commanded_z + direction * self.commanded_z_speed * dt
        if (direction > 0.0 and next_z > target_z) or (
            direction < 0.0 and next_z < target_z
        ):
            next_z = target_z
            self.commanded_z_speed = 0.0
        self.commanded_z = float(next_z)

    def move_xy_setpoint(self, target_xy: np.ndarray, dt: float) -> None:
        assert self.current_pos is not None
        target_xy = np.asarray(target_xy, dtype=float).reshape(2)

        if self.commanded_xy is None:
            self.commanded_xy = self.current_pos[:2].copy()
            self.commanded_xy_speed = 0.0

        delta = target_xy - self.commanded_xy
        distance = float(np.linalg.norm(delta))
        if distance <= 1.0e-4:
            self.commanded_xy = target_xy.copy()
            self.commanded_xy_speed = 0.0
            return

        direction = delta / distance
        braking_speed = math.sqrt(
            max(0.0, 2.0 * self.max_decel_xy_mps2 * distance)
        )
        desired_speed = min(self.max_speed_xy_mps, braking_speed)
        max_speed_delta = self.max_accel_xy_mps2 * max(dt, 1.0e-3)

        if self.commanded_xy_speed < desired_speed:
            self.commanded_xy_speed = min(
                desired_speed,
                self.commanded_xy_speed + max_speed_delta,
            )
        else:
            self.commanded_xy_speed = max(
                desired_speed,
                self.commanded_xy_speed - max_speed_delta,
            )

        step = min(distance, self.commanded_xy_speed * dt)
        self.commanded_xy = self.commanded_xy + direction * step

    def vision_is_ready(
        self,
        now: float,
    ) -> tuple[bool, float, float]:
        """Check fresh BODY-FRD landing-target geometry."""
        if self.latest_target_body is None:
            return False, math.inf, math.inf

        target_fresh = (
            self.latest_target_valid
            and self.last_target_time > 0.0
            and now - self.last_target_time
            <= self.vision_target_timeout_s
        )
        if not target_fresh:
            return False, math.inf, math.inf

        forward = float(self.latest_target_body[0])
        right = float(self.latest_target_body[1])
        down_distance = float(self.latest_target_body[2])

        xy_error = math.hypot(forward, right)

        geometry_ok = (
            xy_error <= self.vision_handoff_max_xy_error_m
            and self.vision_handoff_min_down_m
            <= down_distance
            <= self.vision_handoff_max_down_m
        )

        return geometry_ok, xy_error, down_distance

    def enter_abort(self, reason: str, publish_abort: bool = True) -> None:
        if self.state == TestState.ABORTED:
            return

        self.abort_reason = str(reason)
        self.state = TestState.ABORTED
        self.state_start_time = time.monotonic()
        self.get_logger().fatal(f"CV landing test FAILSAFE: {reason}")
        self.publish_status(f"CV_TEST_ABORTED|reason={self.abort_reason}")
        self.publish_string(self.abort_reason_pub, self.abort_reason)
        self.publish_mission_state("FAILSAFE")
        self.publish_mux_source("PX4_LAND")

        if publish_abort and not self.abort_sent:
            self.abort_sent = True
            abort_msg = String()
            abort_msg.data = f"FAILSAFE|{reason}"
            self.abort_pub.publish(abort_msg)

            emergency_msg = String()
            emergency_msg.data = "EMERGENCY LANDING"
            self.emergency_pub.publish(emergency_msg)

        # q_safety is the primary emergency-landing layer.  This direct
        # NAV_LAND request is the same fallback pattern used by the WP test.
        self.request_nav_land()
        self.last_abort_land_time = time.monotonic()

    # --------------------------------------------------
    # Main state machine
    # --------------------------------------------------
    def control_loop(self) -> None:
        now = time.monotonic()
        dt = float(np.clip(now - self.last_control_time, 0.001, 0.25))
        self.last_control_time = now

        if self.state == TestState.COMPLETE:
            self.publish_mission_state("MISSION_DONE")
            self.publish_mux_source("HOLD")
            self.publish_status("CV_TEST_COMPLETE")
            return

        if self.state == TestState.ABORTED:
            self.publish_mission_state("FAILSAFE")
            self.publish_mux_source("PX4_LAND")
            reason = self.abort_reason or "UNKNOWN"
            self.publish_status(f"CV_TEST_ABORTED|reason={reason}")
            self.publish_string(self.abort_reason_pub, reason)
            if (
                self.arming_state == VehicleStatus.ARMING_STATE_ARMED
                and now - self.last_abort_land_time >= self.abort_land_retry_s
            ):
                self.request_nav_land()
                self.last_abort_land_time = now
            return

        if self.state == TestState.IDLE:
            self.publish_mission_state("INACTIVE")
            self.publish_mux_source("HOLD")
            self.publish_status("CV_TEST_WAIT_START")

            if not self.start_requested:
                return
            if not self.local_position_is_fresh():
                self.publish_status("CV_TEST_WAIT_LOCAL_POSITION")
                return

            self.build_targets_from_current_pose()
            self.state = TestState.PREPARE_OFFBOARD
            self.state_start_time = now
            self.publish_mission_state("CV_LANDING_TEST")
            self.publish_mux_source("GENERATOR")
            return

        # Until CV control is handed over, this node owns only the GENERATOR
        # input of q_setpoint_mux.
        if self.state not in {TestState.PRECISION_LANDING, TestState.PX4_LAND}:
            self.publish_mission_state("CV_LANDING_TEST")
            self.publish_mux_source("GENERATOR")

        if self.state != TestState.PX4_LAND and not self.local_position_is_fresh():
            self.enter_abort("vehicle local position stale")
            return

        if self.state != TestState.PX4_LAND:
            assert self.current_pos is not None
            assert self.origin_xy is not None
            assert self.approach_target is not None

        if self.state == TestState.PREPARE_OFFBOARD:
            # Keep pre-streaming a valid setpoint while PX4 estimator/preflight
            # initializes. Do not spam ARM commands before PX4 says it is ready.
            self.publish_position_setpoint(
                np.array([self.origin_xy[0], self.origin_xy[1], self.commanded_z])
            )

            if not self.pre_flight_checks_pass:
                self.publish_status(
                    "CV_TEST_WAIT_PREFLIGHT|"
                    f"arming={self.arming_state}|nav_state={self.nav_state}"
                )
                return

            self.publish_status("CV_TEST_PREPARE_OFFBOARD")

            if (
                now - self.state_start_time >= self.offboard_prestream_s
                and now - self.last_command_time >= self.command_retry_s
            ):
                self.request_offboard_and_arm()
                self.last_command_time = now

            if self.is_offboard_and_armed():
                # Same principle as q_wp2_test: anchor the relative mission from
                # the confirmed armed pose rather than from an earlier sample.
                self.build_targets_from_current_pose()
                self.state = TestState.TAKEOFF
                self.state_start_time = now
                self.get_logger().info("OFFBOARD + ARM confirmed; taking off to 5 m.")
            return

        if self.state in {
            TestState.TAKEOFF,
            TestState.HOVER_AT_5M,
            TestState.MOVE_FORWARD,
            TestState.WAIT_VISION,
        }:
            # A real disarm during active flight remains a hard failure.
            # Do not automatically re-arm here.
            if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                self.enter_abort("lost ARM state")
                return

            # Match the original generator mission's tolerant OFFBOARD behavior:
            # keep sending a fresh hold setpoint and retry OFFBOARD instead of
            # treating a single non-OFFBOARD VehicleStatus sample as fatal.
            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                if self.offboard_loss_start_time is None:
                    self.offboard_loss_start_time = now
                    self.get_logger().warn(
                        "OFFBOARD temporarily lost; holding current pose and retrying mode."
                    )

                self.publish_position_setpoint(self.current_pos.copy())

                if now - self.last_offboard_retry_time >= self.offboard_retry_s:
                    self.request_offboard_only()
                    self.last_offboard_retry_time = now

                lost_for = now - self.offboard_loss_start_time
                self.publish_status(
                    "CV_TEST_RECOVER_OFFBOARD|"
                    f"nav_state={self.nav_state}|lost_for={lost_for:.2f}"
                )

                if lost_for > self.offboard_recovery_timeout_s:
                    self.enter_abort(
                        f"OFFBOARD recovery timeout after {lost_for:.1f} s"
                    )
                return

            if self.offboard_loss_start_time is not None:
                self.get_logger().info("OFFBOARD recovered; continuing CV test.")
                self.offboard_loss_start_time = None
                self.last_offboard_retry_time = 0.0

        if self.state == TestState.TAKEOFF:
            if now - self.state_start_time > self.takeoff_timeout_s:
                self.enter_abort("takeoff timeout")
                return

            self.move_z_setpoint(self.takeoff_target_z, self.takeoff_speed_mps, dt)
            self.publish_position_setpoint(
                np.array([self.origin_xy[0], self.origin_xy[1], self.commanded_z])
            )

            z_error = abs(float(self.current_pos[2] - self.takeoff_target_z))
            vz = abs(float(self.current_vel[2]))
            self.publish_status(
                "CV_TEST_TAKEOFF|"
                f"z_error={z_error:.3f}|vz={vz:.3f}|sp_z={self.commanded_z:.3f}"
            )

            if (
                z_error <= self.takeoff_z_tolerance_m
                and vz <= self.takeoff_max_vz_mps
            ):
                self.commanded_z = self.takeoff_target_z
                self.commanded_z_speed = 0.0
                self.commanded_xy = self.origin_xy.copy()
                self.commanded_xy_speed = 0.0
                self.state = TestState.HOVER_AT_5M
                self.state_start_time = now
                self.get_logger().info("5 m reached; brief hover before forward flight.")
            return

        if self.state == TestState.HOVER_AT_5M:
            self.publish_position_setpoint(
                np.array([self.origin_xy[0], self.origin_xy[1], self.takeoff_target_z])
            )
            elapsed = now - self.state_start_time
            self.publish_status(
                "CV_TEST_HOVER_AT_5M|"
                f"elapsed={elapsed:.1f}|remaining="
                f"{max(0.0, self.hover_after_takeoff_s - elapsed):.1f}"
            )

            if elapsed >= self.hover_after_takeoff_s:
                self.commanded_xy = self.current_pos[:2].copy()
                self.commanded_xy_speed = 0.0
                self.state = TestState.MOVE_FORWARD
                self.state_start_time = now
                self.get_logger().info(
                    f"Starting {self.forward_distance_m:.1f} m forward flight."
                )
            return

        if self.state == TestState.MOVE_FORWARD:
            if now - self.state_start_time > self.move_timeout_s:
                self.enter_abort("forward movement timeout")
                return

            self.move_xy_setpoint(self.approach_target[:2], dt)
            self.publish_position_setpoint(
                np.array(
                    [
                        self.commanded_xy[0],
                        self.commanded_xy[1],
                        self.takeoff_target_z,
                    ]
                )
            )

            xy_error = float(
                np.linalg.norm(self.current_pos[:2] - self.approach_target[:2])
            )
            z_error = abs(float(self.current_pos[2] - self.takeoff_target_z))
            speed_xy = float(np.linalg.norm(self.current_vel[:2]))
            self.publish_status(
                "CV_TEST_MOVE_FORWARD|"
                f"xy_error={xy_error:.3f}|z_error={z_error:.3f}|"
                f"speed_xy={speed_xy:.3f}|sp_speed={self.commanded_xy_speed:.3f}"
            )

            if (
                xy_error <= self.approach_xy_tolerance_m
                and z_error <= self.approach_z_tolerance_m
                and speed_xy <= self.approach_speed_mps
            ):
                self.commanded_xy = self.approach_target[:2].copy()
                self.commanded_xy_speed = 0.0
                self.vision_ready_since = None
                self.state = TestState.WAIT_VISION
                self.state_start_time = now
                self.get_logger().info(
                    "Body-forward approach point reached; waiting for fresh CV landing target."
                )
            return

        if self.state == TestState.WAIT_VISION:
            self.publish_position_setpoint(self.approach_target)
            ready, xy_error, down_distance = self.vision_is_ready(now)

            if ready:
                if self.vision_ready_since is None:
                    self.vision_ready_since = now
                confirmed_for = now - self.vision_ready_since
            else:
                self.vision_ready_since = None
                confirmed_for = 0.0

            self.publish_status(
                "CV_TEST_WAIT_VISION|"
                f"ready={int(ready)}|xy={xy_error:.3f}|down={down_distance:.3f}|"
                f"confirmed={confirmed_for:.2f}"
            )

            if ready and confirmed_for >= self.vision_confirm_s:
                self.state = TestState.PRECISION_LANDING
                self.state_start_time = now
                self.last_vertiport_status_time = 0.0
                self.publish_mission_state("VERTIPORT_LANDING")
                self.publish_mux_source("VERTIPORT")
                self.publish_status("CV_TEST_PRECISION_LANDING_HANDOFF")
                self.get_logger().warn(
                    "Fresh CV target confirmed; control handed to CV vertiport tracker."
                )
                return

            if now - self.state_start_time > self.vision_wait_timeout_s:
                self.enter_abort("no stable body-frame vision target at approach point")
            return

        if self.state == TestState.PRECISION_LANDING:
            self.publish_mission_state("VERTIPORT_LANDING")
            self.publish_mux_source("VERTIPORT")

            code = status_code(self.vertiport_status)
            self.publish_status(
                f"CV_TEST_PRECISION_LANDING|vertiport={code or 'NO_STATUS'}"
            )

            if code == "VERTIPORT_PX4_LAND_READY":
                self.begin_px4_land_handoff()
                return

            # Backward-compatible safe completion if the base tracker ever
            # reports a completed landing itself.
            if code == "VERTIPORT_LANDING_COMPLETE":
                self.state = TestState.COMPLETE
                self.start_requested = False
                self.publish_mission_state("MISSION_DONE")
                self.publish_mux_source("HOLD")
                self.publish_status("CV_TEST_COMPLETE")
                return

            if now - self.state_start_time > self.landing_timeout_s:
                self.enter_abort("precision landing timeout")
                return

            if (
                now - self.state_start_time > self.vertiport_status_timeout_s
                and (
                    self.last_vertiport_status_time <= 0.0
                    or now - self.last_vertiport_status_time
                    > self.vertiport_status_timeout_s
                )
            ):
                self.enter_abort("q_cv_vertiport_tracking status stale")
            return

        if self.state == TestState.PX4_LAND:
            # q_setpoint_mux must produce NO Offboard output in PX4_LAND mode.
            self.publish_mission_state("PX4_LAND")
            self.publish_mux_source("PX4_LAND")

            if self.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.state = TestState.COMPLETE
                self.start_requested = False
                self.publish_mission_state("MISSION_DONE")
                self.publish_mux_source("HOLD")
                self.publish_status("CV_TEST_COMPLETE|PX4_AUTO_DISARM_CONFIRMED")
                self.get_logger().warn(
                    "PX4 landing + automatic disarm confirmed. MISSION_DONE."
                )
                return

            handoff_elapsed = now - self.land_handoff_start_time
            if (
                handoff_elapsed >= self.PX4_LAND_HANDOFF_DELAY_S
                and not self.px4_auto_land_active()
                and now - self.last_px4_land_command_time >= self.px4_land_retry_s
            ):
                self.request_nav_land()
                self.last_px4_land_command_time = now

            elapsed = now - self.state_start_time
            self.publish_status(
                "CV_TEST_PX4_LAND_ACTIVE|"
                f"auto_land={int(self.px4_auto_land_active())}|"
                f"landed={int(self.vehicle_landed)}|nav_state={self.nav_state}|"
                f"elapsed={elapsed:.1f}"
            )

            if (
                elapsed > self.px4_land_mode_confirm_timeout_s
                and not self.px4_auto_land_active()
                and not self.vehicle_landed
            ):
                self.enter_abort("PX4 AUTO_LAND mode not confirmed")
                return

            if elapsed > self.landing_timeout_s:
                self.enter_abort("PX4 LAND timeout")
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CVLandingTest()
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
