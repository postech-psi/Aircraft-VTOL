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


class TestState(Enum):
    IDLE = auto()
    PREPARE_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER = auto()
    DESCEND = auto()
    DISARMING = auto()
    COMPLETE = auto()
    ABORTED = auto()


class WP1TakeoffHoverLandTest(Node):
    """WP1 수직 이륙, 호버, 감속 하강 및 PX4 자동 DISARM 테스트."""

    ACTIVE_MISSION_STATE = "WP1_TEST"
    LANDED_CONFIRM_S = 0.60
    LANDED_MAX_XY_SPEED_MPS = 0.35
    LANDED_MAX_VZ_MPS = 0.25
    PX4_LAND_HANDOFF_DELAY_S = 0.15
    PX4_LAND_CONFIRM_TIMEOUT_S = 5.0

    def __init__(self) -> None:
        super().__init__("q_wp1_test")

        # ==================================================
        # Test parameters
        # ==================================================
        self.declare_parameter("takeoff_altitude_m", 2.0)
        self.declare_parameter("hover_duration_s", 5.0)
        self.declare_parameter("ground_z_ned", 0.0)

        self.declare_parameter("takeoff_speed_mps", 0.30)
        self.declare_parameter("takeoff_speed_min_mps", 0.08)
        self.declare_parameter("takeoff_slow_zone_m", 1.00)
        self.declare_parameter("descent_speed_max_mps", 0.20)
        self.declare_parameter("descent_speed_min_mps", 0.05)
        self.declare_parameter("descent_slow_zone_m", 2.00)
        self.declare_parameter("max_z_accel_mps2", 0.12)

        self.declare_parameter("takeoff_z_tolerance_m", 0.20)
        self.declare_parameter("takeoff_max_vz_mps", 0.20)

        self.declare_parameter("disarm_z_error_m", 0.20)
        self.declare_parameter("disarm_max_vz_mps", 0.15)
        self.declare_parameter("disarm_max_xy_error_m", 0.50)

        # 추정 지면까지 1 m 이내에서는 Z 위치목표 대신
        # PX4 LAND 모드로 넘겨 실제 접촉과 자동 DISARM을 맡긴다.
        self.declare_parameter("touchdown_commit_height_m", 0.50)
        self.declare_parameter("touchdown_descent_speed_mps", 0.15)
        self.declare_parameter("land_status_timeout_s", 2.00)

        self.declare_parameter("local_position_timeout_s", 0.50)
        self.declare_parameter("offboard_prestream_s", 1.00)
        self.declare_parameter("command_retry_s", 1.00)
        self.declare_parameter("disarm_retry_s", 0.50)
        self.declare_parameter("land_retry_s", 0.50)

        self.takeoff_altitude_m = float(
            self.get_parameter("takeoff_altitude_m").value
        )
        self.hover_duration_s = float(
            self.get_parameter("hover_duration_s").value
        )
        self.ground_z_ned = float(
            self.get_parameter("ground_z_ned").value
        )
        self.takeoff_speed_mps = float(
            self.get_parameter("takeoff_speed_mps").value
        )
        self.takeoff_speed_min_mps = float(
            self.get_parameter("takeoff_speed_min_mps").value
        )
        self.takeoff_slow_zone_m = float(
            self.get_parameter("takeoff_slow_zone_m").value
        )
        self.descent_speed_max_mps = float(
            self.get_parameter("descent_speed_max_mps").value
        )
        self.descent_speed_min_mps = float(
            self.get_parameter("descent_speed_min_mps").value
        )
        self.descent_slow_zone_m = float(
            self.get_parameter("descent_slow_zone_m").value
        )
        self.max_z_accel_mps2 = float(
            self.get_parameter("max_z_accel_mps2").value
        )
        self.takeoff_z_tolerance_m = float(
            self.get_parameter("takeoff_z_tolerance_m").value
        )
        self.takeoff_max_vz_mps = float(
            self.get_parameter("takeoff_max_vz_mps").value
        )
        self.disarm_z_error_m = float(
            self.get_parameter("disarm_z_error_m").value
        )
        self.disarm_max_vz_mps = float(
            self.get_parameter("disarm_max_vz_mps").value
        )
        self.disarm_max_xy_error_m = float(
            self.get_parameter("disarm_max_xy_error_m").value
        )
        self.touchdown_commit_height_m = float(
            self.get_parameter("touchdown_commit_height_m").value
        )
        self.touchdown_descent_speed_mps = float(
            self.get_parameter("touchdown_descent_speed_mps").value
        )
        self.land_status_timeout_s = float(
            self.get_parameter("land_status_timeout_s").value
        )
        self.local_position_timeout_s = float(
            self.get_parameter("local_position_timeout_s").value
        )
        self.offboard_prestream_s = float(
            self.get_parameter("offboard_prestream_s").value
        )
        self.command_retry_s = float(
            self.get_parameter("command_retry_s").value
        )
        self.disarm_retry_s = float(
            self.get_parameter("disarm_retry_s").value
        )
        self.land_retry_s = float(
            self.get_parameter("land_retry_s").value
        )

        positive_values = {
            "takeoff_altitude_m": self.takeoff_altitude_m,
            "hover_duration_s": self.hover_duration_s,
            "takeoff_speed_mps": self.takeoff_speed_mps,
            "takeoff_speed_min_mps": self.takeoff_speed_min_mps,
            "takeoff_slow_zone_m": self.takeoff_slow_zone_m,
            "descent_speed_max_mps": self.descent_speed_max_mps,
            "descent_speed_min_mps": self.descent_speed_min_mps,
            "descent_slow_zone_m": self.descent_slow_zone_m,
            "max_z_accel_mps2": self.max_z_accel_mps2,
            "takeoff_z_tolerance_m": self.takeoff_z_tolerance_m,
            "takeoff_max_vz_mps": self.takeoff_max_vz_mps,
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
        }
        for name, value in positive_values.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")

        if self.takeoff_speed_min_mps > self.takeoff_speed_mps:
            raise ValueError(
                "takeoff_speed_min_mps must be <= takeoff_speed_mps"
            )

        if self.descent_speed_min_mps > self.descent_speed_max_mps:
            raise ValueError(
                "descent_speed_min_mps must be <= descent_speed_max_mps"
            )

        # ==================================================
        # Runtime state
        # ==================================================
        self.mission_state = "INACTIVE"
        self.state = TestState.IDLE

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

        self.hold_xy: Optional[np.ndarray] = None
        self.hold_yaw = 0.0
        self.takeoff_target_z = (
            self.ground_z_ned - self.takeoff_altitude_m
        )

        self.commanded_z = self.ground_z_ned
        self.commanded_speed = 0.0

        self.prepare_start_time = 0.0
        self.hover_start_time: Optional[float] = None
        self.last_command_time = 0.0
        self.last_disarm_time = 0.0
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_control_time = time.monotonic()
        self.last_log_time = 0.0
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

        # q_setpoint_mux의 GENERATOR 입력을 재사용한다.
        # q_generator_tracking은 WP1_TEST 상태에서 IDLE이므로
        # 같은 토픽에 setpoint를 동시에 발행하지 않는다.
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
        self.status_pub = self.create_publisher(
            String,
            "/wp1_test/status",
            10,
        )
        self.mux_source_pub = self.create_publisher(
            String,
            "/setpoint_mux/source",
            10,
        )
        self.abort_pub = self.create_publisher(
            String,
            "/mission/abort",
            10,
        )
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
            "Integrated WP1 test node ready. "
            "Publish 'WP1 TEST' to /mission/start."
        )

    # ==================================================
    # ROS callbacks
    # ==================================================
    def local_position_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        position = np.array(
            [msg.x, msg.y, msg.z],
            dtype=float,
        )
        velocity = np.array(
            [msg.vx, msg.vy, msg.vz],
            dtype=float,
        )

        if np.all(np.isfinite(position)):
            self.current_pos = position
            self.last_local_position_time = time.monotonic()

        if np.all(np.isfinite(velocity)):
            self.current_vel = velocity

        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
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
    def mission_state_callback(
        self,
        msg: String,
    ) -> None:
        new_state = msg.data.strip().upper()

        if new_state == self.mission_state:
            return

        previous_state = self.mission_state
        self.mission_state = new_state

        self.get_logger().info(
            f"Mission state changed: "
            f"{previous_state} -> {new_state}"
        )

        if new_state == self.ACTIVE_MISSION_STATE:
            # 실제 초기화는 local position이 준비된 뒤 control_loop에서 한다.
            self.reset_test_runtime()
            self.state = TestState.IDLE
            return

        # 다른 미션 모드에서는 완전히 비활성화한다.
        self.reset_test_runtime()
        self.state = TestState.IDLE

    @staticmethod
    def normalize_command(
        text: str,
    ) -> str:
        normalized = (
            text.strip()
            .upper()
            .replace("_", " ")
            .replace("-", " ")
        )

        return " ".join(
            normalized.split()
        )


    def emergency_command_callback(
        self,
        msg: String,
    ) -> None:
        command = self.normalize_command(
            msg.data
        )

        accepted_commands = {
            "EMERGENCY LANDING",
            "EMERGENCY LAND",
            "LAND NOW",
            "비상 착륙",
            "비상착륙",
        }

        if command not in accepted_commands:
            return

        # WP1 TEST가 아닐 때는 이 노드가 개입하지 않는다.
        if (
            self.mission_state
            != self.ACTIVE_MISSION_STATE
        ):
            return

        # 이미 종료되었거나 중단된 상태면 중복 처리하지 않는다.
        if self.state in {
            TestState.COMPLETE,
            TestState.ABORTED,
        }:
            return

        # 기존 이륙/호버/정상하강 setpoint 생성을 중단한다.
        self.commanded_speed = 0.0
        self.state = TestState.ABORTED

        self.publish_status(
            "WP1_TEST_ABORTED|EMERGENCY_LANDING"
        )

        self.get_logger().fatal(
            "Emergency landing received during "
            "WP1 TEST. Normal test control stopped. "
            "q_safety will execute NAV_LAND."
        )

    # ==================================================
    # Runtime reset/start
    # ==================================================
    def reset_test_runtime(self) -> None:
        self.hold_xy = None
        self.hold_yaw = float(self.current_yaw)
        self.commanded_z = (
            float(self.current_pos[2])
            if self.current_pos is not None
            else self.ground_z_ned
        )
        self.commanded_speed = 0.0
        self.touchdown_committed = False
        self.landed_true_since = None
        self.prepare_start_time = 0.0
        self.hover_start_time = None
        self.last_command_time = 0.0
        self.last_disarm_time = 0.0
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_control_time = time.monotonic()
        self.last_log_time = 0.0
        self.abort_sent = False

    def begin_test(self) -> None:
        if self.current_pos is None:
            return

        # 미션 시작 순간의 현재 위치를 기준점으로 저장한다.
        self.hold_xy = (
            self.current_pos[:2].copy()
        )
        self.hold_yaw = float(
            self.current_yaw
        )

        # 현재 Local NED z를 출발 지면 z로 사용한다.
        # landed=True 조건은 사용하지 않는다.
        self.ground_z_ned = float(
            self.current_pos[2]
        )

        # Setpoint는 현재 z부터 시작한다.
        self.commanded_z = float(
            self.ground_z_ned
        )
        self.commanded_speed = 0.0

        # NED에서는 위로 갈수록 z가 작아진다.
        # 따라서 현재 z에서 목표 고도만큼 뺀다.
        self.takeoff_target_z = (
            self.ground_z_ned
            - self.takeoff_altitude_m
        )

        self.prepare_start_time = (
            time.monotonic()
        )
        self.hover_start_time = None
        self.last_command_time = 0.0
        self.last_disarm_time = 0.0
        self.last_land_command_time = 0.0
        self.land_handoff_start_time = 0.0
        self.last_control_time = (
            time.monotonic()
        )
        self.abort_sent = False
        self.state = TestState.PREPARE_OFFBOARD

        self.get_logger().warn(
            "WP1 TEST started with relative "
            "Local NED coordinates: "
            f"hold_xy=("
            f"{self.hold_xy[0]:.2f}, "
            f"{self.hold_xy[1]:.2f}), "
            f"start_z="
            f"{self.ground_z_ned:.2f}, "
            f"takeoff_z="
            f"{self.takeoff_target_z:.2f}, "
            f"relative_altitude="
            f"{self.takeoff_altitude_m:.2f}"
        )

    # ==================================================
    # Utility publishers
    # ==================================================
    def now_us(self) -> int:
        return int(
            self.get_clock().now().nanoseconds / 1000
        )

    def publish_status(
        self,
        text: str,
    ) -> None:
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

    def publish_position_setpoint(
        self,
        z_target: float,
    ) -> None:
        if self.hold_xy is None:
            return

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [
            float(self.hold_xy[0]),
            float(self.hold_xy[1]),
            float(z_target),
        ]
        msg.velocity = [
            math.nan,
            math.nan,
            math.nan,
        ]
        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan,
        ]
        msg.yaw = float(self.hold_yaw)
        msg.yawspeed = math.nan
        self.trajectory_pub.publish(msg)

    def publish_velocity_hover(
        self,
        target_z: float,
    ) -> None:
        """Hold the exact WP1 altitude with position control."""
        self.publish_position_setpoint(float(target_z))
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
        descent_speed: float,
    ) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [math.nan, math.nan, math.nan]
        msg.velocity = [0.0, 0.0, float(descent_speed)]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self.hold_yaw)
        msg.yawspeed = math.nan
        self.trajectory_pub.publish(msg)

    def publish_landed_zero_velocity(self) -> None:
        self.publish_touchdown_velocity(0.0)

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

    def request_abort(
        self,
        reason: str,
    ) -> None:
        if self.abort_sent:
            return

        self.abort_sent = True

        abort_msg = String()
        abort_msg.data = f"FAILSAFE|{reason}"
        self.abort_pub.publish(abort_msg)

        emergency_msg = String()
        emergency_msg.data = "EMERGENCY LANDING"
        self.emergency_pub.publish(emergency_msg)

        self.get_logger().fatal(
            f"WP1 TEST requested FAILSAFE: {reason}"
        )

    # ==================================================
    # State helpers
    # ==================================================
    def local_position_is_fresh(self) -> bool:
        return (
            self.current_pos is not None
            and self.last_local_position_time > 0.0
            and (
                time.monotonic()
                - self.last_local_position_time
                <= self.local_position_timeout_s
            )
        )

    def is_offboard_and_armed(self) -> bool:
        return (
            self.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and self.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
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

    def move_z_setpoint(
        self,
        target_z: float,
        target_speed: float,
        dt: float,
    ) -> None:
        direction = (
            1.0
            if target_z > self.commanded_z
            else -1.0
        )

        target_speed = max(
            0.0,
            float(target_speed),
        )

        max_speed_change = (
            self.max_z_accel_mps2 * dt
        )

        if self.commanded_speed < target_speed:
            self.commanded_speed = min(
                target_speed,
                self.commanded_speed + max_speed_change,
            )
        else:
            self.commanded_speed = max(
                target_speed,
                self.commanded_speed - max_speed_change,
            )

        next_z = (
            self.commanded_z
            + direction
            * self.commanded_speed
            * dt
        )

        if (
            direction > 0.0
            and next_z > target_z
        ) or (
            direction < 0.0
            and next_z < target_z
        ):
            next_z = target_z
            self.commanded_speed = 0.0

        self.commanded_z = float(next_z)

    def takeoff_profile_speed(
        self,
        z_error: float,
    ) -> float:
        z_error = abs(float(z_error))

        if z_error >= self.takeoff_slow_zone_m:
            return self.takeoff_speed_mps

        ratio = float(
            np.clip(
                z_error / max(self.takeoff_slow_zone_m, 1.0e-6),
                0.0,
                1.0,
            )
        )

        return float(
            self.takeoff_speed_min_mps
            + ratio
            * (
                self.takeoff_speed_mps
                - self.takeoff_speed_min_mps
            )
        )

    def descent_speed(
        self,
        z_error: float,
    ) -> float:
        z_error = abs(float(z_error))

        if z_error <= self.touchdown_commit_height_m:
            return self.touchdown_descent_speed_mps

        if z_error >= self.descent_slow_zone_m:
            return self.descent_speed_max_mps

        denominator = max(
            1.0e-6,
            self.descent_slow_zone_m
            - self.touchdown_commit_height_m,
        )
        ratio = (
            z_error - self.touchdown_commit_height_m
        ) / denominator
        ratio = float(np.clip(ratio, 0.0, 1.0))

        return float(
            self.touchdown_descent_speed_mps
            + ratio
            * (
                self.descent_speed_max_mps
                - self.touchdown_descent_speed_mps
            )
        )

    def control_loop(self) -> None:
        now = time.monotonic()
        dt = float(
            np.clip(
                now - self.last_control_time,
                0.001,
                0.25,
            )
        )
        self.last_control_time = now

        # 다른 미션에서는 아무 setpoint도 발행하지 않는다.
        if self.mission_state != self.ACTIVE_MISSION_STATE:
            return

        # supervision이 WP1_TEST로 전환한 뒤 local position을 기다린다.
        if self.state == TestState.IDLE:
            if not self.local_position_is_fresh():
                self.publish_status(
                    "WP1_TEST_WAITING_FOR_LOCAL_POSITION"
                )
                return

            self.begin_test()
            return

        if self.state == TestState.COMPLETE:
            self.publish_status("WP1_TEST_COMPLETE")
            return

        if self.state == TestState.ABORTED:
            self.publish_status("WP1_TEST_ABORTED|EMERGENCY_LANDING")
            return

        if self.state == TestState.DISARMING:
            # Keep q_setpoint_mux from publishing Offboard heartbeat/HOLD
            # while PX4 LAND owns the vehicle.
            self.publish_mux_source("PX4_LAND")

            if (
                self.arming_state
                == VehicleStatus.ARMING_STATE_DISARMED
            ):
                self.state = TestState.COMPLETE
                self.publish_status("WP1_TEST_COMPLETE")
                self.get_logger().info(
                    "PX4 auto-disarm confirmed. WP1 TEST complete."
                )
                return

            # Send NAV_LAND only until PX4 confirms AUTO_LAND.
            # Re-sending after the mode is active is unnecessary.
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
                    "WP1_TEST_LANDED_WAITING_AUTO_DISARM"
                )
            else:
                self.publish_status(
                    "WP1_TEST_PX4_LAND_ACTIVE|"
                    f"nav_state={self.nav_state}"
                )
            return

        if not self.local_position_is_fresh():
            self.publish_status(
                "WP1_TEST_LOCAL_POSITION_STALE"
            )

            if (
                self.arming_state
                == VehicleStatus.ARMING_STATE_ARMED
            ):
                self.request_abort(
                    "WP1 test vehicle local position stale"
                )

            self.state = TestState.ABORTED
            return

        assert self.current_pos is not None
        assert self.hold_xy is not None

    
        if (
            self.state
            in {
                TestState.TAKEOFF,
                TestState.HOVER,
                TestState.DESCEND,
            }
            and not self.is_offboard_and_armed()
            and not (
                self.land_detected_is_fresh()
                and self.vehicle_landed
            )
        ):
            self.publish_status(
                "WP1_TEST_FLIGHT_MODE_LOST"
            )

            self.request_abort(
                "WP1 TEST lost OFFBOARD or ARM state"
            )

            self.state = TestState.ABORTED
            return

        if self.state == TestState.PREPARE_OFFBOARD:
            self.publish_position_setpoint(
                self.commanded_z
            )
            self.publish_status(
                "WP1_TEST_PREPARE_OFFBOARD"
            )

            if (
                now - self.prepare_start_time
                >= self.offboard_prestream_s
                and now - self.last_command_time
                >= self.command_retry_s
            ):
                self.request_offboard_and_arm()
                self.last_command_time = now

            if self.is_offboard_and_armed():
                # Re-capture the NED vertical datum at actual ARM/OFFBOARD.
                self.ground_z_ned = float(
                    self.current_pos[2]
                )
                self.takeoff_target_z = (
                    self.ground_z_ned
                    - abs(self.takeoff_altitude_m)
                )
                self.commanded_z = float(
                    self.current_pos[2]
                )
                self.commanded_speed = 0.0
                self.state = TestState.TAKEOFF

                self.get_logger().info(
                    "Offboard and Arm confirmed. "
                    "Starting vertical takeoff: "
                    f"armed_ground_z={self.ground_z_ned:.3f}, "
                    f"target_z={self.takeoff_target_z:.3f}"
                )

            return

        if self.state == TestState.TAKEOFF:
            z_error_before_command = abs(
                float(
                    self.current_pos[2]
                    - self.takeoff_target_z
                )
            )
            takeoff_speed = self.takeoff_profile_speed(
                z_error_before_command
            )
            self.move_z_setpoint(
                self.takeoff_target_z,
                takeoff_speed,
                dt,
            )
            self.publish_position_setpoint(
                self.commanded_z
            )

            z_error = abs(
                float(
                    self.current_pos[2]
                    - self.takeoff_target_z
                )
            )
            vz = abs(
                float(self.current_vel[2])
            )

            relative_altitude = float(
                self.ground_z_ned
                - self.current_pos[2]
            )
            self.publish_status(
                "WP1_TEST_TAKEOFF|"
                f"z_error={z_error:.3f}|"
                f"vz={vz:.3f}|"
                f"sp_z={self.commanded_z:.3f}|"
                f"relative_alt={relative_altitude:.3f}|"
                f"takeoff_speed={takeoff_speed:.3f}"
            )

            # NED Z decreases while climbing. Once the target is crossed,
            # immediately hold the exact target rather than advancing higher.
            target_crossed = (
                self.current_pos[2]
                <= self.takeoff_target_z
            )

            if (
                target_crossed
                or (
                    z_error
                    <= self.takeoff_z_tolerance_m
                    and vz
                    <= self.takeoff_max_vz_mps
                )
            ):
                self.commanded_z = (
                    self.takeoff_target_z
                )
                self.commanded_speed = 0.0
                self.hover_start_time = now
                self.state = TestState.HOVER

                self.get_logger().info(
                    "WP1 altitude reached. "
                    f"Hovering for "
                    f"{self.hover_duration_s:.1f} s."
                )

            return

        if self.state == TestState.HOVER:
            self.commanded_z = (
                self.takeoff_target_z
            )
            self.commanded_speed = 0.0
            self.publish_velocity_hover(
                target_z=self.takeoff_target_z
            )
            

            if self.hover_start_time is None:
                self.hover_start_time = now

            elapsed = (
                now - self.hover_start_time
            )
            remaining = max(
                0.0,
                self.hover_duration_s - elapsed,
            )

            self.publish_status(
                "WP1_TEST_HOVER_ZERO_VELOCITY|"
                f"elapsed={elapsed:.1f}|"
                f"remaining={remaining:.1f}|"
                f"vx={self.current_vel[0]:.3f}|"
                f"vy={self.current_vel[1]:.3f}|"
                f"vz={self.current_vel[2]:.3f}"
            )

            if (
                now - self.last_log_time
                >= 1.0
            ):
                self.last_log_time = now
                self.get_logger().info(
                    "WP1 hover: "
                    f"{elapsed:.1f}/"
                    f"{self.hover_duration_s:.1f} s"
                )

            if elapsed >= self.hover_duration_s:
                # Do not estimate a 0.5 m AGL point from drifting Local Z.
                # Hand the whole descent to PX4 LAND from the settled WP1.
                self.hold_xy = self.current_pos[:2].copy()
                self.commanded_speed = 0.0
                self.begin_px4_land_handoff()
                self.state = TestState.DISARMING
                self.publish_status(
                    "WP1_TEST_PX4_LAND_ACTIVE|phase=HANDOFF"
                )
                self.get_logger().warn(
                    "WP1 hover complete. Entire descent handed to PX4 LAND "
                    "from the settled waypoint."
                )

            return

        if self.state == TestState.DESCEND:
            z_error = abs(
                float(
                    self.current_pos[2]
                    - self.ground_z_ned
                )
            )
            xy_error = float(
                np.linalg.norm(
                    self.current_pos[:2]
                    - self.hold_xy
                )
            )
            vz = abs(float(self.current_vel[2]))

            if (
                self.land_detected_is_fresh()
                and self.vehicle_landed
            ):
                self.touchdown_committed = True
                self.commanded_speed = 0.0
                self.state = TestState.DISARMING
                self.begin_px4_land_handoff()
                self.publish_status(
                    "WP1_TEST_LANDED_WAITING_AUTO_DISARM"
                )
                return

            if (
                not self.touchdown_committed
                and z_error
                <= self.touchdown_commit_height_m
            ):
                self.touchdown_committed = True
                self.commanded_speed = 0.0
                self.state = TestState.DISARMING
                self.begin_px4_land_handoff()
                self.get_logger().warn(
                    "WP1 final landing handed to PX4 LAND: "
                    f"estimated_z_error={z_error:.3f}"
                )
                self.publish_status(
                    "WP1_TEST_PX4_LAND_ACTIVE"
                )
                return

            speed = self.descent_speed(z_error)
            self.move_z_setpoint(
                self.ground_z_ned,
                speed,
                dt,
            )
            self.publish_position_setpoint(
                self.commanded_z
            )
            self.publish_status(
                "WP1_TEST_DESCEND|"
                f"z_error={z_error:.3f}|"
                f"xy_error={xy_error:.3f}|"
                f"vz={vz:.3f}|"
                f"descent_speed={speed:.3f}|"
                f"sp_z={self.commanded_z:.3f}"
            )
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WP1TakeoffHoverLandTest()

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
