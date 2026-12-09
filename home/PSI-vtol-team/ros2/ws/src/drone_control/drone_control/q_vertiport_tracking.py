from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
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


@dataclass
class AxisPIDConfig:
    """한 축의 위치 오차를 속도 명령으로 바꾸는 PD 설정."""

    kp: float = 0.35
    kd: float = 0.12
    output_limit: float = 0.8
    derivative_tau: float = 0.20
    deadband: float = 0.05


@dataclass
class ControllerConfig:
    """최종 버티포트 정밀착륙 제어 설정."""

    x: AxisPIDConfig = field(
        default_factory=lambda: AxisPIDConfig(
            kp=0.35,
            kd=0.16,
            output_limit=0.8,
            derivative_tau=0.20,
            deadband=0.05,
        )
    )
    y: AxisPIDConfig = field(
        default_factory=lambda: AxisPIDConfig(
            kp=0.35,
            kd=0.16,
            output_limit=0.8,
            derivative_tau=0.20,
            deadband=0.05,
        )
    )
    z: AxisPIDConfig = field(
        default_factory=lambda: AxisPIDConfig(
            kp=0.30,
            kd=0.10,
            output_limit=0.40,
            derivative_tau=0.25,
            deadband=0.05,
        )
    )
    yaw: AxisPIDConfig = field(
        default_factory=lambda: AxisPIDConfig(
            kp=0.60,
            kd=0.04,
            output_limit=0.35,
            derivative_tau=0.20,
            deadband=0.03,
        )
    )

    control_period: float = 0.05
    max_accel_xy: float = 0.60
    max_accel_z: float = 0.35
    max_xy_speed_mps: float = 0.60

    filter_alpha: float = 0.35
    outlier_gate_m: float = 1.50
    max_consecutive_outliers: int = 5
    max_target_distance_m: float = 15.0

    # Target 입력 손실 대응
    short_loss_s: float = 0.70
    stale_target_hold_s: float = 2.00
    stale_target_descent_s: float = 1.20
    stale_target_xy_speed_scale: float = 0.50
    stale_target_descent_scale: float = 0.40
    first_target_grace_s: float = 15.00
    long_loss_s: float = 15.00

    # 정렬 및 착륙
    align_xy_threshold_m: float = 0.45
    align_yaw_threshold_rad: float = math.radians(8.0)
    stable_time_s: float = 0.25

    landing_xy_threshold_m: float = 0.65
    landing_descent_speed_max_ned: float = 0.35
    landing_descent_speed_min_ned: float = 0.10
    landing_slow_zone_m: float = 2.00

    # GNSS/EKF 지면 Z가 실제 지면보다 높게 잡혀도 멈추지 않도록,
    # 추정 지면까지 1 m 이내에 들어오면 Z 위치목표를 버리고
    # 고정 하강속도로 실제 접촉까지 내려간다.
    touchdown_commit_height_m: float = 0.50
    touchdown_descent_speed_ned: float = 0.10
    land_status_timeout_s: float = 2.00

    # 지면 가까이에서 마커 입력이 끊겨도 매우 느리게 착륙을 마무리
    landing_commit_z_error_m: float = 0.60
    landing_commit_descent_speed_ned: float = 0.08
    landing_commit_max_loss_s: float = 15.00

    active_mission_states: tuple[str, ...] = ("VERTIPORT_LANDING", "WP1_LANDING")

    local_position_timeout_s: float = 1.00
    failsafe_repeat_s: float = 1.00

    px4_land_retry_s: float = 1.00

    px4_land_handoff_delay_s: float = 0.20


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class AxisPID:
    """한 축의 위치 오차를 속도 명령으로 바꾸는 PD 제어기."""

    def __init__(self, cfg: AxisPIDConfig, name: str):
        self.cfg = cfg
        self.name = name
        self.prev_error: Optional[float] = None
        self.filtered_derivative = 0.0


    def reset(self) -> None:
        self.prev_error = None
        self.filtered_derivative = 0.0

    def update(
        self,
        error: float,
        dt: float,
        measurement_rate: Optional[float] = None,
    ) -> float:
        if dt <= 1.0e-6:
            return 0.0

        error = 0.0 if abs(error) < self.cfg.deadband else float(error)

        if measurement_rate is not None:
            derivative_raw = -float(measurement_rate)
        elif self.prev_error is None:
            derivative_raw = 0.0
        else:
            derivative_raw = (error - self.prev_error) / dt

        alpha = dt / (self.cfg.derivative_tau + dt)
        self.filtered_derivative = (
            alpha * derivative_raw
            + (1.0 - alpha) * self.filtered_derivative
        )

        command = (
            self.cfg.kp * error
            + self.cfg.kd * self.filtered_derivative
        )
        command = float(
            np.clip(
                command,
                -self.cfg.output_limit,
                self.cfg.output_limit,
            )
        )

        self.prev_error = error
        return command


class SlewRateLimiter:
    """속도 명령의 축별 변화율을 제한한다."""

    def __init__(self, max_delta_per_sec: np.ndarray):
        self.max_delta_per_sec = np.asarray(
            max_delta_per_sec,
            dtype=float,
        )
        self.last: Optional[np.ndarray] = None

    def reset(self) -> None:
        self.last = None

    def update(self, command: np.ndarray, dt: float) -> np.ndarray:
        command = np.asarray(command, dtype=float)

        if self.last is None:
            self.last = command.copy()
            return command.copy()

        max_delta = self.max_delta_per_sec * max(dt, 1.0e-6)
        delta = np.clip(
            command - self.last,
            -max_delta,
            max_delta,
        )
        self.last = self.last + delta
        return self.last.copy()


class CascadePositionToVelocityController:
    """NED 위치 오차를 NED 속도 명령으로 변환한다."""

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg
        self.pid_x = AxisPID(cfg.x, "x")
        self.pid_y = AxisPID(cfg.y, "y")
        self.pid_z = AxisPID(cfg.z, "z")
        self.pid_yaw = AxisPID(cfg.yaw, "yaw")
        self.limiter = SlewRateLimiter(
            np.array(
                [
                    cfg.max_accel_xy,
                    cfg.max_accel_xy,
                    cfg.max_accel_z,
                ],
                dtype=float,
            )
        )

    def reset(self) -> None:
        self.pid_x.reset()
        self.pid_y.reset()
        self.pid_z.reset()
        self.pid_yaw.reset()
        self.limiter.reset()

    def compute(
        self,
        pos_error: np.ndarray,
        current_vel: np.ndarray,
        yaw_error: float,
        dt: float,
    ) -> tuple[np.ndarray, float]:
        vx = self.pid_x.update(
            pos_error[0],
            dt,
            measurement_rate=current_vel[0],
        )
        vy = self.pid_y.update(
            pos_error[1],
            dt,
            measurement_rate=current_vel[1],
        )
        vz = self.pid_z.update(
            pos_error[2],
            dt,
            measurement_rate=current_vel[2],
        )
        yaw_rate = self.pid_yaw.update(
            yaw_error,
            dt,
            measurement_rate=None,
        )

        velocity = np.array([vx, vy, vz], dtype=float)
        velocity = self.limit_xy_speed(
            velocity,
            self.cfg.max_xy_speed_mps,
        )
        velocity = self.limiter.update(velocity, dt)
        return velocity, yaw_rate

    @staticmethod
    def limit_xy_speed(
        velocity: np.ndarray,
        max_xy: float,
    ) -> np.ndarray:
        velocity = np.asarray(velocity, dtype=float).copy()
        xy_norm = float(np.linalg.norm(velocity[:2]))

        if xy_norm > max_xy and xy_norm > 1.0e-6:
            velocity[:2] *= max_xy / xy_norm

        return velocity


class TargetFilter:
    """Target NED 좌표 필터링과 순간 outlier 제거."""

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg
        self.filtered: Optional[np.ndarray] = None
        self.last_raw: Optional[np.ndarray] = None
        self.consecutive_outliers = 0

    def reset(self) -> None:
        self.filtered = None
        self.last_raw = None
        self.consecutive_outliers = 0

    def update(
        self,
        raw_target: np.ndarray,
    ) -> tuple[Optional[np.ndarray], bool]:
        raw_target = np.asarray(raw_target, dtype=float)

        if not np.all(np.isfinite(raw_target)):
            return self.filtered, True

        if self.filtered is None:
            self.filtered = raw_target.copy()
            self.last_raw = raw_target.copy()
            self.consecutive_outliers = 0
            return self.filtered.copy(), False

        jump = float(
            np.linalg.norm(raw_target - self.filtered)
        )

        if jump > self.cfg.outlier_gate_m:
            self.consecutive_outliers += 1

            if (
                self.consecutive_outliers
                < self.cfg.max_consecutive_outliers
            ):
                return self.filtered.copy(), True

            self.filtered = raw_target.copy()
            self.last_raw = raw_target.copy()
            self.consecutive_outliers = 0
            return self.filtered.copy(), False

        self.consecutive_outliers = 0
        self.filtered = (
            self.cfg.filter_alpha * raw_target
            + (1.0 - self.cfg.filter_alpha) * self.filtered
        )
        self.last_raw = raw_target.copy()
        return self.filtered.copy(), False


class PX4PrecisionMissionNode(Node):
    """최종 버티포트 정렬과 착륙만 담당하는 노드."""

    def __init__(self) -> None:
        super().__init__("q_vertiport_tracking")

        self.declare_parameter(
            "wp1_landing_x",
            0.0,
        )
        self.declare_parameter(
            "wp1_landing_y",
            0.0,
        )
        self.declare_parameter(
            "wp1_landing_z",
            0.0,
        )

        self.wp1_landing_offset = np.array(
            [
                float(
                    self.get_parameter(
                        "wp1_landing_x"
                    ).value
                ),
                float(
                    self.get_parameter(
                        "wp1_landing_y"
                    ).value
                ),
                float(
                    self.get_parameter(
                        "wp1_landing_z"
                    ).value
                ),
            ],
            dtype=float,
        )

        # 실제 WP1 착륙 절대 Local NED 좌표는
        # GENERATOR_OUTBOUND 시작 시 계산한다.
        self.wp1_landing_target: Optional[
            np.ndarray
        ] = None

        self.cfg = ControllerConfig()
        self.controller = CascadePositionToVelocityController(
            self.cfg
        )
        self.target_filter = TargetFilter(self.cfg)

        self.current_pos = np.zeros(3, dtype=float)
        self.mission_origin_ned: Optional[np.ndarray] = None
        self.current_vel = np.zeros(3, dtype=float)
        self.current_yaw = 0.0
        self.local_ready = False
        self.last_local_position_stamp = 0.0

        self.raw_target_ned = np.zeros(3, dtype=float)
        self.filtered_target_ned: Optional[np.ndarray] = None
        self.target_valid_msg = False
        self.last_msg_stamp = 0.0
        self.last_valid_stamp = 0.0

        self.mission_state = "INACTIVE"
        self.internal_phase = "IDLE"
        self.stable_count = 0
        self.stable_required_count = max(
            1,
            int(
                math.ceil(
                    self.cfg.stable_time_s
                    / self.cfg.control_period
                )
            ),
        )

        self.active_state_enter_stamp = time.monotonic()
        self.last_failsafe_request_stamp = 0.0
        self.last_time = (
            self.get_clock().now().nanoseconds / 1.0e9
        )


        # 아직 VehicleStatus를 받지 않았다는 의미
        self.arming_state = -1

        self.vehicle_landed = False
        self.last_land_detected_stamp = 0.0
        self.disarm_complete_logged = False

        # PX4 NAV_LAND 명령을 마지막으로 보낸 시간
        self.last_px4_land_request_stamp = 0.0

        self.hover_hold_z: Optional[float] = None
        self.hover_hold_key: Optional[str] = None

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

        self.local_sub = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.local_position_callback,
            qos_sub,
        )
        self.target_sub = self.create_subscription(
            Float32MultiArray,
            "/target/ned",
            self.target_callback,
            10,
        )
        self.mission_sub = self.create_subscription(
            String,
            "/mission/state",
            self.mission_callback,
            10,
        )

        self.traj_pub = self.create_publisher(
            TrajectorySetpoint,
            "/vertiport_tracking/trajectory_setpoint",
            qos_pub,
        )
        self.status_pub = self.create_publisher(
            String,
            "/vertiport_tracking/status",
            10,
        )
        self.abort_pub = self.create_publisher(
            String,
            "/mission/abort",
            10,
        )

        self.timer = self.create_timer(
            self.cfg.control_period,
            self.control_loop,
        )

        self.get_logger().info(
            "PX4 final vertiport landing controller started."
        )
        self.get_logger().info(
            "Rescue tracking logic is disabled in this node."
        )
        self.get_logger().info(
            "/target/ned format: "
            "[x_ned, y_ned, z_ned, yaw_rad, valid]."
        )


        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self.vehicle_status_callback,
            qos_sub,
        )

        self.land_detected_sub = self.create_subscription(
            VehicleLandDetected,
            "/fmu/out/vehicle_land_detected",
            self.land_detected_callback,
            qos_sub,
        )

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_pub,
        )

    def now_us(self) -> int:
        return int(
            self.get_clock().now().nanoseconds / 1000
        )

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def publish_debug_status(
        self,
        label: str,
        pos_error: Optional[np.ndarray] = None,
        yaw_error: float = math.nan,
        vel_cmd: Optional[np.ndarray] = None,
    ) -> None:
        loss_s = self.target_loss_duration()

        if pos_error is None:
            xy_error = math.nan
            z_error = math.nan
        else:
            xy_error = float(
                np.linalg.norm(pos_error[:2])
            )
            z_error = float(abs(pos_error[2]))

        if vel_cmd is None:
            vel_cmd = np.array(
                [math.nan, math.nan, math.nan],
                dtype=float,
            )

        yaw_deg = (
            math.degrees(yaw_error)
            if math.isfinite(yaw_error)
            else math.nan
        )

        if self.filtered_target_ned is None:
            target_text = "target=None"
        else:
            target_text = (
                f"target=("
                f"{self.filtered_target_ned[0]:.2f},"
                f"{self.filtered_target_ned[1]:.2f},"
                f"{self.filtered_target_ned[2]:.2f})"
            )

        msg = String()
        msg.data = (
            f"{label} | "
            f"state={self.mission_state}, "
            f"phase={self.internal_phase}, "
            f"xy={xy_error:.3f}, "
            f"z={z_error:.3f}, "
            f"yaw_deg={yaw_deg:.1f}, "
            f"stable="
            f"{self.stable_count}/"
            f"{self.stable_required_count}, "
            f"valid={self.target_valid_msg}, "
            f"loss={loss_s:.2f}, "
            f"pos=("
            f"{self.current_pos[0]:.2f},"
            f"{self.current_pos[1]:.2f},"
            f"{self.current_pos[2]:.2f}), "
            f"vel=("
            f"{vel_cmd[0]:.2f},"
            f"{vel_cmd[1]:.2f},"
            f"{vel_cmd[2]:.2f}), "
            f"{target_text}"
        )
        self.status_pub.publish(msg)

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
            self.local_ready = True
            self.last_local_position_stamp = (
                time.monotonic()
            )

        if np.all(np.isfinite(velocity)):
            self.current_vel = velocity

        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def mission_callback(
        self,
        msg: String,
    ) -> None:
        raw_state = msg.data.strip().upper()
        new_state = raw_state.split("|", 1)[0]

        if new_state == self.mission_state:
            return

        self.get_logger().info(
            f"Mission state changed: "
            f"{self.mission_state} -> {new_state}"
        )

        self.mission_state = new_state
        if new_state == "GENERATOR_OUTBOUND":
            if self.local_ready:
                self.mission_origin_ned = (
                    self.current_pos.copy()
                )

                self.wp1_landing_target = (
                    self.mission_origin_ned
                    + self.wp1_landing_offset
                )

                self.get_logger().warn(
                    "Mission-relative WP1 landing "
                    "target initialized: "
                    f"origin=("
                    f"{self.mission_origin_ned[0]:.2f},"
                    f"{self.mission_origin_ned[1]:.2f},"
                    f"{self.mission_origin_ned[2]:.2f}), "
                    f"target=("
                    f"{self.wp1_landing_target[0]:.2f},"
                    f"{self.wp1_landing_target[1]:.2f},"
                    f"{self.wp1_landing_target[2]:.2f})"
                )
            else:
                self.mission_origin_ned = None
                self.wp1_landing_target = None

                self.get_logger().error(
                    "Could not capture mission origin: "
                    "local position is not ready."
                )
        self.controller.reset()
        self.target_filter.reset()
        self.filtered_target_ned = None
        self.target_valid_msg = False
        self.last_msg_stamp = 0.0
        self.last_valid_stamp = 0.0
        self.hover_hold_z = None
        self.hover_hold_key = None
        self.stable_count = 0

        if new_state in self.cfg.active_mission_states:
            now = time.monotonic()
            self.active_state_enter_stamp = now
            self.disarm_complete_logged = False

            if new_state == "WP1_LANDING":
                # supervision이 mux를 PX4_LAND로 바꿀 시간을 준다.
                self.internal_phase = "PX4_LAND_HANDOFF_WAIT"

                self.last_px4_land_request_stamp = 0.0

                self.publish_status(
                    "WP1_PX4_LAND_HANDOFF_WAIT"
                )

                self.get_logger().warn(
                    "WP1 approach reached. "
                    "Waiting for Offboard handoff before NAV_LAND."
                )
            else:
                # VERTIPORT_LANDING만 기존 정밀착륙 제어를 사용한다.
                self.internal_phase = "ALIGN"

                self.filtered_target_ned = None
                self.target_valid_msg = False
                self.last_msg_stamp = 0.0
                self.last_valid_stamp = 0.0

        else:
            self.internal_phase = "IDLE"


    def target_callback(
        self,
        msg: Float32MultiArray,
    ) -> None:
        if self.mission_state != "VERTIPORT_LANDING":
            return
        data = list(msg.data)
        self.last_msg_stamp = time.monotonic()

        if len(data) < 3:
            self.target_valid_msg = False
            return

        valid = (
            bool(data[4] > 0.5)
            if len(data) >= 5
            else True
        )
        self.target_valid_msg = valid

        if not valid:
            return

        raw_target = np.array(
            [float(data[0]), float(data[1]), float(data[2])],
            dtype=float,
        )


        if self.local_ready:
            target_distance = float(
                np.linalg.norm(
                    raw_target - self.current_pos
                )
            )

            if (
                target_distance
                > self.cfg.max_target_distance_m
            ):
                self.publish_debug_status(
                    "TARGET_REJECTED_TOO_FAR"
                )
                return

        filtered, outlier = self.target_filter.update(
            raw_target
        )

        if outlier:
            self.publish_debug_status(
                "TARGET_OUTLIER_REJECTED"
            )
            return

        self.raw_target_ned = raw_target.copy()
        self.filtered_target_ned = (
            filtered.copy()
            if filtered is not None
            else None
        )

        self.last_valid_stamp = time.monotonic()


    def land_detected_callback(
        self,
        msg: VehicleLandDetected,
    ) -> None:
        previous_landed = self.vehicle_landed
        self.vehicle_landed = bool(msg.landed)
        self.last_land_detected_stamp = time.monotonic()

        if self.vehicle_landed and not previous_landed:
            self.get_logger().info(
                "PX4 land detector confirmed touchdown."
            )

    def vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
        previous_state = self.arming_state
        self.arming_state = int(msg.arming_state)

        just_disarmed = (
            previous_state
            == VehicleStatus.ARMING_STATE_ARMED
            and self.arming_state
            == VehicleStatus.ARMING_STATE_DISARMED
        )

        if (
            just_disarmed
            and self.is_active_state()
            and self.internal_phase == "DISARMING"
        ):
            self.internal_phase = "LANDING_COMPLETE"
            self.disarm_complete_logged = True

            self.get_logger().info(
                "Disarm confirmed. Landing complete."
            )

            self.publish_status(
                "VERTIPORT_LANDING_COMPLETE"
            )

    def is_active_state(self) -> bool:
        return (
            self.mission_state
            in self.cfg.active_mission_states
        )

    def publish_velocity_setpoint(
        self,
        velocity: np.ndarray,
        yaw_sp: float,
        yaw_rate: float,
    ) -> None:
        velocity = np.asarray(
            velocity,
            dtype=float,
        ).reshape(3)

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [
            math.nan,
            math.nan,
            math.nan,
        ]
        msg.velocity = [
            float(velocity[0]),
            float(velocity[1]),
            float(velocity[2]),
        ]
        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan,
        ]
        msg.yaw = math.nan
        msg.yawspeed = 0.0
        self.traj_pub.publish(msg)

    def publish_xy_zero_hold_z(
        self,
        z_target: float,
    ) -> None:

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()

        # X/Y 위치는 사용하지 않고,
        # Z 위치만 목표값으로 사용한다.
        msg.position = [
            math.nan,
            math.nan,
            float(z_target),
        ]

        # XY 속도는 0.
        # Z 속도는 직접 명령하지 않고 위치제어에 맡긴다.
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

        # 현재 코드에서는 yaw를 제어하지 않는다.
        msg.yaw = math.nan
        msg.yawspeed = 0.0

        self.traj_pub.publish(msg)

    def publish_zero_velocity(
        self,
        status: str,
        reset_controller: bool = False,
    ) -> None:
        if reset_controller:
            self.controller.reset()
        else:
            self.controller.limiter.last = np.zeros(
                3,
                dtype=float,
            )

        hold_key = status.split("|", 1)[0]

        if (
            self.hover_hold_z is None
            or self.hover_hold_key != hold_key
        ):
            self.hover_hold_z = float(
                self.current_pos[2]
            )
            self.hover_hold_key = hold_key

            self.get_logger().info(
                "Hover Z latched: "
                f"state={hold_key}, "
                f"z={self.hover_hold_z:.3f}"
            )

        self.publish_xy_zero_hold_z(
            z_target=self.hover_hold_z
        )

        self.publish_debug_status(status)

    def compute_dt(self) -> float:
        now = (
            self.get_clock().now().nanoseconds / 1.0e9
        )
        dt = now - self.last_time
        self.last_time = now

        if dt <= 0.0 or dt > 0.5:
            dt = self.cfg.control_period
            self.controller.reset()

        return dt

    def target_loss_duration(self) -> float:
        if self.mission_state == "WP1_LANDING":
            return 0.0

        if self.last_valid_stamp <= 0.0:
            return float("inf")

        return (
            time.monotonic()
            - self.last_valid_stamp
        )

    def local_position_is_fresh(self) -> bool:
        return (
            self.local_ready
            and self.last_local_position_stamp > 0.0
            and (
                time.monotonic()
                - self.last_local_position_stamp
                <= self.cfg.local_position_timeout_s
            )
        )

    def request_mission_failsafe(
        self,
        reason: str,
    ) -> None:
        now = time.monotonic()

        if (
            now - self.last_failsafe_request_stamp
            < self.cfg.failsafe_repeat_s
        ):
            return

        self.last_failsafe_request_stamp = now

        msg = String()
        msg.data = f"FAILSAFE|{reason}"
        self.abort_pub.publish(msg)
        self.get_logger().error(
            f"Failsafe requested: {reason}"
        )

    def handle_missing_first_target(self) -> None:
        waiting_s = (
            time.monotonic()
            - self.active_state_enter_stamp
        )

        # 첫 target이 들어올 때까지 WP1 상공에서 계속 호버한다.
        # target이 없다는 이유만으로 전체 미션을 FAILSAFE로 보내지 않는다.
        self.publish_zero_velocity(
            f"WAITING_FOR_FIRST_LANDING_TARGET"
            f"|elapsed={waiting_s:.1f}"
        )

        if (
            waiting_s > self.cfg.first_target_grace_s
            and time.monotonic()
            - self.last_failsafe_request_stamp
            >= 5.0
        ):
            self.last_failsafe_request_stamp = (
                time.monotonic()
            )

            self.get_logger().warn(
                "Landing target has not been received. "
                "Continuing hover instead of entering FAILSAFE."
            )

    def handle_target_too_old(
        self,
        loss_s: float,
    ) -> None:
        self.publish_zero_velocity(
            "LANDING_TARGET_TOO_OLD_HOVER"
        )

        if loss_s > self.cfg.long_loss_s:
            self.request_mission_failsafe(
                "precision landing target lost too long"
            )

    def compute_landing_descent_speed(
        self,
        z_error: float,
    ) -> float:
        """추정 지면 1 m 위까지는 부드럽게 감속한다.

        1 m 이하에서는 이 함수의 최저값보다 더 줄이지 않는다.
        실제 제어는 TOUCHDOWN phase에서 고정 하강속도로 전환된다.
        """
        z_error = abs(float(z_error))

        if z_error <= self.cfg.touchdown_commit_height_m:
            return self.cfg.touchdown_descent_speed_ned

        if z_error >= self.cfg.landing_slow_zone_m:
            return self.cfg.landing_descent_speed_max_ned

        denominator = max(
            1.0e-6,
            self.cfg.landing_slow_zone_m
            - self.cfg.touchdown_commit_height_m,
        )
        ratio = (
            z_error - self.cfg.touchdown_commit_height_m
        ) / denominator
        ratio = float(np.clip(ratio, 0.0, 1.0))

        return float(
            self.cfg.touchdown_descent_speed_ned
            + ratio
            * (
                self.cfg.landing_descent_speed_max_ned
                - self.cfg.touchdown_descent_speed_ned
            )
        )

    def check_stable(
        self,
        pos_error: np.ndarray,
        yaw_error: float,
    ) -> bool:
        xy_error = float(
            np.linalg.norm(pos_error[:2])
        )

        stable_now = (
            self.is_active_state()
            and xy_error
            < self.cfg.align_xy_threshold_m
        )

        if stable_now:
            self.stable_count += 1
        else:
            self.stable_count = 0

        return (
            self.stable_count
            >= self.stable_required_count
        )

 
        
    def apply_mission_specific_logic(
        self,
        vel_cmd: np.ndarray,
        pos_error: np.ndarray,
        yaw_error: float,
        stable: bool,
        target_is_stale: bool = False,
        target_age_s: float = 0.0,
    ) -> np.ndarray:
        """정렬, 감속 하강, 접촉 감지 및 PX4 자동 DISARM 대기."""

        vel_cmd = np.asarray(vel_cmd, dtype=float).copy()

        if not self.is_active_state():
            return vel_cmd

        now = time.monotonic()
        xy_error = float(np.linalg.norm(pos_error[:2]))
        z_error = float(abs(pos_error[2]))

        land_status_fresh = (
            self.last_land_detected_stamp > 0.0
            and (
                now - self.last_land_detected_stamp
                <= self.cfg.land_status_timeout_s
            )
        )
        landed_confirmed = (
            land_status_fresh
            and self.vehicle_landed
        )

        # ==================================================
        # 추정 지면 1 m 이하: 위치 Z를 더 이상 믿지 않고
        # 일정한 NED +Z 속도로 실제 접촉까지 계속 하강한다.
        # ==================================================
        if self.internal_phase == "TOUCHDOWN":
            if landed_confirmed:
                self.internal_phase = "DISARMING"
                self.controller.reset()
                vel_cmd[:] = 0.0

                self.get_logger().info(
                    "PX4 landed=True confirmed. "
                    "Waiting for PX4 auto-disarm."
                )
                self.publish_status(
                    "VERTIPORT_LANDED_WAITING_AUTO_DISARM"
                )
                return vel_cmd

            vel_cmd[0] = 0.0
            vel_cmd[1] = 0.0
            vel_cmd[2] = self.cfg.touchdown_descent_speed_ned

            self.publish_debug_status(
                "VERTIPORT_TOUCHDOWN_CONSTANT_DESCENT",
                pos_error,
                yaw_error,
                vel_cmd,
            )
            return vel_cmd

        # ==================================================
        # 실제 접촉 후에는 강제 DISARM을 보내지 않는다.
        # PX4 COM_DISARM_LAND 자동 DISARM을 기다린다.
        # ==================================================
        if self.internal_phase == "DISARMING":
            vel_cmd[:] = 0.0

            if (
                self.arming_state
                == VehicleStatus.ARMING_STATE_DISARMED
            ):
                self.internal_phase = "LANDING_COMPLETE"

                if not self.disarm_complete_logged:
                    self.disarm_complete_logged = True
                    self.get_logger().info(
                        "PX4 auto-disarm confirmed. "
                        "Landing complete."
                    )

                self.publish_status(
                    "VERTIPORT_LANDING_COMPLETE"
                )
                self.publish_debug_status(
                    "VERTIPORT_LANDING_COMPLETE",
                    pos_error,
                    yaw_error,
                    vel_cmd,
                )
                return vel_cmd

            self.publish_status(
                "VERTIPORT_LANDED_WAITING_AUTO_DISARM"
            )
            self.publish_debug_status(
                "VERTIPORT_LANDED_WAITING_AUTO_DISARM",
                pos_error,
                yaw_error,
                vel_cmd,
            )
            return vel_cmd

        if self.internal_phase == "LANDING_COMPLETE":
            vel_cmd[:] = 0.0
            self.publish_status(
                "VERTIPORT_LANDING_COMPLETE"
            )
            return vel_cmd

        # 예상보다 일찍 PX4가 접촉을 확인해도 바로 자동 DISARM 대기로 전환한다.
        if (
            landed_confirmed
            and self.internal_phase in ("ALIGN", "DESCEND")
        ):
            self.internal_phase = "DISARMING"
            self.controller.reset()
            vel_cmd[:] = 0.0
            self.publish_status(
                "VERTIPORT_LANDED_WAITING_AUTO_DISARM"
            )
            return vel_cmd

        if target_is_stale:
            vel_cmd[0] *= self.cfg.stale_target_xy_speed_scale
            vel_cmd[1] *= self.cfg.stale_target_xy_speed_scale

        # ==================================================
        # YOLO/좌표 target과 XY 정렬
        # ==================================================
        if self.internal_phase in ("IDLE", "ALIGN"):
            self.internal_phase = "ALIGN"

            if stable:
                if (
                    target_is_stale
                    and target_age_s
                    > self.cfg.stale_target_descent_s
                ):
                    vel_cmd[2] = 0.0
                    self.publish_debug_status(
                        "VERTIPORT_STALE_TARGET_"
                        "ALIGNED_WAITING_REACQUIRE",
                        pos_error,
                        yaw_error,
                        vel_cmd,
                    )
                    return vel_cmd

                self.internal_phase = "DESCEND"
                self.stable_count = 0
                self.publish_debug_status(
                    "VERTIPORT_ALIGN_COMPLETE_DESCEND_START",
                    pos_error,
                    yaw_error,
                    vel_cmd,
                )
            else:
                status = (
                    "VERTIPORT_ALIGNING_STALE_TARGET"
                    if target_is_stale
                    else "VERTIPORT_ALIGNING"
                )
                self.publish_debug_status(
                    status,
                    pos_error,
                    yaw_error,
                    vel_cmd,
                )

            vel_cmd[2] = 0.0
            return vel_cmd

        # ==================================================
        # Target을 따라 하강
        # ==================================================
        if self.internal_phase == "DESCEND":
            if xy_error > self.cfg.landing_xy_threshold_m:
                vel_cmd[2] = 0.0
                self.internal_phase = "ALIGN"
                self.stable_count = 0
                self.publish_debug_status(
                    "VERTIPORT_XY_ERROR_TOO_LARGE_REALIGN",
                    pos_error,
                    yaw_error,
                    vel_cmd,
                )
                return vel_cmd

            # 1 m 이하 진입을 한 번 확인하면 TOUCHDOWN을 래치한다.
            # 이후 GNSS/EKF Z가 흔들려도 다시 위치 제어로 돌아가지 않는다.
            if z_error <= self.cfg.touchdown_commit_height_m:
                self.internal_phase = "TOUCHDOWN"
                self.controller.reset()
                vel_cmd[0] = 0.0
                vel_cmd[1] = 0.0
                vel_cmd[2] = self.cfg.touchdown_descent_speed_ned

                self.get_logger().warn(
                    "Touchdown constant-descent phase entered: "
                    f"estimated_z_error={z_error:.3f}, "
                    f"descent_speed="
                    f"{self.cfg.touchdown_descent_speed_ned:.3f}"
                )
                self.publish_debug_status(
                    "VERTIPORT_TOUCHDOWN_CONSTANT_DESCENT",
                    pos_error,
                    yaw_error,
                    vel_cmd,
                )
                return vel_cmd

            dynamic_descent_speed = (
                self.compute_landing_descent_speed(z_error)
            )

            if (
                target_is_stale
                and target_age_s
                > self.cfg.stale_target_descent_s
            ):
                vel_cmd[2] = 0.0
                self.publish_debug_status(
                    "VERTIPORT_STALE_TARGET_HOLD_NO_DESCENT",
                    pos_error,
                    yaw_error,
                    vel_cmd,
                )
                return vel_cmd

            if target_is_stale:
                dynamic_descent_speed *= (
                    self.cfg.stale_target_descent_scale
                )

            # PD 출력이 너무 작아도 하강이 멈추지 않도록 최저속도를 둔다.
            minimum_speed = min(
                self.cfg.touchdown_descent_speed_ned,
                dynamic_descent_speed,
            )
            requested_speed = max(
                float(vel_cmd[2]),
                minimum_speed,
            )
            vel_cmd[2] = float(
                np.clip(
                    requested_speed,
                    0.0,
                    dynamic_descent_speed,
                )
            )

            status = (
                "VERTIPORT_DESCENDING_STALE_TARGET_"
                if target_is_stale
                else "VERTIPORT_DESCENDING_"
            )
            self.publish_debug_status(
                f"{status}SPEED_{dynamic_descent_speed:.2f}",
                pos_error,
                yaw_error,
                vel_cmd,
            )
            return vel_cmd

        vel_cmd[:] = 0.0
        return vel_cmd

    def control_loop(self) -> None:
        dt = self.compute_dt()


        if not self.is_active_state():
            self.controller.reset()
            self.stable_count = 0
            self.internal_phase = "IDLE"
            return

        if self.mission_state == "WP1_LANDING":
            handoff_elapsed = (
                time.monotonic()
                - self.active_state_enter_stamp
            )

            if (
                handoff_elapsed
                < self.cfg.px4_land_handoff_delay_s
            ):
                self.publish_status(
                    "WP1_PX4_LAND_HANDOFF_WAIT"
                )
                return

            self.handle_wp1_px4_land()
            return

        if self.internal_phase in (
            "TOUCHDOWN",
            "DISARMING",
            "LANDING_COMPLETE",
        ):
            zero_error = np.zeros(3, dtype=float)
            zero_command = np.zeros(3, dtype=float)

            vel_cmd = self.apply_mission_specific_logic(
                zero_command,
                zero_error,
                0.0,
                stable=True,
                target_is_stale=True,
                target_age_s=0.0,
            )

            self.publish_velocity_setpoint(
                vel_cmd,
                math.nan,
                0.0,
            )
            return

        if not self.local_position_is_fresh():
            self.publish_zero_velocity(
                "LOCAL_POSITION_STALE_HOVER"
            )
            self.request_mission_failsafe(
                "vehicle local position is stale"
            )
            return

        if self.filtered_target_ned is None:
            self.handle_missing_first_target()
            return

        loss_s = self.target_loss_duration()

        max_target_reuse_s = (
            self.cfg.stale_target_hold_s
        )

        if self.internal_phase == "DESCEND":
            max_target_reuse_s = max(
                max_target_reuse_s,
                self.cfg.landing_commit_max_loss_s,
            )

        if loss_s > max_target_reuse_s:
            self.handle_target_too_old(
                loss_s
            )
            return

        target_is_stale = (
            loss_s > self.cfg.short_loss_s
            or not self.target_valid_msg
        )

        target_pos = (
            self.filtered_target_ned.copy()
        )

        self.hover_hold_z = None
        self.hover_hold_key = None

        pos_error = target_pos - self.current_pos

        # yaw는 제어하지 않는다.
        yaw_error = 0.0

        stable = self.check_stable(
            pos_error,
            yaw_error,
        )

        vel_cmd, _ = self.controller.compute(
            pos_error,
            self.current_vel,
            yaw_error,
            dt,
        )

        vel_cmd = self.apply_mission_specific_logic(
            vel_cmd,
            pos_error,
            yaw_error,
            stable,
            target_is_stale=target_is_stale,
            target_age_s=loss_s,
        )

        self.publish_velocity_setpoint(
            vel_cmd,
            math.nan,
            0.0,
        )

    def request_px4_land(
        self,
        force: bool = False,
    ) -> None:
        now = time.monotonic()

        if (
            not force
            and now - self.last_px4_land_request_stamp
            < self.cfg.px4_land_retry_s
        ):
            return

        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_LAND
        )

        self.last_px4_land_request_stamp = now

    def handle_wp1_px4_land(self) -> None:
        now = time.monotonic()

        land_status_fresh = (
            self.last_land_detected_stamp > 0.0
            and (
                now - self.last_land_detected_stamp
                <= self.cfg.land_status_timeout_s
            )
        )

        landed_confirmed = (
            land_status_fresh
            and self.vehicle_landed
        )

        # PX4 자동 DISARM이 완료된 경우
        if (
            self.arming_state
            == VehicleStatus.ARMING_STATE_DISARMED
        ):
            self.internal_phase = (
                "LANDING_COMPLETE"
            )

            self.publish_status(
                "VERTIPORT_LANDING_COMPLETE"
            )
            return

        # 최신 land detector 메시지에서만 landed를 인정한다.
        if landed_confirmed:
            self.internal_phase = "DISARMING"

            self.publish_status(
                "WP1_LANDED_WAITING_AUTO_DISARM"
            )
            return

        # 아직 착륙이 확인되지 않았으면 NAV_LAND를 유지한다.
        self.internal_phase = "PX4_LAND"

        self.request_px4_land()

        self.publish_status(
            "WP1_PX4_LAND_ACTIVE"
        )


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
    


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PX4PrecisionMissionNode()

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
