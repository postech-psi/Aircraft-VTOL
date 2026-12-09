from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np
import rclpy
from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import Float32MultiArray, String


def body_xy_to_ned(
    forward: float,
    right: float,
    yaw: float,
) -> tuple[float, float]:
    """Heading-frame [Forward,Right] -> PX4 Local-NED [North,East].

    This does NOT mean the mission is geographic.
    It is only the final coordinate conversion required by PX4's
    TrajectorySetpoint velocity interface.
    """
    c = math.cos(yaw)
    s = math.sin(yaw)

    north = c * forward - s * right
    east = s * forward + c * right
    return north, east


def ned_xy_to_body(
    north: float,
    east: float,
    yaw: float,
) -> tuple[float, float]:
    """PX4 Local-NED horizontal velocity -> heading-frame F/R."""
    c = math.cos(yaw)
    s = math.sin(yaw)

    forward = c * north + s * east
    right = -s * north + c * east
    return forward, right


class CVFRDLandingTracker(Node):
    """Precision landing controller using target position in Body FRD.

    Input:
      /target/body = [Forward, Right, Down, valid]

    Control logic:
      1. Center marker in body Forward/Right.
      2. Descend while keeping F/R near zero.
      3. At about 1 m with good alignment, publish
         VERTIPORT_PX4_LAND_READY.
      4. q_cv_landing_test releases Offboard and requests PX4 NAV_LAND.

    The vision target is NEVER converted to absolute North/East.

    PX4 velocity setpoints themselves must be Local NED, so only the desired
    horizontal body velocity command is rotated into N/E at the final output.
    """

    def __init__(self) -> None:
        super().__init__("q_cv_frd_tracking")

        # Control frequency / freshness.
        self.declare_parameter("control_period_s", 0.05)
        self.declare_parameter("local_position_timeout_s", 0.5)
        self.declare_parameter("target_timeout_s", 1.0)
        self.declare_parameter("first_target_grace_s", 5.0)
        self.declare_parameter("long_target_loss_s", 5.0)

        # XY body-frame controller.
        self.declare_parameter("kp_xy", 0.45)
        self.declare_parameter("kd_xy", 0.16)
        self.declare_parameter("max_xy_speed_mps", 0.60)
        self.declare_parameter("max_xy_accel_mps2", 0.60)
        self.declare_parameter("body_deadband_m", 0.04)

        # Alignment / descent.
        self.declare_parameter("align_xy_threshold_m", 0.15)
        self.declare_parameter("realign_xy_threshold_m", 0.30)
        self.declare_parameter("stable_time_s", 1.0)

        self.declare_parameter("descent_speed_max_mps", 0.25)
        self.declare_parameter("descent_speed_min_mps", 0.05)
        self.declare_parameter("descent_slow_zone_m", 1.50)

        # Final PX4-land handoff.
        self.declare_parameter("px4_land_handoff_height_m", 1.0)
        self.declare_parameter("px4_land_handoff_xy_error_m", 0.65)

        # Target filtering.
        self.declare_parameter("filter_alpha", 0.35)
        self.declare_parameter("outlier_gate_m", 1.5)

        self.control_period = float(
            self.get_parameter("control_period_s").value
        )
        self.local_timeout = float(
            self.get_parameter("local_position_timeout_s").value
        )
        self.target_timeout = float(
            self.get_parameter("target_timeout_s").value
        )
        self.first_target_grace = float(
            self.get_parameter("first_target_grace_s").value
        )
        self.long_target_loss = float(
            self.get_parameter("long_target_loss_s").value
        )

        self.kp_xy = float(self.get_parameter("kp_xy").value)
        self.kd_xy = float(self.get_parameter("kd_xy").value)
        self.max_xy_speed = float(
            self.get_parameter("max_xy_speed_mps").value
        )
        self.max_xy_accel = float(
            self.get_parameter("max_xy_accel_mps2").value
        )
        self.body_deadband = float(
            self.get_parameter("body_deadband_m").value
        )

        self.align_xy_threshold = float(
            self.get_parameter("align_xy_threshold_m").value
        )
        self.realign_xy_threshold = float(
            self.get_parameter("realign_xy_threshold_m").value
        )
        self.stable_time = float(
            self.get_parameter("stable_time_s").value
        )

        self.descent_speed_max = float(
            self.get_parameter("descent_speed_max_mps").value
        )
        self.descent_speed_min = float(
            self.get_parameter("descent_speed_min_mps").value
        )
        self.descent_slow_zone = float(
            self.get_parameter("descent_slow_zone_m").value
        )

        self.handoff_height = float(
            self.get_parameter("px4_land_handoff_height_m").value
        )
        self.handoff_xy = float(
            self.get_parameter("px4_land_handoff_xy_error_m").value
        )

        self.filter_alpha = float(
            self.get_parameter("filter_alpha").value
        )
        self.outlier_gate = float(
            self.get_parameter("outlier_gate_m").value
        )

        # Vehicle state (PX4 Local NED is used only for output interface).
        self.current_pos = np.zeros(3, dtype=float)
        self.current_vel_ned = np.zeros(3, dtype=float)
        self.current_yaw = 0.0
        self.local_ready = False
        self.last_local_time = 0.0

        # Vision target in Body FRD.
        self.raw_target_body: Optional[np.ndarray] = None
        self.filtered_target_body: Optional[np.ndarray] = None
        self.last_target_time = 0.0
        self.target_valid = False

        self.mission_state = "INACTIVE"
        self.phase = "IDLE"
        self.active_start_time = time.monotonic()
        self.align_stable_since: Optional[float] = None
        self.last_abort_time = 0.0

        self.last_velocity_ned = np.zeros(3, dtype=float)
        self.last_loop_time = time.monotonic()

        qos_pub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_px4 = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.local_callback,
            qos_px4,
        )
        self.create_subscription(
            Float32MultiArray,
            "/target/body",
            self.target_callback,
            10,
        )
        self.create_subscription(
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

        self.create_timer(
            self.control_period,
            self.control_loop,
        )

        self.get_logger().info(
            "FRD CV landing tracker started. "
            "Input /target/body=[F,R,D,valid]."
        )

    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def request_failsafe(self, reason: str) -> None:
        now = time.monotonic()
        if now - self.last_abort_time < 1.0:
            return

        self.last_abort_time = now
        msg = String()
        msg.data = f"FAILSAFE|{reason}"
        self.abort_pub.publish(msg)
        self.get_logger().error(
            f"FRD tracker failsafe requested: {reason}"
        )

    def local_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        pos = np.array([msg.x, msg.y, msg.z], dtype=float)
        vel = np.array([msg.vx, msg.vy, msg.vz], dtype=float)

        if np.all(np.isfinite(pos)):
            self.current_pos = pos
            self.local_ready = True
            self.last_local_time = time.monotonic()

        if np.all(np.isfinite(vel)):
            self.current_vel_ned = vel

        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def target_callback(
        self,
        msg: Float32MultiArray,
    ) -> None:
        data = list(msg.data)

        if len(data) < 3:
            self.target_valid = False
            return

        valid = (
            bool(float(data[3]) > 0.5)
            if len(data) >= 4
            else True
        )

        raw = np.array(
            [data[0], data[1], data[2]],
            dtype=float,
        )

        if (
            not valid
            or not np.all(np.isfinite(raw))
            or raw[2] <= 0.05
        ):
            self.target_valid = False
            return

        # Reject a single implausibly large jump.
        if self.filtered_target_body is not None:
            jump = float(
                np.linalg.norm(
                    raw - self.filtered_target_body
                )
            )
            if jump > self.outlier_gate:
                self.publish_status(
                    f"FRD_TARGET_OUTLIER|jump={jump:.2f}"
                )
                return

        self.raw_target_body = raw

        if self.filtered_target_body is None:
            self.filtered_target_body = raw.copy()
        else:
            a = self.filter_alpha
            self.filtered_target_body = (
                a * raw
                + (1.0 - a) * self.filtered_target_body
            )

        self.target_valid = True
        self.last_target_time = time.monotonic()

    def mission_callback(self, msg: String) -> None:
        new_state = msg.data.strip()

        if new_state == self.mission_state:
            return

        self.get_logger().info(
            f"Mission state: {self.mission_state} -> {new_state}"
        )
        self.mission_state = new_state

        self.filtered_target_body = None
        self.raw_target_body = None
        self.target_valid = False
        self.last_target_time = 0.0
        self.align_stable_since = None
        self.last_velocity_ned[:] = 0.0

        if new_state == "VERTIPORT_LANDING":
            self.phase = "ALIGN"
            self.active_start_time = time.monotonic()
        else:
            self.phase = "IDLE"

    def local_fresh(self) -> bool:
        return (
            self.local_ready
            and self.last_local_time > 0.0
            and time.monotonic() - self.last_local_time
            <= self.local_timeout
        )

    def target_age(self) -> float:
        if self.last_target_time <= 0.0:
            return math.inf
        return time.monotonic() - self.last_target_time

    def publish_velocity_setpoint(
        self,
        velocity_ned: np.ndarray,
    ) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [
            math.nan,
            math.nan,
            math.nan,
        ]
        msg.velocity = [
            float(velocity_ned[0]),
            float(velocity_ned[1]),
            float(velocity_ned[2]),
        ]
        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan,
        ]
        # Hold current heading. CV only translates over the marker.
        msg.yaw = float(self.current_yaw)
        msg.yawspeed = 0.0
        self.traj_pub.publish(msg)

    def limit_and_slew(
        self,
        velocity_ned: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        v = np.asarray(velocity_ned, dtype=float).copy()

        xy = float(np.linalg.norm(v[:2]))
        if xy > self.max_xy_speed and xy > 1.0e-6:
            v[:2] *= self.max_xy_speed / xy

        max_delta_xy = self.max_xy_accel * max(dt, 1.0e-3)
        delta_xy = np.clip(
            v[:2] - self.last_velocity_ned[:2],
            -max_delta_xy,
            max_delta_xy,
        )
        v[:2] = self.last_velocity_ned[:2] + delta_xy

        self.last_velocity_ned = v.copy()
        return v

    def body_xy_command(
        self,
        target_body: np.ndarray,
    ) -> tuple[float, float]:
        forward_error = float(target_body[0])
        right_error = float(target_body[1])

        if abs(forward_error) < self.body_deadband:
            forward_error = 0.0
        if abs(right_error) < self.body_deadband:
            right_error = 0.0

        vel_forward, vel_right = ned_xy_to_body(
            float(self.current_vel_ned[0]),
            float(self.current_vel_ned[1]),
            self.current_yaw,
        )

        cmd_forward = (
            self.kp_xy * forward_error
            - self.kd_xy * vel_forward
        )
        cmd_right = (
            self.kp_xy * right_error
            - self.kd_xy * vel_right
        )

        return cmd_forward, cmd_right

    def descent_speed(self, down_distance: float) -> float:
        # Positive NED velocity means descending.
        distance_above_handoff = max(
            0.0,
            down_distance - self.handoff_height,
        )

        if distance_above_handoff >= self.descent_slow_zone:
            return self.descent_speed_max

        ratio = (
            distance_above_handoff
            / max(self.descent_slow_zone, 1.0e-6)
        )
        speed = (
            self.descent_speed_min
            + ratio
            * (
                self.descent_speed_max
                - self.descent_speed_min
            )
        )
        return float(
            np.clip(
                speed,
                self.descent_speed_min,
                self.descent_speed_max,
            )
        )

    def control_loop(self) -> None:
        if self.mission_state != "VERTIPORT_LANDING":
            return

        now = time.monotonic()
        dt = float(
            np.clip(
                now - self.last_loop_time,
                0.001,
                0.25,
            )
        )
        self.last_loop_time = now

        if not self.local_fresh():
            self.publish_status("FRD_LOCAL_POSITION_STALE")
            self.request_failsafe("FRD tracker local position stale")
            return

        age = self.target_age()

        if self.filtered_target_body is None:
            waited = now - self.active_start_time
            self.publish_velocity_setpoint(
                np.zeros(3, dtype=float)
            )
            self.publish_status(
                f"FRD_WAIT_TARGET|elapsed={waited:.2f}"
            )

            if waited > self.first_target_grace:
                self.request_failsafe(
                    "first FRD landing target not received"
                )
            return

        if (
            not self.target_valid
            or age > self.target_timeout
        ):
            self.publish_velocity_setpoint(
                np.zeros(3, dtype=float)
            )
            self.publish_status(
                f"FRD_TARGET_STALE|age={age:.2f}"
            )

            if age > self.long_target_loss:
                self.request_failsafe(
                    "FRD landing target lost"
                )
            return

        target = self.filtered_target_body.copy()
        forward = float(target[0])
        right = float(target[1])
        down = float(target[2])
        xy_error = math.hypot(forward, right)

        cmd_forward, cmd_right = self.body_xy_command(target)

        # Body-relative horizontal correction -> PX4 Local-NED output.
        cmd_north, cmd_east = body_xy_to_ned(
            cmd_forward,
            cmd_right,
            self.current_yaw,
        )

        if self.phase == "ALIGN":
            cmd_down = 0.0

            if xy_error <= self.align_xy_threshold:
                if self.align_stable_since is None:
                    self.align_stable_since = now
                elif (
                    now - self.align_stable_since
                    >= self.stable_time
                ):
                    self.phase = "DESCEND"
                    self.align_stable_since = None
                    self.get_logger().info(
                        "FRD marker centered; starting descent."
                    )
            else:
                self.align_stable_since = None

        elif self.phase == "DESCEND":
            if xy_error > self.realign_xy_threshold:
                self.phase = "ALIGN"
                self.align_stable_since = None
                cmd_down = 0.0
                self.get_logger().warn(
                    "FRD XY error grew; returning to ALIGN."
                )
            else:
                handoff_ready = (
                    0.0 < down <= self.handoff_height
                    and xy_error <= self.handoff_xy
                )

                if handoff_ready:
                    self.phase = "PX4_LAND_READY"
                    cmd_down = 0.0
                else:
                    cmd_down = self.descent_speed(down)

        elif self.phase == "PX4_LAND_READY":
            cmd_down = 0.0

        else:
            self.phase = "ALIGN"
            cmd_down = 0.0

        velocity_ned = self.limit_and_slew(
            np.array(
                [cmd_north, cmd_east, cmd_down],
                dtype=float,
            ),
            dt,
        )

        if self.phase == "PX4_LAND_READY":
            velocity_ned[2] = 0.0
            self.publish_velocity_setpoint(velocity_ned)
            self.publish_status(
                "VERTIPORT_PX4_LAND_READY|"
                f"F={forward:.3f}|R={right:.3f}|"
                f"D={down:.3f}|xy={xy_error:.3f}"
            )
            return

        self.publish_velocity_setpoint(velocity_ned)
        self.publish_status(
            "FRD_TRACKING|"
            f"phase={self.phase}|"
            f"F={forward:.3f}|R={right:.3f}|"
            f"D={down:.3f}|xy={xy_error:.3f}|"
            f"vFR=({cmd_forward:.3f},{cmd_right:.3f})|"
            f"vNED=({velocity_ned[0]:.3f},"
            f"{velocity_ned[1]:.3f},"
            f"{velocity_ned[2]:.3f})"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CVFRDLandingTracker()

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
