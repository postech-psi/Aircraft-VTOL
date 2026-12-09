"""Safe setpoint multiplexer for the quadrotor mission.

Only this node publishes PX4 OffboardControlMode and TrajectorySetpoint inputs.
It switches between the path generator, precision tracker and a local-position
hold setpoint.  A newly selected source must publish a fresh setpoint after the
switch before it is allowed to control the vehicle.
"""

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np
import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String


def _contains_finite(values) -> bool:
    return any(math.isfinite(float(value)) for value in values)


def _contains_infinity(values) -> bool:
    return any(math.isinf(float(value)) for value in values)


class SetpointMux(Node):
    VALID_SOURCES = {
        "GENERATOR",
        "VERTIPORT",
        "WP2_STOP",
        "WP3_TEST",
        "HOLD",
        "WP2_TEST",
        "PX4_LAND",
        "SAFETY",
        "SYSTEM",
        "TWO_YOLO",
        "ONE_YOLO",
    }

    def __init__(self) -> None:
        super().__init__("q_setpoint_mux")

        self.mission_state = "INACTIVE"
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

        self.declare_parameter("setpoint_timeout_s", 0.5)
        self.declare_parameter("source_switch_hold_s", 0.10)
        self.declare_parameter("local_position_timeout_s", 0.5)

        self.setpoint_timeout_s = float(self.get_parameter("setpoint_timeout_s").value)
        self.source_switch_hold_s = float(self.get_parameter("source_switch_hold_s").value)
        self.local_position_timeout_s = float(
            self.get_parameter("local_position_timeout_s").value
        )
        if self.setpoint_timeout_s <= 0.0 or self.local_position_timeout_s <= 0.0:
            raise ValueError("timeout parameters must be positive")
        if self.source_switch_hold_s < 0.0:
            raise ValueError("source_switch_hold_s must be non-negative")

        self.source = "HOLD"
        self.source_change_time = time.monotonic()

        self.generator_sp: Optional[TrajectorySetpoint] = None
        self.vertiport_sp: Optional[TrajectorySetpoint] = None
        self.system_sp: Optional[TrajectorySetpoint] = None
        self.wp2_stop_sp: Optional[TrajectorySetpoint] = None
        self.wp3_test_sp: Optional[TrajectorySetpoint] = None
        self.wp2_test_sp: Optional[
            TrajectorySetpoint
        ] = None
        self.two_yolo_sp: Optional[TrajectorySetpoint] = None
        self.one_yolo_sp: Optional[TrajectorySetpoint] = None

        self.last_wp2_test_sp_time = 0.0
        self.last_two_yolo_sp_time = 0.0
        self.last_one_yolo_sp_time = 0.0

        self.last_wp2_stop_sp_time = 0.0
        self.last_wp3_test_sp_time = 0.0
        self.last_generator_sp_time = 0.0
        self.last_vertiport_sp_time = 0.0
        self.last_system_sp_time = 0.0

        self.current_pos = np.zeros(3, dtype=float)
        self.current_yaw = 0.0
        self.last_local_position_time = 0.0

        qos_pub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_px4_sub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_tracking = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(String, "/setpoint_mux/source", self.source_callback, 10)
        self.create_subscription(
            TrajectorySetpoint,
            "/generator_tracking/trajectory_setpoint",
            self.generator_sp_callback,
            qos_tracking,
        )
        self.create_subscription(
            TrajectorySetpoint,
            "/vertiport_tracking/trajectory_setpoint",
            self.vertiport_sp_callback,
            qos_tracking,
        )
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.local_position_callback,
            qos_px4_sub,
        )
        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self.vehicle_status_callback,
            qos_px4_sub,
        )

        self.create_subscription(
            TrajectorySetpoint,
            "/system_identification/trajectory_setpoint",
            self.system_sp_callback,
            qos_px4_sub,
        )

        self.create_subscription(
            String,
            "/mission/state",
            self.mission_state_callback,
            10,
        )

        self.create_subscription(
            TrajectorySetpoint,
            "/wp2_stop/trajectory_setpoint",
            self.wp2_stop_sp_callback,
            qos_tracking,
        )

        self.create_subscription(
            TrajectorySetpoint,
            "/wp3_test/trajectory_setpoint",
            self.wp3_test_sp_callback,
            qos_tracking,
        )
        self.create_subscription(
            TrajectorySetpoint,
            "/wp2_test/trajectory_setpoint",
            self.wp2_test_sp_callback,
            qos_tracking,
        )
        self.create_subscription(
            TrajectorySetpoint,
            "/two_yolo_test/trajectory_setpoint",
            self.two_yolo_sp_callback,
            qos_tracking,
        )
        self.create_subscription(
            TrajectorySetpoint,
            "/one_yolo/trajectory_setpoint",
            self.one_yolo_sp_callback,
            qos_tracking,
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", qos_pub
        )
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos_pub
        )
        self.status_pub = self.create_publisher(String, "/setpoint_mux/status", 10)

        self.emergency_sp = None
        self.emergency_sp_time = -math.inf
        self.create_subscription(TrajectorySetpoint, '/safety/trajectory_setpoint',
                                 self.emergency_sp_callback, qos_px4_sub)
        self.emergency_descent_time = -math.inf
        self.create_subscription(String, '/safety_monitor/status', self.emergency_status_callback, 10)
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Setpoint Mux started; it is the only PX4 setpoint publisher.")

    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def source_callback(self, msg: String) -> None:
        source = msg.data.strip().upper()
        if source not in self.VALID_SOURCES:
            self.get_logger().warn(f"Unknown mux source: {source}")
            return
        if source == self.source:
            return

        self.get_logger().info(f"Mux source changed: {self.source} -> {source}")
        self.source = source
        self.source_change_time = time.monotonic()

    def one_yolo_sp_callback(self, msg: TrajectorySetpoint) -> None:
        self.one_yolo_sp = msg
        self.last_one_yolo_sp_time = time.monotonic()

    def generator_sp_callback(self, msg: TrajectorySetpoint) -> None:
        self.generator_sp = msg
        self.last_generator_sp_time = time.monotonic()

    def vertiport_sp_callback(self, msg: TrajectorySetpoint) -> None:
        self.vertiport_sp = msg
        self.last_vertiport_sp_time = time.monotonic()

    def system_sp_callback(
        self,
        msg: TrajectorySetpoint,
    ) -> None:
        self.system_sp = msg
        self.last_system_sp_time = time.monotonic()

    def wp2_stop_sp_callback(
        self,
        msg: TrajectorySetpoint,
    ) -> None:
        self.wp2_stop_sp = msg
        self.last_wp2_stop_sp_time = time.monotonic()

    def wp2_test_sp_callback(
        self,
        msg: TrajectorySetpoint,
    ) -> None:
        self.wp2_test_sp = msg
        self.last_wp2_test_sp_time = (
            time.monotonic()
        )


    def two_yolo_sp_callback(self, msg: TrajectorySetpoint) -> None:
        self.two_yolo_sp = msg
        self.last_two_yolo_sp_time = time.monotonic()

    def wp3_test_sp_callback(
        self,
        msg: TrajectorySetpoint,
    ) -> None:
        self.wp3_test_sp = msg
        self.last_wp3_test_sp_time = time.monotonic()

    def local_position_callback(self, msg: VehicleLocalPosition) -> None:
        position = np.array([msg.x, msg.y, msg.z], dtype=float)
        if np.all(np.isfinite(position)):
            self.current_pos = position
            self.last_local_position_time = time.monotonic()
        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
        self.nav_state = int(msg.nav_state)


    def mission_state_callback(
        self,
        msg: String,
    ) -> None:
        self.mission_state = msg.data.strip().upper()

    def _local_position_is_fresh(self) -> bool:
        return (
            self.last_local_position_time > 0.0
            and time.monotonic() - self.last_local_position_time
            <= self.local_position_timeout_s
        )

    def make_hold_setpoint(self) -> Optional[TrajectorySetpoint]:
        if not self._local_position_is_fresh():
            return None

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(v) for v in self.current_pos]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self.current_yaw)
        msg.yawspeed = math.nan
        return msg

    def _setpoint_is_valid(self, sp: TrajectorySetpoint) -> bool:
        if (
            _contains_infinity(sp.position)
            or _contains_infinity(sp.velocity)
            or _contains_infinity(sp.acceleration)
        ):
            return False
        return (
            _contains_finite(sp.position)
            or _contains_finite(sp.velocity)
            or _contains_finite(sp.acceleration)
        )

    def _source_setpoint_ready(
        self,
        sp: Optional[TrajectorySetpoint],
        stamp: float,
    ) -> bool:
        now = time.monotonic()
        return (
            sp is not None
            and stamp >= self.source_change_time
            and now - stamp <= self.setpoint_timeout_s
            and now - self.source_change_time >= self.source_switch_hold_s
            and self._setpoint_is_valid(sp)
        )

    def select_setpoint(self) -> tuple[Optional[TrajectorySetpoint], str]:
        if self.source == "ONE_YOLO":
            if not self._source_setpoint_ready(
                self.one_yolo_sp, self.last_one_yolo_sp_time
            ):
                return self.make_hold_setpoint(), "ONE_YOLO_WAIT_FRESH_HOLD"
            return self.one_yolo_sp, "ONE_YOLO_SELECTED"

        if self.source == "GENERATOR":
            if not self._source_setpoint_ready(
                self.generator_sp, self.last_generator_sp_time
            ):
                return self.make_hold_setpoint(), "GENERATOR_WAIT_FRESH_HOLD"
            return self.generator_sp, "GENERATOR_SELECTED"

        if self.source == "VERTIPORT":
            if not self._source_setpoint_ready(
                self.vertiport_sp, self.last_vertiport_sp_time
            ):
                return self.make_hold_setpoint(), "VERTIPORT_WAIT_FRESH_HOLD"
            return self.vertiport_sp, "VERTIPORT_SELECTED"

        if self.source == "SYSTEM":

            if not self._source_setpoint_ready(
                self.system_sp,
                self.last_system_sp_time,
            ):
                return (
                    self.make_hold_setpoint(),
                    "SYSTEM_WAIT_FRESH_HOLD",
                )

            return (
                self.system_sp,
                "SYSTEM_SELECTED",
            )

        if self.source == "WP2_TEST":
            if not self._source_setpoint_ready(
                self.wp2_test_sp,
                self.last_wp2_test_sp_time,
            ):
                return (
                    self.make_hold_setpoint(),
                    "WP2_TEST_WAIT_FRESH_HOLD",
                )

            return (
                self.wp2_test_sp,
                "WP2_TEST_SELECTED",
            )

        if self.source == "TWO_YOLO":
            if not self._source_setpoint_ready(
                self.two_yolo_sp, self.last_two_yolo_sp_time
            ):
                return self.make_hold_setpoint(), "TWO_YOLO_WAIT_FRESH_HOLD"
            return self.two_yolo_sp, "TWO_YOLO_SELECTED"

        if self.source == "WP2_STOP":
            if not self._source_setpoint_ready(
                self.wp2_stop_sp,
                self.last_wp2_stop_sp_time,
            ):
                return (
                    self.make_hold_setpoint(),
                    "WP2_STOP_WAIT_FRESH_HOLD",
                )

            return (
                self.wp2_stop_sp,
                "WP2_STOP_SELECTED",
            )


        if self.source == "WP3_TEST":
            if not self._source_setpoint_ready(
                self.wp3_test_sp,
                self.last_wp3_test_sp_time,
            ):
                return (
                    self.make_hold_setpoint(),
                    "WP3_TEST_WAIT_FRESH_HOLD",
                )

            return (
                self.wp3_test_sp,
                "WP3_TEST_SELECTED",
            )

        return self.make_hold_setpoint(), "HOLD_SELECTED"

    def infer_offboard_mode(
        self, sp: TrajectorySetpoint
    ) -> tuple[bool, bool, bool]:
        # Position has priority.  Finite velocity values may still be used by PX4
        # as feed-forward while position control remains active.
        if _contains_finite(sp.position):
            return True, False, False
        if _contains_finite(sp.velocity):
            return False, True, False
        if _contains_finite(sp.acceleration):
            return False, False, True
        return True, False, False

    def publish_offboard_mode(self, sp: TrajectorySetpoint) -> None:
        use_position, use_velocity, use_acceleration = self.infer_offboard_mode(sp)
        msg = OffboardControlMode()
        msg.timestamp = self.now_us()
        msg.position = use_position
        msg.velocity = use_velocity
        msg.acceleration = use_acceleration
        msg.attitude = False
        msg.body_rate = False
        if hasattr(msg, "thrust_and_torque"):
            msg.thrust_and_torque = False
        if hasattr(msg, "direct_actuator"):
            msg.direct_actuator = False
        self.offboard_pub.publish(msg)

    def copy_setpoint(
        self,
        src: TrajectorySetpoint,
    ) -> TrajectorySetpoint:
        """TrajectorySetpoint를 PX4 메시지 형식에 맞게 복사한다."""

        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()

        msg.position = [
            float(src.position[0]),
            float(src.position[1]),
            float(src.position[2]),
        ]

        msg.velocity = [
            float(src.velocity[0]),
            float(src.velocity[1]),
            float(src.velocity[2]),
        ]

        msg.acceleration = [
            float(src.acceleration[0]),
            float(src.acceleration[1]),
            float(src.acceleration[2]),
        ]

        msg.yaw = float(src.yaw)
        msg.yawspeed = float(src.yawspeed)

        return msg

    def emergency_sp_callback(self, msg):
        self.emergency_sp = msg
        self.emergency_sp_time = time.monotonic()

    def emergency_status_callback(self, msg):
        self.emergency_descent_time = time.monotonic() if msg.data == 'EMERGENCY_DESCENT' else -math.inf

    def control_loop(self) -> None:

        # A final-landing node selects PX4_LAND before sending NAV_LAND.
        # While selected, do not publish OffboardControlMode or a fallback
        # HOLD setpoint. PX4 LAND must be the only active controller.
        now = time.monotonic()
        if (self.source == 'SAFETY' and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                and now - self.emergency_sp_time <= self.setpoint_timeout_s
                and now - self.emergency_descent_time <= self.setpoint_timeout_s
                and self._local_position_is_fresh() and self.emergency_sp is not None
                and self._setpoint_is_valid(self.emergency_sp)):
            output = self.copy_setpoint(self.emergency_sp)
            self.publish_offboard_mode(output)
            self.traj_pub.publish(output)
            return
        if self.source in {
            "PX4_LAND",
            "SAFETY",
        }:
            self.publish_status(
                f"{self.source}_NO_OFFBOARD_OUTPUT"
            )
            return

        if self.mission_state == "FAILSAFE":
            self.publish_status(
                "FAILSAFE_PX4_LAND_CONTROL"
            )
            return

        selected_sp, status = self.select_setpoint()

        if selected_sp is None:
            self.publish_status(
                "NO_FRESH_LOCAL_POSITION"
            )
            return

        output_sp = self.copy_setpoint(
            selected_sp
        )

        self.publish_offboard_mode(
            output_sp
        )

        self.traj_pub.publish(
            output_sp
        )

        self.publish_status(
            status
        )
        

def main(args=None) -> None:
    rclpy.init(args=args)
    node = SetpointMux()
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
