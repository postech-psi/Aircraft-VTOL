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


class State(Enum):
    IDLE = auto()
    PREPARE_OFFBOARD = auto()
    TAKEOFF = auto()
    FORWARD = auto()
    ACQUIRE_MARKER = auto()
    PRECISION_DESCENT = auto()
    PX4_LAND = auto()
    COMPLETE = auto()
    ABORTED = auto()


class TwoYoloTest(Node):
    """3 m takeoff, 5 m forward flight, and two-stage YOLO precision landing."""

    SOURCE = "TWO_YOLO"
    START_COMMANDS = {"TWO YOLO TEST", "TWO YOLO", "YOLO TEST"}
    EMERGENCY_COMMANDS = {
        "EMERGENCY LANDING", "EMERGENCY LAND", "LAND NOW", "비상 착륙", "비상착륙"
    }

    def __init__(self):
        super().__init__("q_two_yolo_test")

        self.declare_parameter("takeoff_height_m", 3.0)
        self.declare_parameter("forward_distance_m", 5.0)
        self.declare_parameter("large_to_overlap_m", 1.2)
        self.declare_parameter("force_small_below_m", 0.8)
        self.declare_parameter("small_confidence", 0.6)
        self.declare_parameter("small_confirm_frames", 5)
        self.declare_parameter("detection_timeout_s", 0.6)
        self.declare_parameter("acquire_timeout_s", 15.0)
        self.declare_parameter("local_position_timeout_s", 1.0)
        self.declare_parameter("offboard_prestream_s", 1.2)
        self.declare_parameter("command_retry_s", 1.0)
        self.declare_parameter("waypoint_tolerance_m", 0.20)
        self.declare_parameter("waypoint_speed_tolerance_mps", 0.20)
        self.declare_parameter("xy_gain", 0.65)
        self.declare_parameter("max_xy_speed_mps", 0.55)
        self.declare_parameter("descent_speed_mps", 0.18)
        self.declare_parameter("descent_xy_gate_m", 0.35)
        self.declare_parameter("land_handoff_range_m", 0.25)
        self.declare_parameter("land_handoff_xy_m", 0.12)

        self.takeoff_height = float(self.get_parameter("takeoff_height_m").value)
        self.forward_distance = float(self.get_parameter("forward_distance_m").value)
        self.large_to_overlap = float(self.get_parameter("large_to_overlap_m").value)
        self.force_small_below = float(self.get_parameter("force_small_below_m").value)
        self.small_confidence = float(self.get_parameter("small_confidence").value)
        self.small_confirm_frames = int(self.get_parameter("small_confirm_frames").value)
        self.detection_timeout = float(self.get_parameter("detection_timeout_s").value)
        self.acquire_timeout = float(self.get_parameter("acquire_timeout_s").value)
        self.local_position_timeout = float(self.get_parameter("local_position_timeout_s").value)
        self.offboard_prestream = float(self.get_parameter("offboard_prestream_s").value)
        self.command_retry = float(self.get_parameter("command_retry_s").value)
        self.waypoint_tolerance = float(self.get_parameter("waypoint_tolerance_m").value)
        self.waypoint_speed_tolerance = float(
            self.get_parameter("waypoint_speed_tolerance_mps").value
        )
        self.xy_gain = float(self.get_parameter("xy_gain").value)
        self.max_xy_speed = float(self.get_parameter("max_xy_speed_mps").value)
        self.descent_speed = float(self.get_parameter("descent_speed_mps").value)
        self.descent_xy_gate = float(self.get_parameter("descent_xy_gate_m").value)
        self.land_handoff_range = float(self.get_parameter("land_handoff_range_m").value)
        self.land_handoff_xy = float(self.get_parameter("land_handoff_xy_m").value)

        if not 0.0 < self.force_small_below < self.large_to_overlap:
            raise ValueError("force_small_below_m must be below large_to_overlap_m")
        if self.small_confirm_frames < 1:
            raise ValueError("small_confirm_frames must be positive")

        self.state = State.IDLE
        self.state_started = time.monotonic()
        self.current_pos: Optional[np.ndarray] = None
        self.current_vel = np.zeros(3)
        self.current_yaw = 0.0
        self.last_local_time = 0.0
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.landed = True

        self.origin: Optional[np.ndarray] = None
        self.takeoff_target: Optional[np.ndarray] = None
        self.forward_target: Optional[np.ndarray] = None
        self.prepare_started = 0.0
        self.last_command_time = 0.0
        self.last_land_command_time = 0.0
        self.small_good_frames = 0
        self.small_locked = False

        self.large_target: Optional[np.ndarray] = None
        self.small_target: Optional[np.ndarray] = None
        self.last_large_target_time = 0.0
        self.last_small_target_time = 0.0
        self.last_large_bbox_time = 0.0
        self.last_small_bbox_time = 0.0
        self.large_confidence = 0.0
        self.small_confidence_value = 0.0

        qos_px4 = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_sp = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, "/two_yolo_test/trajectory_setpoint", qos_sp
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", qos_sp
        )
        self.mux_pub = self.create_publisher(String, "/setpoint_mux/source", 10)
        self.status_pub = self.create_publisher(String, "/two_yolo_test/status", 10)
        self.abort_pub = self.create_publisher(String, "/mission/abort", 10)
        self.emergency_pub = self.create_publisher(String, "/mission/emergency", 10)

        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
            self.local_position_callback, qos_px4
        )
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status_v1", self.vehicle_status_callback, qos_px4
        )
        self.create_subscription(
            VehicleLandDetected, "/fmu/out/vehicle_land_detected",
            self.land_callback, qos_px4
        )
        self.create_subscription(String, "/mission/start", self.start_callback, 10)
        self.create_subscription(String, "/mission/emergency", self.emergency_callback, 10)
        self.create_subscription(
            Float32MultiArray, "/vision/yolo_bbox", self.small_bbox_callback, 10
        )
        self.create_subscription(
            Float32MultiArray, "/two_yolo/large_bbox", self.large_bbox_callback, 10
        )
        self.create_subscription(
            Float32MultiArray, "/target/ned", self.small_target_callback, 10
        )
        self.create_subscription(
            Float32MultiArray, "/two_yolo/large_target_ned",
            self.large_target_callback, 10
        )
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            "TWO YOLO TEST ready. Publish 'TWO YOLO TEST' to /mission/start."
        )

    @staticmethod
    def normalize(text):
        return " ".join(text.strip().upper().replace("_", " ").replace("-", " ").split())

    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_text(self, publisher, text):
        msg = String()
        msg.data = text
        publisher.publish(msg)

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f"state {self.state.name} -> {state.name}")
            self.state = state
            self.state_started = time.monotonic()

    def local_position_callback(self, msg):
        values = np.array([msg.x, msg.y, msg.z], dtype=float)
        velocity = np.array([msg.vx, msg.vy, msg.vz], dtype=float)
        if np.all(np.isfinite(values)):
            self.current_pos = values
            self.last_local_time = time.monotonic()
        if np.all(np.isfinite(velocity)):
            self.current_vel = velocity
        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def vehicle_status_callback(self, msg):
        self.nav_state = int(msg.nav_state)
        self.arming_state = int(msg.arming_state)

    def land_callback(self, msg):
        self.landed = bool(msg.landed)

    def parse_target(self, msg):
        if len(msg.data) < 3:
            return None
        target = np.asarray(msg.data[:3], dtype=float)
        return target if np.all(np.isfinite(target)) else None

    def large_target_callback(self, msg):
        target = self.parse_target(msg)
        if target is not None:
            self.large_target = target
            self.last_large_target_time = time.monotonic()

    def small_target_callback(self, msg):
        target = self.parse_target(msg)
        if target is not None:
            self.small_target = target
            self.last_small_target_time = time.monotonic()

    def large_bbox_callback(self, msg):
        now = time.monotonic()
        valid = len(msg.data) >= 3 and msg.data[0] >= 0.5 and int(msg.data[1]) == 1
        self.large_confidence = float(msg.data[2]) if valid else 0.0
        if valid:
            self.last_large_bbox_time = now

    def small_bbox_callback(self, msg):
        now = time.monotonic()
        valid = len(msg.data) >= 3 and msg.data[0] >= 0.5 and int(msg.data[1]) == 0
        self.small_confidence_value = float(msg.data[2]) if valid else 0.0
        if valid:
            self.last_small_bbox_time = now
        if valid and self.small_confidence_value >= self.small_confidence:
            self.small_good_frames += 1
            if self.small_good_frames >= self.small_confirm_frames:
                self.small_locked = True
        else:
            self.small_good_frames = 0

    def fresh(self, stamp):
        return stamp > 0.0 and time.monotonic() - stamp <= self.detection_timeout

    def local_fresh(self):
        return (
            self.current_pos is not None
            and self.last_local_time > 0.0
            and time.monotonic() - self.last_local_time <= self.local_position_timeout
        )

    def start_callback(self, msg):
        if self.normalize(msg.data) not in self.START_COMMANDS:
            return
        if self.state not in {State.IDLE, State.COMPLETE}:
            self.get_logger().warn("TWO YOLO TEST is already active")
            return
        if not self.local_fresh():
            self.get_logger().error("Cannot start: VehicleLocalPosition is unavailable")
            return
        if self.arming_state == VehicleStatus.ARMING_STATE_ARMED:
            self.get_logger().error("Cannot start a new test while already armed")
            return

        self.origin = self.current_pos.copy()
        forward = np.array([math.cos(self.current_yaw), math.sin(self.current_yaw), 0.0])
        self.takeoff_target = self.origin.copy()
        self.takeoff_target[2] -= self.takeoff_height
        self.forward_target = self.takeoff_target + self.forward_distance * forward
        self.small_good_frames = 0
        self.small_locked = False
        self.prepare_started = time.monotonic()
        self.last_command_time = 0.0
        self.publish_text(self.mux_pub, self.SOURCE)
        self.set_state(State.PREPARE_OFFBOARD)

    def emergency_callback(self, msg):
        if self.normalize(msg.data) not in self.EMERGENCY_COMMANDS:
            return
        if self.state in {State.IDLE, State.COMPLETE, State.ABORTED}:
            return
        self.publish_text(self.mux_pub, "SAFETY")
        self.set_state(State.ABORTED)
        self.publish_text(
            self.status_pub, "TWO_YOLO_TEST_ABORTED|q_safety_NAV_LAND"
        )
        self.get_logger().fatal("Emergency landing: control handed to q_safety")

    def publish_position(self, target):
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(v) for v in target]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self.current_yaw)
        msg.yawspeed = math.nan
        self.trajectory_pub.publish(msg)

    def publish_velocity(self, velocity):
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [math.nan, math.nan, math.nan]
        msg.velocity = [float(v) for v in velocity]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = float(self.current_yaw)
        msg.yawspeed = math.nan
        self.trajectory_pub.publish(msg)

    def vehicle_command(self, command, param1=0.0, param2=0.0):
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
        self.command_pub.publish(msg)

    def request_offboard_arm(self):
        self.vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)

    def request_land(self):
        now = time.monotonic()
        if now - self.last_land_command_time < 0.5:
            return
        self.last_land_command_time = now
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = VehicleCommand.VEHICLE_CMD_NAV_LAND
        msg.param1 = msg.param2 = msg.param3 = msg.param4 = math.nan
        msg.param5 = msg.param6 = msg.param7 = math.nan
        msg.target_system = msg.source_system = 1
        msg.target_component = msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def abort(self, reason):
        self.publish_text(self.mux_pub, "SAFETY")
        self.publish_text(self.abort_pub, f"FAILSAFE|{reason}")
        self.publish_text(self.emergency_pub, "EMERGENCY LANDING")
        self.set_state(State.ABORTED)
        self.get_logger().fatal(reason)

    def choose_marker(self):
        if self.current_pos is None:
            return None, "NONE", math.inf
        large_fresh = self.fresh(self.last_large_target_time) and self.fresh(self.last_large_bbox_time)
        small_fresh = self.fresh(self.last_small_target_time) and self.fresh(self.last_small_bbox_time)
        reference = self.large_target if large_fresh else self.small_target if small_fresh else None
        if reference is None:
            return None, "NONE", math.inf
        distance = float(np.linalg.norm(reference - self.current_pos))

        if distance > self.large_to_overlap:
            return (self.large_target, "LARGE", distance) if large_fresh else (None, "WAIT_LARGE", distance)
        if distance <= self.force_small_below:
            return (self.small_target, "SMALL", distance) if small_fresh else (None, "WAIT_SMALL", distance)
        if self.small_locked and small_fresh:
            return self.small_target, "SMALL", distance
        return (self.large_target, "LARGE", distance) if large_fresh else (None, "WAIT_LARGE", distance)

    def waypoint_reached(self, target):
        position_error = float(np.linalg.norm(self.current_pos - target))
        speed = float(np.linalg.norm(self.current_vel))
        return position_error <= self.waypoint_tolerance and speed <= self.waypoint_speed_tolerance

    def control_loop(self):
        if self.state in {State.IDLE, State.COMPLETE, State.ABORTED}:
            return
        if not self.local_fresh():
            if self.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                self.abort("TWO YOLO TEST local position stale")
            return
        assert self.current_pos is not None
        assert self.takeoff_target is not None
        assert self.forward_target is not None

        if self.state != State.PX4_LAND:
            self.publish_text(self.mux_pub, self.SOURCE)

        if self.state == State.PREPARE_OFFBOARD:
            self.publish_position(self.current_pos)
            now = time.monotonic()
            if (
                now - self.prepare_started >= self.offboard_prestream
                and now - self.last_command_time >= self.command_retry
            ):
                self.request_offboard_arm()
                self.last_command_time = now
            if (
                self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                and self.arming_state == VehicleStatus.ARMING_STATE_ARMED
            ):
                self.origin = self.current_pos.copy()
                forward = np.array([math.cos(self.current_yaw), math.sin(self.current_yaw), 0.0])
                self.takeoff_target = self.origin.copy()
                self.takeoff_target[2] -= self.takeoff_height
                self.forward_target = self.takeoff_target + self.forward_distance * forward
                self.set_state(State.TAKEOFF)
            return

        if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.abort("Unexpected disarm during TWO YOLO TEST")
            return
        if self.state != State.PX4_LAND and self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.abort("OFFBOARD mode lost during TWO YOLO TEST")
            return

        if self.state == State.TAKEOFF:
            self.publish_position(self.takeoff_target)
            self.publish_text(self.status_pub, "TWO_YOLO_TEST_TAKEOFF|height=3.0")
            if self.waypoint_reached(self.takeoff_target):
                self.set_state(State.FORWARD)
            return

        if self.state == State.FORWARD:
            self.publish_position(self.forward_target)
            self.publish_text(self.status_pub, "TWO_YOLO_TEST_FORWARD|distance=5.0")
            if self.waypoint_reached(self.forward_target):
                self.set_state(State.ACQUIRE_MARKER)
            return

        if self.state == State.ACQUIRE_MARKER:
            self.publish_position(self.forward_target)
            target, marker, distance = self.choose_marker()
            self.publish_text(
                self.status_pub,
                f"TWO_YOLO_TEST_ACQUIRE|marker={marker}|range={distance:.2f}|"
                f"small_frames={self.small_good_frames}"
            )
            if target is not None:
                self.set_state(State.PRECISION_DESCENT)
            elif time.monotonic() - self.state_started > self.acquire_timeout:
                self.abort("No landing marker acquired")
            return

        if self.state == State.PRECISION_DESCENT:
            target, marker, distance = self.choose_marker()
            if target is None:
                self.publish_velocity([0.0, 0.0, 0.0])
                self.publish_text(
                    self.status_pub, f"TWO_YOLO_TEST_HOLD|marker={marker}|range={distance:.2f}"
                )
                if time.monotonic() - max(
                    self.last_large_target_time, self.last_small_target_time
                ) > self.acquire_timeout:
                    self.abort("Landing marker lost")
                return

            error_xy = target[:2] - self.current_pos[:2]
            xy_norm = float(np.linalg.norm(error_xy))
            velocity_xy = self.xy_gain * error_xy
            speed = float(np.linalg.norm(velocity_xy))
            if speed > self.max_xy_speed:
                velocity_xy *= self.max_xy_speed / speed
            velocity_down = self.descent_speed if xy_norm <= self.descent_xy_gate else 0.0

            if (
                marker == "SMALL"
                and distance <= self.land_handoff_range
                and xy_norm <= self.land_handoff_xy
            ):
                self.publish_text(self.mux_pub, "PX4_LAND")
                self.last_land_command_time = 0.0
                self.set_state(State.PX4_LAND)
                return

            self.publish_velocity([velocity_xy[0], velocity_xy[1], velocity_down])
            self.publish_text(
                self.status_pub,
                f"TWO_YOLO_TEST_DESCENT|marker={marker}|range={distance:.2f}|"
                f"xy_error={xy_norm:.2f}|small_conf={self.small_confidence_value:.2f}|"
                f"small_frames={self.small_good_frames}"
            )
            return

        if self.state == State.PX4_LAND:
            self.publish_text(self.mux_pub, "PX4_LAND")
            self.publish_text(self.status_pub, "TWO_YOLO_TEST_PX4_LAND_ACTIVE")
            self.request_land()
            if self.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.set_state(State.COMPLETE)
                self.publish_text(self.status_pub, "TWO_YOLO_TEST_COMPLETE")
            return


def main(args=None):
    rclpy.init(args=args)
    node = TwoYoloTest()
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

