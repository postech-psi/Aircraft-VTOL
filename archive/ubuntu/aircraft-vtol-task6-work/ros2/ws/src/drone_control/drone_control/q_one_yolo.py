"""ONE YOLO: take off 3 m, fly forward 8 m, land on one existing marker.

Vision nodes and topics are unchanged: yolo_detector -> target_depth_estimator
-> target_camera_to_ned -> /target/ned. Reuse vertiport_tracking's controller,
target filter, alignment thresholds and variable landing descent speed policy.
Takeoff/forward motion reuse q_wp2_test's bounded setpoint generators and
10 s hover. Local finite-value acceptance also follows WP2.
Only q_setpoint_mux publishes PX4 OffboardControlMode/TrajectorySetpoint inputs.
"""
from __future__ import annotations

import math
import time
from enum import Enum, auto

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy,
)
from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from std_msgs.msg import Float32MultiArray, String

from drone_control.vertiport_tracking import (
    CascadePositionToVelocityController, ControllerConfig, TargetFilter, wrap_pi,
)


class State(Enum):
    IDLE = auto()
    WAITING_FOR_READY = auto()
    PREPARE_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER = auto()
    FORWARD = auto()
    ACQUIRE_MARKER = auto()
    ALIGN = auto()
    DESCEND = auto()
    PX4_LAND = auto()
    COMPLETE = auto()
    ABORTED = auto()

    
class OneYolo(Node):
    SOURCE = "ONE_YOLO"
    EMERGENCY_COMMANDS = {
        "EMERGENCY LANDING", "EMERGENCY LAND", "LAND NOW", "비상 착륙", "비상착륙",
    }
    TERMINAL = {State.IDLE, State.COMPLETE, State.ABORTED}

    def __init__(self):
        super().__init__("q_one_yolo")
        defaults = {
            "takeoff_height_m": 3.0,
            "forward_distance_m": 8.0,
            "offboard_prestream_s": 1.2,
            "command_retry_s": 1.0,
            "local_position_timeout_s": 0.50,
            "vehicle_status_timeout_s": 5.0,
            "prepare_timeout_s": 0.0,  # WP2: retry until accepted or cancelled.
            "waypoint_timeout_s": 120.0,
            "acquire_timeout_s": 15.0,
            "waypoint_tolerance_m": 0.20,
            "waypoint_speed_tolerance_mps": 0.20,
            "land_handoff_range_m": 0.80,
            "land_handoff_xy_m": 0.12,
            "target_class_id": 0,
            "minimum_confidence": 0.5,
            "max_heading_stddev_deg": 30.0,  # Diagnostic warning threshold only.
            "marker_timeout_s": 2.00,
            "start_wait_timeout_s": 0.0,
            "ready_stable_s": 0.0,
            "takeoff_speed_mps": 0.25, "max_z_accel_mps2": 0.12,
            "hover_duration_s": 10.0,
            "max_speed_xy_mps": 1.0, "max_accel_xy_mps2": 0.4,
            "max_decel_xy_mps2": 0.35,
            "takeoff_z_tolerance_m": 0.20, "takeoff_max_vz_mps": 0.20,
            "forward_tolerance_m": 0.30, "forward_arrival_speed_mps": 0.15,
            "takeoff_timeout_s": 30.0, "move_timeout_s": 60.0,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)
        for name in defaults:
            value = float(getattr(self, name))
            zero_allowed = {"target_class_id", "prepare_timeout_s", "start_wait_timeout_s",
                            "ready_stable_s", "hover_duration_s"}
            if not math.isfinite(value) or (value < 0.0 if name in zero_allowed else value <= 0.0):
                raise ValueError(f"Invalid {name}: {value}")
        if not 0.0 < self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be in (0, 1]")
        if self.target_class_id < 0:
            raise ValueError("target_class_id must be nonnegative")
        if self.offboard_prestream_s < 1.0:
            raise ValueError("offboard_prestream_s must be at least 1.0")



        self.cfg = ControllerConfig()
        self.controller = CascadePositionToVelocityController(self.cfg)
        self.target_filter = TargetFilter(self.cfg)
        self.state = State.IDLE
        self.state_started = time.monotonic()
        self.mission_state = "INACTIVE"
        self.current_pos = None
        self.current_vel = np.zeros(3, dtype=float)
        self.current_yaw = 0.0
        self.mission_yaw = 0.0
        self.last_local_time = 0.0
        self.last_local_message_time = 0.0
        self.local_invalid_reason = "local_position:not_received"
        self.last_heading_var = math.nan
        self.last_status_time = 0.0
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.takeoff_target = None
        self.forward_target = None
        self.commanded_z = 0.0
        self.commanded_speed = 0.0
        self.commanded_xy = None
        self.commanded_xy_speed = 0.0
        self.hold_xy = None
        self.last_motion_time = time.monotonic()
        self.filtered_target = None
        self.target_yaw = math.nan
        self.last_target_time = 0.0
        self.last_bbox_time = 0.0
        self.target_valid = False
        self.bbox_valid = False
        self.stable_since = None
        self.marker_lost_since = None
        self.last_control_time = time.monotonic()
        self.last_command_time = 0.0
        self.last_land_time = 0.0
        self.ready_since = None
        self.arming_requested = False
        self.last_status_text = ""
        self.last_status_publish_time = 0.0
        self.last_wait_reason = None

        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1,
        )
        setpoint_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1,
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, "/one_yolo/trajectory_setpoint", setpoint_qos)
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", setpoint_qos)
        self.mux_pub = self.create_publisher(String, "/setpoint_mux/source", 10)
        self.status_pub = self.create_publisher(String, "/one_yolo/status", 10)
        self.abort_pub = self.create_publisher(String, "/mission/abort", 10)
        self.emergency_pub = self.create_publisher(String, "/mission/emergency", 10)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position",
                                 self.local_position_callback, px4_qos)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status",
                                 self.vehicle_status_callback, px4_qos)
        self.create_subscription(Float32MultiArray, "/target/ned", self.target_callback, 10)
        self.create_subscription(Float32MultiArray, "/vision/yolo_bbox", self.bbox_callback, 10)
        self.create_subscription(String, "/mission/state", self.mission_callback, 10)
        self.create_subscription(String, "/mission/emergency", self.emergency_callback, 10)
        # Also accept emergency text typed on the existing command input topic.
        self.create_subscription(String, "/mission/start", self.emergency_callback, 10)
        self.timer = self.create_timer(self.cfg.control_period, self.control_loop)
        self.get_logger().info("ONE YOLO ready; send ONE YOLO to /mission/start.")

    @staticmethod
    def normalize(text):
        return " ".join(text.strip().upper().replace("_", " ").replace("-", " ").split())

    def publish_text(self, publisher, text):
        msg = String()
        msg.data = text
        publisher.publish(msg)
        if publisher is self.status_pub:
            self.last_status_text = text
            self.last_status_publish_time = time.monotonic()

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f"ONE YOLO {self.state.name} -> {state.name}")
            self.state = state
            self.state_started = time.monotonic()

    def local_position_callback(self, msg):
        now = time.monotonic()
        self.last_local_message_time = now
        position = np.array([msg.x, msg.y, msg.z], dtype=float)
        velocity = np.array([msg.vx, msg.vy, msg.vz], dtype=float)
        self.last_heading_var = float(getattr(msg, "heading_var", math.nan))
        # Match WP2: finite local values update the controller. Validity flags
        # remain diagnostics, rather than an immediate extra abort condition.
        self.local_invalid_reason = ",".join(
            f"{flag}=false" for flag in ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid")
            if not bool(getattr(msg, flag, False)))
        if np.all(np.isfinite(position)):
            self.current_pos = position
            self.last_local_time = now
        if np.all(np.isfinite(velocity)):
            self.current_vel = velocity
        if math.isfinite(float(msg.heading)):
            self.current_yaw = float(msg.heading)

    def vehicle_status_callback(self, msg):
        self.nav_state, self.arming_state = int(msg.nav_state), int(msg.arming_state)
        self.last_status_time = time.monotonic()

    def local_fresh(self):
        return (self.current_pos is not None and self.last_local_time > 0.0
                and time.monotonic() - self.last_local_time <= self.local_position_timeout_s)

    def status_fresh(self):
        return (self.last_status_time > 0.0
                and time.monotonic() - self.last_status_time <= self.vehicle_status_timeout_s)

    def readiness_reasons(self):
        now = time.monotonic()
        reasons = []
        if self.last_local_message_time <= 0.0:
            reasons.append("local_position:not_received")
        elif not self.local_fresh():
            reasons.append(f"local_position:stale({now - self.last_local_time:.2f}s)")
        if self.last_status_time <= 0.0:
            reasons.append("vehicle_status:not_received")
        elif not self.status_fresh():
            reasons.append(f"vehicle_status:stale({now - self.last_status_time:.2f}s)")
        elif self.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
            reasons.append("vehicle:already_armed")
        return reasons

    def wait_for_ready(self, reason):
        self.ready_since = None
        self.arming_requested = False
        self.set_state(State.WAITING_FOR_READY)
        self.last_wait_reason = None
        self.publish_wait_status(reason, force=True)

    def publish_wait_status(self, reason, force=False):
        changed = reason != self.last_wait_reason
        if force or changed or time.monotonic() - self.last_status_publish_time >= 1.0:
            heading_warning = (not math.isfinite(self.last_heading_var)
                               or self.last_heading_var < 0.0
                               or self.last_heading_var > math.radians(self.max_heading_stddev_deg) ** 2)
            text = (f"ONE_YOLO_WAITING_FOR_READY|reason={reason}|"
                    f"heading_var={self.last_heading_var:.6g}(diagnostic_only)|"
                    f"heading_warning={heading_warning}")
            self.publish_text(self.status_pub, text)
            if changed:
                self.get_logger().info(text)
            self.last_wait_reason = reason

    def reject_start(self, reason):
        # No ARM request has been issued on this path. Refuse the mission
        # without commanding LAND or changing another controller's mode.
        self.set_state(State.IDLE)
        self.publish_text(self.status_pub, f"ONE_YOLO_START_REJECTED|{reason}")
        self.get_logger().warn(f"ONE YOLO start rejected: {reason}")

    def bbox_callback(self, msg):
        data = list(msg.data)
        self.bbox_valid = (
            len(data) >= 3 and all(math.isfinite(float(v)) for v in data[:3])
            and data[0] >= 0.5 and data[1] == self.target_class_id
            and self.minimum_confidence <= data[2] <= 1.0
        )
        self.last_bbox_time = time.monotonic() if self.bbox_valid else 0.0

    def target_callback(self, msg):
        data = list(msg.data)
        self.target_valid = False
        if len(data) < 3 or not self.local_fresh():
            return
        # Same [N, E, D, yaw, valid] format and three-value fallback as vertiport_tracking.
        if len(data) >= 5 and (not math.isfinite(float(data[4])) or data[4] <= 0.5):
            return
        target = np.asarray(data[:3], dtype=float)
        if not np.all(np.isfinite(target)):
            return
        if np.linalg.norm(target - self.current_pos) > self.cfg.max_target_distance_m:
            return
        if time.monotonic() - self.last_target_time > self.cfg.long_loss_s:
            self.target_filter.reset()
        filtered, outlier = self.target_filter.update(target)
        if outlier or filtered is None:
            return
        self.filtered_target = filtered.copy()
        self.target_yaw = float(data[3]) if len(data) >= 4 and math.isfinite(float(data[3])) else math.nan
        self.last_target_time = time.monotonic()
        self.target_valid = True

    def marker_fresh(self):
        now = time.monotonic()
        return (self.filtered_target is not None and self.target_valid and self.bbox_valid
                and self.last_target_time > 0.0 and self.last_bbox_time > 0.0
                and now - self.last_target_time <= self.marker_timeout_s
                and now - self.last_bbox_time <= self.marker_timeout_s)

    def mission_callback(self, msg):
        mission = msg.data.strip().upper()
        changed = mission != self.mission_state
        self.mission_state = mission
        # Start only on an accepted manager state edge, never directly from a
        # competing /mission/start request while another mission owns the mux.
        if mission == self.SOURCE and changed and self.state in {State.IDLE, State.COMPLETE}:
            self.start()
        elif mission != self.SOURCE and self.state not in self.TERMINAL:
            reason = f"Mission manager changed state to {mission}"
            if self.state == State.WAITING_FOR_READY or (
                    self.state == State.PREPARE_OFFBOARD and not self.arming_requested):
                self.reject_start(reason)
            else:
                self.abort(reason)

    def start(self):
        self.wait_for_ready("checking_position_and_status")

    def begin_preparation(self):
        self.capture_waypoints()
        self.controller.reset()
        self.target_filter.reset()
        self.filtered_target = None
        self.target_valid = self.bbox_valid = False
        self.last_target_time = self.last_bbox_time = 0.0
        self.marker_lost_since = self.stable_since = None
        self.last_command_time = self.last_land_time = 0.0
        self.arming_requested = False
        self.set_state(State.PREPARE_OFFBOARD)
        self.publish_text(self.mux_pub, self.SOURCE)
        self.publish_text(self.status_pub, "ONE_YOLO_PREPARE_OFFBOARD")

    def capture_waypoints(self):
        self.mission_yaw = self.current_yaw
        self.takeoff_target = self.current_pos.copy()
        self.takeoff_target[2] -= self.takeoff_height_m
        forward = np.array([math.cos(self.mission_yaw), math.sin(self.mission_yaw), 0.0])
        self.forward_target = self.takeoff_target + self.forward_distance_m * forward
        self.commanded_z = float(self.current_pos[2])
        self.commanded_speed = 0.0
        self.commanded_xy = self.current_pos[:2].copy()
        self.commanded_xy_speed = 0.0
        self.hold_xy = self.current_pos[:2].copy()
        self.last_motion_time = time.monotonic()

    def emergency_callback(self, msg):
        if self.normalize(msg.data) in self.EMERGENCY_COMMANDS and self.state not in self.TERMINAL:
            self.abort("Manual EMERGENCY LANDING; handing control to q_safety")

    def abort(self, reason):
        if self.state == State.ABORTED:
            return
        self.set_state(State.ABORTED)
        self.publish_text(self.mux_pub, "SAFETY")
        self.publish_text(self.status_pub, f"ONE_YOLO_ABORTED|{reason}")
        self.publish_text(self.abort_pub, f"FAILSAFE|{reason}")
        self.publish_text(self.emergency_pub, "EMERGENCY LANDING")
        self.get_logger().error(reason)

    def publish_setpoint(self, position=None, velocity=None, yaw=None, yaw_rate=math.nan):
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = [math.nan] * 3 if position is None else [float(v) for v in position]
        msg.velocity = [math.nan] * 3 if velocity is None else [float(v) for v in velocity]
        msg.acceleration = [math.nan] * 3
        msg.yaw = float(self.mission_yaw if yaw is None else yaw)
        msg.yawspeed = float(yaw_rate)
        self.trajectory_pub.publish(msg)

    def vehicle_command(self, command, param1=0.0, param2=0.0, land=False):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = int(command)
        msg.param1, msg.param2 = float(param1), float(param2)
        if land:
            msg.param1 = msg.param2 = msg.param3 = msg.param4 = math.nan
            msg.param5 = msg.param6 = msg.param7 = math.nan
        msg.target_system = msg.source_system = 1
        msg.target_component = msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def request_land(self):
        now = time.monotonic()
        if now - self.last_land_time >= 0.5:
            self.last_land_time = now
            self.vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND, land=True)

    def handoff_land(self):
        self.set_state(State.PX4_LAND)
        self.publish_text(self.mux_pub, "PX4_LAND")
        self.publish_text(self.status_pub, "ONE_YOLO_PX4_LAND_ACTIVE")
        self.last_land_time = 0.0
        self.request_land()

    def move_xy_setpoint(
        self,
        target_xy: np.ndarray,
        dt: float,
    ) -> None:
        target_xy = np.asarray(target_xy, dtype=float).reshape(2)

        if self.commanded_xy is None:
            assert self.current_pos is not None
            self.commanded_xy = self.current_pos[:2].copy()
            self.commanded_xy_speed = 0.0

        delta = target_xy - self.commanded_xy
        distance = float(np.linalg.norm(delta))

        if distance <= 1.0e-4:
            self.commanded_xy = target_xy.copy()
            self.commanded_xy_speed = 0.0
            self.hold_xy = target_xy.copy()
            return

        direction = delta / distance
        braking_speed = math.sqrt(
            max(
                0.0,
                2.0 * self.max_decel_xy_mps2 * distance,
            )
        )
        target_speed = min(
            self.max_speed_xy_mps,
            braking_speed,
        )
        max_delta_speed = self.max_accel_xy_mps2 * max(dt, 1.0e-3)

        if self.commanded_xy_speed < target_speed:
            self.commanded_xy_speed = min(
                target_speed,
                self.commanded_xy_speed + max_delta_speed,
            )
        else:
            self.commanded_xy_speed = max(
                target_speed,
                self.commanded_xy_speed - max_delta_speed,
            )

        step = min(distance, self.commanded_xy_speed * dt)
        self.commanded_xy = self.commanded_xy + direction * step
        self.hold_xy = self.commanded_xy.copy()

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

    def waypoint_reached(self, target):
        return (np.linalg.norm(self.current_pos - target) <= self.waypoint_tolerance_m
                and np.linalg.norm(self.current_vel) <= self.waypoint_speed_tolerance_mps)

    def descent_speed(self, height):
        # Same slow-zone interpolation as vertiport_tracking.compute_landing_descent_speed.
        if height <= self.cfg.landing_finish_z_error_m:
            return 0.0
        ratio = np.clip((height - self.cfg.landing_finish_z_error_m) /
                        (self.cfg.landing_slow_zone_m - self.cfg.landing_finish_z_error_m), 0., 1.)
        return float(self.cfg.landing_descent_speed_min_ned + ratio *
                     (self.cfg.landing_descent_speed_max_ned - self.cfg.landing_descent_speed_min_ned))

    def hold(self):
        self.controller.reset()
        self.controller.limiter.last = np.zeros(3)
        self.stable_since = None
        self.publish_setpoint(velocity=np.zeros(3))

    def control_loop(self):
        now = time.monotonic()
        motion_dt = float(np.clip(now - self.last_motion_time, 0.001, 0.25))
        self.last_motion_time = now
        if self.state in self.TERMINAL:
            if self.last_status_text and now - self.last_status_publish_time >= 1.0:
                self.publish_text(self.status_pub, self.last_status_text)
            return
        if self.state == State.WAITING_FOR_READY:
            reasons = self.readiness_reasons()
            if "vehicle:already_armed" in reasons:
                self.reject_start("Cannot start ONE YOLO while already armed")
                return
            if reasons:
                self.ready_since = None
                if self.start_wait_timeout_s > 0.0 and now - self.state_started >= self.start_wait_timeout_s:
                    self.reject_start("Readiness timeout: " + ";".join(reasons))
                else:
                    self.publish_wait_status(";".join(reasons))
                return
            if self.ready_since is None:
                self.ready_since = now
            if now - self.ready_since < self.ready_stable_s:
                if self.start_wait_timeout_s > 0.0 and now - self.state_started >= self.start_wait_timeout_s:
                    self.reject_start("Readiness timeout: ready_not_stable")
                else:
                    self.publish_wait_status("ready_stabilizing")
                return
            self.begin_preparation()
            return
        if self.state == State.PX4_LAND:
            self.publish_text(self.mux_pub, "PX4_LAND")
            if self.status_fresh() and self.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.set_state(State.COMPLETE)
                self.publish_text(self.status_pub, "ONE_YOLO_COMPLETE")
            else:
                self.publish_text(self.status_pub, "ONE_YOLO_PX4_LAND_ACTIVE")
                self.request_land()
            return
        if not self.local_fresh():
            reason = self.local_invalid_reason or "local_position:stale"
            if self.state == State.PREPARE_OFFBOARD and not self.arming_requested:
                self.wait_for_ready(reason)
            else:
                self.abort(f"Local position stale / invalid: {reason}")
            return
        if not self.status_fresh():
            reason = f"Vehicle status stale: age={now - self.last_status_time:.2f}s"
            if self.state == State.PREPARE_OFFBOARD and not self.arming_requested:
                self.wait_for_ready(reason)
            else:
                self.abort(reason)
            return
        self.publish_text(self.mux_pub, self.SOURCE)
        if self.state == State.PREPARE_OFFBOARD:
            self.publish_setpoint(position=self.current_pos)
            self.publish_text(self.status_pub, "ONE_YOLO_PREPARE_OFFBOARD")
            if (self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                    and self.arming_state == VehicleStatus.ARMING_STATE_ARMED):
                self.capture_waypoints()
                self.set_state(State.TAKEOFF)
            elif self.prepare_timeout_s > 0.0 and now - self.state_started >= self.prepare_timeout_s:
                if self.arming_requested:
                    self.abort("OFFBOARD / ARM preparation timeout")
                else:
                    self.reject_start("Preparation timeout before ARM request")
            elif (now - self.state_started >= self.offboard_prestream_s
                  and now - self.last_command_time >= self.command_retry_s):
                self.last_command_time = now
                self.arming_requested = True
                self.vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1., 6.)
                self.vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.)
            return
        if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.abort("Unexpected disarm before final landing")
            return
        if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.abort("OFFBOARD mode lost")
            return
        if self.state == State.TAKEOFF:
            self.move_z_setpoint(float(self.takeoff_target[2]), self.takeoff_speed_mps, motion_dt)
            self.publish_setpoint(position=[*self.hold_xy, self.commanded_z])
            self.publish_text(self.status_pub,
                              f"ONE_YOLO_TAKEOFF|height={self.takeoff_height_m:.1f}|sp_z={self.commanded_z:.3f}")
            if (abs(float(self.current_pos[2] - self.takeoff_target[2])) <= self.takeoff_z_tolerance_m
                    and abs(float(self.current_vel[2])) <= self.takeoff_max_vz_mps):
                self.commanded_z = float(self.takeoff_target[2])
                self.commanded_speed = 0.0
                self.set_state(State.HOVER)
            elif now - self.state_started >= self.takeoff_timeout_s:
                self.abort("Takeoff waypoint timeout")
            return
        if self.state == State.HOVER:
            self.publish_setpoint(position=[math.nan, math.nan, float(self.takeoff_target[2])],
                                  velocity=[0.0, 0.0, math.nan])
            self.publish_text(self.status_pub, "ONE_YOLO_HOVER")
            if now - self.state_started >= self.hover_duration_s:
                self.commanded_xy = self.current_pos[:2].copy()
                self.commanded_xy_speed = 0.0
                self.set_state(State.FORWARD)
            return
        if self.state == State.FORWARD:
            self.move_xy_setpoint(self.forward_target[:2], motion_dt)
            self.publish_setpoint(position=[*self.commanded_xy, float(self.takeoff_target[2])])
            self.publish_text(self.status_pub,
                              f"ONE_YOLO_FORWARD|distance={self.forward_distance_m:.1f}")
            if (np.linalg.norm(self.current_pos[:2] - self.forward_target[:2]) <= self.forward_tolerance_m
                    and np.linalg.norm(self.current_vel[:2]) <= self.forward_arrival_speed_mps):
                self.set_state(State.ACQUIRE_MARKER)
                self.target_filter.reset()
                self.filtered_target = None
                self.target_valid = False
                self.last_target_time = 0.0
            elif now - self.state_started >= self.move_timeout_s:
                self.abort("Forward waypoint timeout")
            return
        if self.state == State.ACQUIRE_MARKER:
            self.publish_setpoint(position=self.forward_target)
            self.publish_text(self.status_pub, "ONE_YOLO_ACQUIRE_MARKER")
            if self.marker_fresh():
                self.controller.reset()
                self.controller.limiter.last = np.zeros(3)
                self.last_control_time = now
                self.stable_since = None
                self.set_state(State.ALIGN)
            elif now - self.state_started >= self.acquire_timeout_s:
                self.abort("No single landing marker acquired")
            return
        if not self.marker_fresh():
            self.hold()
            self.set_state(State.ALIGN)
            self.publish_text(self.status_pub, "ONE_YOLO_HOLD_MARKER_LOST")
            if self.marker_lost_since is None:
                self.marker_lost_since = now
            if now - self.marker_lost_since >= self.cfg.long_loss_s:
                self.abort("Single landing marker lost; handing control to q_safety")
            return
        self.marker_lost_since = None
        error = self.filtered_target - self.current_pos
        xy_error = float(np.linalg.norm(error[:2]))
        yaw_sp = self.target_yaw if math.isfinite(self.target_yaw) else self.mission_yaw
        yaw_error = wrap_pi(yaw_sp - self.current_yaw)
        yaw_ok = abs(yaw_error) < self.cfg.align_yaw_threshold_rad
        dt = now - self.last_control_time
        self.last_control_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = self.cfg.control_period
            self.controller.reset()
            self.controller.limiter.last = np.zeros(3)
        velocity, yaw_rate = self.controller.compute(error, self.current_vel, yaw_error, dt)
        # Never descend until horizontal/yaw alignment has remained stable.
        if self.state == State.ALIGN:
            velocity[2] = 0.0
            if (xy_error < self.cfg.align_xy_threshold_m and yaw_ok
                    and np.linalg.norm(self.current_vel[:2]) <= self.waypoint_speed_tolerance_mps):
                if self.stable_since is None:
                    self.stable_since = now
                if now - self.stable_since >= self.cfg.stable_time_s:
                    self.set_state(State.DESCEND)
            else:
                self.stable_since = None
        elif xy_error > self.cfg.landing_xy_threshold_m or not yaw_ok:
            velocity[2] = 0.0
            self.stable_since = None
            self.set_state(State.ALIGN)
        elif error[2] < -self.cfg.landing_finish_z_error_m:
            self.abort("Landing target is above the vehicle")
            return
        elif (0.0 <= error[2] and np.linalg.norm(error) <= self.land_handoff_range_m
              and xy_error <= self.land_handoff_xy_m):
            self.handoff_land()
            return
        else:
            velocity[2] = min(max(float(velocity[2]), 0.0), self.descent_speed(float(error[2])))
        self.controller.limiter.last = velocity.copy()
        self.publish_setpoint(velocity=velocity, yaw=yaw_sp, yaw_rate=yaw_rate)
        self.publish_text(self.status_pub, f"ONE_YOLO_{self.state.name}|xy_error={xy_error:.2f}|"
                          f"height={error[2]:.2f}")


def main(args=None):
    rclpy.init(args=args)
    node = OneYolo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node.state not in node.TERMINAL:
            node.abort("ONE YOLO node interrupted")
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
