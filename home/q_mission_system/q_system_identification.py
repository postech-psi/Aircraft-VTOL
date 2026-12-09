#!/usr/bin/env python3
"""
q_system_identification.py

System-identification flight-test sequencer for PX4 + ROS 2.

Design goals
------------
1) Send ONLY velocity setpoints to PX4 during the experiment.
2) Use NED coordinates.
3) Run one axis at a time:
      N: velocity doublet -> primarily pitch response
      E: velocity doublet -> primarily roll response
      D: velocity doublet -> thrust / vertical response
4) Hold non-excited axes weakly with velocity feedback.
5) Never apply position-hold correction on the currently excited axis.
6) Recenter only after the doublet.
7) Provide SI-0A instrumentation checkout without intentional excitation.
8) Log experiment command, hold command, final setpoint, phase, axis,
   repetition number, local state, attitude, attitude setpoint, thrust
   setpoint, torque setpoint, and angular velocity into one CSV.
9) Keep an explicit abort path and geofence-like displacement checks.

IMPORTANT
---------
- First test in SITL.
- Run with q_setpoint_mux and select its SYSTEM source. Only the mux publishes
  the PX4 trajectory setpoint and Offboard heartbeat.
- Topic names are parameters because PX4 message versioning may add
  suffixes to some /fmu/out topics.
"""

import csv
import math
from dataclasses import dataclass
from enum import Enum, auto
from pathlib import Path
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from px4_msgs.msg import (
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleAttitude,
    VehicleAttitudeSetpoint,
    VehicleThrustSetpoint,
    VehicleTorqueSetpoint,
    VehicleAngularVelocity,
)


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def finite3(x, y, z) -> bool:
    return math.isfinite(x) and math.isfinite(y) and math.isfinite(z)


def quat_to_euler_wxyz(q):
    """PX4 VehicleAttitude.q is [w, x, y, z]. Returns roll,pitch,yaw [rad]."""
    w, x, y, z = validated_quaternion(q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def validated_quaternion(q):
    values = tuple(float(v) for v in q)
    if len(values) != 4 or not all(math.isfinite(v) for v in values):
        raise ValueError("quaternion must contain four finite values")
    norm = math.sqrt(sum(v * v for v in values))
    if not math.isfinite(norm) or abs(norm - 1.0) > 0.05:
        raise ValueError("quaternion must have unit norm")
    return tuple(v / norm for v in values)


LOG_STREAMS = ("lpos", "status", "att", "att_sp", "thr_sp", "tor_sp", "angvel", "px4_sp")


class Mode(Enum):
    IDLE = auto()
    PRESTREAM = auto()
    WAIT_READY = auto()
    TAKEOFF = auto()
    SETTLE = auto()
    POSITIVE = auto()
    NEGATIVE = auto()
    ZERO = auto()
    RECENTER = auto()
    HOLD = auto()
    LAND = auto()
    EMERGENCY_LAND = auto()
    ABORTED = auto()
    DONE = auto()


@dataclass
class Vec3:
    n: float = 0.0
    e: float = 0.0
    d: float = 0.0

    def as_list(self):
        return [self.n, self.e, self.d]

    def __add__(self, other):
        return Vec3(self.n + other.n, self.e + other.e, self.d + other.d)


@dataclass
class AxisPlan:
    axis: str
    amplitude: float
    positive_s: float
    negative_s: float
    zero_s: float


class SysIdExperiment(Node):

    def __init__(self):
        super().__init__("q_system_identification")

        # ---------------------------
        # User-adjustable parameters
        # ---------------------------
        self.declare_parameter("mode", "SI_0A")     # SI_0A or SI_1
        self.declare_parameter("axes", "N,E,D")
        self.declare_parameter("repeats", 3)

        # Safe initial values: intentionally conservative.
        self.declare_parameter("n_amplitude_mps", 0.8)
        self.declare_parameter("e_amplitude_mps", 0.8)
        self.declare_parameter("d_amplitude_mps", 0.35)

        self.declare_parameter("positive_duration_s", 1.5)
        self.declare_parameter("negative_duration_s", 1.5)
        self.declare_parameter("zero_duration_s", 1.0)
        self.declare_parameter("settle_duration_s", 5.0)
        self.declare_parameter("prestream_duration_s", 2.0)
        self.declare_parameter("ready_timeout_s", 30.0)
        self.declare_parameter("takeoff_timeout_s", 30.0)
        self.declare_parameter("settle_timeout_s", 30.0)
        self.declare_parameter("recenter_timeout_s", 30.0)
        self.declare_parameter("settled_horizontal_speed_mps", 0.15)
        self.declare_parameter("settled_vertical_speed_mps", 0.10)
        self.declare_parameter("use_height_rate_for_settle", False)
        self.declare_parameter("max_settled_vertical_rate_difference_mps", 0.35)
        self.declare_parameter("mux_timeout_s", 0.5)

        # Takeoff is also velocity-only.
        # False: this node performs a velocity-controlled takeoff after ARM+OFFBOARD.
        # True : the aircraft must already be hovering; current position becomes hover_ref.
        self.declare_parameter("start_from_hover", False)
        self.declare_parameter("takeoff_height_m", 3.0)
        self.declare_parameter("takeoff_speed_mps", 0.6)
        self.declare_parameter("takeoff_tolerance_m", 0.15)
        self.declare_parameter("takeoff_settle_s", 1.5)

        # If true, the node requests OFFBOARD and ARM after the prestream period.
        # If false, it only waits until VehicleStatus reports both conditions.
        self.declare_parameter("auto_arm_and_offboard", False)
        self.declare_parameter("arm_request_interval_s", 1.0)

        # Weak outer hold implemented as velocity correction.
        self.declare_parameter("hold_kp_xy", 0.35)
        self.declare_parameter("hold_kp_z", 0.45)
        self.declare_parameter("height_hold_ki", 0.12)
        self.declare_parameter("height_hold_integral_limit_mps", 0.25)
        self.declare_parameter("height_hold_integral_zone_m", 0.75)
        self.declare_parameter("hold_vmax_xy_mps", 0.5)
        self.declare_parameter("hold_vmax_z_mps", 0.35)

        # Recenter can be a little stronger than hold.
        self.declare_parameter("recenter_kp_xy", 0.45)
        self.declare_parameter("recenter_kp_z", 0.55)
        self.declare_parameter("recenter_vmax_xy_mps", 0.7)
        self.declare_parameter("recenter_vmax_z_mps", 0.45)
        self.declare_parameter("recenter_tolerance_xy_m", 0.25)
        self.declare_parameter("recenter_tolerance_z_m", 0.20)
        self.declare_parameter("recenter_settle_s", 2.0)

        # Safety envelope relative to the experiment origin.
        self.declare_parameter("max_xy_displacement_m", 8.0)
        self.declare_parameter("max_z_error_m", 2.0)
        self.declare_parameter("max_horizontal_speed_mps", 3.0)
        self.declare_parameter("max_vertical_speed_mps", 2.0)
        self.declare_parameter("max_tilt_deg", 30.0)
        self.declare_parameter("state_timeout_s", 1.5)
        # Keep transport/heartbeat timing in OS time, while slow SITL phases use
        # Gazebo time. PX4 DDS timestamps may jump as timesync reconverges.
        self.declare_parameter("status_timeout_s", 1.5)
        self.declare_parameter("use_simulation_clock", False)
        self.declare_parameter("simulation_clock_timeout_s", 1.5)
        self.declare_parameter("topic_simulation_clock", "/clock")

        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("log_rate_hz", 50.0)
        self.declare_parameter("auto_land_after_finish", False)
        self.declare_parameter("land_command_interval_s", 1.0)
        self.declare_parameter("yaw_setpoint_rad", float("nan"))
        self.declare_parameter("log_directory", "/tmp/sysid_logs")

        # PX4 v1.16+ may append _vN to versioned DDS topic names.
        # When enabled, the suffix is inferred from the installed px4_msgs class.
        self.declare_parameter("auto_versioned_topics", True)

        # Topic base names are parameterized for compatibility/custom bridges.
        self.declare_parameter("topic_experiment_setpoint", "/system_identification/trajectory_setpoint")
        self.declare_parameter("topic_trajectory_setpoint", "/fmu/in/trajectory_setpoint")
        self.declare_parameter("topic_vehicle_command", "/fmu/in/vehicle_command")

        self.declare_parameter("topic_vehicle_local_position", "/fmu/out/vehicle_local_position")
        self.declare_parameter("topic_vehicle_status", "/fmu/out/vehicle_status")
        self.declare_parameter("topic_vehicle_attitude", "/fmu/out/vehicle_attitude")
        self.declare_parameter("topic_vehicle_attitude_setpoint", "/fmu/out/vehicle_attitude_setpoint")
        self.declare_parameter("topic_vehicle_thrust_setpoint", "/fmu/out/vehicle_thrust_setpoint")
        self.declare_parameter("topic_vehicle_torque_setpoint", "/fmu/out/vehicle_torque_setpoint")
        self.declare_parameter("topic_vehicle_angular_velocity", "/fmu/out/vehicle_angular_velocity")

        # ---------------------------
        # Load parameters
        # ---------------------------
        self.test_mode = str(self.get_parameter("mode").value).upper()
        self.axes = [a.strip().upper() for a in str(self.get_parameter("axes").value).split(",")
                     if a.strip()]
        self.repeats = int(self.get_parameter("repeats").value)

        self.amp = {
            "N": float(self.get_parameter("n_amplitude_mps").value),
            "E": float(self.get_parameter("e_amplitude_mps").value),
            "D": float(self.get_parameter("d_amplitude_mps").value),
        }
        self.t_pos = float(self.get_parameter("positive_duration_s").value)
        self.t_neg = float(self.get_parameter("negative_duration_s").value)
        self.t_zero = float(self.get_parameter("zero_duration_s").value)
        self.t_settle = float(self.get_parameter("settle_duration_s").value)
        self.t_prestream = float(self.get_parameter("prestream_duration_s").value)
        self.ready_timeout = float(self.get_parameter("ready_timeout_s").value)
        self.takeoff_timeout = float(self.get_parameter("takeoff_timeout_s").value)
        self.settle_timeout = float(self.get_parameter("settle_timeout_s").value)
        self.recenter_timeout = float(self.get_parameter("recenter_timeout_s").value)
        self.settled_vxy = float(self.get_parameter("settled_horizontal_speed_mps").value)
        self.settled_vz = float(self.get_parameter("settled_vertical_speed_mps").value)
        self.use_height_rate_for_settle = bool(self.get_parameter("use_height_rate_for_settle").value)
        self.max_settled_rate_difference = float(
            self.get_parameter("max_settled_vertical_rate_difference_mps").value)
        self.mux_timeout = float(self.get_parameter("mux_timeout_s").value)

        self.start_from_hover = bool(self.get_parameter("start_from_hover").value)
        self.takeoff_height = float(self.get_parameter("takeoff_height_m").value)
        self.takeoff_speed = float(self.get_parameter("takeoff_speed_mps").value)
        self.takeoff_tolerance = float(self.get_parameter("takeoff_tolerance_m").value)
        self.takeoff_settle = float(self.get_parameter("takeoff_settle_s").value)
        self.arm_request_interval = float(self.get_parameter("arm_request_interval_s").value)

        self.hold_kp_xy = float(self.get_parameter("hold_kp_xy").value)
        self.hold_kp_z = float(self.get_parameter("hold_kp_z").value)
        self.height_hold_ki = float(self.get_parameter("height_hold_ki").value)
        self.height_integral_limit = float(self.get_parameter("height_hold_integral_limit_mps").value)
        self.height_integral_zone = float(self.get_parameter("height_hold_integral_zone_m").value)
        self.hold_vmax_xy = float(self.get_parameter("hold_vmax_xy_mps").value)
        self.hold_vmax_z = float(self.get_parameter("hold_vmax_z_mps").value)

        self.recenter_kp_xy = float(self.get_parameter("recenter_kp_xy").value)
        self.recenter_kp_z = float(self.get_parameter("recenter_kp_z").value)
        self.recenter_vmax_xy = float(self.get_parameter("recenter_vmax_xy_mps").value)
        self.recenter_vmax_z = float(self.get_parameter("recenter_vmax_z_mps").value)
        self.recenter_tol_xy = float(self.get_parameter("recenter_tolerance_xy_m").value)
        self.recenter_tol_z = float(self.get_parameter("recenter_tolerance_z_m").value)
        self.recenter_settle = float(self.get_parameter("recenter_settle_s").value)

        self.max_xy_disp = float(self.get_parameter("max_xy_displacement_m").value)
        self.max_z_err = float(self.get_parameter("max_z_error_m").value)
        self.max_vxy = float(self.get_parameter("max_horizontal_speed_mps").value)
        self.max_vz = float(self.get_parameter("max_vertical_speed_mps").value)
        self.max_tilt = math.radians(float(self.get_parameter("max_tilt_deg").value))
        self.state_timeout = float(self.get_parameter("state_timeout_s").value)
        self.status_timeout = float(self.get_parameter("status_timeout_s").value)
        self.use_simulation_clock = bool(self.get_parameter("use_simulation_clock").value)
        self.simulation_clock_timeout = float(self.get_parameter("simulation_clock_timeout_s").value)
        self.sim_time_s = None
        self.last_sim_clock_rx_s = None
        self.sim_clock_reversed = False
        self.last_status_experiment_s = None

        self.control_rate = float(self.get_parameter("control_rate_hz").value)
        self.log_rate = float(self.get_parameter("log_rate_hz").value)
        self.auto_arm = bool(self.get_parameter("auto_arm_and_offboard").value)
        self.auto_land = bool(self.get_parameter("auto_land_after_finish").value)
        self.land_request_interval = float(self.get_parameter("land_command_interval_s").value)
        self.yaw_sp = float(self.get_parameter("yaw_setpoint_rad").value)
        self.auto_versioned_topics = bool(self.get_parameter("auto_versioned_topics").value)
        self.validate_parameters()

        def topic(base_param: str, msg_cls):
            base = str(self.get_parameter(base_param).value)
            if not self.auto_versioned_topics:
                return base
            version = int(getattr(msg_cls, "MESSAGE_VERSION", 0))
            suffix = "" if version == 0 else f"_v{version}"
            # Do not double-append if user already supplied the suffix.
            return base if (suffix and base.endswith(suffix)) or not suffix else base + suffix

        # ---------------------------
        # PX4-compatible QoS
        # ---------------------------
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers
        self.pub_sp = self.create_publisher(
            TrajectorySetpoint,
            str(self.get_parameter("topic_experiment_setpoint").value),
            px4_qos)
        self.pub_cmd = self.create_publisher(
            VehicleCommand,
            topic("topic_vehicle_command", VehicleCommand),
            px4_qos)

        # This string is intentionally easy to rosbag and inspect.
        self.pub_event = self.create_publisher(String, "/sysid/event", 10)
        self.pub_mux_source = self.create_publisher(String, "/setpoint_mux/source", 10)

        # Commands:
        #   ros2 topic pub --once /sysid/command std_msgs/msg/String "{data: 'start'}"
        #   ros2 topic pub --once /sysid/command std_msgs/msg/String "{data: 'abort'}"
        self.sub_command = self.create_subscription(
            String, "/sysid/command", self.command_cb, 10)

        # Subscribers
        self.sub_lpos = self.create_subscription(
            VehicleLocalPosition,
            topic("topic_vehicle_local_position", VehicleLocalPosition),
            self.lpos_cb, px4_qos)
        self.sub_status = self.create_subscription(
            VehicleStatus,
            topic("topic_vehicle_status", VehicleStatus),
            self.status_cb, px4_qos)
        self.sub_att = self.create_subscription(
            VehicleAttitude,
            topic("topic_vehicle_attitude", VehicleAttitude),
            self.att_cb, px4_qos)
        self.sub_att_sp = self.create_subscription(
            VehicleAttitudeSetpoint,
            topic("topic_vehicle_attitude_setpoint", VehicleAttitudeSetpoint),
            self.att_sp_cb, px4_qos)
        self.sub_thr_sp = self.create_subscription(
            VehicleThrustSetpoint,
            topic("topic_vehicle_thrust_setpoint", VehicleThrustSetpoint),
            self.thr_sp_cb, px4_qos)
        self.sub_tor_sp = self.create_subscription(
            VehicleTorqueSetpoint,
            topic("topic_vehicle_torque_setpoint", VehicleTorqueSetpoint),
            self.tor_sp_cb, px4_qos)
        self.sub_angvel = self.create_subscription(
            VehicleAngularVelocity,
            topic("topic_vehicle_angular_velocity", VehicleAngularVelocity),
            self.angvel_cb, px4_qos)
        self.sub_px4_sp = self.create_subscription(
            TrajectorySetpoint, topic("topic_trajectory_setpoint", TrajectorySetpoint),
            self.px4_sp_cb, px4_qos)
        self.sub_mux_status = self.create_subscription(
            String, "/setpoint_mux/status", self.mux_status_cb, 10)
        if self.use_simulation_clock:
            self.sub_sim_clock = self.create_subscription(
                Clock, str(self.get_parameter("topic_simulation_clock").value),
                self.sim_clock_cb, px4_qos)

        # State data
        self.lpos: Optional[VehicleLocalPosition] = None
        self.status: Optional[VehicleStatus] = None
        self.att: Optional[VehicleAttitude] = None
        self.att_sp: Optional[VehicleAttitudeSetpoint] = None
        self.thr_sp: Optional[VehicleThrustSetpoint] = None
        self.tor_sp: Optional[VehicleTorqueSetpoint] = None
        self.angvel: Optional[VehicleAngularVelocity] = None
        self.px4_sp: Optional[TrajectorySetpoint] = None
        self.rx_s = {name: None for name in LOG_STREAMS}
        self.mux_status = ""
        self.last_mux_rx_s = None

        self.last_lpos_rx_s = None
        self.last_att_rx_s = None
        self.last_status_rx_s = None

        self.mode = Mode.IDLE
        self.phase_start_s = self.experiment_now_s()
        self.last_transition_reason = ""
        self.recenter_inside_since_s = None
        self.takeoff_inside_since_s = None
        self.settle_inside_since_s = None
        self.last_arm_request_s = -1e9
        self.last_land_request_s = -1e9
        self.started = False
        self.height_integral = 0.0
        self.last_height_control_s = None
        self.experiment_completed = False
        self.completed_runs = 0
        self.failure_reason = ""

        self.origin: Optional[Vec3] = None
        self.hover_ref: Optional[Vec3] = None
        self.axis_index = 0
        self.repeat_index = 0
        self.current_axis = ""

        self.exp_cmd = Vec3()
        self.hold_cmd = Vec3()
        self.final_cmd = Vec3()
        self.command_record = None

        self.csv_file = None
        self.csv_writer = None
        self.log_path = None

        self.control_timer = self.create_timer(1.0 / self.control_rate, self.control_loop)
        self.log_timer = self.create_timer(1.0 / self.log_rate, self.log_loop)

        self.get_logger().info(
            f"Ready. mode={self.test_mode}, axes={self.axes}, repeats={self.repeats}. "
            "Send /sysid/command 'start' only after checking the vehicle and setpoint-publisher exclusivity."
        )

    # ---------------------------
    # Basic helpers
    # ---------------------------

    def validate_parameters(self):
        if self.test_mode not in ("SI_0A", "SI_1"):
            raise ValueError("mode must be SI_0A or SI_1")
        if any(a not in ("N", "E", "D") for a in self.axes):
            raise ValueError("axes must contain only N,E,D")
        if len(set(self.axes)) != len(self.axes):
            raise ValueError("axes must not contain duplicates")
        if self.test_mode == "SI_1" and not self.axes:
            raise ValueError("SI_1 requires at least one axis")
        if self.repeats < 1:
            raise ValueError("repeats must be at least 1")
        positive = (
            "t_pos", "t_neg", "t_zero", "t_settle", "t_prestream",
            "ready_timeout", "takeoff_timeout", "settle_timeout", "recenter_timeout",
            "settled_vxy", "settled_vz", "mux_timeout", "takeoff_height", "takeoff_speed",
            "max_settled_rate_difference", "height_integral_limit", "height_integral_zone",
            "takeoff_tolerance", "takeoff_settle", "arm_request_interval",
            "hold_vmax_xy", "hold_vmax_z", "recenter_kp_xy", "recenter_kp_z",
            "recenter_vmax_xy", "recenter_vmax_z", "recenter_tol_xy", "recenter_tol_z",
            "recenter_settle", "max_xy_disp", "max_z_err", "max_vxy", "max_vz",
            "max_tilt", "state_timeout", "status_timeout", "simulation_clock_timeout",
            "control_rate", "log_rate", "land_request_interval",
        )
        for name in positive:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        for name in ("hold_kp_xy", "hold_kp_z", "height_hold_ki"):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        for axis, amplitude in self.amp.items():
            if not math.isfinite(amplitude) or amplitude < 0.0:
                raise ValueError(f"{axis} amplitude must be finite and non-negative")
            if self.test_mode == "SI_1" and axis in self.axes and amplitude == 0.0:
                raise ValueError(f"{axis} amplitude must be positive for SI_1")
        if self.control_rate <= 2.0 or self.t_prestream <= 1.0:
            raise ValueError("control_rate_hz must exceed 2 and prestream_duration_s must exceed 1")
        if self.max_tilt >= math.pi / 2.0 or math.isinf(self.yaw_sp):
            raise ValueError("max_tilt_deg must be below 90; yaw must be finite or NaN")
        if self.settle_timeout <= self.t_settle or self.takeoff_timeout <= self.takeoff_settle:
            raise ValueError("phase timeouts must exceed their stabilization dwell times")
        if self.recenter_timeout <= self.recenter_settle:
            raise ValueError("recenter_timeout_s must exceed recenter_settle_s")
        horizontal = max(math.hypot(self.amp['N'], self.hold_vmax_xy),
                         math.hypot(self.amp['E'], self.hold_vmax_xy),
                         math.sqrt(2.0) * self.hold_vmax_xy,
                         math.sqrt(2.0) * self.recenter_vmax_xy)
        vertical = max(self.amp['D'], self.takeoff_speed, self.hold_vmax_z, self.recenter_vmax_z)
        if horizontal > self.max_vxy or vertical > self.max_vz:
            raise ValueError("commanded velocities must fit within the safety speed limits")
        if self.settled_vxy > self.max_vxy or self.settled_vz > self.max_vz:
            raise ValueError("settled speeds must fit within the safety speed limits")

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def experiment_now_s(self) -> float:
        # Do not use DDS telemetry timestamps here: they are offset-corrected
        # to OS time and jump during slow Gazebo simulations.
        if self.use_simulation_clock:
            return self.sim_time_s if self.sim_time_s is not None else 0.0
        return self.now_s()

    def simulation_clock_ok(self) -> Tuple[bool, str]:
        if not self.use_simulation_clock:
            return True, ""
        if self.sim_clock_reversed:
            return False, "simulation clock moved backwards; restart experiment node"
        if self.last_sim_clock_rx_s is None:
            return False, "simulation clock missing"
        age = self.now_s() - self.last_sim_clock_rx_s
        if not 0.0 <= age <= self.simulation_clock_timeout:
            return False, "simulation clock stopped/stale"
        return True, ""

    def phase_elapsed(self) -> float:
        return self.experiment_now_s() - self.phase_start_s

    def transition(self, new_mode: Mode, reason: str = ""):
        old = self.mode
        self.mode = new_mode
        self.phase_start_s = self.experiment_now_s()
        self.last_transition_reason = reason
        self.recenter_inside_since_s = None
        self.takeoff_inside_since_s = None
        self.settle_inside_since_s = None
        self.last_height_control_s = None
        if new_mode in (Mode.EMERGENCY_LAND, Mode.ABORTED):
            self.failure_reason = reason
        if (new_mode in (Mode.LAND, Mode.EMERGENCY_LAND)
                or (new_mode == Mode.ABORTED and self.mux_status.startswith("SYSTEM"))):
            # Disable mux fallback/heartbeat before handing control back to PX4.
            self.release_mux()
        self.publish_event(f"{old.name}->{new_mode.name} {reason}".strip())
        self.get_logger().info(
            f"[SYSID] {old.name} -> {new_mode.name}"
            + (f" | {reason}" if reason else "")
        )

    def publish_event(self, text: str):
        msg = String()
        msg.data = text
        self.pub_event.publish(msg)

    def release_mux(self):
        msg = String()
        msg.data = "PX4_LAND"
        self.pub_mux_source.publish(msg)

    def record_command(self, timestamp_us=0, published=False):
        self.command_record = {
            "command_timestamp_us": timestamp_us,
            "request_published": int(published),
            "experiment_time_s": self.experiment_now_s(),
            "axis": self.current_axis,
            "phase": self.mode.name,
            "repeat": self.repeat_index + 1 if self.test_mode == "SI_1" else 0,
            "exp": tuple(self.exp_cmd.as_list()),
            "hold": tuple(self.hold_cmd.as_list()),
            "final": tuple(self.final_cmd.as_list()),
        }

    def current_position(self) -> Optional[Vec3]:
        if self.lpos is None:
            return None
        if not finite3(self.lpos.x, self.lpos.y, self.lpos.z):
            return None
        return Vec3(float(self.lpos.x), float(self.lpos.y), float(self.lpos.z))

    def position_error_to_ref(self, ref: Vec3) -> Vec3:
        p = self.current_position()
        if p is None:
            return Vec3()
        return Vec3(ref.n - p.n, ref.e - p.e, ref.d - p.d)

    # ---------------------------
    # Subscriptions
    # ---------------------------

    def sim_clock_cb(self, msg):
        stamp = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if self.sim_time_s is not None and stamp < self.sim_time_s:
            self.sim_clock_reversed = True
        if self.sim_time_s is None or stamp > self.sim_time_s:
            self.last_sim_clock_rx_s = self.now_s()
        self.sim_time_s = stamp

    def lpos_cb(self, msg):
        self.lpos = msg
        self.last_lpos_rx_s = self.now_s()
        self.rx_s["lpos"] = self.last_lpos_rx_s

    def status_cb(self, msg):
        self.status = msg
        self.last_status_rx_s = self.now_s()
        self.rx_s["status"] = self.last_status_rx_s
        self.last_status_experiment_s = (self.experiment_now_s()
                                         if not self.use_simulation_clock or self.sim_time_s is not None
                                         else None)

    def att_cb(self, msg):
        self.att = msg
        self.last_att_rx_s = self.now_s()
        self.rx_s["att"] = self.last_att_rx_s

    def att_sp_cb(self, msg):
        self.att_sp = msg
        self.rx_s["att_sp"] = self.now_s()

    def thr_sp_cb(self, msg):
        self.thr_sp = msg
        self.rx_s["thr_sp"] = self.now_s()

    def tor_sp_cb(self, msg):
        self.tor_sp = msg
        self.rx_s["tor_sp"] = self.now_s()

    def angvel_cb(self, msg):
        self.angvel = msg
        self.rx_s["angvel"] = self.now_s()

    def px4_sp_cb(self, msg):
        self.px4_sp = msg
        self.rx_s["px4_sp"] = self.now_s()

    def mux_status_cb(self, msg):
        self.mux_status = msg.data.strip()
        self.last_mux_rx_s = self.now_s()

    def command_cb(self, msg: String):
        command = msg.data.strip().lower()

        if command == "start":
            if self.mode != Mode.IDLE:
                self.get_logger().warn("Start ignored: experiment is not IDLE.")
                return
            self.start_experiment()

        elif command in ("abort", "emergency_land"):
            if self.mode not in (Mode.IDLE, Mode.DONE, Mode.EMERGENCY_LAND):
                self.transition(Mode.EMERGENCY_LAND, "operator emergency landing")

        elif command == "land":
            if self.mode not in (Mode.IDLE, Mode.DONE, Mode.LAND):
                self.transition(Mode.LAND, "operator requested landing")

        elif command == "arm_offboard":
            # Useful in SITL/manual checkout after setpoint prestream has begun.
            ok, why = self.state_ok()
            if (self.mode == Mode.WAIT_READY and ok and self.mux_selected()
                    and bool(getattr(self.status, "pre_flight_checks_pass", True))
                    and (not self.start_from_hover or self.is_armed())):
                if self.start_from_hover:
                    self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                else:
                    self.request_offboard_and_arm()
                self.last_arm_request_s = self.now_s()
                self.publish_event("manual ARM+OFFBOARD request sent")
            else:
                self.get_logger().warn(f"arm_offboard requires healthy WAIT_READY and SYSTEM mux: {why}")

        else:
            self.get_logger().warn(
                "Unknown /sysid/command. Use: start, arm_offboard, land, emergency_land"
            )

    # ---------------------------
    # Start / setup
    # ---------------------------

    def start_experiment(self):
        ok, why = self.state_ok()
        if not ok:
            self.get_logger().error(f"Cannot start: {why}")
            self.publish_event(f"START_REJECTED {why}")
            return
        if self.start_from_hover and (not self.is_armed() or not self.velocity_settled()):
            self.get_logger().error("Cannot start_from_hover: aircraft must be armed with low velocity.")
            self.publish_event("START_REJECTED hover workflow requires armed, low-velocity aircraft")
            return
        p = self.current_position()
        if p is None:
            self.get_logger().error("Cannot start: no valid VehicleLocalPosition.")
            return

        if self.test_mode not in ("SI_0A", "SI_1"):
            self.get_logger().error("mode must be SI_0A or SI_1.")
            return

        if self.test_mode == "SI_1" and not self.axes:
            self.get_logger().error("SI_1 requires at least one of N,E,D.")
            return

        # Origin is the position at START.
        self.origin = p

        # Two explicitly different workflows:
        #   start_from_hover=False: this node climbs takeoff_height_m before the test.
        #   start_from_hover=True : aircraft is already hovering; current position is the test reference.
        if self.start_from_hover:
            self.hover_ref = Vec3(p.n, p.e, p.d)
        else:
            self.hover_ref = Vec3(p.n, p.e, p.d - self.takeoff_height)

        self.axis_index = 0
        self.repeat_index = 0
        self.current_axis = self.axes[0] if self.axes else ""
        self.started = True
        self.height_integral = 0.0
        self.last_height_control_s = None
        self.experiment_completed = False
        self.completed_runs = 0
        self.failure_reason = ""

        self.open_log()
        self.publish_event(
            f"START mode={self.test_mode} origin=({p.n:.3f},{p.e:.3f},{p.d:.3f})"
        )
        self.transition(Mode.PRESTREAM, "begin setpoint prestream")

    def open_log(self):
        directory = Path(str(self.get_parameter("log_directory").value))
        directory.mkdir(parents=True, exist_ok=True)
        stamp = self.get_clock().now().nanoseconds
        self.log_path = directory / f"sysid_{self.test_mode}_{stamp}.csv"

        self.csv_file = open(self.log_path, "w", newline="")
        fieldnames = [
            "ros_time_s", "px4_lpos_timestamp_us",
            "experiment_time_s", "command_experiment_time_s", "simulation_clock_rx_age_s",
            "status_experiment_age_s", "phase_elapsed_s", "transition_reason",
            "experiment", "axis", "phase", "repeat", "experiment_active",
            "experiment_completed", "completed_runs", "failure_reason",
            "height_rate_d", "vertical_rate_difference", "height_integral_vd",
            "instrumentation_complete",
            "exp_vn", "exp_ve", "exp_vd",
            "hold_vn", "hold_ve", "hold_vd",
            "final_vn", "final_ve", "final_vd",
            "pos_n", "pos_e", "pos_d",
            "vel_n", "vel_e", "vel_d",
            "roll_rad", "pitch_rad", "yaw_rad",
            "attsp_qd_w", "attsp_qd_x", "attsp_qd_y", "attsp_qd_z",
            "thrust_sp_x", "thrust_sp_y", "thrust_sp_z",
            "torque_sp_x", "torque_sp_y", "torque_sp_z",
            "p_rad_s", "q_rad_s", "r_rad_s",
            "state_phase", "command_timestamp_us", "request_published",
            "request_age_s", "mux_status", "mux_rx_age_s",
            "px4_pos_n", "px4_pos_e", "px4_pos_d",
            "px4_vn", "px4_ve", "px4_vd", "px4_yaw_rad",
        ]
        # final_v* retain their original meaning: the request sent TO the mux.
        # px4_v* / px4_pos_* are the observed output published BY the mux.
        for name in LOG_STREAMS:
            label = "output_sp" if name == "px4_sp" else name
            timestamp_field = f"px4_{label}_timestamp_us"
            if timestamp_field not in fieldnames:
                fieldnames.append(timestamp_field)
            fieldnames.extend((f"px4_{label}_timestamp_sample_us", f"{name}_rx_age_s"))
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=fieldnames)
        self.csv_writer.writeheader()
        self.csv_file.flush()
        self.get_logger().info(f"CSV log: {self.log_path}")

    # ---------------------------
    # PX4 publishing
    # ---------------------------

    def publish_velocity_setpoint(self, v: Vec3):
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()

        nan = float("nan")
        msg.position = [nan, nan, nan]
        msg.velocity = [float(v.n), float(v.e), float(v.d)]
        msg.acceleration = [nan, nan, nan]
        msg.jerk = [nan, nan, nan]
        msg.yaw = self.yaw_sp
        msg.yawspeed = nan

        self.pub_sp.publish(msg)
        self.record_command(msg.timestamp, published=True)

    def publish_vehicle_command(self, command: int, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.command = int(command)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.pub_cmd.publish(msg)

    def request_offboard_and_arm(self):
        # MAV_CMD_DO_SET_MODE: param1=1 custom, param2=6 PX4 offboard custom mode.
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)

    def request_land(self):
        # Let PX4 perform its native landing.
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0, 0.0)

    # ---------------------------
    # Controllers
    # ---------------------------

    def height_velocity(self, error: float, kp: float, limit: float) -> float:
        """Bounded PI height hold; integrate only near the target, without windup."""
        now = self.experiment_now_s()
        dt = 0.0 if self.last_height_control_s is None else clamp(
            now - self.last_height_control_s, 0.0, 0.1)
        self.last_height_control_s = now
        proportional = kp * error
        if abs(error) <= self.height_integral_zone:
            increment = self.height_hold_ki * error * dt
            output = proportional + self.height_integral
            if (abs(output) < limit or output * increment < 0.0):
                self.height_integral = clamp(
                    self.height_integral + increment,
                    -self.height_integral_limit, self.height_integral_limit)
        return clamp(proportional + self.height_integral, -limit, limit)

    def weak_hold(self, ref: Vec3, excited_axis: Optional[str]) -> Vec3:
        """
        Position error -> weak VELOCITY correction.
        Crucially, the excited axis correction is forced to exactly zero.
        """
        e = self.position_error_to_ref(ref)

        v = Vec3(
            clamp(self.hold_kp_xy * e.n, -self.hold_vmax_xy, self.hold_vmax_xy),
            clamp(self.hold_kp_xy * e.e, -self.hold_vmax_xy, self.hold_vmax_xy),
            0.0,
        )

        if excited_axis == "N":
            v.n = 0.0
        elif excited_axis == "E":
            v.e = 0.0
        elif excited_axis == "D":
            # Freeze the trim during D excitation, and never add it to the pulse.
            self.last_height_control_s = self.experiment_now_s()
            v.d = 0.0

        if excited_axis != "D":
            v.d = self.height_velocity(e.d, self.hold_kp_z, self.hold_vmax_z)

        return v

    def recenter_velocity(self, ref: Vec3) -> Vec3:
        e = self.position_error_to_ref(ref)
        return Vec3(
            clamp(self.recenter_kp_xy * e.n, -self.recenter_vmax_xy, self.recenter_vmax_xy),
            clamp(self.recenter_kp_xy * e.e, -self.recenter_vmax_xy, self.recenter_vmax_xy),
            self.height_velocity(e.d, self.recenter_kp_z, self.recenter_vmax_z),
        )

    def doublet_command(self, axis: str, sign: float) -> Vec3:
        a = self.amp[axis] * sign
        if axis == "N":
            return Vec3(a, 0.0, 0.0)
        if axis == "E":
            return Vec3(0.0, a, 0.0)
        return Vec3(0.0, 0.0, a)

    def recentered(self) -> bool:
        if self.hover_ref is None or self.current_position() is None:
            return False
        e = self.position_error_to_ref(self.hover_ref)
        return (math.hypot(e.n, e.e) <= self.recenter_tol_xy
                and abs(e.d) <= self.recenter_tol_z and self.velocity_settled())

    def velocity_settled(self) -> bool:
        if self.lpos is None or not finite3(self.lpos.vx, self.lpos.vy, self.lpos.vz):
            return False
        rate = self.lpos.vz
        if self.use_height_rate_for_settle:
            # PX4 publishes an altitude derivative separately from EKF vz.
            # Check altitude motion, while bounding disagreement with raw vz.
            rate = float(getattr(self.lpos, "z_deriv", math.nan))
            if (not math.isfinite(rate)
                    or abs(self.lpos.vz - rate) > self.max_settled_rate_difference):
                return False
        return (math.hypot(self.lpos.vx, self.lpos.vy) <= self.settled_vxy
                and abs(rate) <= self.settled_vz)

    def stabilization_diagnostics(self) -> str:
        if self.hover_ref is None or self.lpos is None:
            return "reference/state missing"
        error = self.position_error_to_ref(self.hover_ref)
        return (f"xy_error={math.hypot(error.n, error.e):.3f}m "
                f"z_error={abs(error.d):.3f}m "
                f"vxy={math.hypot(self.lpos.vx, self.lpos.vy):.3f}m/s "
                f"vz={self.lpos.vz:.3f}m/s "
                f"z_deriv={getattr(self.lpos, 'z_deriv', math.nan):.3f}m/s")

    def status_fresh(self) -> bool:
        age = None if self.last_status_rx_s is None else self.now_s() - self.last_status_rx_s
        if self.status is None or age is None or not 0.0 <= age <= self.status_timeout:
            return False
        if self.use_simulation_clock:
            if self.last_status_experiment_s is None:
                return False
            sim_age = self.experiment_now_s() - self.last_status_experiment_s
            return 0.0 <= sim_age <= self.state_timeout
        return True

    def mux_selected(self) -> bool:
        age = None if self.last_mux_rx_s is None else self.now_s() - self.last_mux_rx_s
        return (self.mux_status == "SYSTEM_SELECTED" and age is not None
                and 0.0 <= age <= self.mux_timeout)

    def control_authority_ok(self) -> Tuple[bool, str]:
        ok, why = self.simulation_clock_ok()
        if not ok:
            return False, why
        if not self.status_fresh():
            return False, "VehicleStatus missing/stale"
        if not self.is_armed():
            return False, "vehicle disarmed"
        if not self.is_offboard():
            return False, "OFFBOARD control released"
        if bool(getattr(self.status, "failsafe", False)):
            return False, "PX4 failsafe has taken control"
        if not self.mux_selected():
            return False, f"SYSTEM mux control missing/stale: {self.mux_status}"
        return True, ""

    def is_armed(self) -> bool:
        if self.status is None:
            return False
        armed_value = int(getattr(VehicleStatus, "ARMING_STATE_ARMED", 2))
        return int(getattr(self.status, "arming_state", -1)) == armed_value

    def is_offboard(self) -> bool:
        if self.status is None:
            return False
        offboard_value = int(getattr(VehicleStatus, "NAVIGATION_STATE_OFFBOARD", 14))
        return int(getattr(self.status, "nav_state", -1)) == offboard_value

    def vehicle_ready(self) -> Tuple[bool, str]:
        ok, why = self.state_ok()
        if not ok:
            return False, why
        if not self.mux_selected():
            return False, "waiting for fresh SYSTEM_SELECTED mux status"

        if hasattr(self.status, "pre_flight_checks_pass"):
            if not bool(self.status.pre_flight_checks_pass):
                return False, "PX4 pre-flight checks have not passed"

        if not self.is_armed():
            return False, "waiting for ARMED"

        if not self.is_offboard():
            return False, "waiting for OFFBOARD"

        return True, ""

    def request_land_periodically(self):
        now = self.now_s()
        if now - self.last_land_request_s >= self.land_request_interval:
            self.request_land()
            self.last_land_request_s = now

    # ---------------------------
    # Safety
    # ---------------------------

    def state_ok(self) -> Tuple[bool, str]:
        """Validate telemetry before arming as well as during the experiment."""
        now = self.now_s()
        ok, why = self.simulation_clock_ok()
        if not ok:
            return False, why
        if not self.status_fresh():
            return False, "VehicleStatus missing/stale"
        if bool(getattr(self.status, "failsafe", False)):
            return False, "PX4 reports failsafe"

        if self.lpos is None:
            return False, "no local position"
        if self.last_lpos_rx_s is None or not 0.0 <= now - self.last_lpos_rx_s <= self.state_timeout:
            return False, "local-position timeout"

        if not bool(getattr(self.lpos, "xy_valid", False)):
            return False, "local XY invalid"
        if not bool(getattr(self.lpos, "z_valid", False)):
            return False, "local Z invalid"
        if not bool(getattr(self.lpos, "v_xy_valid", False)):
            return False, "local XY velocity invalid"
        if not bool(getattr(self.lpos, "v_z_valid", False)):
            return False, "local Z velocity invalid"
        if not finite3(self.lpos.vx, self.lpos.vy, self.lpos.vz):
            return False, "non-finite local velocity"
        vxy = math.hypot(self.lpos.vx, self.lpos.vy)
        if vxy > self.max_vxy or abs(self.lpos.vz) > self.max_vz:
            return False, "velocity exceeds safety limit"
        if self.use_height_rate_for_settle:
            rate = float(getattr(self.lpos, "z_deriv", math.nan))
            if not math.isfinite(rate):
                return False, "non-finite local height derivative"
            if abs(rate) > self.max_vz:
                return False, "height derivative exceeds safety limit"

        if self.att is None:
            return False, "no attitude"
        if self.last_att_rx_s is None or not 0.0 <= now - self.last_att_rx_s <= self.state_timeout:
            return False, "attitude timeout"

        p = self.current_position()
        if p is None:
            return False, "invalid local position"

        try:
            _, x, y, _ = validated_quaternion(self.att.q)
            tilt = math.acos(clamp(1.0 - 2.0 * (x*x + y*y), -1.0, 1.0))
            if tilt > self.max_tilt:
                return False, "tilt angle exceeds limit"
        except (ValueError, TypeError, OverflowError):
            return False, "invalid attitude quaternion"
        return True, ""

    def safety_ok(self) -> Tuple[bool, str]:
        ok, why = self.control_authority_ok()
        if not ok:
            return False, why
        ok, why = self.state_ok()
        if not ok:
            return False, why
        p = self.current_position()

        if self.origin is not None:
            xy = math.hypot(p.n - self.origin.n, p.e - self.origin.e)
            if xy > self.max_xy_disp:
                return False, f"horizontal displacement {xy:.2f}m > {self.max_xy_disp:.2f}m"

        if self.hover_ref is not None:
            if self.mode == Mode.TAKEOFF and self.origin is not None:
                # During takeoff the vehicle is intentionally far from hover_ref at first.
                # Accept the corridor from the START altitude to target altitude, with margin.
                d_low = min(self.origin.d, self.hover_ref.d) - self.max_z_err
                d_high = max(self.origin.d, self.hover_ref.d) + self.max_z_err
                if not (d_low <= p.d <= d_high):
                    return False, "takeoff altitude left safety corridor"
            elif self.mode not in (Mode.LAND, Mode.EMERGENCY_LAND):
                if abs(p.d - self.hover_ref.d) > self.max_z_err:
                    return False, "altitude error exceeds limit"

        return True, ""

    # ---------------------------
    # Main state machine
    # ---------------------------

    def control_loop(self):
        if self.mode == Mode.IDLE:
            return

        # Reset command components each cycle for clean logging.
        self.exp_cmd = Vec3()
        self.hold_cmd = Vec3()
        self.final_cmd = Vec3()

        # Control loss ends the experiment without issuing a LAND/ARM command.
        # Telemetry/envelope violations under our control use native PX4 landing.
        safety_states = {
            Mode.TAKEOFF, Mode.SETTLE, Mode.POSITIVE, Mode.NEGATIVE,
            Mode.ZERO, Mode.RECENTER, Mode.HOLD
        }
        if self.mode in safety_states:
            authority, why = self.control_authority_ok()
            if not authority:
                self.transition(Mode.ABORTED, why)
            else:
                ok, why = self.safety_ok()
                if not ok:
                    self.transition(Mode.EMERGENCY_LAND, f"safety violation: {why}")

        if self.mode in (Mode.PRESTREAM, Mode.WAIT_READY):
            ok, why = self.state_ok()
            if not ok:
                self.transition(Mode.ABORTED, f"preflight telemetry invalid: {why}")
            elif self.start_from_hover and not self.is_armed():
                self.transition(Mode.ABORTED, "hover workflow disarmed")

        timeout = {
            Mode.WAIT_READY: self.ready_timeout,
            Mode.TAKEOFF: self.takeoff_timeout,
            Mode.SETTLE: self.settle_timeout,
            Mode.RECENTER: self.recenter_timeout,
        }.get(self.mode)
        if timeout is not None and self.phase_elapsed() >= timeout:
            target = Mode.ABORTED if self.mode == Mode.WAIT_READY else Mode.EMERGENCY_LAND
            self.transition(target, f"{self.mode.name} phase timeout: {self.stabilization_diagnostics()}")

        if self.mode == Mode.PRESTREAM:
            # PX4 requires an offboard control stream before OFFBOARD can be entered.
            self.final_cmd = Vec3()
            self.publish_velocity_setpoint(self.final_cmd)

            if self.phase_elapsed() >= self.t_prestream:
                self.transition(Mode.WAIT_READY, "prestream complete; waiting for ARMED+OFFBOARD")

        elif self.mode == Mode.WAIT_READY:
            # Continue zero-velocity stream while waiting for PX4 readiness.
            self.final_cmd = Vec3()
            self.publish_velocity_setpoint(self.final_cmd)

            if (self.auto_arm and self.mux_selected()
                    and bool(getattr(self.status, "pre_flight_checks_pass", True))
                    and self.now_s() - self.last_arm_request_s >= self.arm_request_interval):
                if self.start_from_hover:
                    # Never re-arm an aircraft that unexpectedly disarms in the hover workflow.
                    if not self.is_armed():
                        self.transition(Mode.ABORTED, "hover workflow disarmed")
                        return
                    self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                else:
                    self.request_offboard_and_arm()
                self.last_arm_request_s = self.now_s()

            ready, why = self.vehicle_ready()
            if ready:
                if self.start_from_hover:
                    # No extra climb. The START position itself is the hover reference.
                    self.transition(Mode.SETTLE, "already hovering: TAKEOFF skipped")
                else:
                    self.transition(Mode.TAKEOFF, "ARMED+OFFBOARD confirmed")
            elif int(self.phase_elapsed()) % 3 == 0:
                # Throttled by log output behaviour rather than command behaviour;
                # harmless if repeated.
                self.get_logger().debug(f"WAIT_READY: {why}")

        elif self.mode == Mode.TAKEOFF:
            if self.hover_ref is None:
                self.transition(Mode.EMERGENCY_LAND, "missing hover reference")
            else:
                p = self.current_position()
                if p is None:
                    self.transition(Mode.EMERGENCY_LAND, "invalid position during takeoff")
                else:
                    # NED: more-negative z is higher. Drive toward hover_ref using velocity only.
                    e = self.hover_ref.d - p.d

                    if abs(e) > self.takeoff_tolerance:
                        vd = self.height_velocity(e, self.recenter_kp_z, self.takeoff_speed)
                        self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis="D")
                        self.final_cmd = self.hold_cmd + Vec3(0.0, 0.0, vd)
                        self.takeoff_inside_since_s = None
                    else:
                        # Once near target height, weakly hold all axes and require dwell time.
                        self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis=None)
                        self.final_cmd = self.hold_cmd

                        if not self.recentered():
                            self.takeoff_inside_since_s = None
                        elif self.takeoff_inside_since_s is None:
                            self.takeoff_inside_since_s = self.experiment_now_s()

                    self.publish_velocity_setpoint(self.final_cmd)
                    if (self.takeoff_inside_since_s is not None
                            and self.experiment_now_s() - self.takeoff_inside_since_s >= self.takeoff_settle):
                        self.transition(Mode.SETTLE, "takeoff position and velocity stabilized")

        elif self.mode == Mode.SETTLE:
            self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis=None)
            self.final_cmd = self.hold_cmd
            self.publish_velocity_setpoint(self.final_cmd)

            if not self.recentered():
                self.settle_inside_since_s = None
            elif self.settle_inside_since_s is None:
                self.settle_inside_since_s = self.experiment_now_s()

            if (self.settle_inside_since_s is not None
                    and self.experiment_now_s() - self.settle_inside_since_s >= self.t_settle):
                if self.test_mode == "SI_0A":
                    self.experiment_completed = True
                    if self.auto_land:
                        self.transition(Mode.LAND, "SI-0A checkout complete")
                    else:
                        self.transition(Mode.HOLD, "SI-0A complete; holding hover")
                else:
                    self.current_axis = self.axes[self.axis_index]
                    self.transition(
                        Mode.POSITIVE,
                        f"axis={self.current_axis} repeat={self.repeat_index + 1}"
                    )

        elif self.mode == Mode.POSITIVE:
            self.exp_cmd = self.doublet_command(self.current_axis, +1.0)
            self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis=self.current_axis)
            self.final_cmd = self.exp_cmd + self.hold_cmd
            self.publish_velocity_setpoint(self.final_cmd)

            if self.phase_elapsed() >= self.t_pos:
                self.transition(Mode.NEGATIVE)

        elif self.mode == Mode.NEGATIVE:
            self.exp_cmd = self.doublet_command(self.current_axis, -1.0)
            self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis=self.current_axis)
            self.final_cmd = self.exp_cmd + self.hold_cmd
            self.publish_velocity_setpoint(self.final_cmd)

            if self.phase_elapsed() >= self.t_neg:
                self.transition(Mode.ZERO)

        elif self.mode == Mode.ZERO:
            # ZERO remains part of the excitation record: the excited axis has no
            # position feedback until ZERO ends.
            self.exp_cmd = Vec3()
            self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis=self.current_axis)
            self.final_cmd = self.hold_cmd
            self.publish_velocity_setpoint(self.final_cmd)

            if self.phase_elapsed() >= self.t_zero:
                self.transition(Mode.RECENTER)

        elif self.mode == Mode.RECENTER:
            # Excitation is over. Position correction is now enabled on all axes.
            self.hold_cmd = self.recenter_velocity(self.hover_ref)
            self.final_cmd = self.hold_cmd
            self.publish_velocity_setpoint(self.final_cmd)

            if self.recentered():
                if self.recenter_inside_since_s is None:
                    self.recenter_inside_since_s = self.experiment_now_s()
                elif self.experiment_now_s() - self.recenter_inside_since_s >= self.recenter_settle:
                    self.advance_experiment()
            else:
                self.recenter_inside_since_s = None

        elif self.mode == Mode.HOLD:
            self.hold_cmd = self.weak_hold(self.hover_ref, excited_axis=None)
            self.final_cmd = self.hold_cmd
            self.publish_velocity_setpoint(self.final_cmd)

        elif self.mode == Mode.LAND:
            self.record_command()
            self.release_mux()
            self.request_land_periodically()
            if self.status_fresh() and not self.is_armed():
                self.transition(Mode.DONE, "normal landing complete/disarmed")

        elif self.mode == Mode.EMERGENCY_LAND:
            self.record_command()
            self.release_mux()
            self.request_land_periodically()
            if self.status_fresh() and not self.is_armed():
                self.transition(Mode.DONE, "emergency landing complete/disarmed")

        elif self.mode in (Mode.DONE, Mode.ABORTED):
            if self.mode == Mode.ABORTED and self.mux_status.startswith("SYSTEM"):
                # Cover a SYSTEM selection arriving before supervision consumes
                # our abort event, without replacing another controller's source.
                self.release_mux()
            self.record_command()
            self.log_loop()
            self.close_log()

    def advance_experiment(self):
        self.completed_runs += 1
        self.repeat_index += 1

        if self.repeat_index < self.repeats:
            self.transition(Mode.SETTLE,
                            f"repeat complete; next repeat={self.repeat_index + 1}")
            return

        self.repeat_index = 0
        self.axis_index += 1

        if self.axis_index < len(self.axes):
            self.current_axis = self.axes[self.axis_index]
            self.transition(Mode.SETTLE, f"next axis={self.current_axis}")
            return

        self.experiment_completed = True
        if self.auto_land:
            self.transition(Mode.LAND, "all SI-1 runs complete")
        else:
            # Keep a controlled hover instead of abruptly dropping the Offboard stream.
            self.transition(Mode.HOLD, "all SI-1 runs complete; holding hover until LAND")

    # ---------------------------
    # CSV logging
    # ---------------------------

    def safe_vec(self, obj, field, default=(math.nan, math.nan, math.nan)):
        if obj is None or not hasattr(obj, field):
            return default
        try:
            v = getattr(obj, field)
            return float(v[0]), float(v[1]), float(v[2])
        except Exception:
            return default

    def log_loop(self):
        if self.csv_writer is None or self.mode == Mode.IDLE:
            return

        p = self.current_position()
        pos = (math.nan, math.nan, math.nan) if p is None else (p.n, p.e, p.d)

        vel = (math.nan, math.nan, math.nan)
        ts_lpos = 0
        if self.lpos is not None:
            ts_lpos = int(getattr(self.lpos, "timestamp", 0))
            if hasattr(self.lpos, "vx"):
                vel = (
                    float(getattr(self.lpos, "vx", math.nan)),
                    float(getattr(self.lpos, "vy", math.nan)),
                    float(getattr(self.lpos, "vz", math.nan)),
                )

        rpy = (math.nan, math.nan, math.nan)
        if self.att is not None:
            try:
                rpy = quat_to_euler_wxyz(self.att.q)
            except Exception:
                pass

        qd = (math.nan,) * 4
        if self.att_sp is not None and hasattr(self.att_sp, "q_d"):
            try:
                qd = tuple(float(x) for x in self.att_sp.q_d[:4])
            except Exception:
                pass

        thrust = self.safe_vec(self.thr_sp, "xyz")
        torque = self.safe_vec(self.tor_sp, "xyz")
        omega = self.safe_vec(self.angvel, "xyz")

        record = self.command_record
        if record is None:
            self.record_command()
            record = self.command_record
        now = self.now_s()
        experiment_active = (record["request_published"]
                             and record["phase"] in ("POSITIVE", "NEGATIVE", "ZERO"))
        px4_pos = self.safe_vec(self.px4_sp, "position")
        px4_vel = self.safe_vec(self.px4_sp, "velocity")

        row = {
            "ros_time_s": now,
            "experiment_time_s": self.experiment_now_s(),
            "command_experiment_time_s": record["experiment_time_s"],
            "simulation_clock_rx_age_s": (now - self.last_sim_clock_rx_s
                                           if self.last_sim_clock_rx_s is not None else math.nan),
            "status_experiment_age_s": (self.experiment_now_s() - self.last_status_experiment_s
                                         if self.last_status_experiment_s is not None else math.nan),
            "phase_elapsed_s": self.phase_elapsed(),
            "transition_reason": self.last_transition_reason,
            "px4_lpos_timestamp_us": ts_lpos,
            "experiment": self.test_mode,
            "axis": record["axis"],
            "phase": record["phase"],
            "state_phase": self.mode.name,
            "repeat": record["repeat"],
            "experiment_active": int(experiment_active),
            "experiment_completed": int(self.experiment_completed),
            "completed_runs": self.completed_runs,
            "failure_reason": self.failure_reason,
            "height_rate_d": float(getattr(self.lpos, "z_deriv", math.nan)),
            "vertical_rate_difference": (float(self.lpos.vz - getattr(self.lpos, "z_deriv", math.nan))
                                         if self.lpos is not None else math.nan),
            "height_integral_vd": self.height_integral,
            "instrumentation_complete": int(all(
                self.rx_s[name] is not None and 0.0 <= now - self.rx_s[name] <= self.state_timeout
                for name in ("att_sp", "thr_sp", "tor_sp", "angvel"))),
            "command_timestamp_us": record["command_timestamp_us"],
            "request_published": record["request_published"],
            "request_age_s": (now - record["command_timestamp_us"] * 1e-6
                              if record["request_published"] else math.nan),
            "mux_status": self.mux_status,
            "mux_rx_age_s": (now - self.last_mux_rx_s
                             if self.last_mux_rx_s is not None else math.nan),
            "px4_pos_n": px4_pos[0], "px4_pos_e": px4_pos[1], "px4_pos_d": px4_pos[2],
            "px4_vn": px4_vel[0], "px4_ve": px4_vel[1], "px4_vd": px4_vel[2],
            "px4_yaw_rad": float(getattr(self.px4_sp, "yaw", math.nan)),

            "exp_vn": record["exp"][0], "exp_ve": record["exp"][1], "exp_vd": record["exp"][2],
            "hold_vn": record["hold"][0], "hold_ve": record["hold"][1], "hold_vd": record["hold"][2],
            "final_vn": record["final"][0], "final_ve": record["final"][1], "final_vd": record["final"][2],

            "pos_n": pos[0], "pos_e": pos[1], "pos_d": pos[2],
            "vel_n": vel[0], "vel_e": vel[1], "vel_d": vel[2],

            "roll_rad": rpy[0], "pitch_rad": rpy[1], "yaw_rad": rpy[2],

            "attsp_qd_w": qd[0], "attsp_qd_x": qd[1],
            "attsp_qd_y": qd[2], "attsp_qd_z": qd[3],

            "thrust_sp_x": thrust[0], "thrust_sp_y": thrust[1], "thrust_sp_z": thrust[2],
            "torque_sp_x": torque[0], "torque_sp_y": torque[1], "torque_sp_z": torque[2],
            "p_rad_s": omega[0], "q_rad_s": omega[1], "r_rad_s": omega[2],
        }
        for name in LOG_STREAMS:
            obj = getattr(self, name)
            label = "output_sp" if name == "px4_sp" else name
            row[f"px4_{label}_timestamp_us"] = int(getattr(obj, "timestamp", 0))
            # Zero means the installed message schema has no sample timestamp.
            row[f"px4_{label}_timestamp_sample_us"] = int(getattr(obj, "timestamp_sample", 0))
            received = self.rx_s[name]
            row[f"{name}_rx_age_s"] = now - received if received is not None else math.nan

        self.csv_writer.writerow(row)
        # Flush frequently so an interrupted flight does not lose the experiment log.
        self.csv_file.flush()

    def close_log(self):
        if self.csv_file is not None:
            try:
                self.csv_file.flush()
                self.csv_file.close()
            finally:
                self.csv_file = None
                self.csv_writer = None
                self.get_logger().info(f"Log closed: {self.log_path}")


def main(args=None):
    rclpy.init(args=args)
    node = SysIdExperiment()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_log()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
