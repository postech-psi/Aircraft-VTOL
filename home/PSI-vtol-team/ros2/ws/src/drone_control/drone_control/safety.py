from __future__ import annotations

import json
import math
import time
from .clock_utils import node_time_s
from .px4_compat import airspeed_sensor_valid
from typing import Optional

import rclpy
from px4_msgs.msg import (
    AirspeedValidated,
    TrajectorySetpoint,
    SensorCombined,
    VehicleAttitude,
    VehicleCommand,
    VehicleCommandAck,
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
from .dtc_safety import DtcSafetyMethods, finite_json_float


from .emergency_descent import EmergencyDescent


class SafetyMonitor(EmergencyDescent, Node, DtcSafetyMethods):

    def __init__(self) -> None:
        super().__init__("safety")
        self.init_descent()

        # ==================================================
        # 안전 판정 파라미터
        # ==================================================

        self.declare_parameter("land_status_timeout_s", 2.0,)
        self.last_vehicle_status_stamp = 0.0

        self.armed_seen_since_disarm = False

        # 비상착륙 중 Status가 끊겨도
        # 근접 지면 강제 DISARM을 허용할지 저장
        self.emergency_disarm_authorized = False

        # roll 또는 pitch 절댓값이 이 각도를 넘으면 위험 후보
        self.declare_parameter(
            "max_tilt_deg",
            40.0,
        )

        # roll 또는 pitch 각속도가 이 값을 넘으면 위험 후보
        self.declare_parameter(
            "max_roll_pitch_rate_deg_s",
            120.0,
        )

        # 기울기 초과가 이 시간 이상 지속되어야 비상착륙
        self.declare_parameter(
            "tilt_confirm_s",
            0.40,
        )

        # 각속도 초과가 이 시간 이상 지속되어야 비상착륙
        self.declare_parameter(
            "rate_confirm_s",
            0.25,
        )

        # Arm 직후 순간적인 기체 움직임은 감시하지 않음
        self.declare_parameter(
            "arming_grace_s",
            2.0,
        )

        # 자세 데이터가 이 시간 이상 갱신되지 않으면 stale 처리
        self.declare_parameter(
            "sensor_timeout_s",
            0.50,
        )

        # 비상 LAND 명령 재전송 간격
        self.declare_parameter(
            "land_retry_s",
            0.50,
        )

        # SAFETY_OK 상태 출력 주기
        self.declare_parameter(
            "status_period_s",
            1.00,
        )

        # 비상착륙 시 지면의 Local NED Z 좌표
        self.declare_parameter(
            "emergency_ground_z_ned",
            0.0,
        )

        # 지면과의 Z 오차가 이 값 이하면 DISARM
        self.declare_parameter(
            "emergency_disarm_z_error_m",
            0.20,
        )

        # DISARM할 때 허용하는 최대 수직속도
        self.declare_parameter(
            "emergency_disarm_max_vz_mps",
            0.15,
        )

        self.declare_parameter(
            "emergency_disarm_confirm_s",
            0.25,
        )

        self.declare_parameter(
            "vehicle_status_timeout_s",
            1.5,
        )

        # ==================================================
        # 파라미터 읽기
        # ==================================================

        self.land_status_timeout_s = float(self.get_parameter("land_status_timeout_s").value)

        self.max_tilt_rad = math.radians(
            float(
                self.get_parameter(
                    "max_tilt_deg"
                ).value
            )
        )

        self.max_roll_pitch_rate_rad_s = math.radians(
            float(
                self.get_parameter(
                    "max_roll_pitch_rate_deg_s"
                ).value
            )
        )

        self.tilt_confirm_s = float(
            self.get_parameter(
                "tilt_confirm_s"
            ).value
        )

        self.rate_confirm_s = float(
            self.get_parameter(
                "rate_confirm_s"
            ).value
        )

        self.arming_grace_s = float(
            self.get_parameter(
                "arming_grace_s"
            ).value
        )

        self.sensor_timeout_s = float(
            self.get_parameter(
                "sensor_timeout_s"
            ).value
        )

        self.land_retry_s = float(
            self.get_parameter(
                "land_retry_s"
            ).value
        )

        self.status_period_s = float(
            self.get_parameter(
                "status_period_s"
            ).value
        )

        self.emergency_ground_z_ned = float(
            self.get_parameter(
                "emergency_ground_z_ned"
            ).value
        )

        self.emergency_disarm_z_error_m = float(
            self.get_parameter(
                "emergency_disarm_z_error_m"
            ).value
        )

        self.emergency_disarm_max_vz_mps = float(
            self.get_parameter(
                "emergency_disarm_max_vz_mps"
            ).value
        )

        self.emergency_disarm_confirm_s = float(
            self.get_parameter(
                "emergency_disarm_confirm_s"
            ).value
        )

        self.vehicle_status_timeout_s = float(
            self.get_parameter(
                "vehicle_status_timeout_s"
            ).value
        )

        self.validate_parameters()

        # ==================================================
        # 현재 자세 및 각속도
        # ==================================================

        self.roll = 0.0
        self.pitch = 0.0

        self.roll_rate = 0.0
        self.pitch_rate = 0.0

        # 마지막으로 정상 자세 데이터를 받은 시간
        self.last_attitude_stamp = 0.0

        # 마지막으로 정상 각속도 데이터를 받은 시간
        self.last_rate_stamp = 0.0

        self.last_land_detected_stamp = 0.0

        # ==================================================
        # PX4 및 미션 상태
        # ==================================================

        self.arming_state = (
            VehicleStatus.ARMING_STATE_DISARMED
        )

        # 아직 land detector 메시지를 받지 않았으면 None
        self.vehicle_landed: Optional[bool] = None

        self.current_z: Optional[float] = None
        self.current_vz: Optional[float] = None
        self.last_local_position_stamp = 0.0
        self.emergency_ground_z_valid = False
        self.disarm_command_sent = False
        self.last_disarm_command_stamp = 0.0

        self.mission_state = "INACTIVE"

        # Arm된 시간
        self.armed_since: Optional[float] = None

        # 기울기 초과가 시작된 시간
        self.tilt_bad_since: Optional[float] = None

        # 각속도 초과가 시작된 시간
        self.rate_bad_since: Optional[float] = None

        self.near_ground_since: Optional[float] = None

        # ==================================================
        # 비상착륙 상태
        # ==================================================

        self.emergency_active = False
        self.emergency_reason = ""

        self.last_land_command_stamp = 0.0
        self.last_status_stamp = 0.0

        # ==================================================
        # QoS
        # ==================================================

        qos_sub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        qos_pub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # PX4 subscriptions
        # ==================================================

        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            "/fmu/out/vehicle_attitude",
            self.attitude_callback,
            qos_sub,
        )

        self.angular_velocity_sub = self.create_subscription(
            SensorCombined,
            "/fmu/out/sensor_combined",
            self.angular_velocity_callback,
            qos_sub,
        )

        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status",
            self.vehicle_status_callback,
            qos_sub,
        )

        self.land_detected_sub = self.create_subscription(
            VehicleLandDetected,
            "/fmu/out/vehicle_land_detected",
            self.land_detected_callback,
            qos_sub,
        )

        self.command_ack_sub = self.create_subscription(
            VehicleCommandAck,
            "/fmu/out/vehicle_command_ack",
            self.command_ack_callback,
            qos_sub,
        )

        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.local_position_callback,
            qos_sub,
        )

        # ==================================================
        # Mission subscriptions
        # ==================================================

        self.mission_state_sub = self.create_subscription(
            String,
            "/mission/state",
            self.mission_state_callback,
            10,
        )

        self.emergency_command_sub = self.create_subscription(
            String,
            "/mission/emergency",
            self.emergency_command_callback,
            10,
        )

        # ==================================================
        # Publishers
        # ==================================================

        # supervision을 FAILSAFE로 전환
        self.abort_pub = self.create_publisher(
            String,
            "/mission/abort",
            10,
        )

        # PX4에 NAV_LAND 명령 전송
        self.command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_pub,
        )

        # 안전 상태 출력
        self.status_pub = self.create_publisher(
            String,
            "/safety_monitor/status",
            10,
        )

        # Existing q_safety checks remain; VTOL recovery uses the same timer.
        self.init_vtol_safety(qos_sub, qos_pub)
        self.init_dtc_safety(qos_sub, qos_pub)

        # 20Hz 안전 감시
        self.timer = self.create_timer(
            0.05,
            self.control_loop,
        )

        self.get_logger().info(
            "Safety monitor started: "
            "VTOL G/corridor monitoring and MC return-home landing enabled; "
            "PX4 retains motor blending and auto-disarm."
        )

    # ==================================================
    # Parameter validation
    # ==================================================
    def local_position_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        if not self.accept_sample('local', msg):
            return
        self.descent_local = msg
        self.local_valid = bool(msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid)
        values = [float(getattr(msg, name)) for name in ('x', 'y', 'z', 'vx', 'vy', 'vz', 'heading')]
        self.local_valid = self.local_valid and all(math.isfinite(v) for v in values)
        frame = (msg.xy_reset_counter, msg.z_reset_counter, msg.heading_reset_counter,
                 getattr(msg, 'ref_timestamp', 0))
        if self.local_frame is not None and frame != self.local_frame:
            if frame[:2] != self.local_frame[:2] or frame[3] != self.local_frame[3]:
                self.emergency_home_valid = False
                self.emergency_ground_z_valid = False
            self.transition_plan = None
        self.local_frame = frame
        if not self.local_valid:
            return
        self.current_pos = values[:3]
        self.current_vel = values[3:6]
        self.current_yaw = values[6]
        z = float(msg.z)
        vz = float(msg.vz)

        if not (
            math.isfinite(z)
            and math.isfinite(vz)
        ):
            return

        self.current_z = z
        self.current_vz = vz
        self.last_local_position_stamp = (
            node_time_s(self)
        )

        # 기체가 Disarm 상태일 때의 현재 z를
        # 다음 비행의 물리적 지면 기준으로 사용한다.
        #
        # 예:
        # PX4 Local NED 지면 z = -4.20
        # → emergency_ground_z_ned = -4.20
        #
        # Arm 이후에는 이 값을 더 이상 변경하지 않는다.
        if (
            self.arming_state
            == VehicleStatus.ARMING_STATE_DISARMED
            and not self.emergency_active
        ):
            self.emergency_ground_z_ned = z
            self.emergency_ground_z_valid = True

    def validate_parameters(self) -> None:
        positive_values = {
            "max_tilt_deg": math.degrees(
                self.max_tilt_rad
            ),
            "max_roll_pitch_rate_deg_s": math.degrees(
                self.max_roll_pitch_rate_rad_s
            ),
            "tilt_confirm_s": self.tilt_confirm_s,
            "rate_confirm_s": self.rate_confirm_s,
            "arming_grace_s": self.arming_grace_s,
            "sensor_timeout_s": self.sensor_timeout_s,
            "land_retry_s": self.land_retry_s,
            "status_period_s": self.status_period_s,
            "emergency_disarm_z_error_m":
                self.emergency_disarm_z_error_m,

            "emergency_disarm_max_vz_mps":
                self.emergency_disarm_max_vz_mps,

            "emergency_disarm_confirm_s":
                self.emergency_disarm_confirm_s,
            "land_status_timeout_s":
                self.land_status_timeout_s,

        
        }

        for name, value in positive_values.items():
            if value <= 0.0:
                raise ValueError(
                    f"{name} must be positive"
                )

        if self.max_tilt_rad >= math.radians(90.0):
            raise ValueError(
                "max_tilt_deg must be less than "
                "90 degrees"
            )

    def now_us(self) -> int:
        return int(
            self.get_clock().now().nanoseconds
            / 1000
        )

    # ==================================================
    # Vehicle attitude
    # ==================================================

    def attitude_callback(
        self,
        msg: VehicleAttitude,
    ) -> None:
        if not self.accept_sample('attitude', msg):
            return
        self.last_attitude_stamp = 0.0
        self.attitude_q = None
        if len(msg.q) < 4:
            return

        # PX4 quaternion 순서:
        # q = [w, x, y, z]
        w = float(msg.q[0])
        x = float(msg.q[1])
        y = float(msg.q[2])
        z = float(msg.q[3])

        if not all(
            math.isfinite(value)
            for value in (w, x, y, z)
        ):
            return

        norm = math.sqrt(w*w + x*x + y*y + z*z)
        if not 0.9 <= norm <= 1.1:
            self.last_attitude_stamp = 0.0
            self.attitude_q = None
            return
        w, x, y, z = [v / norm for v in (w, x, y, z)]
        self.attitude_q = (w, x, y, z)
        self.attitude_sample_us = int(msg.timestamp)

        # Quaternion -> roll
        sin_roll = 2.0 * (
            w * x
            + y * z
        )

        cos_roll = 1.0 - 2.0 * (
            x * x
            + y * y
        )

        self.roll = math.atan2(
            sin_roll,
            cos_roll,
        )

        # Quaternion -> pitch
        sin_pitch = 2.0 * (
            w * y
            - z * x
        )

        sin_pitch = max(
            -1.0,
            min(1.0, sin_pitch),
        )

        self.pitch = math.asin(
            sin_pitch
        )

        self.last_attitude_stamp = (
            node_time_s(self)
        )


    # ==================================================
    # Vehicle angular velocity
    # ==================================================

    def angular_velocity_callback(
        self,
        msg: SensorCombined,
    ) -> None:
        if not self.accept_sample('sensor', msg):
            return
        self.acceleration_callback(msg)
        self.last_rate_stamp = 0.0
        if len(msg.gyro_rad) < 3:
            return

        # SensorCombined의 gyro_rad는
        # body FRD 좌표계 각속도이며 단위는 rad/s
        roll_rate = float(msg.gyro_rad[0])
        pitch_rate = float(msg.gyro_rad[1])

        if not (
            math.isfinite(roll_rate)
            and math.isfinite(pitch_rate)
        ):
            return

        # Low-pass with the same time constant as the acceleration (see imu_filter_tau_s).
        now = node_time_s(self)
        dt = now - getattr(self, 'rate_filter_at', 0.0)
        if 0.0 < dt < 0.2:
            k = -math.expm1(-dt / self.imu_filter_tau_s)
            roll_rate = self.roll_rate + k*(roll_rate - self.roll_rate)
            pitch_rate = self.pitch_rate + k*(pitch_rate - self.pitch_rate)
        self.rate_filter_at = now
        self.roll_rate = roll_rate
        self.pitch_rate = pitch_rate
        self.last_rate_stamp = now

    # ==================================================
    # Vehicle status
    # ==================================================

    def vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
        if not self.accept_sample('status', msg):
            return
        self.descent_status = msg
        self.vehicle_type = int(msg.vehicle_type)
        self.in_transition_mode = bool(msg.in_transition_mode)
        self.in_transition_to_fw = bool(msg.in_transition_to_fw)
        self.nav_state = int(msg.nav_state)
        self.px4_failsafe = bool(msg.failsafe)
        self.last_vehicle_status_stamp = node_time_s(self)

        previous_state = self.arming_state

        self.arming_state = int(
            msg.arming_state
        )

        just_armed = (
            self.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
            and previous_state
            != VehicleStatus.ARMING_STATE_ARMED
        )

        just_disarmed = (
            self.arming_state
            == VehicleStatus.ARMING_STATE_DISARMED
            and previous_state
            != VehicleStatus.ARMING_STATE_DISARMED
        )

        # ARMED를 한 번이라도 정상적으로 확인했음을 기억한다.
        if just_armed:
            self.armed_seen_since_disarm = True
            if not self.emergency_active:
                self.emergency_home_valid = self.local_position_is_fresh(node_time_s(self))
                self.emergency_home = list(self.current_pos) if self.emergency_home_valid else None
                self.emergency_phase = 'IDLE'
                self.transition_plan = None

        if just_armed and self.emergency_active:
            # 실제 ARMED 상태를 새로 확인했으므로,
            # 이후 Status가 끊겨도 근접 지면 DISARM을 허용한다.
            self.armed_seen_since_disarm = True
            self.emergency_disarm_authorized = True

            self.last_land_command_stamp = 0.0

            self.get_logger().fatal(
                "Vehicle re-armed during emergency. "
                "Keeping emergency landing active."
            )

            return

        # 새 미션에서 Arm되면 안전감시 상태 초기화
        if just_armed:
            now = node_time_s(self)

            self.disarm_command_sent = False
            self.last_disarm_command_stamp = 0.0
            self.near_ground_since = None
            self.armed_since = now

            # Arm 순간의 현재 z를 지면 기준으로 최종 확정한다.
            position_fresh = (
                self.current_z is not None
                and self.last_local_position_stamp > 0.0
                and (
                    now - self.last_local_position_stamp
                    <= self.sensor_timeout_s
                )
            )

            if position_fresh:
                self.emergency_ground_z_ned = float(
                    self.current_z
                )
                self.emergency_ground_z_valid = True

                self.get_logger().warn(
                    "Emergency ground reference captured "
                    "at ARM: "
                    f"ground_z_ned="
                    f"{self.emergency_ground_z_ned:.3f}"
                )

            else:
                # 기준을 알 수 없는 상태에서는
                # 잘못된 z=0을 사용해 공중 DISARM하지 않는다.
                self.emergency_ground_z_valid = False

                self.get_logger().error(
                    "Emergency ground reference could "
                    "not be captured at ARM because "
                    "local position is unavailable or stale."
                )

            self.emergency_active = False
            self.emergency_reason = ""

            self.last_land_command_stamp = 0.0

            self.reset_detection()

            self.get_logger().info(
                "Vehicle armed. "
                "Safety monitoring grace period started."
            )

        # 비상착륙 후 Disarm되면 완료 처리
        if just_disarmed:
            self.emergency_phase = 'IDLE'
            self.emergency_home_valid = False
            self.transition_plan = None
            self.disarm_command_sent = False
            self.last_disarm_command_stamp = 0.0
            self.near_ground_since = None
            self.armed_seen_since_disarm = False
            self.emergency_disarm_authorized = False
            if self.emergency_active:
                self.get_logger().warn(
                    "Emergency landing finished: "
                    "vehicle is DISARMED."
                )

                self.publish_status(
                    "EMERGENCY_LANDING_COMPLETE|"
                    f"{self.emergency_reason}"
                )

            self.armed_since = None

            self.emergency_active = False
            self.emergency_reason = ""

            self.reset_detection()
            self.near_ground_since = None

    # ==================================================
    # Land detector
    # ==================================================

    def land_detected_callback(
        self,
        msg: VehicleLandDetected,
    ) -> None:
        self.update_descent_contact(msg.landed, node_time_s(self))
        self.vehicle_landed = bool(
            msg.landed
        )

        self.last_land_detected_stamp = (node_time_s(self))

    # ==================================================
    # Mission state
    # ==================================================

    def mission_state_callback(
        self,
        msg: String,
    ) -> None:
        raw_state = msg.data.strip().upper()
        state_name = raw_state.split("|", 1)[0]

        self.mission_state = state_name

        if (
            state_name == "FAILSAFE"
            and not self.emergency_active
        ):
            airborne_by_z = (
                self.current_z is not None
                and self.emergency_ground_z_valid
                and abs(
                    self.current_z
                    - self.emergency_ground_z_ned
                ) >= 0.50
            )

            flight_started = (
                self.armed_seen_since_disarm
                or self.arming_state
                == VehicleStatus.ARMING_STATE_ARMED
                or airborne_by_z
            )

            # START 전 또는 ARM 전의 일시적인 FAILSAFE는
            # PX4 LAND로 연결하지 않는다.
            if not flight_started:
                self.get_logger().warn(
                    "Pre-arm FAILSAFE ignored: "
                    "vehicle has not been armed or airborne."
                )

                self.publish_status(
                    "PREARM_FAILSAFE_IGNORED"
                )
                return

            self.trigger_emergency(
                "mission manager entered FAILSAFE"
            )

    # ==================================================
    # PX4 command acknowledgement
    # ==================================================

    def command_ack_callback(
        self,
        msg: VehicleCommandAck,
    ) -> None:
        command = int(msg.command)
        result = int(msg.result)

        if command in (VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION,
                       VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 17):
            if self.emergency_active and result not in (0, 1, 5):
                self.emergency_command_rejected = True
                self.get_logger().error(f'PX4 rejected emergency command {command}: {result}')
            return

        if command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            command_name = "NAV_LAND"

        elif (
            command
            == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        ):
            command_name = "ARM_DISARM"

        else:
            return

        if result == 0:
            self.get_logger().warn(
                f"PX4 accepted {command_name} command."
            )

        elif result == 5:
            self.get_logger().warn(
                f"PX4 is executing {command_name} command."
            )

        else:
            self.get_logger().error(
                f"PX4 rejected {command_name} command: "
                f"result={result}"
            )

    # ==================================================
    # Manual Emergency landing command
    # ==================================================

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
        raw_command = msg.data

        command = self.normalize_command(
            raw_command
        )

        accepted_commands = {
            "EMERGENCY LANDING",
            "EMERGENCY LAND",
            "LAND NOW",
            "비상 착륙",
            "비상착륙",
        }

        if command not in accepted_commands:
            self.get_logger().warn(
                "Unknown emergency command: "
                f"{raw_command!r}"
            )

            return

        if (
            self.arming_state
            != VehicleStatus.ARMING_STATE_ARMED
        ):
            self.get_logger().warn(
                "Emergency landing command received, "
                "but the vehicle is not armed."
            )

        self.trigger_emergency(
            "manual Emergency landing command"
        )

    # ==================================================
    # Detection reset
    # ==================================================

    def reset_detection(self) -> None:
        self.tilt_bad_since = None
        self.rate_bad_since = None


    # ==================================================
    # Status publishing
    # ==================================================

    def publish_status(
        self,
        text: str,
    ) -> None:
        msg = String()
        msg.data = text

        self.status_pub.publish(
            msg
        )

    # ==================================================
    # Mission FAILSAFE request
    # ==================================================

    def request_mission_failsafe(
        self,
        reason: str,
    ) -> None:
        msg = String()

        msg.data = (
            f"FAILSAFE|{reason}"
        )

        self.abort_pub.publish(
            msg
        )

        self.get_logger().error(
            "Mission FAILSAFE requested: "
            f"{reason}"
        )

    # ==================================================
    # PX4 NAV_LAND request
    # ==================================================

    def request_land(self) -> None:
        now = node_time_s(self)

        if (
            now - self.last_land_command_stamp
            < self.land_retry_s
        ):
            return

        self.last_land_command_stamp = now

        msg = VehicleCommand()

        msg.timestamp = self.now_us()

        msg.command = (
            VehicleCommand.VEHICLE_CMD_NAV_LAND
        )

        # 특정 위도/경도 목표를 지정하지 않고
        # 현재 위치에서 PX4 LAND 모드 실행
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

        self.command_pub.publish(
            msg
        )

        self.get_logger().error(
            "Emergency NAV_LAND command sent."
        )

    def trigger_emergency(
        self,
        reason: str,
    ) -> None:
        if (self.vehicle_status_is_fresh(node_time_s(self)) and
                self.arming_state == VehicleStatus.ARMING_STATE_DISARMED and
                not self.armed_seen_since_disarm):
            self.publish_status('PREARM_EMERGENCY_CLEARED')
            return
        if self.dtc_before_emergency(reason):
            return
        # 이미 비상착륙이 실행 중이면 중복 실행하지 않음
        if self.emergency_active:
            return

        self.reset_descent()
        self.emergency_active = True
        self.emergency_reason = reason


        self.emergency_disarm_authorized = (
            self.armed_seen_since_disarm
            or self.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )
        self.reset_detection()

        self.get_logger().fatal(
            "Emergency landing triggered: "
            f"{reason}"
        )

        self.publish_status(
            f"EMERGENCY_LANDING|{reason}"
        )

        # 기존 generator/vertiport 제어 중지
        self.request_mission_failsafe(
            reason
        )

        self.emergency_phase = 'MC_RECOVERY'
        self.emergency_started_at = node_time_s(self)
        self.emergency_phase_at = self.emergency_started_at
        self.emergency_last_tick = self.emergency_started_at
        self.emergency_last_command = {}
        self.emergency_command_rejected = False
        self.emergency_velocity = None
        self.emergency_acceleration = [0.0] * 3
        self.emergency_stable_since = None
        self.emergency_stream_since = None
        self.emergency_z = (min(self.current_z, self.emergency_home[2] - self.emergency_min_height_m)
                            if self.emergency_home_valid and self.current_z is not None else self.current_z)
        self.publish_status('EMERGENCY_MC_RECOVERY|' + reason)
        self.emergency_control_loop(self.emergency_started_at)


    def vehicle_status_is_fresh(
        self,
        now: float,
    ) -> bool:
        return (
            self.last_vehicle_status_stamp > 0.0
            and 0.0 <= now - self.last_vehicle_status_stamp <= self.vehicle_status_timeout_s
        )

    # ==================================================
    # Sensor freshness
    # ==================================================

    def sensors_are_fresh(
        self,
        now: float,
    ) -> bool:
        attitude_fresh = (
            self.last_attitude_stamp > 0.0
            and 0.0 <= now - self.last_attitude_stamp <= self.sensor_timeout_s
        )

        rate_fresh = (
            self.last_rate_stamp > 0.0
            and 0.0 <= now - self.last_rate_stamp <= self.sensor_timeout_s
        )

        return (
            attitude_fresh
            and rate_fresh
        )

    # ==================================================
    # Normal status
    # ==================================================

    def publish_normal_status(
        self,
        now: float,
    ) -> None:
        if (
            now - self.last_status_stamp
            < self.status_period_s
        ):
            return

        self.last_status_stamp = now

        status_age = (
            now - self.last_vehicle_status_stamp
            if self.last_vehicle_status_stamp > 0.0
            else math.inf
        )

        attitude_age = (
            now - self.last_attitude_stamp
            if self.last_attitude_stamp > 0.0
            else math.inf
        )

        rate_age = (
            now - self.last_rate_stamp
            if self.last_rate_stamp > 0.0
            else math.inf
        )

        land_age = (
            now - self.last_land_detected_stamp
            if self.last_land_detected_stamp > 0.0
            else math.inf
        )

        self.publish_status(
            "SAFETY_OK|"
            f"state={self.mission_state}|"
            f"arming={self.arming_state}|"
            f"landed={self.vehicle_landed}|"
            f"status_age={status_age:.2f}|"
            f"attitude_age={attitude_age:.2f}|"
            f"rate_age={rate_age:.2f}|"
            f"land_age={land_age:.2f}|"
            f"roll={math.degrees(self.roll):.1f}|"
            f"pitch={math.degrees(self.pitch):.1f}|"
            f"p={math.degrees(self.roll_rate):.1f}|"
            f"q={math.degrees(self.pitch_rate):.1f}"
        )

    # ==================================================
    # Main safety loop
    # ==================================================

    def control_loop(self) -> None:
        now = node_time_s(self)
        self.dtc_update(now)

        # ==================================================
        # 비상착륙 진행 중
        # ==================================================
        if self.emergency_active:
            status_fresh = self.vehicle_status_is_fresh(now)

            disarmed_confirmed = (
                status_fresh
                and self.arming_state
                == VehicleStatus.ARMING_STATE_DISARMED
            )

            if disarmed_confirmed:
                # ARM 전에 잘못 걸린 emergency는 해제한다.
                if not self.armed_seen_since_disarm:
                    self.get_logger().warn(
                        "Clearing pre-arm emergency because "
                        "the vehicle is confirmed DISARMED."
                    )
                    self.emergency_active = False
                    self.emergency_reason = ""
                    self.last_land_command_stamp = 0.0
                    self.publish_status(
                        "PREARM_EMERGENCY_CLEARED"
                    )
                return

            land_status_fresh = (
                self.last_land_detected_stamp > 0.0
                and (
                    now - self.last_land_detected_stamp
                    <= self.land_status_timeout_s
                )
            )

            landed_confirmed = (
                land_status_fresh
                and self.vehicle_landed is True
            )

            if landed_confirmed and self.emergency_phase != 'DESCENT':
                # PX4 land detector가 실제 착륙을 확인했다.
                # 강제 DISARM은 보내지 않고 COM_DISARM_LAND에
                # 의한 PX4 자동 DISARM을 기다린다.
                self.publish_status(
                    "EMERGENCY_LANDED_WAITING_AUTO_DISARM"
                )
                return

            self.emergency_control_loop(now)
            return

        # ==================================================
        # DISARM 상태에서는 감시하지 않음
        # ==================================================
        if (
            self.arming_state
            != VehicleStatus.ARMING_STATE_ARMED
        ):
            self.reset_detection()
            return

        # ==================================================
        # Land detector freshness
        # ==================================================
        land_status_fresh = (
            self.last_land_detected_stamp > 0.0
            and (
                now
                - self.last_land_detected_stamp
                <= self.land_status_timeout_s
            )
        )

        landed_confirmed = (
            land_status_fresh
            and self.vehicle_landed is True
        )

        if landed_confirmed:
            self.reset_detection()
            return

        if self.monitor_transition(now):
            return

        # ==================================================
        # ARM 직후 grace period
        # ==================================================
        if (
            self.armed_since is None
            or (
                now - self.armed_since
                < self.arming_grace_s
            )
        ):
            self.reset_detection()
            return

        # 지면 기준으로 0.5m 이상 상승했는지 확인
        airborne_confirmed = (
            self.current_z is not None
            and self.emergency_ground_z_valid
            and abs(
                self.current_z
                - self.emergency_ground_z_ned
            ) >= 0.50
        )

        # ==================================================
        # 자세·각속도 데이터 freshness
        # ==================================================
        if not self.sensors_are_fresh(now):
            self.reset_detection()

            if airborne_confirmed:
                self.trigger_emergency(
                    "attitude or angular velocity data stale"
                )
            else:
                self.publish_status(
                    "SAFETY_SENSOR_STALE_ON_GROUND_IGNORED"
                )

            return

        # --------------------------------------------------
        # 현재 기울기 및 각속도 계산
        # --------------------------------------------------
        tilt = max(
            abs(self.roll),
            abs(self.pitch),
        )

        roll_pitch_rate = max(
            abs(self.roll_rate),
            abs(self.pitch_rate),
        )

        # --------------------------------------------------
        # 기울기 임계값 초과 시간 측정
        # --------------------------------------------------
        if tilt > self.max_tilt_rad:
            if self.tilt_bad_since is None:
                self.tilt_bad_since = now
        else:
            self.tilt_bad_since = None

        # --------------------------------------------------
        # 각속도 임계값 초과 시간 측정
        # --------------------------------------------------
        if (
            roll_pitch_rate
            > self.max_roll_pitch_rate_rad_s
        ):
            if self.rate_bad_since is None:
                self.rate_bad_since = now
        else:
            self.rate_bad_since = None

        # --------------------------------------------------
        # 지속시간 조건 검사
        # --------------------------------------------------
        tilt_confirmed = (
            self.tilt_bad_since is not None
            and (
                now - self.tilt_bad_since
                >= self.tilt_confirm_s
            )
        )

        rate_confirmed = (
            self.rate_bad_since is not None
            and (
                now - self.rate_bad_since
                >= self.rate_confirm_s
            )
        )

        # --------------------------------------------------
        # 비정상 기울기
        # --------------------------------------------------
        if tilt_confirmed:
            self.trigger_emergency(
                "excessive tilt: "
                f"roll={math.degrees(self.roll):.1f} deg, "
                f"pitch={math.degrees(self.pitch):.1f} deg"
            )

            return

        # --------------------------------------------------
        # 비정상 roll/pitch 각속도
        # --------------------------------------------------
        if rate_confirmed:
            self.trigger_emergency(
                "excessive roll/pitch rate: "
                f"p={math.degrees(self.roll_rate):.1f} deg/s, "
                f"q={math.degrees(self.pitch_rate):.1f} deg/s"
            )

            return

        if not self.g_limited:
            self.publish_normal_status(now)


    # ==================================================
    # Standard VTOL transition guard / emergency recovery
    # ==================================================
    def init_vtol_safety(self, qos_sub, qos_pub) -> None:
        defaults = {
            'max_extra_acceleration_g': 0.3,
            'abort_extra_acceleration_g': 0.4,
            'g_hysteresis': 0.02,
            'acceleration_attitude_skew_s': 0.10,
            # Low-pass time constant for the raw sensor_combined accel/gyro used by
            # the G and oscillation warnings. Raw samples carry 1-2 m/s^2 and ~5 deg/s
            # of motor vibration, which tripped DTC freeze in steady hover (12/4 m5).
            'imu_filter_tau_s': 0.1,
            'transition_max_deceleration_mps2': 2.0,
            'transition_max_acceleration_mps2': 2.0,
            'transition_reaction_s': 0.5,
            'transition_distance_margin_m': 10.0,
            'transition_completion_s': 1.0,
            'transition_tailwind_bound_mps': 0.0,
            'transition_max_altitude_loss_m': 5.0,
            'emergency_return_speed_mps': 3.0,
            'emergency_vertical_speed_mps': 0.6,
            'emergency_acceleration_mps2': 2.0,
            'emergency_jerk_mps3': 2.0,
            'emergency_min_height_m': 5.0,
            'emergency_max_height_m': 60.0,
            'emergency_return_radius_m': 400.0,
            'emergency_arrival_xy_m': 2.0,
            'emergency_arrival_z_m': 1.0,
            'emergency_arrival_speed_mps': 0.5,
            'emergency_stable_s': 1.0,
            'emergency_mc_timeout_s': 20.0,
            'emergency_brake_timeout_s': 40.0,
            'emergency_return_timeout_s': 240.0,
            'emergency_command_retry_s': 1.0,
            'emergency_offboard_prestream_s': 1.1,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value < 0 or (value == 0 and name != 'transition_tailwind_bound_mps'):
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        self.declare_parameter('allow_relaxed_simulation_limits', False)
        relaxed = (bool(self.get_parameter('allow_relaxed_simulation_limits').value)
                   and bool(self.get_parameter('use_sim_time').value))
        warning_max, abort_max = (0.6, 0.8) if relaxed else (0.3, 0.4)
        if not (0 < self.max_extra_acceleration_g <= warning_max
                and self.max_extra_acceleration_g < self.abort_extra_acceleration_g <= abort_max):
            raise ValueError('G limits exceed the selected hardware/simulation profile')
        self.gravity_mps2 = 9.80665
        self.max_extra_acceleration_mps2 = self.max_extra_acceleration_g * self.gravity_mps2
        for name in ('transition_max_deceleration_mps2', 'transition_max_acceleration_mps2',
                     'emergency_acceleration_mps2'):
            if getattr(self, name) > self.max_extra_acceleration_mps2:
                raise ValueError(f'{name} exceeds the additional acceleration budget')
        if self.g_hysteresis >= self.max_extra_acceleration_g:
            raise ValueError('g_hysteresis must be smaller than the G limit')
        if self.emergency_min_height_m >= self.emergency_max_height_m:
            raise ValueError('invalid return altitude range')
        self.current_pos = None
        self.current_vel = None
        self.current_yaw = math.nan
        self.local_valid = False
        self.local_frame = None
        self.attitude_q = None
        self.attitude_sample_us = 0
        self.sample_stamps = {}
        self.extra_acceleration_g = math.nan
        self.extra_acceleration_body = None
        self.imu_filter_sample_us = 0
        self.last_acceleration_stamp = 0.0
        self.g_limited = False
        self.vehicle_type = 0
        self.in_transition_mode = False
        self.in_transition_to_fw = False
        self.nav_state = 0
        self.px4_failsafe = False
        self.emergency_home = None
        self.emergency_home_valid = False
        self.emergency_phase = 'IDLE'
        self.emergency_started_at = 0.0
        self.emergency_phase_at = 0.0
        self.emergency_last_tick = 0.0
        self.emergency_velocity = None
        self.emergency_acceleration = [0.0] * 3
        self.emergency_stable_since = None
        self.emergency_stream_since = None
        self.emergency_last_command = {}
        self.emergency_command_rejected = False
        self.emergency_z = None
        self.transition_plan = None
        self.last_transition_plan_stamp = 0.0
        self.transition_approved_id = ''
        self.airspeed = math.nan
        self.last_airspeed_stamp = 0.0
        self.transition_status_pub = self.create_publisher(String, '/safety/transition_status', 10)
        self.transition_debug_pub = self.create_publisher(String, '/safety/transition_debug', 10)
        self.safety_trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/safety/trajectory_setpoint', qos_pub)
        self.transition_plan_sub = self.create_subscription(
            String, '/generator_tracking/transition_plan', self.transition_plan_callback, 10)
        self.airspeed_sub = self.create_subscription(
            AirspeedValidated, '/fmu/out/airspeed_validated', self.airspeed_callback, qos_sub)

    def accept_sample(self, key, msg) -> bool:
        stamp = int(msg.timestamp)
        previous = self.sample_stamps.get(key, 0)
        if stamp <= 0 or stamp == previous:
            return False
        if stamp < previous:
            # PX4 restart / timebase reset: never reuse the old local home.
            self.emergency_home_valid = False
            self.emergency_ground_z_valid = False
            self.transition_plan = None
            self.sample_stamps[key] = stamp
            return False
        self.sample_stamps[key] = stamp
        return True

    def local_position_is_fresh(self, now) -> bool:
        return (self.local_valid and self.current_pos is not None and self.current_vel is not None
                and self.last_local_position_stamp > 0
                and 0.0 <= now - self.last_local_position_stamp <= self.sensor_timeout_s)

    def acceleration_callback(self, msg: SensorCombined) -> None:
        # An unmatched DDS sample does not erase the last synchronized one.
        # Clipping invalidates immediately; missing valid samples expire normally.
        if int(msg.accelerometer_clipping) != 0:
            self.last_acceleration_stamp = 0.0
            return
        relative = int(msg.accelerometer_timestamp_relative)
        sample = int(msg.timestamp) + relative
        now = node_time_s(self)
        if (relative == 2147483647 or int(msg.accelerometer_clipping) != 0
                or self.attitude_q is None or now - self.last_attitude_stamp > self.sensor_timeout_s
                or abs(sample - self.attitude_sample_us) > self.acceleration_attitude_skew_s * 1e6):
            return
        a = list(msg.accelerometer_m_s2)
        if len(a) != 3 or not all(math.isfinite(float(v)) for v in a):
            return
        w, x, y, z = self.attitude_q
        # SensorCombined is FRD specific force. Add R_NED_to_body * [0,0,g].
        # Taking abs(norm(raw_accel)-g) would miss horizontal acceleration!
        gravity_body = [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]
        raw = [float(v) + self.gravity_mps2*b for v, b in zip(a, gravity_body)]
        previous = self.extra_acceleration_body
        dt = (sample - self.imu_filter_sample_us) * 1e-6 if self.imu_filter_sample_us else 0.0
        if previous is None or not 0.0 < dt < 0.2:
            self.extra_acceleration_body = raw
        else:
            k = -math.expm1(-dt / self.imu_filter_tau_s)
            self.extra_acceleration_body = [p + k*(r-p) for p, r in zip(previous, raw)]
        self.imu_filter_sample_us = sample
        self.extra_acceleration_g = math.sqrt(sum(v*v for v in self.extra_acceleration_body)) / self.gravity_mps2
        self.last_acceleration_stamp = now

    def airspeed_callback(self, msg: AirspeedValidated) -> None:
        if not self.accept_sample('airspeed', msg):
            return
        self.last_airspeed_stamp = 0.0
        speed = float(msg.true_airspeed_m_s)
        # Resolve signed pitot zero noise only in the explicit SITL clock domain.
        if (self.simulation_mode and bool(self.get_parameter('use_sim_time').value)
                and self.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING
                and self.current_vel is not None and math.isfinite(speed) and speed < 0.0
                and math.hypot(*self.current_vel[:2]) <= 5.0):
            speed = 0.0
        if airspeed_sensor_valid(msg) and math.isfinite(speed) and speed >= 0:
            self.airspeed = speed
            self.last_airspeed_stamp = node_time_s(self)

    def transition_plan_callback(self, msg: String) -> None:
        if getattr(self, 'require_dtc_safety', False) and self.emergency_active:
            return
        try:
            plan = json.loads(msg.data)
            if 'reference_z' in plan:
                reference = float(plan['reference_z'])
                if not math.isfinite(reference):
                    raise ValueError('invalid flight altitude reference')
                self.flight_reference_z = reference
                self.last_flight_reference_at = node_time_s(self)
            if not plan.get('active', False):
                # The final plan message can arrive before the matching PX4
                # vehicle_status on another DDS topic. Let the current plan
                # age normally until this subscriber sees transition exit.
                if self.in_transition_mode and self.transition_plan is not None:
                    return
                self.transition_plan = None
                self.transition_approved_id = ''
                return
            for name in ('start', 'end'):
                if len(plan[name]) != 3 or not all(math.isfinite(float(v)) for v in plan[name]):
                    raise ValueError('invalid corridor coordinates')
            if plan['kind'] not in ('FRONT', 'BACK') or not isinstance(plan['id'], str):
                raise ValueError('invalid corridor kind/id')
            for name in ('target_speed_mps', 'cross_track_m'):
                if not math.isfinite(float(plan[name])) or float(plan[name]) < 0:
                    raise ValueError('invalid corridor bounds')
            self.transition_plan = plan
            self.last_transition_plan_stamp = node_time_s(self)
        except (ValueError, KeyError, TypeError, AttributeError):
            self.transition_plan = None
            self.transition_approved_id = ''

    @staticmethod
    def transition_required_distance(speed, terminal_speed, deceleration, reaction_s, margin_m, completion_s=0.0):
        """Necessary lower bound; configured maximum deceleration is not a guarantee."""
        return (speed * reaction_s + max(0.0, speed*speed-terminal_speed*terminal_speed) / (2*deceleration)
                + terminal_speed*completion_s + margin_m)

    def transition_distance_check(self, now):
        p = self.transition_plan
        if p is None or not 0.0 <= now - self.last_transition_plan_stamp <= self.sensor_timeout_s:
            return False, 'TRANSITION_PLAN_MISSING_OR_STALE', math.nan, math.nan
        if not self.local_position_is_fresh(now):
            return False, 'TRANSITION_POSITION_INVALID', math.nan, math.nan
        start, end = p['start'], p['end']
        delta = [end[i] - start[i] for i in range(2)]
        length = math.hypot(*delta)
        if length <= 0.01:
            return False, 'TRANSITION_CORRIDOR_UNCONFIGURED', 0.0, math.inf
        direction = [v / length for v in delta]
        along = sum((self.current_pos[i] - start[i])*direction[i] for i in range(2))
        cross = abs((self.current_pos[0]-start[0])*direction[1] - (self.current_pos[1]-start[1])*direction[0])
        remaining = length - along
        if self.current_pos[2] - start[2] > self.transition_max_altitude_loss_m:
            return False, 'TRANSITION_ALTITUDE_LOSS', remaining, math.inf
        if along < -self.emergency_arrival_xy_m or cross > p['cross_track_m']:
            return False, 'TRANSITION_CORRIDOR_DEVIATION', remaining, math.inf
        # Ground-relative corridor -> ground speed, never substitute CAS for it.
        speed = math.hypot(*self.current_vel[:2])
        projected = sum(self.current_vel[i]*direction[i] for i in range(2))
        lateral_speed = abs(self.current_vel[0]*direction[1]-self.current_vel[1]*direction[0])
        lateral_required = (lateral_speed*self.transition_reaction_s
                            + lateral_speed*lateral_speed/(2*self.transition_max_deceleration_mps2))
        if cross + lateral_required > p['cross_track_m']:
            return False, 'TRANSITION_LATERAL_BRAKING_MARGIN', remaining, math.inf
        if projected < -self.emergency_arrival_speed_mps:
            return False, 'TRANSITION_MOVING_AWAY', remaining, math.inf
        stop = self.transition_required_distance(speed, 0.0, self.transition_max_deceleration_mps2,
                                                self.transition_reaction_s, self.transition_distance_margin_m)
        target = float(p['target_speed_mps'])
        if p['kind'] == 'BACK':
            required = self.transition_required_distance(speed, target, self.transition_max_deceleration_mps2,
                        self.transition_reaction_s, self.transition_distance_margin_m, self.transition_completion_s)
        else:
            if self.last_airspeed_stamp <= 0 or not 0.0 <= now-self.last_airspeed_stamp <= self.sensor_timeout_s:
                return False, 'TRANSITION_AIRSPEED_INVALID', remaining, math.inf
            # Conservative configured tailwind envelope, plus current ground/TAS difference.
            # This screening is conditional on that wind bound, not a flight-performance proof.
            target_ground = max(target + self.transition_tailwind_bound_mps,
                                speed + target - self.airspeed, speed)
            accelerate = max(0.0, target_ground*target_ground-speed*speed)/(2*self.transition_max_acceleration_mps2)
            required = (accelerate + speed*self.transition_reaction_s + target_ground*self.transition_completion_s
                        + self.transition_distance_margin_m)
            # Keep MC abort room throughout forward transition.
            required = max(required, stop)
        return required <= remaining, ('TRANSITION_DISTANCE_OK' if required <= remaining
                                      else 'TRANSITION_DISTANCE_INSUFFICIENT'), remaining, required

    def monitor_transition(self, now) -> bool:
        if getattr(self, 'require_dtc_safety', False):
            return self.dtc_monitor_transition(now)
        armed = self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if not armed:
            return False
        guarding = self.in_transition_mode or self.transition_plan is not None
        acceleration_fresh = self.last_acceleration_stamp > 0 and now-self.last_acceleration_stamp <= self.sensor_timeout_s
        if guarding and (not acceleration_fresh or not self.vehicle_status_is_fresh(now)):
            self.trigger_emergency('TRANSITION_ACCELERATION_OR_STATUS_STALE')
            return True
        if not guarding:
            # The 0.3/0.4 g budget belongs to transitions. Outside one, raw IMU
            # vibration and gusts in MC flight must not trigger an emergency;
            # tilt and rate monitoring below still apply.
            self.g_limited = False
        elif acceleration_fresh:
            if self.extra_acceleration_g > self.abort_extra_acceleration_g:
                self.trigger_emergency(f'EXTRA_ACCELERATION_ABORT|g={self.extra_acceleration_g:.3f}')
                return True
            if self.extra_acceleration_g > self.max_extra_acceleration_g:
                self.g_limited = True
            elif self.extra_acceleration_g < self.max_extra_acceleration_g-self.g_hysteresis:
                self.g_limited = False
            if self.g_limited:
                self.publish_status(f'SAFETY_G_LIMITED|g={self.extra_acceleration_g:.3f}')
        if guarding:
            ok, reason, remaining, required = self.transition_distance_check(now)
            plan_id = self.transition_plan['id'] if self.transition_plan else ''
            msg = String()
            # At 0.3G do not release a NEW transition request. An active PX4 blend
            # cannot be frozen via VehicleCommand; 0.4G abort remains immediate.
            ready = ok and not self.g_limited
            msg.data = f'{"READY" if ready else "LIMITED" if ok else "ABORT"}|{plan_id}'
            self.transition_status_pub.publish(msg)
            debug = String()
            debug.data = json.dumps(dict(id=plan_id, reason=reason, remaining_m=finite_json_float(remaining),
                        required_m=finite_json_float(required),extra_g=finite_json_float(self.extra_acceleration_g),
                        limited=bool(self.g_limited), phase=self.emergency_phase), allow_nan=False)
            self.transition_debug_pub.publish(debug)
            if not ok:
                self.trigger_emergency(f'{reason}|remaining={remaining:.2f}|required={required:.2f}')
                return True
        return False

    def request_emergency_command(self, command, param1=0.0, param2=0.0):
        now = node_time_s(self)
        if now - self.emergency_last_command.get(command, -math.inf) < self.emergency_command_retry_s:
            return
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = command
        msg.param1, msg.param2 = float(param1), float(param2)
        msg.target_system = msg.source_system = 1
        msg.target_component = msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)
        self.emergency_last_command[command] = now

    def request_transition_to_mc(self):
        # param2=0: normal PX4 back transition, never force an unblended motor step.
        self.request_emergency_command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION, 3.0)

    def change_emergency_phase(self, phase, now):
        self.emergency_phase = phase
        self.emergency_phase_at = now
        self.emergency_stable_since = None
        self.publish_status('EMERGENCY_' + phase + '|' + self.emergency_reason)

    def emergency_fallback_land(self, reason, now):
        self.emergency_reason += '|FALLBACK:' + reason
        self.change_emergency_phase('NAV_LAND', now)
        self.request_land()

    @staticmethod
    def limit_vector(vector, maximum):
        norm = math.sqrt(sum(v*v for v in vector))
        return [v*min(1.0, maximum/norm) for v in vector] if norm > 0 else list(vector)

    def publish_emergency_setpoint(self, now, desired_velocity=None):
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [math.nan] * 3
        msg.velocity = [math.nan] * 3
        msg.acceleration = [math.nan] * 3
        msg.yaw = math.nan
        msg.yawspeed = math.nan
        if desired_velocity is None:
            # Until actual MC confirmation, keep a forward FW target. Never
            # substitute hover/zero-velocity commands while PX4 is still FW.
            speed = math.hypot(*self.current_vel[:2])
            direction = ([v/speed for v in self.current_vel[:2]] if speed > 0.5 else
                         [math.cos(self.current_yaw), math.sin(self.current_yaw)])
            lead = max(20.0, 3.0*speed)
            msg.position = [self.current_pos[0]+direction[0]*lead,
                            self.current_pos[1]+direction[1]*lead, self.emergency_z]
        else:
            if self.emergency_velocity is None:
                self.emergency_velocity = list(self.current_vel)
                self.emergency_acceleration = [0.0]*3
            elapsed = now-self.emergency_last_tick
            if elapsed > 0.20:
                # Timer stall: re-seed from measured state instead of a stale profile.
                self.emergency_velocity = list(self.current_vel)
                self.emergency_acceleration = [0.0]*3
            dt = min(0.10, max(0.001, elapsed))
            wanted = self.limit_vector([(d-v)/1.0 for d,v in zip(desired_velocity, self.emergency_velocity)],
                                       self.emergency_acceleration_mps2)
            change = self.limit_vector([a-b for a,b in zip(wanted, self.emergency_acceleration)],
                                       self.emergency_jerk_mps3*dt)
            self.emergency_acceleration = self.limit_vector(
                [a+b for a,b in zip(self.emergency_acceleration, change)], self.emergency_acceleration_mps2)
            self.emergency_velocity = [v+a*dt for v,a in zip(self.emergency_velocity, self.emergency_acceleration)]
            # Velocity mode avoids unbounded position error integrator on a distant home.
            msg.velocity = list(self.emergency_velocity)
            msg.acceleration = list(self.emergency_acceleration)
            msg.yaw = self.current_yaw
        self.emergency_last_tick = now
        self.safety_trajectory_pub.publish(msg)
        if self.emergency_stream_since is None:
            self.emergency_stream_since = now

    def emergency_stable(self, condition, now):
        if not condition:
            self.emergency_stable_since = None
            return False
        if self.emergency_stable_since is None:
            self.emergency_stable_since = now
        return now-self.emergency_stable_since >= self.emergency_stable_s

    def emergency_control_loop(self, now):
        self.publish_status('EMERGENCY_' + self.emergency_phase + '|' + self.emergency_reason)
        if self.dtc_emergency_loop(now):
            return
        if self.emergency_phase == 'DESCENT':
            if self.emergency_command_rejected or not self.run_descent(now):
                self.emergency_fallback_land('DESCENT_CONTROL_UNAVAILABLE', now)
            return
        if self.emergency_phase == 'NAV_LAND':
            self.request_land()
            return
        if (not self.vehicle_status_is_fresh(now) or not self.local_position_is_fresh(now)
                or self.px4_failsafe or self.emergency_command_rejected):
            self.emergency_fallback_land('STATUS_POSITION_COMMAND_OR_PX4_FAILSAFE', now)
            return
        if not self.emergency_home_valid or self.emergency_home is None or self.emergency_z is None:
            self.request_transition_to_mc()
            self.emergency_fallback_land('HOME_REFERENCE_UNAVAILABLE', now)
            return
        if (math.hypot(self.current_pos[0]-self.emergency_home[0], self.current_pos[1]-self.emergency_home[1])
                > self.emergency_return_radius_m or self.emergency_home[2]-self.emergency_z > self.emergency_max_height_m):
            self.emergency_fallback_land('RETURN_GEOFENCE', now)
            return
        actual_mc = (self.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING and not self.in_transition_mode)
        if not actual_mc:
            if self.emergency_phase != 'MC_RECOVERY':
                self.emergency_fallback_land('MC_MODE_LOST', now)
                return
            if now-self.emergency_phase_at > self.emergency_mc_timeout_s:
                self.emergency_fallback_land('MC_TRANSITION_TIMEOUT', now)
                return
            self.publish_emergency_setpoint(now)
            if not (self.in_transition_mode and not self.in_transition_to_fw):
                self.request_transition_to_mc()
            return
        if self.emergency_phase == 'MC_RECOVERY':
            self.change_emergency_phase('MC_BRAKE', now)
            self.emergency_velocity = None
        if not self.sensors_are_fresh(now):
            self.emergency_fallback_land('ATTITUDE_OR_RATE_STALE', now)
            return
        if self.last_acceleration_stamp <= 0 or now-self.last_acceleration_stamp > self.sensor_timeout_s:
            self.emergency_fallback_land('ACCELERATION_STALE', now)
            return
        if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.publish_emergency_setpoint(now, list(self.current_vel))
            if now-self.emergency_stream_since >= self.emergency_offboard_prestream_s:
                self.request_emergency_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            if now-self.emergency_phase_at > self.emergency_mc_timeout_s:
                self.emergency_fallback_land('OFFBOARD_TIMEOUT', now)
            return
        vertical = max(-self.emergency_vertical_speed_mps, min(self.emergency_vertical_speed_mps,
                       0.5*(self.emergency_z-self.current_pos[2])))
        level = (max(abs(self.roll), abs(self.pitch)) < math.radians(15.0)
                 and max(abs(self.roll_rate), abs(self.pitch_rate)) < math.radians(30.0)
                 and self.extra_acceleration_g <= self.max_extra_acceleration_g)
        if self.emergency_phase == 'MC_BRAKE':
            self.publish_emergency_setpoint(now, [0.0, 0.0, vertical])
            slow = (math.sqrt(sum(v*v for v in self.current_vel)) <= self.emergency_arrival_speed_mps
                    and math.sqrt(sum(v*v for v in self.emergency_velocity)) <= self.emergency_arrival_speed_mps)
            if self.emergency_stable(slow and level, now):
                self.change_emergency_phase('RETURN_HOME', now)
            elif now-self.emergency_phase_at > self.emergency_brake_timeout_s:
                self.emergency_fallback_land('STABILIZATION_TIMEOUT', now)
            return
        if self.emergency_phase == 'RETURN_HOME':
            if now-self.emergency_phase_at > self.emergency_return_timeout_s:
                self.emergency_fallback_land('RETURN_TIMEOUT', now)
                return
            error = [self.emergency_home[i]-self.current_pos[i] for i in range(2)]
            horizontal = self.limit_vector([0.5*v for v in error], self.emergency_return_speed_mps)
            # Pause return acceleration if attitude or measured G leaves the stable envelope.
            self.publish_emergency_setpoint(now, horizontal+[vertical] if level else [0.0, 0.0, vertical])
            arrived = (math.hypot(*error) <= self.emergency_arrival_xy_m
                       and abs(self.current_pos[2]-self.emergency_z) <= self.emergency_arrival_z_m
                       and math.sqrt(sum(v*v for v in self.current_vel)) <= self.emergency_arrival_speed_mps
                       and math.sqrt(sum(v*v for v in self.emergency_velocity)) <= self.emergency_arrival_speed_mps)
            if self.emergency_stable(arrived and level, now):
                self.change_emergency_phase('DESCENT', now)
                if not self.run_descent(now):
                    self.emergency_fallback_land('DESCENT_CONTROL_UNAVAILABLE', now)


def main(args=None) -> None:
    rclpy.init(args=args)

    node = SafetyMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if hasattr(node, 'dtc_search'):
            node.dtc_search.close()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
