from __future__ import annotations

import math
from typing import Optional

import rclpy
from px4_msgs.msg import (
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

from .clock_utils import node_time_s


from .emergency_descent import EmergencyDescent


class SafetyMonitor(EmergencyDescent, Node):

    def __init__(self) -> None:
        super().__init__("q_safety")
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

        self.command_ack_sub = self.create_subscription(
            VehicleCommandAck,
            "/fmu/out/vehicle_command_ack",
            self.command_ack_callback,
            qos_sub,
        )

        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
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
        self.safety_trajectory_pub = self.create_publisher(TrajectorySetpoint, "/safety/trajectory_setpoint", qos_pub)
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

        # 20Hz 안전 감시
        self.timer = self.create_timer(
            0.05,
            self.control_loop,
        )

        self.get_logger().info(
            "Safety monitor started: "
            "manual emergency landing and "
            "attitude-instability landing with PX4 auto-disarm is enabled."
        )

    # ==================================================
    # Parameter validation
    # ==================================================
    def local_position_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        self.descent_local = msg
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

        self.roll_rate = roll_rate
        self.pitch_rate = pitch_rate
        self.last_rate_stamp = node_time_s(self)

    # ==================================================
    # Vehicle status
    # ==================================================

    def vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
        self.descent_status = msg
        self.last_vehicle_status_stamp = (
            node_time_s(self)
        )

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

        self.offboard_descent = self.run_descent(node_time_s(self))
        if not self.offboard_descent:
            self.request_land()

    def vehicle_status_is_fresh(
        self,
        now: float,
    ) -> bool:
        return (
            self.last_vehicle_status_stamp > 0.0
            and (
                now
                - self.last_vehicle_status_stamp
                <= self.vehicle_status_timeout_s
            )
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
            and (
                now - self.last_attitude_stamp
                <= self.sensor_timeout_s
            )
        )

        rate_fresh = (
            self.last_rate_stamp > 0.0
            and (
                now - self.last_rate_stamp
                <= self.sensor_timeout_s
            )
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

            if self.offboard_descent:
                if self.run_descent(now):
                    return
                self.offboard_descent = False
                self.publish_status('EMERGENCY_NAV_LAND')
                self.request_land()
                return
            if landed_confirmed:
                # PX4 land detector가 실제 착륙을 확인했다.
                # 강제 DISARM은 보내지 않고 COM_DISARM_LAND에
                # 의한 PX4 자동 DISARM을 기다린다.
                self.publish_status(
                    "EMERGENCY_LANDED_WAITING_AUTO_DISARM"
                )
                return

            # VehicleStatus가 stale이어도 NAV_LAND는 반복한다.
            self.request_land()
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

        self.publish_normal_status(
            now
        )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = SafetyMonitor()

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