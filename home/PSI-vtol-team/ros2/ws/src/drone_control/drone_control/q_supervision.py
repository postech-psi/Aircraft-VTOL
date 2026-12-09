"""Top-level mission state manager for the quadrotor control stack."""

from __future__ import annotations

import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MissionState(Enum):
    WAIT_START = auto()
    WP1_TEST = auto()
    GENERATOR_OUTBOUND = auto()
    GENERATOR_HALF = auto()
    GENERATOR_NEW_HALF = auto()
    RESCUE_TRACKING = auto()
    GENERATOR_RETURN = auto()
    VERTIPORT_TRACKING = auto()

    SYSTEM_ID = auto()
    SYSTEM_LAND = auto()
    SYSTEM_ABORTED = auto()

    WP2_STOP = auto()
    WP3_TEST = auto()
    WP1_LANDING = auto()
    WP2_TEST = auto()
    TWO_YOLO_TEST = auto()
    ONE_YOLO = auto()

    MISSION_DONE = auto()
    FAILSAFE = auto()


def _status_code(text: str) -> str:
    """Return the stable code before optional debug details."""
    return text.split("|", 1)[0].strip()


class MissionManager(Node):
    def __init__(self) -> None:
        super().__init__("q_mission_manager")

        self.declare_parameter("status_warning_timeout_s", 2.0)
        self.declare_parameter("status_failsafe_timeout_s", 10.0)
        self.declare_parameter("failsafe_on_status_timeout", True)

        self.status_warning_timeout_s = float(
            self.get_parameter("status_warning_timeout_s").value
        )
        self.status_failsafe_timeout_s = float(
            self.get_parameter("status_failsafe_timeout_s").value
        )
        self.failsafe_on_status_timeout = bool(
            self.get_parameter("failsafe_on_status_timeout").value
        )
        if self.status_warning_timeout_s <= 0.0:
            raise ValueError("status_warning_timeout_s must be positive")
        if self.status_failsafe_timeout_s < self.status_warning_timeout_s:
            raise ValueError(
                "status_failsafe_timeout_s must be >= status_warning_timeout_s"
            )

        self.state = MissionState.WAIT_START
        self.sysid_rejection_reason = ""
        self.state_start_time = time.monotonic()
        # VERTIPORT: YOLO/ArUco 기반 착륙
        self.landing_mode = "VERTIPORT"

        self.generator_status = ""
        self.vertiport_status = ""
        self.wp1_test_status = ""
        self.wp2_stop_status = ""
        self.wp3_test_status = ""
        self.wp2_test_status = ""
        self.two_yolo_test_status = ""
        self.one_yolo_status = ""
        self.one_yolo_request_acknowledged = False


        self.last_wp2_stop_status_time = 0.0
        self.last_wp3_test_status_time = 0.0
        self.last_generator_status_time = 0.0
        self.last_vertiport_status_time = 0.0
        self.last_wp1_test_status_time = 0.0
        self.last_timeout_warning_time = 0.0
        self.last_wp2_test_status_time = 0.0
        self.last_two_yolo_test_status_time = 0.0
        self.last_one_yolo_status_time = 0.0


        self.mission_state_pub = self.create_publisher(String, "/mission/state", 10)
        self.mux_source_pub = self.create_publisher(String, "/setpoint_mux/source", 10)
        self.status_pub = self.create_publisher(String, "/mission/status", 10)
        self.emergency_pub = self.create_publisher(String, "/mission/emergency", 10)
        self.sysid_command_pub = self.create_publisher(
            String,
            "/sysid/command",
            10
        )

        self.create_subscription(
            String,
            "/generator_tracking/status",
            self.generator_status_callback,
            10,
        )
        self.create_subscription(
            String,
            "/vertiport_tracking/status",
            self.vertiport_status_callback,
            10,
        )

        self.create_subscription(
            String,
            "/sysid/event",
            self.sysid_event_callback,
            10
        )

        self.create_subscription(
            String,
            "/wp1_test/status",
            self.wp1_test_status_callback,
            10,
        )

        self.create_subscription(
            String,
            "/wp2_stop/status",
            self.wp2_stop_status_callback,
            10,
        )

        self.create_subscription(
            String,
            "/wp3_test/status",
            self.wp3_test_status_callback,
            10,
        )

        self.create_subscription(
            String,
            "/wp2_test/status",
            self.wp2_test_status_callback,
            10,
        )
        self.create_subscription(
            String,
            "/two_yolo_test/status",
            self.two_yolo_test_status_callback,
            10,
        )

        self.create_subscription(String, "/mission/start", self.start_callback, 10)
        self.create_subscription(String, "/mission/emergency", self.emergency_callback, 10)
        self.create_subscription(String, "/one_yolo/status", self.one_yolo_status_callback, 10)
        self.create_subscription(String, "/mission/abort", self.abort_callback, 10)

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Mission Manager started.")
        self.get_logger().info(
            "Publish SYSTEM, ONE YOLO, VERTIPORT, WP1, or WP1 TEST "
            "to /mission/start. Mux selection is automatic."
        )

    def start_callback(self, msg: String) -> None:
        command = msg.data.strip().upper()
        normalized = " ".join(command.replace("_", " ").replace("-", " ").split())
        if normalized in {"EMERGENCY LANDING", "EMERGENCY LAND", "LAND NOW", "비상 착륙", "비상착륙"}:
            self.publish_string(self.emergency_pub, "EMERGENCY LANDING")
            self.emergency_callback(msg)
            return

        if self.state not in (
            MissionState.WAIT_START,
            MissionState.MISSION_DONE,
            MissionState.SYSTEM_ABORTED,
        ):
            self.get_logger().warn(
                f"Mission is already active. "
                f"Ignoring start command: {command}"
            )
            return

        if normalized == "ONE YOLO":
            self.get_logger().info("Mission selected: ONE YOLO, 3 m takeoff, 8 m forward, single-marker landing.")
            self.change_state(MissionState.ONE_YOLO)
            return

        if command in {"TWO YOLO TEST", "TWO_YOLO_TEST", "TWO YOLO", "YOLO TEST"}:
            self.get_logger().info(
                "Mission selected: 3 m takeoff, 5 m forward, two-marker YOLO landing."
            )
            self.change_state(MissionState.TWO_YOLO_TEST)
            return

        if command == "WP2 TEST":
            self.get_logger().info(
                "Mission selected: "
                "WP1 takeoff, WP2 landing test."
            )

            self.change_state(
                MissionState.WP2_TEST
            )
            return

        if command == "SYSTEM":

            self.get_logger().info(
                "Mission selected: SYSTEM IDENTIFICATION."
            )

            self.change_state(
                MissionState.SYSTEM_ID
            )

            # Select the source before sending the start request. The timer
            # keeps publishing it while SYSTEM_ID is active.
            self.publish_mux_source("SYSTEM")
            self.publish_string(
                self.sysid_command_pub,
                "start"
            )

            return

        if command == "WP2 STOP":
            self.get_logger().info(
                "Mission selected: WP2 stop test."
            )

            self.change_state(
                MissionState.WP2_STOP
            )
            return


        if command == "WP3 TEST":
            self.get_logger().info(
                "Mission selected: smooth WP2 corner test."
            )

            self.change_state(
                MissionState.WP3_TEST
            )
            return
        
        if command in {
            "NEW_HALF",
            "NEW HALF",
        }:
            # WP5 도착 후 PX4 NAV_LAND
            self.landing_mode = "WP1"

            self.get_logger().info(
                "Mission selected: NEW_HALF -> WP5 -> PX4 NAV_LAND."
            )

            self.change_state(
                MissionState.GENERATOR_NEW_HALF
            )
            return


        if command in {
            "START_HALF",
            "START HALF",
        }:
            # WP5 도착 후 YOLO 정밀착륙
            self.landing_mode = "VERTIPORT"

            self.get_logger().info(
                "Mission selected: START_HALF -> WP5 -> YOLO landing."
            )

            self.change_state(
                MissionState.GENERATOR_NEW_HALF
            )
            return

        if command in {
            "VERTIPORT",
            "START",
        }:
            # START는 기존 호환성을 위해 VERTIPORT로 처리
            self.landing_mode = "VERTIPORT"

            self.get_logger().info(
                "Mission selected: "
                "YOLO/ArUco vertiport landing."
            )

            self.change_state(
                MissionState.GENERATOR_OUTBOUND
            )
            return

        if command == "WP1 HALF":
            self.landing_mode = "WP1"

            self.get_logger().info(
                "Mission selected: half route to REP, "
                "then PX4 LAND at REP."
            )

            self.change_state(
                MissionState.GENERATOR_HALF
            )
            return

        if command == "WP1":
            self.landing_mode = "WP1"

            self.get_logger().info(
                "Mission selected: "
                "fixed-coordinate WP1 landing."
            )

            self.change_state(
                MissionState.GENERATOR_OUTBOUND
            )
            return

        if command == "WP1 TEST":
            self.get_logger().info(
                "Mission selected: "
                "WP1 vertical takeoff-hover-land test."
            )

            self.change_state(
                MissionState.WP1_TEST
            )
            return

        self.get_logger().warn(
            f"Unknown mission start command: {command}. "
            "Use ONE YOLO, TWO YOLO TEST, VERTIPORT, WP1, WP1 TEST, WP2 STOP, or WP3 TEST."
        )

    def wp1_test_status_callback(
        self,
        msg: String,
    ) -> None:
        self.wp1_test_status = msg.data.strip()
        self.last_wp1_test_status_time = (
            time.monotonic()
        )

    def wp1_test_done(self) -> bool:
        return (
            _status_code(
                self.wp1_test_status
            )
            == "WP1_TEST_COMPLETE"
        )

    def emergency_callback(self, msg: String) -> None:
        command = " ".join(msg.data.strip().upper().replace("_", " ").replace("-", " ").split())
        if command in {"EMERGENCY LANDING", "EMERGENCY LAND", "LAND NOW", "비상 착륙", "비상착륙"}:
            if self.state not in {MissionState.WAIT_START, MissionState.MISSION_DONE, MissionState.FAILSAFE}:
                self.change_state(MissionState.FAILSAFE)
                self.publish_mux_source("SAFETY")

    def one_yolo_status_callback(self, msg: String) -> None:
        self.one_yolo_status = msg.data.strip()
        self.last_one_yolo_status_time = time.monotonic()
        if self.state == MissionState.ONE_YOLO and _status_code(self.one_yolo_status) in {
            "ONE_YOLO_WAITING_FOR_READY", "ONE_YOLO_PREPARE_OFFBOARD",
            "ONE_YOLO_TAKEOFF", "ONE_YOLO_FORWARD", "ONE_YOLO_ACQUIRE_MARKER",
            "ONE_YOLO_ALIGN", "ONE_YOLO_DESCEND", "ONE_YOLO_HOLD_MARKER_LOST",
            "ONE_YOLO_PX4_LAND_ACTIVE",
        }:
            self.one_yolo_request_acknowledged = True

    def two_yolo_test_status_callback(self, msg: String) -> None:
        self.two_yolo_test_status = msg.data.strip()
        self.last_two_yolo_test_status_time = time.monotonic()

    def two_yolo_test_done(self) -> bool:
        return _status_code(self.two_yolo_test_status) == "TWO_YOLO_TEST_COMPLETE"

    def two_yolo_test_aborted(self) -> bool:
        return _status_code(self.two_yolo_test_status) in {
            "TWO_YOLO_TEST_ABORTED",
            "TWO_YOLO_TEST_LOCAL_POSITION_STALE",
        }

    def wp2_test_status_callback(
        self,
        msg: String,
    ) -> None:
        self.wp2_test_status = (
            msg.data.strip()
        )

        self.last_wp2_test_status_time = (
            time.monotonic()
        )

    def wp2_test_done(self) -> bool:
        return (
            _status_code(
                self.wp2_test_status
            )
            == "WP2_TEST_COMPLETE"
        )


    def wp2_test_aborted(self) -> bool:
        return _status_code(
            self.wp2_test_status
        ) in {
            "WP2_TEST_ABORTED",
            "WP2_TEST_LOCAL_POSITION_STALE",
            "WP2_TEST_FLIGHT_MODE_LOST",
    }
    def wp2_stop_done(self) -> bool:
        return _status_code(
            self.wp2_stop_status
        ) in {
            "WP2_STOP_DISARMED",
            "WP2_STOP_COMPLETE",
        }


    def wp3_test_done(self) -> bool:
        return _status_code(
            self.wp3_test_status
        ) in {
            "WP3_TEST_DISARMED",
            "WP3_TEST_COMPLETE",
        }

    def wp1_test_aborted(self) -> bool:
        return _status_code(
            self.wp1_test_status
        ) in {
            "WP1_TEST_ABORTED",
            "WP1_TEST_LOCAL_POSITION_STALE",
        }

    def wp2_stop_status_callback(
        self,
        msg: String,
    ) -> None:
        self.wp2_stop_status = msg.data.strip()
        self.last_wp2_stop_status_time = time.monotonic()


    def wp3_test_status_callback(
        self,
        msg: String,
    ) -> None:
        self.wp3_test_status = msg.data.strip()
        self.last_wp3_test_status_time = time.monotonic()

    def wp2_stop_aborted(self) -> bool:
        return _status_code(
            self.wp2_stop_status
        ) in {
            "WP2_STOP_ABORTED",
            "WP2_STOP_LOCAL_POSITION_STALE",
            "WP2_STOP_UNEXPECTED_DISARM",
        }


    def wp3_test_aborted(self) -> bool:
        return _status_code(
            self.wp3_test_status
        ) in {
            "WP3_TEST_ABORTED",
            "WP3_TEST_LOCAL_POSITION_STALE",
            "WP3_TEST_UNEXPECTED_DISARM",
        }

    def abort_callback(self, msg: String) -> None:
        raw_message = msg.data.strip()

        command = (
            raw_message
            .split("|", 1)[0]
            .strip()
            .upper()
        )

        reason = (
            raw_message.split("|", 1)[1].strip()
            if "|" in raw_message
            else "no reason supplied"
        )

        if command in {
            "ABORT",
            "STOP",
            "FAILSAFE",
        }:

            self.get_logger().warn(
                "Mission abort command received: "
                f"{command}, reason={reason}"
            )

            if self.state in (
                MissionState.SYSTEM_ID,
                MissionState.SYSTEM_LAND,
            ):

                self.publish_string(
                    self.sysid_command_pub,
                    "emergency_land"
                )

                self.change_state(
                    MissionState.SYSTEM_LAND
                )

                return

            self.change_state(
                MissionState.FAILSAFE
            )

    def generator_status_callback(self, msg: String) -> None:
        self.generator_status = msg.data.strip()
        self.last_generator_status_time = time.monotonic()

    def vertiport_status_callback(self, msg: String) -> None:
        self.vertiport_status = msg.data.strip()
        self.last_vertiport_status_time = time.monotonic()

    def sysid_event_callback(
        self,
        msg: String,
    ) -> None:

        event = msg.data.strip()

        if self.state not in (
            MissionState.SYSTEM_ID,
            MissionState.SYSTEM_LAND,
        ):
            return

        if event.startswith("START_REJECTED"):
            self.sysid_rejection_reason = event
            self.get_logger().warn(
                f"System-ID start rejected: {event}. Restore telemetry, then "
                "publish SYSTEM to /mission/start again; no automatic retry."
            )
            self.publish_mux_source("PX4_LAND")
            self.change_state(MissionState.SYSTEM_ABORTED)
            return

        if "->ABORTED" in event:
            self.get_logger().warn(f"System-ID released control: {event}")
            self.change_state(MissionState.SYSTEM_ABORTED)
            return

        if (
            "->LAND" in event
            or "->EMERGENCY_LAND" in event
        ):

            self.get_logger().warn(
                f"System-ID landing handoff: {event}"
            )

            self.change_state(
                MissionState.SYSTEM_LAND
            )

            return

        if "->DONE" in event:

            self.get_logger().info(
                f"System-ID complete: {event}"
            )

            self.change_state(
                MissionState.MISSION_DONE
            )

    @staticmethod
    def publish_string(pub, text: str) -> None:
        msg = String()
        msg.data = text
        pub.publish(msg)

    def publish_mission_state(self, text: str) -> None:
        self.publish_string(self.mission_state_pub, text)

    def publish_mux_source(self, text: str) -> None:
        self.publish_string(self.mux_source_pub, text)

    def publish_status(self, text: str) -> None:
        self.publish_string(self.status_pub, text)

    @staticmethod
    def px4_land_handoff_active(status_text: str) -> bool:
        return _status_code(status_text) in {
            "WP1_TEST_PX4_LAND_ACTIVE",
            "WP1_TEST_LANDED_WAITING_AUTO_DISARM",
            "WP2_TEST_PX4_LAND_ACTIVE",
            "WP2_TEST_LANDED_WAITING_AUTO_DISARM",
            "WP2_STOP_PX4_LAND_ACTIVE",
            "WP2_STOP_LANDED_WAITING_AUTO_DISARM",
            "WP3_TEST_PX4_LAND_ACTIVE",
            "WP3_TEST_LANDED_WAITING_AUTO_DISARM",
            "TWO_YOLO_TEST_PX4_LAND_ACTIVE",
            "ONE_YOLO_PX4_LAND_ACTIVE",
        }

    def change_state(self, new_state: MissionState) -> None:
        if new_state == self.state:
            return
        self.get_logger().info(
            f"Mission state changed: {self.state.name} -> {new_state.name}"
        )
        self.state = new_state
        if new_state == MissionState.SYSTEM_ID:
            self.sysid_rejection_reason = ""
        self.state_start_time = time.monotonic()
        self.generator_status = ""
        self.vertiport_status = ""
        self.wp1_test_status = ""
        self.wp2_stop_status = ""
        self.wp3_test_status = ""
        self.wp2_test_status = ""
        self.two_yolo_test_status = ""
        self.one_yolo_status = ""
        self.one_yolo_request_acknowledged = False
        self.last_wp2_test_status_time = 0.0
        self.last_two_yolo_test_status_time = 0.0
        self.last_one_yolo_status_time = 0.0
        self.last_generator_status_time = 0.0
        self.last_vertiport_status_time = 0.0
        self.last_wp1_test_status_time = 0.0
        self.last_wp2_stop_status_time = 0.0
        self.last_wp3_test_status_time = 0.0
        self.last_timeout_warning_time = 0.0

    def elapsed(self) -> float:
        return time.monotonic() - self.state_start_time

    def _status_age(self, stamp: float) -> float:
        if stamp <= 0.0:
            return self.elapsed()
        return time.monotonic() - stamp

    def _check_active_node_timeout(self, node_name: str, stamp: float) -> bool:
        age = self._status_age(stamp)
        if age <= self.status_warning_timeout_s:
            return False

        now = time.monotonic()
        if now - self.last_timeout_warning_time >= 1.0:
            self.last_timeout_warning_time = now
            self.get_logger().warn(
                f"{node_name} status timeout: no update for {age:.1f} s"
            )

        if (
            self.failsafe_on_status_timeout
            and age >= self.status_failsafe_timeout_s
        ):
            self.get_logger().error(
                f"{node_name} status exceeded failsafe timeout; entering FAILSAFE."
            )
            self.change_state(MissionState.FAILSAFE)
            return True
        return False

    def generator_half_done(
        self,
    ) -> bool:
        return (
            _status_code(
                self.generator_status
            )
            == "GENERATOR_HALF_REP_REACHED"
        )
    def generator_new_half_done(
        self,
    ) -> bool:
        return (
            _status_code(
                self.generator_status
            )
            == "GENERATOR_NEW_HALF_WP5_REACHED"
        )

    def generator_half_aborted(
        self,
    ) -> bool:
        return _status_code(
            self.generator_status
        ) in {
            "GENERATOR_HALF_LOCAL_POSITION_STALE",
            "GENERATOR_DISARMED_STOP",
            "GENERATOR_OFFBOARD_LOST_STOP",
            "GENERATOR_PATH_NOT_READY",
            "GENERATOR_TAKEOFF_PATH_NOT_READY",
            "GENERATOR_HALF_REP_TARGET_MISSING",
        }
    def generator_new_half_aborted(
        self,
    ) -> bool:
        return _status_code(
            self.generator_status
        ) in {
            "GENERATOR_NEW_HALF_LOCAL_POSITION_STALE",
            "GENERATOR_NEW_HALF_DISARMED_STOP",
            "GENERATOR_NEW_HALF_OFFBOARD_LOST_STOP",
            "GENERATOR_NEW_HALF_PATH_NOT_READY",
            "GENERATOR_NEW_HALF_TAKEOFF_PATH_NOT_READY",
            "GENERATOR_NEW_HALF_WP5_TARGET_MISSING",
        }

    def outbound_done(self) -> bool:
        return _status_code(self.generator_status) in {
            "GENERATOR_OUTBOUND_DONE",
            "ARRIVED_REP",
            "OUTBOUND_DONE",
        }

    def rescue_done(self) -> bool:
        return _status_code(self.vertiport_status) in {
            "RESCUE_RETURN_ALT_REACHED",
            "RESCUE_DONE_HOLD",
            "RESCUE_TRACKING_DONE",
        }

    def return_done(self) -> bool:
        return _status_code(self.generator_status) in {
            "GENERATOR_RETURN_DONE",
            "ARRIVED_WP1",
            "RETURN_DONE",
        }

    def landing_done(self) -> bool:
        return (
            _status_code(self.vertiport_status)
            == "VERTIPORT_LANDING_COMPLETE"
        )

    def control_loop(self) -> None:
        if self.state == MissionState.SYSTEM_ABORTED:
            # SysId has released its mux source. Do not override a pilot/source
            # takeover or keep reselecting SYSTEM after an aborted experiment.
            self.publish_mission_state("SYSTEM_ABORTED")
            self.publish_status(
                "SYSTEM_ID_ABORTED_CONTROL_RELEASED"
                + (f"|{self.sysid_rejection_reason}" if self.sysid_rejection_reason else "")
            )
            return

        if self.state == MissionState.WAIT_START:
            self.publish_mission_state("INACTIVE")
            self.publish_mux_source("HOLD")
            self.publish_status("WAIT_START")
            return

        if self.state == MissionState.SYSTEM_ID:

            self.publish_mission_state(
                "SYSTEM_ID"
            )

            self.publish_mux_source(
                "SYSTEM"
            )

            self.publish_status(
                "SYSTEM_ID_ACTIVE"
            )

            return


        if self.state == MissionState.SYSTEM_LAND:

            self.publish_mission_state(
                "SYSTEM_LAND"
            )

            self.publish_mux_source(
                "PX4_LAND"
            )

            self.publish_status(
                "SYSTEM_ID_PX4_LAND_ACTIVE"
            )

            return

        if self.state == MissionState.GENERATOR_OUTBOUND:
            self.publish_mission_state(
                "GENERATOR_OUTBOUND"
            )

            self.publish_mux_source(
                "GENERATOR"
            )

            self.publish_status(
                "GENERATOR_OUTBOUND_ACTIVE"
            )

            if self._check_active_node_timeout(
                "generator_tracking",
                self.last_generator_status_time,
            ):
                return

            if self.outbound_done():
                self.change_state(
                    MissionState.GENERATOR_RETURN
                )

            return

        if self.state == MissionState.GENERATOR_HALF:
            self.publish_mission_state(
                "GENERATOR_HALF"
            )

            # 기존 generator setpoint 입력을 그대로 사용한다.
            self.publish_mux_source(
                "GENERATOR"
            )

            self.publish_status(
                "GENERATOR_HALF_ACTIVE"
            )

            

            if self._check_active_node_timeout(
                "generator_tracking_half",
                self.last_generator_status_time,
            ):
                return

            if self.generator_half_aborted():
                self.get_logger().error(
                    "WP1 HALF generator fault detected: "
                    f"{self.generator_status}"
                )

                self.change_state(
                    MissionState.FAILSAFE
                )
                return

            # REP 도착 즉시 귀환하지 않고 착륙으로 전환
            if self.generator_half_done():
                self.change_state(
                    MissionState.WP1_LANDING
                )
                return
        if self.state == MissionState.GENERATOR_NEW_HALF:
            self.publish_mission_state(
                "GENERATOR_NEW_HALF"
            )

            # 새 generator도 기존 GENERATOR mux 입력을 재사용
            self.publish_mux_source(
                "GENERATOR"
            )

            self.publish_status(
                "GENERATOR_NEW_HALF_ACTIVE"
            )

            if self._check_active_node_timeout(
                "generator_tracking_new_half",
                self.last_generator_status_time,
            ):
                return

            if self.generator_new_half_aborted():
                self.get_logger().error(
                    "NEW HALF generator fault detected: "
                    f"{self.generator_status}"
                )

                self.change_state(
                    MissionState.FAILSAFE
                )
                return

            if self.generator_new_half_done():

                if self.landing_mode == "VERTIPORT":
                    # START_HALF:
                    # WP5 이후 YOLO 정밀착륙
                    self.get_logger().info(
                        "START_HALF reached WP5. "
                        "Switching to YOLO precision landing."
                    )

                    self.change_state(
                        MissionState.VERTIPORT_TRACKING
                    )

                else:
                    # NEW_HALF:
                    # WP5 현재 위치에서 PX4 NAV_LAND
                    self.get_logger().info(
                        "NEW_HALF reached WP5. "
                        "Switching to PX4 NAV_LAND."
                    )

                    self.change_state(
                        MissionState.WP1_LANDING
                    )

                return

            return

        if self.state == MissionState.RESCUE_TRACKING:
            self.publish_mission_state("RESCUE_APPROACH")
            self.publish_mux_source("VERTIPORT")
            self.publish_status("RESCUE_TRACKING_ACTIVE")
            if self._check_active_node_timeout(
                "vertiport_tracking", self.last_vertiport_status_time
            ):
                return
            if self.rescue_done():
                self.change_state(MissionState.GENERATOR_RETURN)
            return

        if self.state == MissionState.GENERATOR_RETURN:
            self.publish_mission_state(
                "GENERATOR_RETURN"
            )
            self.publish_mux_source(
                "GENERATOR"
            )
            self.publish_status(
                "GENERATOR_RETURN_ACTIVE"
            )

            if self._check_active_node_timeout(
                "generator_tracking",
                self.last_generator_status_time,
            ):
                return

            if self.return_done():
                if self.landing_mode == "WP1":
                    self.change_state(
                        MissionState.WP1_LANDING
                    )
                else:
                    self.change_state(
                        MissionState.VERTIPORT_TRACKING
                    )

            return

        if self.state == MissionState.VERTIPORT_TRACKING:
            self.publish_mission_state("VERTIPORT_LANDING")
            self.publish_mux_source("VERTIPORT")
            self.publish_status("VERTIPORT_TRACKING_ACTIVE")
            if self._check_active_node_timeout(
                "vertiport_tracking", self.last_vertiport_status_time
            ):
                return
            if self.landing_done():
                self.change_state(MissionState.MISSION_DONE)
            return

        if self.state == MissionState.WP1_LANDING:


            self.publish_mux_source(
                "PX4_LAND"
            )
            
            self.publish_mission_state(
                "WP1_LANDING"
            )

            # Generator가 WP1 상공에 도착했으므로
            # Offboard setpoint를 중단하고 PX4 AUTO LAND로 넘긴다.
            

            self.publish_status(
                "WP1_PX4_LAND_ACTIVE"
            )

            if self._check_active_node_timeout(
                "vertiport_tracking",
                self.last_vertiport_status_time,
            ):
                return

            if self.landing_done():
                self.change_state(
                    MissionState.MISSION_DONE
                )

            return

        if self.state == MissionState.WP2_STOP:
            self.publish_mission_state(
                "WP2_STOP"
            )

            self.publish_mux_source(
                "PX4_LAND"
                if self.px4_land_handoff_active(
                    self.wp2_stop_status
                )
                else "WP2_STOP"
            )

            self.publish_status(
                "WP2_STOP_ACTIVE"
            )

            if self._check_active_node_timeout(
                "wp2_stop",
                self.last_wp2_stop_status_time,
            ):
                return

            if self.wp2_stop_aborted():
                self.change_state(
                    MissionState.FAILSAFE
                )
                return

            if self.wp2_stop_done():
                self.change_state(
                    MissionState.MISSION_DONE
                )

            return


        if self.state == MissionState.WP3_TEST:
            self.publish_mission_state(
                "WP3_TEST"
            )

            self.publish_mux_source(
                "PX4_LAND"
                if self.px4_land_handoff_active(
                    self.wp3_test_status
                )
                else "WP3_TEST"
            )

            self.publish_status(
                "WP3_TEST_ACTIVE"
            )

            if self._check_active_node_timeout(
                "wp3_test",
                self.last_wp3_test_status_time,
            ):
                return

            if self.wp3_test_aborted():
                self.change_state(
                    MissionState.FAILSAFE
                )
                return

            if self.wp3_test_done():
                self.change_state(
                    MissionState.MISSION_DONE
                )

            return

        if self.state == MissionState.ONE_YOLO:
            # Terminal diagnostics are repeated for late subscribers. Ignore
            # an old COMPLETE/REJECTED until this request gets a fresh phase ACK.
            if not self.one_yolo_request_acknowledged:
                if self._check_active_node_timeout("one_yolo_start_ack", 0.0):
                    self.publish_mux_source("SAFETY")
                    return
                self.publish_mission_state("ONE_YOLO")
                self.publish_mux_source("HOLD")
                self.publish_status("ONE_YOLO_START_REQUESTED")
                return
            code = _status_code(self.one_yolo_status)
            if code == "ONE_YOLO_START_REJECTED":
                rejected_status = self.one_yolo_status
                self.get_logger().warn(rejected_status)
                self.change_state(MissionState.WAIT_START)
                self.publish_mission_state("INACTIVE")
                self.publish_mux_source("HOLD")
                self.publish_status(rejected_status)
                return
            if code == "ONE_YOLO_ABORTED":
                self.change_state(MissionState.FAILSAFE)
                self.publish_mux_source("SAFETY")
                return
            if code == "ONE_YOLO_COMPLETE":
                self.change_state(MissionState.MISSION_DONE)
                self.publish_mux_source("HOLD")
                return
            if self._check_active_node_timeout("one_yolo", self.last_one_yolo_status_time):
                self.publish_mux_source("SAFETY")
                return
            self.publish_mission_state("ONE_YOLO")
            self.publish_mux_source("PX4_LAND" if self.px4_land_handoff_active(self.one_yolo_status)
                                    else "ONE_YOLO")
            self.publish_status("ONE_YOLO_ACTIVE")
            return

        if self.state == MissionState.TWO_YOLO_TEST:
            self.publish_mission_state("TWO_YOLO_TEST")
            self.publish_mux_source(
                "PX4_LAND"
                if self.px4_land_handoff_active(self.two_yolo_test_status)
                else "TWO_YOLO"
            )
            self.publish_status("TWO_YOLO_TEST_ACTIVE")

            if self._check_active_node_timeout(
                "two_yolo_test", self.last_two_yolo_test_status_time
            ):
                return
            if self.two_yolo_test_aborted():
                self.change_state(MissionState.FAILSAFE)
                return
            if self.two_yolo_test_done():
                self.change_state(MissionState.MISSION_DONE)
            return

        if self.state == MissionState.WP2_TEST:
            self.publish_mission_state(
                "WP2_TEST"
            )

            self.publish_mux_source(
                "PX4_LAND"
                if self.px4_land_handoff_active(
                    self.wp2_test_status
                )
                else "WP2_TEST"
            )

            self.publish_status(
                "WP2_TEST_ACTIVE"
            )

            if self._check_active_node_timeout(
                "wp2_test",
                self.last_wp2_test_status_time,
            ):
                return

            if self.wp2_test_aborted():
                self.change_state(
                    MissionState.FAILSAFE
                )
                return

            if self.wp2_test_done():
                self.change_state(
                    MissionState.MISSION_DONE
                )

            return

        if self.state == MissionState.MISSION_DONE:
            self.publish_mission_state("MISSION_DONE")
            self.publish_mux_source("HOLD")
            self.publish_status("MISSION_DONE")
            return

        if self.state == MissionState.FAILSAFE:
            self.publish_mission_state(
                "FAILSAFE"
            )
            self.publish_mux_source(
                "SAFETY"
            )
            self.publish_status(
                "FAILSAFE_SAFETY_ACTIVE"
            )
            return

        if self.state == MissionState.WP1_TEST:
            self.publish_mission_state(
                "WP1_TEST"
            )

            self.publish_mux_source(
                "PX4_LAND"
                if self.px4_land_handoff_active(
                    self.wp1_test_status
                )
                else "GENERATOR"
            )

            self.publish_status(
                "WP1_TEST_ACTIVE"
            )

            if self._check_active_node_timeout(
                "wp1_test",
                self.last_wp1_test_status_time,
            ):
                return

            if self.wp1_test_aborted():
                self.change_state(
                    MissionState.FAILSAFE
                )
                return

            if self.wp1_test_done():
                self.change_state(
                    MissionState.MISSION_DONE
                )



            return

def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionManager()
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
