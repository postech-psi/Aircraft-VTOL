"""Jetson의 PWM 요청을 MAVLink 메시지로 바꿔 Pixhawk에 보냅니다.

코드를 공부할 때 main.py와 runner.py를 읽은 뒤 보세요.
connect()는 Pixhawk 설정을 읽어 확인하고, start()는 시험 출력을 시작합니다.
모터 출력 명령은 만료 시간이 있으므로 별도 실행 흐름(thread)에서 계속 갱신합니다.
stop()은 갱신을 멈추고 정지 출력/시험 제어권 반환을 요청합니다.
ACK는 명령을 받았다는 응답이며 실제 펄스나 모터 정지를 측정한 결과는 아닙니다.
비행용 arm 상태로 전환하거나 Pixhawk 파라미터를 자동 변경하지 않습니다.
"""

import math
import threading
import time

COMMAND = 310


class ControlError(RuntimeError):
    """연결/명령 응답/설정 확인에 문제가 있어 출력을 계속할 수 없다는 오류."""


class MavlinkTransport:
    """pymavlink 라이브러리로 실제 USB-TTL 포트를 읽고 씁니다.

    Controller는 메시지의 의미를 판단하고, 이 클래스는 메시지를 실제 선으로 보냅니다.
    모의 실행에서는 같은 함수 이름을 가진 FakeTransport로 이 부분만 바꿉니다.
    """

    def __init__(self, config):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.config = config
        self.connection = mavutil.mavlink_connection(config["port"],
            baud=config["baud"], source_system=config["source_system"],
            source_component=config["source_component"], dialect="common",
            autoreconnect=False)

    def receive(self, timeout):
        if timeout <= 0:
            # pymavlink는 timeout=0이면 이미 도착한 프레임도 읽기 전에 반환할 수 있습니다.
            return self.connection.recv_match(blocking=False)
        return self.connection.recv_match(blocking=True, timeout=timeout)

    def send_test(self, value, timeout):
        # Pixhawk에는 'MAIN 3번' 대신 'Motor 1 기능'을 시험하라는 명령을 보냅니다.
        # 이 메시지의 다섯 번째 인자는 1000 + 기능 번호입니다. Motor1=101 → 1101.
        config = self.config
        self.connection.mav.command_long_send(config["target_system"],
            config["target_component"], COMMAND, 0, value, timeout, 0, 0,
            1000 + config["motor_function"], 0, 0)

    def request_param(self, name):
        self.connection.mav.param_request_read_send(self.config["target_system"],
            self.config["target_component"], name.encode("ascii"), -1)

    def decode_param(self, message):
        # Pixhawk 설정의 정수는 4바이트 묶음으로 실려 올 수 있습니다.
        # 보이는 float 숫자를 단순 int()로 바꾸지 않고, 원래 정수 형식으로 풀어야
        # Motor 기능 번호나 최소 PWM을 정확하게 비교할 수 있습니다.
        import struct
        param_type = int(message.param_type)
        if param_type == self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32:
            return float(message.param_value)
        formats = {1: "B", 2: "b", 3: "H", 4: "h", 5: "I", 6: "i"}
        if param_type not in formats:
            raise ControlError(f"지원하지 않는 파라미터 형식: {param_type}")
        packed = struct.pack("<f", message.param_value)
        size = struct.calcsize(formats[param_type])
        return struct.unpack("<" + formats[param_type], packed[:size])[0]

    def close(self):
        self.connection.close()


class PixhawkController:
    """읽은 장치 설정, 반복 출력, 오류와 정지 결과를 한 곳에서 관리합니다."""
    def __init__(self, config, transport=None):
        self.config = config
        self.transport = transport
        # Event는 다른 실행 흐름에 '그만 보내라' 같은 신호를 전달하는 표식입니다.
        self._stop = threading.Event()
        self._started = threading.Event()
        self._thread = None
        # 실험 흐름과 통신 흐름이 같은 값을 동시에 바꾸지 못하게 잠급니다.
        self._lock = threading.Lock()
        self._error = None
        self._value = float("nan")
        self._progress = time.monotonic()
        self._heartbeat = 0.0
        self._armed = False
        self.stop_report = {"nan_ack": False, "release_ack": False,
                            "physical_stop_verified": False, "output_attempted": False}
        self.preflight_parameters = {}

    def _ours(self, message):
        return (message.get_srcSystem() == self.config["target_system"] and
                message.get_srcComponent() == self.config["target_component"])

    def _observe(self, message):
        if message and self._ours(message) and message.get_type() == "HEARTBEAT":
            if message.autopilot != 12:  # MAV_AUTOPILOT_PX4
                raise ControlError("설정된 대상이 PX4 autopilot이 아닙니다.")
            self._heartbeat = time.monotonic()
            self._armed = bool(message.base_mode & 128)
            if self._armed:
                raise ControlError("arm 상태에서는 실행할 수 없습니다. 갱신을 중단합니다.")

    def _receive(self, timeout):
        message = self.transport.receive(timeout)
        self._observe(message)
        return message

    def _param(self, name):
        # 파라미터는 Pixhawk 안에 저장된 설정값입니다. 여기서는 읽기만 합니다.
        # 값이 다르면 자동으로 바꾸지 않고 중단하므로 QGroundControl에서 확인하세요.
        self.transport.request_param(name)
        deadline = time.monotonic() + self.config["connect_timeout_s"]
        while time.monotonic() < deadline:
            message = self._receive(min(0.05, deadline - time.monotonic()))
            if message and self._ours(message) and message.get_type() == "PARAM_VALUE":
                identifier = message.param_id
                if isinstance(identifier, bytes):
                    identifier = identifier.decode("ascii")
                if identifier.rstrip("\x00") == name:
                    value = self.transport.decode_param(message)
                    self.preflight_parameters[name] = value
                    return value
        raise ControlError(f"파라미터 응답 없음: {name}")

    def connect(self):
        if self.transport is None:
            self.transport = MavlinkTransport(self.config)
        deadline = time.monotonic() + self.config["connect_timeout_s"]
        while not self._heartbeat and time.monotonic() < deadline:
            self._receive(0.05)
        if not self._heartbeat:
            raise ControlError("대상 PX4 HEARTBEAT 시간 초과")
        channel = self.config["output_channel"]
        expected = {f"PWM_MAIN_FUNC{channel}": self.config["motor_function"],
            f"PWM_MAIN_MIN{channel}": self.config["pwm_min_us"],
            f"PWM_MAIN_MAX{channel}": self.config["pwm_max_us"],
            f"PWM_MAIN_DIS{channel}": self.config["pwm_disarmed_us"],
            "THR_MDL_FAC": 0, "CA_R_REV": 0, "COM_MOT_TEST_EN": 1}
        for name, wanted in expected.items():
            actual = self._param(name)
            if not math.isfinite(actual) or abs(actual - wanted) > 1e-6:
                raise ControlError(f"{name}={actual}, 필요한 값={wanted}. QGC에서 확인하세요.")
        if int(self._param("PWM_MAIN_REV")) & (1 << (channel - 1)):
            raise ControlError("해당 MAIN 출력 반전은 지원하지 않습니다.")
        timer_index = 0 if channel <= 2 else 1 if channel <= 4 else 2
        rate = self._param(f"PWM_MAIN_TIM{timer_index}")
        if not 1 <= rate <= 1000:
            raise ControlError("MAIN 출력은 일반 PWM 양수 Hz로 설정해야 합니다 (OneShot 제외).")
        # 같은 Motor 기능을 두 출력에 배정하면 둘 다 움직일 수 있습니다.
        # 명령은 물리 채널이 아니라 Motor 기능을 지정합니다. 다른 Motor 기능은
        # 그대로 두되, 선택한 기능이 다른 출력에도 배정되어 있으면 시작하지 않습니다.
        for prefix in ("PWM_MAIN", "PWM_AUX"):
            for index in range(1, 9):
                if prefix == "PWM_MAIN" and index == channel:
                    continue
                name = f"{prefix}_FUNC{index}"
                function = self._param(name)
                if not math.isfinite(function) or function != int(function):
                    raise ControlError(f"{name}: 출력 기능 값을 확인할 수 없습니다.")
                if function == self.config["motor_function"]:
                    raise ControlError(f"{name}={int(function)}: 선택한 Motor 기능이 중복 배정되어 있습니다.")
        self._drain()
        self._check_link()

    def _drain(self):
        # ACK는 Pixhawk의 명령 응답입니다. 이전 응답을 새 명령의 것으로 오해하지
        # 않도록 수신 대기분을 먼저 읽습니다. 아주 늦은 같은 명령의 ACK까지
        # 완벽히 구별할 수는 없으므로 실제 파형 검증도 별도로 필요합니다.
        for unused in range(256):
            if self._receive(0) is None:
                return
        raise ControlError("수신 버퍼가 과도하게 밀려 있습니다.")

    def _check_link(self):
        if self._armed or time.monotonic() - self._heartbeat > self.config["heartbeat_timeout_s"]:
            raise ControlError("HEARTBEAT 만료 또는 arm 감지")

    def _command(self, value, timeout):
        self._drain()
        if math.isfinite(value) and timeout > 0:
            self.stop_report["output_attempted"] = True
        self.transport.send_test(value, timeout)
        deadline = time.monotonic() + self.config["ack_timeout_s"]
        received = 0
        last_ack = None
        while time.monotonic() < deadline:
            message = self._receive(min(0.02, deadline - time.monotonic()))
            if message is None:
                continue
            received += 1
            if message.get_type() != "COMMAND_ACK":
                continue
            last_ack = message
            if not self._ours(message) or message.command != COMMAND:
                continue
            # MAVLink 1에서 ACK target 필드는 없을 수 있어 0도 허용합니다.
            if getattr(message, "target_system", 0) not in (0, self.config["source_system"]):
                continue
            if getattr(message, "target_component", 0) not in (0, self.config["source_component"]):
                continue
            if time.monotonic() > deadline:
                break
            if message.result != 0:  # ACCEPTED만 인정. IN_PROGRESS도 출력 성공으로 간주하지 않음
                raise ControlError(f"ACTUATOR_TEST ACK 거부/미완료 result={message.result}")
            return
        # 출력 명령 재시도는 하지 않습니다. ACK 유실도 시험 실패로 정지합니다.
        if math.isfinite(value):
            phase = "출력 갱신" if self._started.is_set() else "첫 출력"
        else:
            phase = "정지" if timeout > 0 else "제어권 반환"
        detail = "없음"
        if last_ack is not None:
            detail = (f"cmd={last_ack.command} result={last_ack.result} "
                      f"src={last_ack.get_srcSystem()}/{last_ack.get_srcComponent()} "
                      f"dst={getattr(last_ack, 'target_system', 0)}/{getattr(last_ack, 'target_component', 0)}")
        raise ControlError(f"ACTUATOR_TEST ACK 시간 초과 ({phase}, 제한 {self.config['ack_timeout_s']:g} s, "
                           f"수신 메시지 {received}개, 마지막 ACK: {detail})")

    def set_pwm(self, pwm):
        minimum, maximum = self.config["pwm_min_us"], self.config["pwm_max_us"]
        if isinstance(pwm, bool) or not isinstance(pwm, int) or not minimum <= pwm <= maximum:
            raise ValueError("PWM은 설정 범위 안의 정수 us여야 합니다.")
        with self._lock:
            # MAVLink 시험 명령은 us가 아니라 0~1 값을 받습니다.
            # 예: 최소 1000, 최대 2000일 때 1500 us는 0.5입니다.
            # 출력 반전/가역 모터/추력 곡선이 켜지면 이 식이 맞지 않아 connect에서 막습니다.
            self._value = (pwm - minimum) / (maximum - minimum)

    def start(self, pwm):
        if self._thread is not None:
            raise ControlError("Controller는 한 번만 시작할 수 있습니다.")
        self.set_pwm(pwm)
        self._progress = time.monotonic()
        self._thread = threading.Thread(target=self._worker, name="pixhawk-refresh", daemon=True)
        self._thread.start()
        if not self._started.wait(self.config["ack_timeout_s"] + 0.5):
            self._stop.set()
            raise ControlError("출력 worker 시작 시간 초과")
        self.assert_healthy()

    def assert_healthy(self):
        # Runner가 여기까지 실행됐다는 시간을 남깁니다. 통신은 살아 있어도
        # 측정 프로그램이 멎으면 출력을 유지하면 안 되기 때문입니다.
        if self._thread is None and self.transport is not None:
            # 영점 중에도 상태를 확인합니다. 출력 시작 뒤 수신은 worker만 합니다.
            self._drain()
            self._check_link()
        with self._lock:
            if self._error:
                raise ControlError(str(self._error)) from self._error
            self._progress = time.monotonic()

    def _worker(self):
        try:
            while not self._stop.is_set():
                self._drain()
                self._check_link()
                with self._lock:
                    value, progress = self._value, self._progress
                if time.monotonic() - progress > self.config["main_lease_s"]:
                    raise ControlError("실험 스레드 진행 watchdog 만료")
                self._command(value, self.config["command_timeout_s"])
                self._started.set()
                self._stop.wait(self.config["refresh_s"])
        except BaseException as error:
            with self._lock:
                self._error = error
            self._started.set()
        finally:
            # 이 명령에서 NaN은 '설정된 정지 출력'을 뜻합니다. 값 0은 최소 운전
            # 출력이므로 정지 용도로 쓰지 않습니다. 그다음 timeout=0으로 시험을 끝냅니다.
            # 통신이 끊기면 이 요청도 못 전하므로 이전 명령의 만료 시간이 필요합니다.
            for value, timeout, key in [(float("nan"), self.config["command_timeout_s"], "nan_ack"),
                                        (float("nan"), 0, "release_ack")]:
                try:
                    self._command(value, timeout)
                    self.stop_report[key] = True
                except BaseException as error:
                    self.stop_report[key + "_error"] = str(error)

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(3 * self.config["ack_timeout_s"] + 1)
            if self._thread.is_alive():
                raise ControlError("출력 worker 종료 실패. ESC 전원 차단이 필요합니다.")
        if self._error is not None:
            self.stop_report["worker_error"] = str(self._error)
        return dict(self.stop_report)

    def close(self):
        self.stop()
        if self.transport is not None:
            self.transport.close()
