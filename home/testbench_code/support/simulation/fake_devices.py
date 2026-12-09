"""--simulate 실행에서 진짜 장치 대신 쓸 응답과 센서 숫자를 만듭니다.

PC에서 실행 순서와 CSV 저장을 익히기 위한 파일입니다. 평소 수정하지 않습니다.
숫자를 다시 비교할 수 있도록 같은 난수 시작값(seed)을 사용합니다.
Pixhawk 펌웨어를 실행하는 시험이 아니므로 실제 모터 성능을 예측하지 못합니다.
"""

import math
import random
import time
from collections import deque
from types import SimpleNamespace


class FakeMessage(SimpleNamespace):
    def get_type(self):
        return self.kind

    def get_srcSystem(self):
        return self.system

    def get_srcComponent(self):
        return self.component


class FakeTransport:
    def __init__(self, config):
        self.config = config
        channel = config["output_channel"]
        self.parameters = {f"{prefix}_FUNC{index}": 0 for prefix in ("PWM_MAIN", "PWM_AUX")
                           for index in range(1, 9)}
        self.parameters.update({f"PWM_MAIN_FUNC{channel}": config["motor_function"],
            f"PWM_MAIN_MIN{channel}": config["pwm_min_us"],
            f"PWM_MAIN_MAX{channel}": config["pwm_max_us"],
            f"PWM_MAIN_DIS{channel}": config["pwm_disarmed_us"],
            "THR_MDL_FAC": 0, "CA_R_REV": 0, "PWM_MAIN_REV": 0, "COM_MOT_TEST_EN": 1,
            "PWM_MAIN_TIM0": 400, "PWM_MAIN_TIM1": 400, "PWM_MAIN_TIM2": 400})
        self.queue = deque()
        self.commands = []
        self.ack_result = 0
        self.drop_ack = False
        self.heartbeat_enabled = True
        self.armed = False
        self._last_heartbeat = 0
        self.value = float("nan")
        self.expires = 0
        self.closed = False

    def message(self, kind, **fields):
        return FakeMessage(kind=kind, system=self.config["target_system"],
                           component=self.config["target_component"], **fields)

    def receive(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            if self.queue:
                return self.queue.popleft()
            if self.heartbeat_enabled and time.monotonic() - self._last_heartbeat >= 0.1:
                self._last_heartbeat = time.monotonic()
                return self.message("HEARTBEAT", autopilot=12, base_mode=128 if self.armed else 0)
            if time.monotonic() >= deadline:
                return None
            time.sleep(min(0.001, max(0, deadline - time.monotonic())))

    def send_test(self, value, timeout):
        self.commands.append((time.monotonic(), value, timeout))
        if self.ack_result == 0:
            self.value = value
            self.expires = time.monotonic() + timeout if timeout > 0 else 0
        if not self.drop_ack:
            self.queue.append(self.message("COMMAND_ACK", command=310, result=self.ack_result))

    def request_param(self, name):
        if name in self.parameters:
            self.queue.append(self.message("PARAM_VALUE", param_id=name, param_value=self.parameters[name]))

    def decode_param(self, message):
        return message.param_value

    def active_value(self):
        return self.value if time.monotonic() < self.expires else float("nan")

    def close(self):
        self.closed = True


class FakeHX711:
    def __init__(self, transport, rate_sps=80):
        self.transport, self.rate_sps = transport, rate_sps
        self.random = random.Random(20261109)
        self.closed = False

    def read_raw(self):
        time.sleep(1 / self.rate_sps)
        value = self.transport.active_value()
        # 가상 교정은 100000 counts/kg. 추력 특성은 설명용이며 실제 모터 추정 아님.
        mass = 0 if math.isnan(value) else 2 * value ** 2
        return round(20000 + 100000 * mass + self.random.gauss(0, 12))

    def close(self):
        self.closed = True
