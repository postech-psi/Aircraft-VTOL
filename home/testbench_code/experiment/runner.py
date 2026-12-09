"""실험을 어떤 순서로 진행할지 적은 파일. main.py 다음에 읽으세요.

정지 상태에서 영점 구하기 → 고정 PWM 시작 → 10초 기다리기 → N개 측정 → 정지/저장.
motor는 출력 담당, sensor는 raw 읽기 담당, calibration은 N 환산 담당입니다.
이 파일에는 키보드 입력을 넣지 않아 나중에 화면에서도 같은 실험을 호출할 수 있습니다.
"""

import threading
import time
from sensors.hx711 import InvalidSample
from settings import validate_request


class ExperimentRunner:
    def __init__(self, motor, sensor, calibration, config, on_event=None):
        self.motor, self.sensor = motor, sensor
        self.calibration, self.config = calibration, config
        self.on_event = on_event or (lambda event: None)
        self.cancel_event = threading.Event()
        self.deadline = None
        self.invalid_samples = 0

    def cancel(self):
        # 중단 요청 표시입니다. 측정/대기 중 _check()가 이 표시를 보고 빠져나옵니다.
        self.cancel_event.set()

    def _check(self):
        if self.cancel_event.is_set():
            raise InterruptedError("사용자 중단 요청")
        if self.deadline and time.monotonic() >= self.deadline:
            raise TimeoutError("실험 최대 시간 초과")
        self.motor.assert_healthy()

    def _wait(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self._check()
            self.cancel_event.wait(min(0.02, max(0, deadline - time.monotonic())))
        self._check()

    def _read(self):
        while True:
            self._check()
            try:
                value = self.sensor.read_raw()
                self._check()
                return value
            except InvalidSample as error:
                self.invalid_samples += 1
                self.on_event({"phase": "invalid_sample", "reason": str(error),
                               "count": self.invalid_samples})
                if self.invalid_samples > self.config["experiment"]["max_invalid_samples"]:
                    raise RuntimeError("유효하지 않은 표본 허용 누계 초과") from error

    def run(self, pwm, samples, logger, simulated=False):
        status, error_text = "failed", None
        body_failed = False
        measurement_started = None
        stabilization_actual_s = None
        run_started = time.monotonic()
        experiment = self.config["experiment"]
        self.deadline = time.monotonic() + experiment["max_duration_s"]
        try:
            validate_request(self.config, pwm, samples)
            self.on_event({"phase": "tare"})
            # 센서 기동 필터가 안정되도록 5개를 먼저 읽고 버립니다.
            for unused in range(5):
                self._read()
            # 이때까지는 모터 출력 시험을 시작하지 않습니다. 장치 자체 무게가 기준입니다.
            self.calibration.tare(self.sensor, self.config["calibration"]["tare_samples"], self._check)
            self._check()
            self.motor.start(pwm)
            self.on_event({"phase": "stabilizing", "seconds": experiment["stabilization_s"]})
            stabilization_started = time.monotonic()
            self._wait(experiment["stabilization_s"])
            stabilization_actual_s = time.monotonic() - stabilization_started
            # 기다리는 동안 HX711 안에 남아 있던 값은 본 측정에 넣지 않습니다.
            for unused in range(experiment["discard_after_start"]):
                self._read()
            measurement_started = time.monotonic()
            for index in range(1, samples + 1):
                raw = self._read()
                thrust = self.calibration.thrust_n(raw)
                if abs(thrust) > experiment["max_abs_thrust_n"]:
                    raise RuntimeError(f"추력 중단 임계값 초과: {thrust:.3f} N")
                logger.sample(index, time.monotonic() - measurement_started, pwm, thrust, raw)
                self.on_event({"phase": "sample", "index": index, "total": samples,
                               "thrust_n": thrust})
            status = "completed"
        except BaseException as error:
            body_failed = True
            error_text = f"{type(error).__name__}: {error}"
            if isinstance(error, (KeyboardInterrupt, InterruptedError)):
                status = "cancelled"
            raise
        finally:
            # finally는 정상 완료와 오류 모두에서 실행됩니다. 파일 마무리보다
            # 모터 정지 요청을 먼저 합니다. 강제 전원 차단 때는 실행되지 못합니다.
            try:
                stop_report = self.motor.stop()
            except BaseException as error:
                stop_report = {"error": str(error), "physical_stop_verified": False}
                status = "failed"
                error_text = (error_text or "") + f"; 정지 오류: {error}"
            if stop_report.get("output_attempted") and (
                    not stop_report.get("nan_ack") or not stop_report.get("release_ack")):
                status = "failed"
                error_text = (error_text or "") + "; 정지 ACK 미확인: 전원 차단/장치 확인 필요"
            if stop_report.get("worker_error"):
                status = "failed"
                error_text = (error_text or "") + "; 출력 worker: " + stop_report["worker_error"]
            logger.finish(status, error_text, stop_report, {"simulated": simulated,
                "invalid_samples": self.invalid_samples, "tare_offset_counts": self.calibration.offset,
                "counts_per_kg": self.calibration.counts_per_kg,
                "stabilization_target_s": experiment["stabilization_s"],
                "stabilization_actual_s": stabilization_actual_s,
                "runtime_s": time.monotonic() - run_started,
                "measurement_clock": "monotonic seconds after discard",
                "hx711_timing_verified": self.config["hx711"].get("timing_verified", False),
                "hx711_allow_unverified_timing": self.config["hx711"].get("allow_unverified_timing", False),
                "hx711_backend": getattr(self.sensor, "backend", "simulation" if simulated else "unknown"),
                "hx711_max_sck_high_us": self.config["hx711"]["max_sck_high_us"],
                "hx711_peak_high_upper_bound_us": getattr(self.sensor, "max_high_upper_us", None),
                "max_abs_thrust_n": experiment["max_abs_thrust_n"],
                "preflight_parameters": self.motor.preflight_parameters})
            if status == "failed" and error_text and not body_failed:
                # 측정 본문의 원래 예외는 보존하고, 정상 측정 후 정지 실패만 새로 알립니다.
                raise RuntimeError(error_text)
        return logger.summary_path

    def calibrate_esc(self, high_pwm, low_pwm):
        """ESC가 높은/낮은 PWM의 의미를 배우는 별도 교정 절차입니다.

        로드셀에 추를 올리는 Arduino 교정과 다릅니다. 일반 측정에서는 호출하지 않습니다.
        제조사가 이 절차를 지원할 때만 프로펠러 제거/ESC 전원 분리 후 시작하세요.
        high 유지 시간 안에 사용자가 전원을 연결하고, 코드는 정해진 시간 후 low로 바꿉니다.
        """
        validate_request(self.config, high_pwm, 1)
        validate_request(self.config, low_pwm, 1)
        if high_pwm <= low_pwm:
            raise ValueError("교정 high PWM은 low PWM보다 커야 합니다.")
        experiment = self.config["experiment"]
        self.deadline = time.monotonic() + experiment["max_duration_s"]
        try:
            self.motor.start(high_pwm)
            self.on_event({"phase": "esc_high", "message": "지금 ESC 전원을 연결하세요."})
            self._wait(experiment["esc_high_hold_s"])
            self.motor.set_pwm(low_pwm)
            self.on_event({"phase": "esc_low"})
            self._wait(experiment["esc_low_hold_s"])
        finally:
            report = self.motor.stop()
            if not report.get("nan_ack") or not report.get("release_ack"):
                raise RuntimeError("ESC 교정 종료 ACK 미확인. 전원을 차단하세요.")
