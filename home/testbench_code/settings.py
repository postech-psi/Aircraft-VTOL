"""config.yaml을 읽고 잘못된 설정으로 모터 명령을 보내지 않도록 막습니다.

load_config: YAML 글을 Python에서 다룰 설정 묶음으로 읽습니다.
validate: 실제 실행에 필요한 포트/핀/계수와 시간 조건을 검사합니다.
simulation_config: 실제 설정 파일은 보존하고 가짜 장치 값만 채웁니다.
설정을 직접 입력할 때는 이 파일보다 config.yaml과 README를 먼저 보세요.
"""

import copy
import math
from pathlib import Path


def load_config(path):
    # 실행한 위치가 달라도 결과가 같은 곳에 쌓이도록 config 파일 위치를 기준으로 씁니다.
    import yaml
    config_path = Path(path).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("설정 최상위는 YAML mapping이어야 합니다.")
    config["logging"]["results_dir"] = str(
        config_path.parent / config["logging"]["results_dir"])
    return config


def simulation_config(config):
    # 복사본만 바꿉니다. 가짜 교정 계수가 사용자의 config.yaml에 저장되면 안 됩니다.
    result = copy.deepcopy(config)
    result["pixhawk"].update(port="SIMULATION", baud=115200, target_system=1,
        output_channel=1, motor_function=101, pwm_min_us=1000,
        pwm_max_us=2000, pwm_disarmed_us=900, bench_verified=True)
    result["hx711"].update(dout_pin=29, sck_pin=31, timing_verified=True,
        logic_3v3_verified=True)
    result["calibration"]["counts_per_kg"] = 100000.0
    result["experiment"]["max_abs_thrust_n"] = 100.0
    return result


def number(section, key, minimum=None, maximum=None, integer=False):
    """숫자와 범위를 확인합니다. 미입력(null), 참/거짓, 무한대는 숫자로 받지 않습니다."""
    value = section.get(key)
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValueError(f"{key}: 숫자를 입력하세요 (현재 {value!r}).")
    if not math.isfinite(value) or (integer and int(value) != value):
        raise ValueError(f"{key}: 유한한 {'정수' if integer else '수'}가 필요합니다.")
    if minimum is not None and value < minimum:
        raise ValueError(f"{key}: {minimum} 이상이어야 합니다.")
    if maximum is not None and value > maximum:
        raise ValueError(f"{key}: {maximum} 이하여야 합니다.")
    return value


def validate(config):
    """장치 연결 전에 필수 설정과 오류 감지용 시간 간격을 확인합니다."""
    motor, sensor = config["pixhawk"], config["hx711"]
    calibration, experiment = config["calibration"], config["experiment"]
    if not isinstance(motor.get("port"), str) or not motor["port"].strip():
        raise ValueError("pixhawk.port에 실제 시리얼 포트를 입력하세요.")
    for key, lower, upper in [("baud", 9600, 3000000), ("target_system", 1, 255),
            ("target_component", 1, 255), ("source_system", 1, 255),
            ("source_component", 1, 255), ("output_channel", 1, 8),
            ("motor_function", 101, 112)]:
        number(motor, key, lower, upper, integer=True)
    if motor["source_system"] == motor["target_system"]:
        raise ValueError("MAVLink 송신 system id는 Pixhawk와 달라야 합니다.")
    for key in ("pwm_min_us", "pwm_max_us", "pwm_disarmed_us"):
        number(motor, key, 800, 2200, integer=True)
    if not motor["pwm_disarmed_us"] <= motor["pwm_min_us"] < motor["pwm_max_us"]:
        raise ValueError("정지 PWM <= 최소 PWM < 최대 PWM이어야 합니다.")
    for key in ("refresh_s", "ack_timeout_s", "command_timeout_s",
                "heartbeat_timeout_s", "connect_timeout_s", "main_lease_s"):
        number(motor, key, 0.01)
    if motor["command_timeout_s"] > 3:
        raise ValueError("PX4 ACTUATOR_TEST timeout은 최대 3초입니다.")
    if 2 * (motor["refresh_s"] + motor["ack_timeout_s"]) >= motor["command_timeout_s"]:
        # 정상 통신에서도 ACK 응답을 기다리는 시간이 있습니다. 그 사이 PX4 명령이
        # 만료되지 않도록 갱신+대기 합계보다 만료 시간을 충분히 길게 잡습니다.
        raise ValueError("갱신 주기+ACK 대기 합계는 명령 timeout 절반 미만이어야 합니다.")
    if motor.get("bench_verified") is not True:
        raise ValueError("pixhawk.bench_verified: 무프로펠러 출력/정지 시험 확인이 필요합니다.")
    for key in ("dout_pin", "sck_pin"):
        number(sensor, key, 1, 40, integer=True)
    if sensor["dout_pin"] == sensor["sck_pin"]:
        raise ValueError("DOUT와 SCK 핀은 달라야 합니다.")
    if sensor.get("rate_sps") not in (10, 80) or sensor.get("gain") != 128:
        raise ValueError("HX711 RATE는 10/80, gain은 128만 지원합니다.")
    number(sensor, "read_timeout_s", 0.05)
    number(sensor, "max_sck_high_us", 1, 50)
    if sensor["read_timeout_s"] + motor["refresh_s"] >= motor["main_lease_s"]:
        # 센서가 정상적으로 대기하는 동안을 프로그램 멈춤으로 오해하지 않게 합니다.
        raise ValueError("센서 timeout+갱신 주기는 main lease보다 짧아야 합니다.")
    if sensor.get("logic_3v3_verified") is not True:
        raise ValueError("hx711.logic_3v3_verified: 3.3V 로직/공통접지 확인이 필요합니다.")
    for key in ("timing_verified", "allow_unverified_timing"):
        if not isinstance(sensor.get(key, False), bool):
            raise ValueError(f"hx711.{key}: true 또는 false로 입력하세요.")
    if not sensor.get("timing_verified", False) and not sensor.get("allow_unverified_timing", False):
        raise ValueError("HX711 파형 미실측: timing_verified는 false로 유지하고, "
                         "50 us 소프트웨어 검사로 진행하려면 allow_unverified_timing: true를 입력하세요.")
    if number(calibration, "counts_per_kg") == 0:
        raise ValueError("교정 계수는 0일 수 없습니다.")
    number(calibration, "tare_samples", 1, 10000, integer=True)
    number(calibration, "gravity_m_s2", 9, 10)
    number(experiment, "stabilization_s", 10)
    number(experiment, "discard_after_start", 5, 100, integer=True)
    number(experiment, "max_invalid_samples", 0, 1000, integer=True)
    number(experiment, "max_duration_s", 10, 3600)
    number(experiment, "max_abs_thrust_n", 0.001)
    for key in ("esc_high_hold_s", "esc_low_hold_s"):
        number(experiment, key, 1, 30)


def validate_request(config, pwm, samples):
    """CLI 이외에서 호출하는 경우에도 범위 밖 PWM/샘플 수를 차단합니다."""
    motor = config["pixhawk"]
    number({"pwm": pwm}, "pwm", motor["pwm_min_us"], motor["pwm_max_us"], True)
    number({"samples": samples}, "samples", 1, 1000000, True)
