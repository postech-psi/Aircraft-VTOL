"""프로그램을 시작하는 파일. 코드를 공부할 때 첫 번째로 읽으세요.

역할: 설정 읽기 → PWM/표본 수 입력 → 장치 연결 → 실험 실행 → 연결 정리.
실험의 세부 순서는 experiment/runner.py가 담당합니다.
--simulate를 붙이면 가짜 장치를 사용하므로 Windows에서도 연습할 수 있습니다.
"""

import argparse
import signal
import sys
from pathlib import Path
from control.pixhawk import PixhawkController
from data.csv_logger import CSVLogger
from experiment.runner import ExperimentRunner
from sensors.calibration import Calibration
from settings import load_config, simulation_config, validate, validate_request
from support.analyze_mapping import build_summaries, identifier, next_repeat_id


def event_printer(event):
    """실험 모듈이 보낸 진행 정보를 사람이 읽을 문장으로 표시합니다."""
    if event["phase"] == "sample":
        print(f"[3/4] 측정 {event['index']}/{event['total']}: {event['thrust_n']:.6f} N", flush=True)
    else:
        messages = {
            "tare": "[1/4] 모터가 멈춘 상태에서 로드셀 영점을 구합니다.",
            "stabilizing": f"[2/4] 입력 PWM을 유지하며 {event.get('seconds', 0):g}초 기다립니다.",
            "invalid_sample": f"측정값을 건너뜁니다: {event.get('reason', '')}",
            "esc_high": "ESC 교정: 높은 PWM을 보내는 중입니다. 지금 ESC 전원을 연결하세요.",
            "esc_low": "ESC 교정: 낮은 PWM으로 바꿨습니다.",
        }
        print(messages.get(event["phase"], event["phase"]), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description="고정 PWM에서 로드셀 추력을 측정하고 CSV로 저장합니다.")
    parser.add_argument("--config", default=str(Path(__file__).with_name("config.yaml")),
                        help="설정 파일 경로. 기본값은 main.py 옆 config.yaml")
    parser.add_argument("--simulate", action="store_true", help="장치 접근 없이 모의 실행")
    parser.add_argument("--mode", choices=["measure", "esc-calibrate"], default="measure",
                        help="measure=일반 추력 측정, esc-calibrate=별도 ESC PWM 교정")
    parser.add_argument("--pwm", type=int, help="실험 중 유지할 PWM 펄스 폭 [us]. 생략하면 질문")
    parser.add_argument("--samples", type=int, help="저장할 유효 표본 수. 생략하면 질문")
    parser.add_argument("--high-pwm", type=int, help="ESC 교정의 높은 PWM [us]. 일반 측정에는 사용 안 함")
    parser.add_argument("--low-pwm", type=int, help="ESC 교정의 낮은 PWM [us]. 일반 측정에는 사용 안 함")
    parser.add_argument("--results-dir", help="이번 결과를 저장할 폴더. 생략하면 config 설정 사용")
    parser.add_argument("--motor-id", help="측정 모터 ID. 예: lift_1, pusher_1")
    parser.add_argument("--condition-id", help="프로펠러/전원 등 동일 조건의 이름. 예: propA_6s")
    parser.add_argument("--repeat-id", type=int, help="반복 번호. 생략하면 원본 기록에서 다음 번호 계산")
    args = parser.parse_args(argv)
    motor = sensor = None
    old_handlers = {}
    logger = None
    analysis_pending = False
    analysis_directory = None
    try:
        # config에는 포트/핀/계수가 들어 있습니다. 모의 값은 메모리에서만 바꿉니다.
        config = load_config(args.config)
        if args.simulate:
            config = simulation_config(config)
            print("SIMULATION: 실제 장치 미접속, 가상 계수/센서 사용", flush=True)
        validate(config)
        if not args.simulate and not config["hx711"].get("timing_verified", False):
            print("HX711 파형 미실측으로 진행합니다. native-c의 50 us 이내 검사와 초과 시 중단은 유지합니다.",
                  flush=True)
        if args.results_dir:
            config["logging"]["results_dir"] = args.results_dir
        if args.mode == "measure":
            pwm = args.pwm if args.pwm is not None else int(input("고정 PWM [us]: "))
            samples = args.samples if args.samples is not None else int(input("측정할 유효 샘플 수: "))
            validate_request(config, pwm, samples)
            motor_id = identifier(args.motor_id if args.motor_id is not None else
                ("sim_motor" if args.simulate else input("모터 ID (예 lift_1 / pusher_1): ").strip()))
            condition_id = identifier(args.condition_id if args.condition_id is not None else
                ("sim_6s" if args.simulate else input("측정 조건 ID (예 propA_6s): ").strip()))
            repeat_id = (args.repeat_id if args.repeat_id is not None else
                next_repeat_id(config["logging"]["results_dir"], motor_id, condition_id, pwm))
            if repeat_id < 1:
                raise ValueError("반복 번호는 1 이상이어야 합니다.")
            print(f"측정: {motor_id} / {condition_id} / PWM {pwm} us / {repeat_id}회", flush=True)
        else:
            high = args.high_pwm if args.high_pwm is not None else int(input("ESC 교정 high PWM [us]: "))
            low = args.low_pwm if args.low_pwm is not None else int(input("ESC 교정 low PWM [us]: "))
            validate_request(config, high, 1)
            validate_request(config, low, 1)
            if high <= low:
                raise ValueError("high는 low보다 커야 합니다.")
        if not args.simulate:
            text = ("MEASURE" if args.mode == "measure" else "ESC_CALIBRATE")
            prompt = ("고정부·주변 통제·비상 전원 차단 준비 확인" if args.mode == "measure" else
                      "프로펠러 제거·ESC 전원 분리·제조사 교정 절차 확인")
            if input(f"{prompt}. 진행하려면 {text} 입력: ").strip() != text:
                raise InterruptedError("실행 확인 취소")
        if args.simulate:
            from support.simulation.fake_devices import FakeTransport, FakeHX711
            transport = FakeTransport(config["pixhawk"])
            motor = PixhawkController(config["pixhawk"], transport)
            sensor = FakeHX711(transport, config["hx711"]["rate_sps"])
        else:
            from sensors.hx711 import HX711
            motor = PixhawkController(config["pixhawk"])
            if args.mode == "measure":
                sensor = HX711(config["hx711"])
        calibration = Calibration(config["calibration"]["counts_per_kg"],
                                  config["calibration"]["gravity_m_s2"])
        runner = ExperimentRunner(motor, sensor, calibration, config, event_printer)
        # Jetson에서 종료 요청이나 SSH 연결 종료가 오면 실험 중단을 요청합니다.
        # 강제 전원 차단에는 이 함수가 실행되지 않으므로 PX4의 명령 만료도 필요합니다.
        def request_cancel(signum, frame):
            runner.cancel()
        for name in ("SIGTERM", "SIGHUP"):
            signum = getattr(signal, name, None)
            if signum is not None:
                old_handlers[signum] = signal.signal(signum, request_cancel)
        motor.connect()
        if args.mode == "measure":
            logger = CSVLogger(config["logging"]["results_dir"], {
                "pwm_us": pwm, "requested_samples": samples, "simulated": args.simulate,
                "motor_id": motor_id, "condition_id": condition_id, "repeat_id": repeat_id,
                "pwm_is_commanded_not_measured": True, "hardware_verified": False})
            analysis_directory = config["logging"]["results_dir"]
            analysis_pending = True
            result = runner.run(pwm, samples, logger, args.simulate)
            print(f"[4/4] 정지 명령의 응답을 확인하고 결과를 저장했습니다: {result}")
            print(f"평균 추력: {sum(logger.values) / len(logger.values):.6f} N")
            analysis_pending = False
            report = build_summaries(analysis_directory, include_simulated=args.simulate)
            print(f"요약 갱신: run_summary.csv / mapping_summary.csv / parametr.csv "
                  f"(매핑 {report['mapping_rows']}행, 1 us 표 {report['parameter_rows']}행)")
        else:
            runner.calibrate_esc(high, low)
            print("ESC 교정 출력 순서 완료. 제조사 음과 실제 펄스 확인이 별도로 필요합니다.")
        return 0
    except (KeyboardInterrupt, InterruptedError) as error:
        print(f"중단: {error}", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"실패: {type(error).__name__}: {error}", file=sys.stderr)
        return 1
    finally:
        # 연결/영점 단계에서 실패해도 이미 만들어진 자원은 개별적으로 정리합니다.
        for resource in (motor, sensor):
            if resource is not None:
                try:
                    resource.close()
                except Exception as error:
                    print(f"정리 실패: {error}; 실제 ESC 전원을 확인하세요.", file=sys.stderr)
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)
        if analysis_pending and logger is not None and logger.finished:
            try:
                build_summaries(analysis_directory, include_simulated=args.simulate)
            except Exception as error:
                print(f"요약 갱신 실패: {error}; 실행별 원본 파일은 보존했습니다.", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
