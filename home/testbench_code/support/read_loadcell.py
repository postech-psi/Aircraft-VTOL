"""Jetson에서 로드셀만 확인하는 도구. Pixhawk에 모터 명령을 보내지 않습니다.

README 3단계에서 python support/read_loadcell.py --samples 20 으로 실행합니다.
출력은 무게가 아니라 raw count입니다. 추를 올렸을 때 값이 바뀌는지 확인하세요.
timing_verified가 false여도 실행되지만, 3.3V 전압 확인은 먼저 해야 합니다.
명령이 성공했다고 실제 SCK 파형까지 검증된 것은 아닙니다.
처음에는 --build-native로 Jetson용 C 수집기를 빌드합니다. --timing은
수집 방식과 최대 HIGH 상한 추정을 표준 오류로 출력해 raw CSV와 분리합니다.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sensors.hx711 import HX711, build_native
from settings import load_config, number


def main():
    parser = argparse.ArgumentParser(description="모터 접근 없는 HX711 원시 측정")
    parser.add_argument("--config", default=str(Path(__file__).resolve().parents[1] / "config.yaml"))
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--build-native", action="store_true", help="이 Jetson용 C 수집기를 빌드하고 종료")
    parser.add_argument("--timing", action="store_true", help="수집 방식과 HIGH 상한 추정 통계를 stderr에 출력")
    args = parser.parse_args()
    sensor = None
    try:
        if args.build_native:
            print(f"C 수집기 빌드 완료: {build_native()}")
            return 0
        config = load_config(args.config)["hx711"]
        for key in ("dout_pin", "sck_pin"):
            number(config, key, 1, 40, True)
        number(config, "read_timeout_s", 0.05)
        number(config, "max_sck_high_us", 1, 50)
        number({"samples": args.samples}, "samples", 1, 10000, True)
        if (config["dout_pin"] == config["sck_pin"] or config["gain"] != 128 or
                config["rate_sps"] not in (10, 80) or config["logic_3v3_verified"] is not True):
            raise ValueError("핀, gain A/128, RATE, 3.3V 로직 확인 설정을 먼저 입력하세요.")
        sensor = HX711(config)
        if args.timing:
            print(f"수집 방식: {sensor.backend}", file=sys.stderr)
        for unused in range(5):
            sensor.read_raw()
        for index in range(1, args.samples + 1):
            print(f"{index},{sensor.read_raw()}", flush=True)
        return 0
    except Exception as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    finally:
        if sensor is not None:
            if args.timing:
                print(f"최대 SCK HIGH 상한 추정: {sensor.max_high_upper_us:.3f} us (물리 실측값 아님)", file=sys.stderr)
            sensor.close()


if __name__ == "__main__":
    raise SystemExit(main())
