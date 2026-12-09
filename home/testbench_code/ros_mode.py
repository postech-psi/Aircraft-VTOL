"""테스트벤치를 마친 뒤 기존 ROS Agent 컨테이너를 다시 시작합니다.

실행: sudo .venv/bin/python ros_mode.py
먼저 벤치 측정/진단 프로그램을 종료하세요. 포트를 다른 프로그램이 사용 중이면
복귀를 중단합니다. 기존 컨테이너 ID/이미지와 실제 포트 점유까지 확인합니다.
Agent의 실행 복구는 비행 준비 완료나 PX4와의 DDS 연결 성공 판정이 아닙니다.
PX4의 비행용 출력 설정과 DDS 포트/baud는 원래 비행 구성으로 맞춰야 합니다.
"""

import argparse
from pathlib import Path
import sys

from settings import load_config
from bench_mode import (CONTAINER, ROOT, LinuxDocker, ModeSwitcher, StateStore,
                        configured_port, require_jetson)


def main(argv=None):
    parser = argparse.ArgumentParser(description="기존 Docker ROS Agent의 실행과 포트 사용 복구")
    parser.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    args = parser.parse_args(argv)
    try:
        require_jetson()
        store = StateStore()
        with store.locked():
            # 복귀 기록이 있으면 현재 config가 수정됐어도 원래 사용한 포트를 씁니다.
            saved = store.read()
            port = saved["port"] if saved else configured_port(load_config(args.config))
            state = ModeSwitcher(LinuxDocker(), store).ros(port)
            print(f"ROS Agent 실행 복구: {CONTAINER}, 포트 {state['port']}")
            print("PX4의 DDS 포트/baud 및 ROS 토픽 수신을 확인한 뒤 비행 작업을 진행하세요.")
        return 0
    except KeyboardInterrupt:
        print("전환을 중단했습니다. 같은 명령으로 현재 컨테이너 상태를 다시 확인할 수 있습니다.", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"ROS 복귀 실패: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
