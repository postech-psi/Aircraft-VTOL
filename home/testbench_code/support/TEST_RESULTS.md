# PWM-only acquisition and mapping — 2026-11-22

This is the current behavior. Battery streaming requests, voltage parsing/cache/age checks,
start/abort voltage requirements, voltage logging fields and voltage-bin grouping were removed.
The old optional `battery` configuration is ignored. Existing GPIO logic-level validation,
50 us SCK guard, heartbeat/ACK/progress checks and stop/release handling remain active.

New raw CSV columns are `record_type,sample_index,elapsed_s,pwm_us,thrust_n,raw_counts`.
Run JSON, run summary, PWM summary and lookup exports contain no voltage or battery-ID fields.
Mapping groups use motor ID, condition ID and real/simulated status, then combine repeats by PWM.
Legacy extra voltage fields are ignored when reanalyzing original runs; originals are not rewritten.

| Check | Result |
|---|---|
| Windows / Python 3.14.4 | 116 tests: 105 passed, 11 Linux-specific skips |
| WSL Ubuntu 22.04 / Python 3.10 | All 116 tests passed, including the Linux native C reader tests |
| No battery telemetry | Fake transport without a battery request/stream API completes output and both stop ACKs; invalid unsolicited battery messages do not block output |
| Existing Jetson config | Legacy `battery` section does not block otherwise valid configuration |
| Actual `main.py --simulate`, 1500 us, 20 samples | Completed; mean 4.903114157025 N; stop/release ACKs confirmed; raw CSV, JSON and all three exports have no voltage fields |
| Legacy originals | Runs previously stored with different voltage/battery values combine by PWM under the new grouping; original bytes preserved |
| Actual Matplotlib export | Synthetic lift/pusher, each 17 PWM anchors x 3 repeats: 102 runs, 34 mapping rows, 1602 lookup rows; PNG visually checked |
| Standalone mapping CSV export | Reproduced exactly the same `parametr.csv` bytes and graph using only the PWM summary |

These are software/fake-device checks. This change has not been tested on the physical Jetson,
power system or loaded motor stand. No physical PWM waveform, stop or thrust accuracy is certified.

## Historical verification records

The voltage-feature record immediately below describes a superseded version; it is retained as history.

# 전압 기록·매핑 요약·1 us 보간 — 2026-11-22 (superseded)

BATTERY_STATUS(147)를 기존 MAVLink 연결로 5 Hz 요청하고 선택한 배터리 ID의 pack 전압만 수집합니다.
셀 전압 합산/첫 칸 전체 전압, mV→V, UINT16_MAX와 확장 배열의 미제공 값 처리를 확인했습니다.
각 추력 표본의 voltage/voltage_age_s, 실행 JSON의 평균 전압, 실행/PWM 요약의 평균 전압을 저장합니다.
전압 없음/만료는 모터 출력 시작을 차단하거나 진행 중 실험을 중단시키며 정지 처리는 유지합니다.

새 소스는 support/analyze_mapping.py, 자동 시험은 support/test_mapping.py입니다.
main.py 종료 후 CSV 세 개를 자동 갱신하며 Matplotlib은 별도 분석 명령에서만 불러옵니다.
원본에서 다시 요약하는 모드와 mapping_summary.csv 한 파일만 읽는 모드를 모두 제공합니다.
모터·조건·배터리·전압 구간·실측/모의 자료를 분리합니다. 기존 자료를 덮어 보정하거나 전압을 추정해 채우지 않습니다.

| 검사 | 결과 |
|---|---|
| Windows Python 3.14 전체 시험 | 123개 중 112개 통과, Linux 전용 11개 제외 |
| WSL Ubuntu 22.04 / Python 3.10 전체 시험 | 123개 모두 통과. 실제 Linux C 코어 시험 8개 포함 |
| 전압 관련 시험 | 합산/단위/센티널/ID/잘못된 갱신/만료, 누락 시 출력 전 차단, 동작 중 누락 후 정지, 511 ACK와 310 ACK 분리 |
| 요약·보간 시험 | sample만 계산, 반복 평균/SD, 중복 회차 제외, 실패·모의·전압 없는 자료 제외, 조건 분리, 재분석 중복 없음 |
| 실제 Matplotlib PNG | 모의 lift/pusher 각각 17점×3회, 요약 34행, 보간 1602행 생성 및 육안 확인 |
| 독립 CSV 재현 | mapping_summary.csv만 읽어 같은 parametr.csv 바이트 재현 확인 |
| 선형 보간 | 인접 구간별 계산, 끝점 보존, 1100~1900 us 801행 중 실측 17행, 외삽 없음 |
| 정적 검사 | Python 15개/소스·설정 19개, README 링크·문법·설명·코드 블록 통과 |

실제 Jetson에서 BATTERY_STATUS가 수신되는지, 파워 모듈 전압 교정이 정확한지, 장시간 실행 성능은 실기 확인이 남아 있습니다.
소프트웨어 모의 전압 24 V는 simulated로 표시합니다. 실측값이나 6S 고정 전압으로 사용하지 않습니다.
0.5 V 구간 분리는 전압 보정이 아니며 같은 구간에서도 기록된 min/max를 확인해야 합니다.
parametr.csv는 PWM→추력의 정방향 자료이며 펌웨어 업로드, 역변환 또는 1 us 물리 정확도를 보장하지 않습니다.
초기 시험에서 테스트 코드 오타와 import 누락, Matplotlib 모의 객체 연결 오류가 발견되어 수정 후 최종 전체 시험을 통과했습니다.

# 공유 기체에서 main.py 매핑 실행 — 2026-11-21

기존 Motor 2/3/4 기능을 유지하고, 선택한 Motor 기능이 다른 MAIN/AUX 출력에 중복된 경우만 거부하도록 변경했습니다.
파형 계측기가 없을 때 timing_verified=false를 보존하면서 allow_unverified_timing=true로 진행할 수 있습니다.
3.3V 확인, native-c 수집, 50 us 이하 검사와 타이밍 오류 중단, Arm 거부, ACK/명령 만료/정지는 유지합니다.
JSON에 파형 실측 여부, 미실측 진행 허용 여부, 수집 방식, HIGH 시간 상한 추정, 추력 중단값을 기록합니다.

| 검사 | 결과 |
|---|---|
| Windows 전체 시험 | 92개 중 81개 통과, Linux 전용 11개 건너뜀 |
| WSL Ubuntu 22.04 / Python 3.10 변경 관련 시험 | ConfigTests, MainTests, MotorTests, RunnerTests 총 36개 통과 |
| main.py CLI 경로 | 가짜 장치를 주입해 미실측 진행 허용, 기존 Motor 2/3/4 보존, CSV/JSON 저장과 정지 ACK 확인 |
| main.py --simulate 통합 실행 | 1500 us, 유효 20개와 mean 행 저장, 평균 4.903114 N, status=completed |
| 정적 검사 | Python 13개/소스·설정 17개, 문법·설명·README 링크·코드 블록 검사 통과 |

타이밍 미실측 허용이 3.3V 확인이나 50 us 상한을 우회하지 않는지, 허용하지 않으면 장치 생성 전에 거부하는지 확인했습니다.
다른 출력에 같은 Motor 기능이 있거나 기능 값이 유효하지 않으면 출력 명령 없이 거부합니다.
미실측 진행을 허용한 상태에서도 TimingError는 정지와 실패 저장으로 이어집니다.
실제 Jetson에서 이 수정본을 실행하거나 파형을 계측한 시험은 아닙니다. CLI 시험의 GPIO/Pixhawk는 가짜이고 안정화 대기만 생략했습니다.
20개 모의 통합 실행은 기본 안정화 10초를 포함합니다. 이번 변경에서는 HX711 C 소스를 수정하지 않았습니다.
추력 중단값은 본 측정 표본에 적용되며, 기존 안정화 대기 동안 연속 힘 감시는 추가하지 않았습니다.

# 공유 Jetson의 ROS/벤치 전환 — 2026-11-20

## 구현한 범위

새 소스 두 개를 main.py 옆에 추가했습니다. 실행 순서는 루트 README의 [공유 Jetson 전환](../README.md#switch)을 따릅니다.

- bench_mode.py: 기존 Docker `microxrce-agent`의 복귀 대상을 기록하고 정지한 뒤 포트가 비었는지 확인합니다.
- bench_mode.py --run: 기존 측정 설정을 먼저 검사한 뒤 전환하고 main.py를 실행합니다. 측정 종료까지 전환 잠금을 유지합니다.
- ros_mode.py: 벤치 포트 사용이 끝났는지 확인한 뒤 기록된 기존 컨테이너를 시작하고 Agent의 포트 점유를 확인합니다.

사용자가 제공한 실제 조회 결과는 컨테이너 이름 microxrce-agent, AutoRemove=false,
RestartPolicy=unless-stopped, 실행 명령 `bash -lc 'MicroXRCEAgent serial ... -b ${PX4_UXRCE_BAUD:-921600}'`입니다.
해당 컨테이너를 stop/start하므로 기존 이미지/실행 명령/환경 변수/재시작 정책을 보존합니다.
컨테이너를 새로 만들거나 정책을 변경하지 않습니다. 복귀 기록은 Jetson의 관리자 전용
`/var/lib/motor-testbench-mode/state.json`에 저장하며 환경 변수/비밀번호는 기록하지 않습니다.

## 실제 실행한 소프트웨어 검증

| 검사 | 결과 |
|---|---|
| Windows 전체 Python 시험 | 83개 중 72개 통과, Linux 전용 11개 건너뜀 |
| WSL Ubuntu 22.04 / Python 3.10 전환 시험 | 29개 모두 통과. Docker와 포트 점유는 가짜로 공급 |
| Linux 실제 파일 동작 | 비공개 상태 기록 저장/읽기, 동시 전환 잠금, 심볼릭 링크 거부 확인 |
| 포트 판별 | 가짜 /proc fd 목록과 실제 /dev/null·/dev/zero 문자 장치로 장치 번호 판별 확인 |
| Python 3.10 문법 | Python 파일 13개 AST 검사 통과 |
| 정적 검사 | Python 설명/문법, 소스·설정 17개 해시, README 링크/단계/코드 블록 검사 통과 |
| 두 CLI 도움말 | --help 정상 실행 |

전환 시험은 정지 전 기록 저장, 정지/복귀 반복 실행, 동일 컨테이너 ID 복귀,
이미지·실행 명령·재시작 정책 보존, 다른 프로그램의 포트 점유, 자동 삭제 컨테이너 거부,
정지/시작 실패 후 기록 보존, 컨테이너 소실/교체 시 자동 대체 거부,
컨테이너가 실행 중이어도 포트를 열지 못하면 완료로 표시하지 않는 동작을 포함합니다.
Docker 시작 직후 bash가 Agent로 바뀌는 구간, --run 설정 검사 순서,
측정 중 전환 잠금 유지, Ctrl+C 때 자식 측정 프로그램의 종료 대기도 확인했습니다.

초기 전체 시험에서는 기존 시험 하나가 '사용자 port는 항상 null'이라고 가정하여 실패했습니다.
사용자가 실제 포트를 입력한 구성에서도 원본 설정 전체가 보존되는지 비교하도록 시험을 수정한 뒤 전체가 통과했습니다.
config.yaml의 실제 포트/교정값은 수정하지 않았습니다.

Windows에서 건너뛴 11개는 기존 HX711 C 시험 8개와 이번 Linux 전용 파일 시험 3개입니다.
이번 Linux 실행 대상은 전환 시험 29개이며, 변경하지 않은 HX711 C 시험 8개를 재실행한 기록은 아닙니다.

## 실기 확인이 남은 부분

실제 Jetson의 Docker 컨테이너를 정지/시작한 시험은 아직 수행하지 않았습니다.
ROS 토픽 수신, DDS 세션 연결, 비행 중 동작, 실제 ESC 정지도 이번 검증에 포함되지 않습니다.
ROS 복귀 성공 표시는 컨테이너 실행과 해당 시리얼 포트 사용 확인입니다.
Pixhawk 쪽의 비행용 DDS 포트/baud와 출력 설정은 이전 비행 구성으로 복구하고 토픽 수신을 확인해야 합니다.

작업 전 원본·실행 로그는 Codex 작업 폴더의 `output/mode_switch_evidence_20261120`에 별도 보관합니다.
아래는 과거 검증 기록입니다.

---

# HX711 소프트웨어 처리시간 축소 — 2026-11-16

## 이번 변경

실제 Jetson의 수집 경로를 **Python의 펄스별 GPIO 호출 → C 함수의 25개 펄스 일괄 처리**로 바꿨습니다.
핀 설정은 계속 Jetson.GPIO 2.1.13이 담당합니다. C는 이미 열린 GPIO line handle로 Linux ioctl을 호출합니다.
핀 해석, Python 함수 호출, GPIO 전달 구조체 생성이 펄스마다 반복되지 않게 했습니다.
DOUT 읽기는 LOW 구간에 두고, HIGH 동안에는 출력/파일 저장/메모리 할당을 하지 않습니다.

추가 소스는 `sensors/hx711_native.c` 하나입니다. 실제 CPU에 맞는 `_hx711_native.so`는 Jetson에서 빌드합니다.
프로덕션 라이브러리에 자동 시험용 가짜 GPIO 함수는 포함하지 않습니다.
`main.py`의 호출 방식과 CSV 형식은 유지합니다. config.yaml, Arduino 스케치, Pixhawk 제어 코드는 변경하지 않았습니다.

**50 us 제한을 유지합니다.** GPIO/시계 오류, 시간 초과, 포화, 고정 LOW를 구분하고 오류 때 SCK LOW 복구를 시도합니다.
LOW 복구 요청도 실패하면 정상 표본으로 인정하지 않습니다. 신호가 실제로 LOW인지 계측한 것은 아닙니다.
시작 시 이전의 중단된 프레임을 정리하려고 1 ms HIGH 리셋과 500 ms 대기를 한 번 실행합니다.
리셋의 의도적인 HIGH와 정상 읽기의 짧은 HIGH는 서로 다른 동작입니다.

## 실행한 검증과 결과

| 검증 | 결과 |
|---|---|
| Windows Python 회귀 시험 | 총 54개 중 46개 통과, Linux 전용 8개는 건너뜀 |
| Linux C 시험 | 건너뛴 8개를 WSL Ubuntu 22.04/Python 3.10에서 별도 실행, 모두 통과 |
| C 빌드 | GCC 11.4.0, C11, -O2 -Wall -Wextra -Werror로 실행 파일/시험용 라이브러리/프로덕션 라이브러리 빌드 성공 |
| Python/C 연결 | 실제 ctypes와 컴파일한 C를 연결해 raw 반환, 음수, 리셋, 타이밍 오류 전달 확인 |
| C 인터페이스 | ABI 1, 결과 구조체 32 bytes 일치. 프로덕션에 시험용 진입점 없음 |
| Python 3.10 문법 | 프로젝트 Python 11개 파일 AST 검사 통과 |
| 프로젝트 정적 검사 | Python 설명/문법, 소스·설정 15개 해시, README 링크/단계/코드 블록 검사 통과 |
| main.py 모의 통합 실행 | 1500 us, 유효 표본 20개 + mean 1행, status=completed |
| CSV/요약 확인 | 표본 인덱스 1~20, 일정 PWM, 평균 일치, 부분 평균 아님 |
| 모의 평균/정지 | 4.90311415725 N, NaN 정지와 제어권 반환의 가상 ACK 확인 |

C 시험은 **실제 수집 C 소스**를 컴파일하고 GPIO/시계/대기 함수만 가짜로 연결합니다. 물리 핀에는 접근하지 않습니다.
25개 펄스, 양수/음수/0, DOUT 준비 대기, LOW에서만 데이터 읽기, 입력 호출 200 us 지연을 확인했습니다.
49999/50000 ns는 허용하고 51400/90800 ns는 거부하는 경계, ready timeout, 포화, 고정 LOW,
GPIO 읽기/쓰기 실패, 시계 오류, 리셋 중단과 LOW 복구 성공/실패도 확인했습니다.
55 us로 제한을 올리는 인자도 C에서 거부합니다.

Python 시험은 프레임당 C 호출 1회, 오류 전달, GPIO 정리, pinmux 방향 불일치 시 시작 차단,
라이브러리 누락 시 느린 Python 경로로 자동 전환하지 않는 동작을 포함합니다.
기존 실험 순서/유효 표본 수/통신 ACK/워치독/중단/저장 실패 시험도 통과했습니다.

## 아직 확인하지 않은 것

위 Linux 빌드는 **WSL의 x86_64 환경**입니다. Jetson ARM64 빌드와 실제 GPIO 실행은 아직 하지 않았습니다.
가상 시간 시험은 처리 순서와 오류 검사를 확인하며, 실제 처리 속도 측정이나 성능 향상 비율의 증거는 아닙니다.
Jetson에서 50 us 이내로 계속 읽히는지, 부하 중 파형이 맞는지, 센서 수치가 정확한지는 사용자의 장비에서 확인해야 합니다.
C로 옮겨도 일반 Linux의 실행 지연을 완전히 없애지는 못합니다. pinmux 방향 문제 역시 별도로 해결해야 합니다.
Pixhawk/ESC의 물리 출력·정지와 기준 추 교정은 이번 소프트웨어 검증에 포함되지 않습니다.

## 다시 실행하기

Jetson에서 C 수집기를 빌드하고 센서만 확인하는 순서는 **루트 README 3단계**를 따릅니다.
개발 검증은 프로젝트 폴더에서 다음으로 실행합니다. Linux에서 C 컴파일러가 있으면 C 시험 8개도 자동 실행됩니다.

```bash
.venv/bin/python -B -m unittest discover -s support -v
.venv/bin/python -B support/validate_project.py
```

이번 작업의 원본 스냅샷·실행 로그·모의 CSV는 Codex 작업 폴더의 `output/hx711_native_evidence_20261116`에 별도 보관했습니다.
프로젝트에 시험 결과 파일을 여러 개 추가하지 않았습니다. 아래는 날짜별 과거 기록이며 이번에 Arduino 컴파일을 다시 수행했다는 뜻은 아닙니다.

---

# STOP 다점 교정 검증 — 2026-11-14

실행 방법은 루트 README 2단계와 arduino_calibration/README.md를 따르세요.
이번 변경 전 코드와 원문 시험 기록은 support/evidence.zip에 보존합니다.

## 바뀐 동작

ZERO로 영점을 한 번 구한 뒤 원하는 개수의 **현재 총무게 g**를 등록합니다.
STOP을 보내면 그동안 성공적으로 읽은 모든 점으로 공통 계수 하나를 계산합니다.
계수는 영점 고정 최소제곱 `합(m_kg × raw차이) / 합(m_kg²)`입니다. 점별 계수의 평균이나 자유 절편 회귀가 아닙니다.
STOP 이후 CHECK는 검증만 하며 점을 추가하지 않습니다. 새 실행 RESET/재부팅/재업로드는 이전 데이터를 지웁니다.
점 배열 대신 합계만 유지하며, 고정 입력 버퍼로 긴 줄을 거부합니다. 사용자 핀 2/3 및 YAML 설정값을 보존했습니다.

## 실제 실행 결과

| 검사 | 결과 |
|---|---|
| 변경 스케치 Uno 컴파일 | 성공. flash 10222/32256 bytes, 전역 RAM 324/2048 bytes |
| 실제 ino를 포함한 C++ host 시험 | 서로 다른 28개 시나리오 통과 |
| float32 수치 시험 | 같은 28개 시나리오를 double→float로 바꾼 별도 빌드에서도 통과 |
| 500~4500 g, 9점 모의 교정 | STOP에서 100000 counts/kg, CHECK에서 4500 g 출력 |
| 기존 Python 회귀 시험 | 34개 통과, 1.932초 |
| 정적 검사 | Python 11개 문법/설명, 소스·설정 14개 해시, 두 README 링크·코드 블록 검사 통과 |
| 모터 측정 모의 통합 실행 | 1500 us, 표본 5개, 안정화 10.0069564초, 정상 완료 |
| 모의 평균/정지 요청 | 4.903977142225 N, NaN/제어권 반환 ACK 확인 |
| 사용자 설정 | 기존 YAML 모든 값과 Arduino DOUT/SCK 값을 보존 |
| 설명/그림 | 임의 점 수와 STOP 순서로 수정 후 PNG를 실제로 열어 확인 |

host 시험은 Serial/HX711만 가짜로 바꾸고 수정한 ino를 그대로 include했습니다.
500→4500의 9점, 임의 간격의 3점, 1점, 1,000점, 반복/하강 하중, 음수 계수,
점이 없을 때 STOP, STOP 재입력, RESET 초기화, STOP 후 숫자 차단, 영점 재입력 방지,
잘못된 숫자/긴 줄/부분 입력, ready timeout/포화/점 측정 중 실패, 계수 0, 카운터 범위를 확인했습니다.
잡음 예제에서 최소제곱 정답 100080과 점별 계수 평균 100050이 다름도 확인했습니다.

float32 빌드는 Uno의 32bit 부동소수 수치 조건을 부분적으로 재현하는 host 시험입니다.
실제 AVR의 모든 동작/타이밍/메모리 조건을 에뮬레이트한 것은 아닙니다. 별도로 Uno 대상으로 실제 크로스 컴파일했습니다.
가상 100000 counts/kg나 가상 평균 추력은 실제 센서/모터 측정값이 아닙니다.

환경: Windows/Python 3.14.4, PyYAML 6.0.3, pymavlink 2.4.50, pyserial 3.5,
MSVC C++17, Arduino CLI 1.5.2-rc.1, arduino:avr 1.8.8, bogde HX711 0.7.5.

## 검증하지 않은 것

실제 Uno 업로드/기준 추 오차/장착 조건/드리프트/비선형/히스테리시스는 미검증입니다.
이 계산은 영점이 유지되고 raw와 질량이 선형 관계라는 가정이며, 가정이 틀리면 계수 하나로 정확도를 보장하지 못합니다.
Python/Jetson 실기, GPIO 파형, Pixhawk/ESC의 물리 PWM/정지도 기존과 같이 미검증입니다.
EEPROM/PC CSV 자동 저장과 STOP 후 점 전체 재출력은 구현하지 않았습니다. 원시 기록은 입력마다 나오는 POINT 줄을 복사해 보관합니다.

## 기록 위치와 다시 검사하기

evidence.zip의 `before_stop_multipoint/`는 이번 변경 직전 관리 파일,
`stop_multipoint_verification/`은 host 코드/로그/9점 출력/컴파일/정적 검사/모의 CSV입니다.
과거 검증 기록도 보존했으며 예전 README는 현재 명령과 다를 수 있습니다.
기존 .venv와 사용자가 만든 data/results 파일은 수정하지 않습니다. 배포 파일을 추가하지 않았습니다.

프로젝트 폴더에서 Python 회귀 시험과 정적 검사는 다음으로 다시 실행할 수 있습니다.

```text
python -B -m unittest discover -s support -v
python -B support/validate_project.py
```

Arduino는 IDE에서 Uno/bogde HX711을 선택하고 확인/업로드합니다.
실제 측정 전에 기준 하중으로 결과를 확인하세요. 교정 데이터 분석 참고:
[NIST 최소제곱 교정 분석](https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc365.htm).

## HX711 HIGH 구간 축소 수정 — 2026-11-15

### 변경 이유와 동작

사용자 젯슨 시험에서 SCK HIGH 상한 추정 51.4 us, 90.8 us 초과로 읽기가 중단됐습니다.
기존 드라이버는 SCK가 HIGH일 때 GPIO 입력 함수를 호출했습니다.
수정본은 HIGH 최소 유지 → LOW → HIGH 구간 시간 검사 → DOUT 읽기 순서입니다.
HX711의 데이터는 다음 상승 에지까지 유지되므로 LOW 구간에서 읽습니다.
데이터시트 7쪽의 기준 어셈블리 코드도 SCK를 내린 뒤 데이터 비트를 읽습니다.
[HX711 데이터시트](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/hx711_english.pdf)

GPIO 입력 호출의 지연을 HIGH 구간에서 제외했습니다. 허용 시간 50 us, 25개 펄스,
24bit 부호 변환, 포화/고정 LOW 검사, 오류 때 SCK를 LOW로 내리는 동작은 유지합니다.
config.yaml과 Arduino 스케치의 설정은 수정하지 않습니다.

### 이번에 실행한 검증

| 검사 | 결과 |
|---|---|
| HX711 전용 자동 시험 | 8개 통과 |
| 전체 Python 자동 시험 | 37개 통과, 2.100초 |
| 구버전으로 재현 | GPIO 데이터 읽기마다 200 us 지연을 주면 기존 드라이버에서 TimingError 발생 |
| 같은 지연의 수정본 | 원시 값 0x123456을 정상 복원, 25회 펄스와 LOW 상태의 24bit 읽기 확인 |
| HIGH 상한 경계 | 49.999/50.000 us 허용, 51.4/90.8 us는 계속 거부 |
| GPIO 데이터 읽기 예외 | 예외를 전달하고 SCK가 LOW인 상태를 유지 |
| 정적 검사 | Python 11개 문법/모듈 설명, README 링크/코드 블록, 소스 14개 해시 검사 통과 |
| 모의 통합 실행 | 1500 us, 유효 표본 20개, 안정화 10.0045763초, completed |
| 모의 CSV/정지 응답 | sample 20행과 mean 1행, 평균 4.903114157025 N, NaN/제어권 반환 ACK 확인 |

검증 환경은 Windows/Python 3.14.4입니다. 지연 및 경계값 검사는 가짜 GPIO와 가상 시계로 수행했습니다.
모의 실행의 센서/Pixhawk/응답 역시 가상 장치입니다.

### 아직 확인하지 않은 것

수정본을 적용한 실제 Jetson의 읽기 성공, HIGH/LOW 파형, 부하 중 스케줄링 지연은 미검증입니다.
코드가 보고하는 HIGH 시간은 GPIO 호출 비용까지 포함한 상한 추정이며 실제 펄스 폭 측정값이 아닙니다.
이 수정은 Linux/Python의 실시간 동작을 보장하지 않습니다. 수정 후에도 시간 초과가 발생하면
상한을 높이지 말고 실제 파형과 수집 방식의 변경 필요성을 확인해야 합니다.
