# Emergency landing 테스트 검증 (2026-10-06)

실제 `drone_stack` ROS 코드의 safety / DTC / mux / generator / supervision 콜백을 호출하는 테스트를 추가했다. 새 테스트에서는 **require_dtc_safety=true**를 기본으로 사용하며 실제 DTC 계산을 실행한다. 테스트 전용 합성 모델을 임시 파일에 넣어 읽고, 실기 `config/dtc_airframe.json`은 변경하지 않았다.

## 결과

신규 emergency landing 테스트 29개 + 기존 회귀 검사 131개 = **160개 통과, 실패/오류 0개**. 실제 C++ `transition_safety.h` standalone 테스트도 통과했다. `summary.json`에 검사한 소스 SHA256, 각 테스트의 결과를 기록했고, `junit.xml` 및 시나리오별 CSV·명령/상태 JSON도 저장했다.

## 검사 중 발견해서 고친 문제

- PX4 firmware feedback에 MC recovery가 표시되어도 VehicleStatus는 아직 FW일 수 있다. 기존 분기는 `in_transition_mode=false`만 확인하여 FW에도 MC 감속 velocity reference를 보냈다. **실제 vehicle_type=MC와 천이 종료를 함께 확인**하도록 수정했다. 이 회귀 테스트는 수정 전 실패했다.
- MC blend 대기 분기의 early return이 기존 비상 제어 루프의 명령 거부, 센서/위치 유효성, native failsafe, 시작점/지오펜스 검사를 건너뛰었다. 부적합하면 기존 루프의 native LAND fallback을 먼저 적용하도록 했다. ACK 거부·자세 stale·지오펜스 테스트는 수정 전 실패했다.
- blend를 기다릴 때 OFFBOARD 상태가 아니면 current-velocity prestream 뒤 OFFBOARD 재진입을 요청한다. 실제 확인 뒤 감속한다. 재진입·blend 대기는 기존 시간 제한을 유지한다.

production 수정은 `drone_control/dtc_safety.py`의 `dtc_emergency_loop()`에 한정했다. 기존 함수명, waypoint, q_safety, PX4 설정/펌웨어는 이번에 변경하지 않았다.

## 정상 흐름

아래 수치는 실제 기체 성능이 아니라 **테스트 응답 모형의 결과**다. 위치를 목표점으로 순간 이동시키지 않고, 50ms 간격으로 속도 응답과 위치를 적분했다. FW→MC 상태 전달에 지연을 넣고 ACK와 실제 mode를 별도로 처리했다. MC 복구 후 안정화 → home 복귀 → NAV_LAND → 모형의 지면 접촉 → 모형의 PX4 자동 DISARM을 확인했다.

| 시나리오 | 시작 속도 | 비상 시작부터 완료 | 최종 home XY 오차 | 관측 최대 추가 G |
|---|---:|---:|---:|---:|
| MC 시작 | 8 m/s | 90.00 s | 0.681 m | 0.245 G |
| FW 시작 | 10 m/s | 100.15 s | 0.680 m | 0.245 G |
| 다른 원점·90° heading | 8 m/s | 90.00 s | 0.681 m | 0.245 G |

최초 LAND 명령은 home XY 2m 이내와 현재·명령 속도 안정 조건을 만족한 뒤에만 발생했다. 시작점의 NED Z가 0이 아닌 경우에도 지면 기준을 유지했다. NAV_LAND 단계에서는 Offboard heartbeat가 증가하지 않았고, 어떤 테스트에서도 ARM/강제 DISARM 명령을 보내지 않았다. generator가 비상 종료 후 기존 임무를 자동 재개하지 않는 것도 확인했다.

## 고장/경계 조건

- ±0.4G 초과 천이 중단, MC return 중 0.3G 초과 시 귀환 가속 중지.
- 실제 MC mode 확인 전 FW forward-position 목표 유지.
- 명령 ACK 거부와 ACK 수락 후 mode 미변경.
- MC 전환 20초, output blend 20초, OFFBOARD 20초, 안정화 40초, 귀환 240초의 대기 한계.
- 자세/IMU/위치/firmware feedback stale, 좌표계 reset, home reference 미확보.
- lift motor fault 시 강제 MC 전환 억제와 PX4 native failsafe 인계.
- LAND 재전송 간격, 중복 emergency 명령, 실제 landed 확인 후 자동 DISARM 대기.
- 명령 XYZ 합성 가속도 2m/s² 및 jerk 2m/s³ 제한, 현재와 명령 속도 모두 안정된 뒤 LAND.
- mux 안전 제어 우선권, LAND/failsafe에서 heartbeat 중지, 기존 generator 명령 중지.

## 추가 파일과 다시 실행하는 방법

ROS 패키지 `/home/seojin/drone_stack/ros2/ws/src/drone_control`:

- `test/emergency_landing_harness.py`: 가짜 ROS transport, PX4 ACK/mode/blend 응답 및 bounded point-mass 위치 적분 모형.
- `test/test_emergency_landing.py`: 새 29개 통합·고장 테스트.
- `tools/run_emergency_landing_tests.py`: 실행과 JSON/JUnit/CSV 결과 저장.
- `EMERGENCY_LANDING_TEST_REPORT.md`: 이 보고서.

전체 회귀 검사:

```bash
cd /home/seojin/drone_stack/ros2/ws/src/drone_control
python3 tools/run_emergency_landing_tests.py --output-dir /tmp/emergency-results
```

새 emergency 테스트만:

```bash
python3 tools/run_emergency_landing_tests.py --emergency-only --output-dir /tmp/emergency-results
```

C++ 검사:

```bash
cd /home/seojin/drone_stack/px4/PX4-Autopilot
g++ -std=c++14 -Wall -Wextra -Werror src/modules/vtol_att_control/test/transition_safety_test.cpp -o /tmp/transition_safety_test
/tmp/transition_safety_test
```

## 검증 범위

실제 동작 코드는 사용하지만 ROS transport와 PX4 response는 doubles/모형이다. point-mass 응답에는 합성 가속도 한계가 들어 있으므로 최대 G 결과는 그 가정 아래의 값이다. native LAND 및 auto-disarm도 모형이 수행하며 이 테스트가 실제 PX4 착륙 성능을 검증하는 것은 아니다. C++ 테스트는 분리된 safety state machine과 출력 필터를 검사하며 전체 Standard allocator integration 비행 시험은 아니다.

**실제 ROS/DDS 통신, 펌웨어 전체 build, PX4/Gazebo SITL, 6DOF 공력, 실제 모터/ESC, 실제 7kg 기체의 DTC 및 비행 안전은 이번 검사로 검증되지 않았다.** 따라서 판정은 ‘테스트 환경에서 emergency 상태 전이·명령·복귀·착륙 인계가 정상’이며, ‘지금 실기 비행해도 안전’이라는 의미는 아니다.
