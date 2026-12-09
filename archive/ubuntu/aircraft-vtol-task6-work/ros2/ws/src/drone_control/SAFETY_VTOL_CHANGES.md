# 조종면 없는 Standard VTOL 비상 복구 변경

적용 대상: `/home/seojin/drone_stack/ros2/ws/src/drone_control`의 **q가 없는** mission_system.
`q_safety.py`와 q launch는 변경하지 않았다. 새 `drone_control/safety.py`는 기존
`SafetyMonitor` 클래스 및 기존 함수 이름을 모두 그대로 포함하고 VTOL 기능을 추가한다.

## 비상 시 동작

1. 수동 `/mission/emergency` 명령, 미션 FAILSAFE, 기존 기울기/각속도 이상,
   추가 가속도 0.4G 초과, 천이 구간 부족/이탈/고도 손실 등이 비상을 시작한다.
2. 미션 FAILSAFE를 요청하고 generator의 명령 출력을 정지한다. mux는 safety setpoint를 우선한다.
3. `MC_RECOVERY`: PX4에 `DO_VTOL_TRANSITION(param1=3, param2=0)`을 요청한다.
   ACK나 경과 시간만으로 MC 완료 처리하지 않는다. `vehicle_type=ROTARY_WING`과
   `in_transition_mode=false`를 실제 확인한다. 그 전에는 전방 고정익 위치 목표를 사용한다.
4. `MC_BRAKE`: 현재 측정 속도에서 시작하는 속도 목표를 부드럽게 낮춘다.
   필요하면 setpoint를 먼저 1.1초 스트리밍한 뒤 Offboard를 요청한다.
   실측 속도와 명령 속도 모두 0.5m/s 이하이고 자세/각속도/G가 안정해야 복귀한다.
5. `RETURN_HOME`: ARM 순간 저장한 시작점 N/E로 복귀한다. 현재 고도를 유지하며,
   시작점보다 낮은 비행이면 최소 5m 상공을 목표로 한다. 복귀 수평 목표 속도는 3m/s,
   수직 목표 속도는 0.6m/s이다. 장애물 회피 기능은 없으므로 복귀 경로는 비어 있어야 한다.
6. 시작점 수평 오차 2m, 고도 오차 1m, 속도 0.5m/s 이하 조건이 1초 지속되면
   `NAV_LAND`로 넘긴다. mux는 heartbeat/setpoint 송신을 멈추고 PX4 착륙을 기다린다.
   착륙 및 DISARM은 PX4 판단을 사용한다. 강제 DISARM은 보내지 않는다.

시작점 미확보, EKF 위치/heading 기준 변경, PX4 시간 초기화, 위치/상태/자세/가속도 stale,
명령 거부, 회전익 전환/안정화/복귀 timeout, PX4 자체 failsafe이면 잘못된 위치 복귀를 중지하고
**PX4 NAV_LAND fallback**으로 넘긴다. 이 경우 시작점 복귀는 보장되지 않는다.
회전익 추진계가 고장 나면 ROS에서 MC 요청을 보내는 것만으로 복구할 수 없다.
비상은 latch되며 중복 요청은 타이머를 초기화하지 않는다. 완료 후 기존 미션을 자동 재개하지 않는다.

## G 정의와 제한 범위

`SensorCombined.accelerometer_m_s2`는 FRD specific force이다.
PX4 quaternion을 정규화한 후 body 좌표계의 중력 벡터를 더한다:

```
a_extra_body = a_specific_body + R_NED_to_body * [0, 0, 9.80665]
extra_G = norm(a_extra_body) / 9.80665
```

정지 호버는 0G, 어느 방향이든 ±가속도는 벡터 크기로 판단한다.
`abs(norm(IMU)-g)`를 쓰면 수평 가속도를 놓치므로 사용하지 않는다.
자세/가속도 샘플 시간 차이는 최대 0.1초이고, clipping/잘못된 quaternion/재전송은 정상 데이터로 처리하지 않는다.

- **0.3G = 2.942m/s²:** 제한 상태. 새 천이 명령 승인을 보류한다. 복귀 중에는
  실측 G/자세가 안정 범위를 벗어나면 수평 복귀 목표를 0으로 낮춘다.
- **0.4G = 3.923m/s² 초과:** 별도 dwell 없이 비상 복구를 시작한다.
- 비상 감속/복귀의 **XYZ 합성 명령 가속도**는 기본 2.0m/s²(약 0.204G),
  합성 jerk는 2.0m/s³ 이하로 제한한다. 각 축에 2.0을 독립 적용하지 않는다.

**실측 가속도 0.3G 이하를 이 ROS 코드만으로 보장하지 않는다.** 0.3G 부근의 정상 천이 중
PX4가 이미 진행 중인 pusher 증가/authority blend를 freeze하지 않는다.
0.4G에서 정상 back-transition을 요청하며 모터 출력을 직접 변경하지 않는다.
실제 제한은 PX4 `standard.cpp`의 천이 추력/피치/blending, MC 속도 제어기 가속도/jerk,
FW bank 제한과 모델/바람 검증을 함께 적용해야 한다. PX4 AUTO LAND 단계의 G도 이 ROS profile이 제한하지 않는다.

## 지정 구간과 거리 판정

generator는 매 주기 `/generator_tracking/transition_plan`에 시작/끝 NED, FRONT/BACK,
목표 속도, 횡방향 경계를 보낸다. safety는 같은 plan ID에 대해 fresh `READY`를 보내야 한다.
승인 전에는 generator가 실제 천이 VehicleCommand를 보내지 않고, 보내지 않은 명령은 retry 횟수에 포함하지 않는다.

- FRONT 구간: 기존 stage부터 FW 진입점 앞 `fw_lookahead_m`까지. 기존 경로/waypoint 이름은 유지한다.
- BACK 구간: 실제 back-transition 진입 위치에서 출구 지상 진행 방향으로
  **`back_transition_corridor_length_m`** 만큼. 기본 0은 미설정이며 MC 비상 복구로 넘긴다.
  자동으로 REP/WP1까지의 직선 거리나 동체 길이를 감속 구간으로 간주하지 않는다.

```
u = (end_NE - start_NE) / norm(end_NE - start_NE)
s_remaining = corridor_length - dot(current_NE - start_NE, u)
s_required_back = V_ground * reaction_time
                  + max(0, V_ground² - V_terminal²) / (2 * a_decel_max)
                  + V_terminal * completion_time + distance_margin
```

기본 `a_decel_max=2.0m/s²`, reaction=0.5초, completion=1초, margin=10m.
예: 20→2m/s이면 `10 + 99 + 2 + 10 = 121m`이다. 이 설정값은 7kg 기체에서 실측된 성능이 아니다.
지상 구간이므로 **ground speed**를 사용한다. CAS를 지상 거리 계산에 대입하지 않는다.
남은 거리보다 필요 거리가 크면 waypoint를 넘기기 전에 비상을 시작한다.
횡속도/최대 감속도로 예상한 횡방향 제동 거리도 경계 안에 있어야 하며, 5m 초과 고도 손실은 중단한다.

FRONT는 true airspeed와 현재 ground speed 차이 및 설정된 순풍 상한으로 목표 ground speed를
보수적으로 추정하고, 가속 최소 거리와 MC 중단 제동 거리 중 큰 값을 검사한다.
`transition_tailwind_bound_mps=0`은 바람 없는 초기 테스트용 가정이다. 실제 운용에는 검증한 순풍 상한이 필요하다.

이는 **최대 허용 가감속도를 사용할 수 있다고 가정한 필요조건 검사**이다.
불충분 판정은 중단 사유이지만, 통과가 실제 천이 가능성을 증명하지 않는다.
전진 모터 성능, 실측 감속도, 실제 전환 지연/모터 상승 시간, 바람을 이용해 설정해야 한다.
ROS 명령/estimator 지연과 jerk 제한에 따른 추가 거리는 reaction/margin을 실측하여 포함해야 한다.

## 파일별 변경

| 파일 | 변경 |
|---|---|
| `drone_control/safety.py` | q_safety 복사 후 기존 검사 유지, G 보정/감시, 천이 구간 평가, ARM home 저장, MC 감속/복귀/LAND 상태 추가 |
| `drone_control/generator_tracking.py` | 기존 클래스/함수/waypoint 유지, 천이 plan/READY 연결, 비상 시 명령 송신 정지 |
| `drone_control/setpoint_mux.py` | safety 우선 선택, safety 손실 시 옛 미션 자동 재개 금지, LAND handoff 시 heartbeat 정지 |
| `drone_control/supervision.py` | `FAILSAFE\|reason`의 앞 상태 코드를 읽도록 한 줄 수정 |
| `launch/mission_system.launch.py` | 기존 노드 유지, safety 및 safety.yaml 추가 |
| `setup.py` | `safety = drone_control.safety:main` 실행 등록; q_safety 등록 유지 |
| `config/safety.yaml` | G/가감속도/복귀/timeout 기본값 |
| `config/generator_tracking.yaml` | BACK 지정 구간 길이 파라미터 추가 |
| `test/test_safety.py` | 실제 콜백과 mux/명령 연결, 중력 보정, 거리, 복귀/fallback 회귀 테스트 |
| PX4 `src/modules/uxrce_dds_client/dds_topics.yaml` | 기존 q_safety도 구독하던 `vehicle_land_detected` 송신이 누락되어 3줄로 export 추가 |

추가 메서드도 기존 형태로 작성했다: `acceleration_callback`, `transition_plan_callback`,
`transition_distance_check`, `monitor_transition`, `request_transition_to_mc`,
`change_emergency_phase`, `publish_emergency_setpoint`, `emergency_control_loop` 등.

## 실행과 검증

ROS 환경에서 패키지 재빌드 후 **q 없는** launch를 실행한다:
PX4 DDS 목록에도 착륙 상태 토픽을 추가했으므로 사용 중인 PX4 SITL/펌웨어도 재빌드해야 한다.

```
cd /home/seojin/drone_stack/ros2/ws
colcon build --packages-select drone_control --symlink-install
source install/setup.bash
ros2 launch drone_control mission_system.launch.py
```

실제 빌드/실행은 이 작업 환경에 ROS와 colcon이 없어 수행하지 못했다.
단위 테스트는 ROS transport double로 실행했으며 실제 PX4/Gazebo 비행 성공 판정은 아니다.
기존 64개와 새 32개를 합한 **96개 테스트 통과**, Python 구문 검사 및 기존 함수명 22개 보존 확인.
실제 적용 경로에서도 `PYTHONPATH=.:test python3 -m unittest test_generator_mission test_generator_ros_adapter test_safety -q`
로 96개 동작 테스트를 실행했다. 전체 test discovery에 포함된 기존 ament copyright/flake8/pep257 검사는
각 ament 패키지가 없어 import 단계에서 실행하지 못했다.
기존 자동 ARM 차단/미측정 airspeed 설정은 그대로 유지했다. 시뮬레이션 모델이 준비되면
FRONT/BACK 구간, 가감속도, 바람 상한을 먼저 설정하고 SITL에서 검증해야 한다.
`q_safety`와 `safety`를 동시에 실행하지 않는다.

모니터링: `/safety_monitor/status`, `/safety/transition_status`, `/safety/transition_debug`,
`/safety/trajectory_setpoint`, `/setpoint_mux/status`.
debug JSON은 판단 이유, 현재 추가 G, 남은/필요 거리와 phase를 출력한다.

첨부 문서의 authority freeze, rotor/pusher 직접 jerk blend, actuator-health 기반 FW/MC commit 선택,
정밀 DTC/reachability는 PX4 내부 모델/제어기 작업이므로 이 ROS 노드에 구현됐다고 주장하지 않는다.
또한 사용자가 지정한 0.4G/거리 부족 시 MC 복구 정책을 적용했으므로 문서의 late-transition FW commit은 선택하지 않는다.

근거: [PX4 v1.15 parameter reference](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference),
[PX4 Offboard interface](https://docs.px4.io/main/en/flight_modes/offboard),
로컬 PX4의 `msg/SensorCombined.msg`, `dds_topics.yaml` 및 제공 HWPX 문서.
