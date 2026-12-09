# 비접두사 계열 경로·임무 코드 가이드

이 문서는 파일명에 `q_`가 붙지 않은 기존 VTOL 계열을 참고해 경로 생성·추종 코드를 작성할 때 사용하는 개발자 참고서다.

대상 핵심 파일은 `supervision.py`, `setpoint_mux.py`, `generator_tracking.py`, `vertiport_tracking.py`, `fw_path_generator.py`, `dubins_path_wrapper.py`, `DubinsAirplaneFunctions_cleaned.py`, `datatypes.py`다.

## 1. 기존 VTOL 제어 흐름

```text
/mission/start: START
    -> supervision.py
       -> /mission/state
       -> /setpoint_mux/source
    -> generator_tracking.py 또는 vertiport_tracking.py
       -> 전용 trajectory_setpoint
       -> status
    -> setpoint_mux.py
       -> /fmu/in/offboard_control_mode
       -> /fmu/in/trajectory_setpoint
```

최상위 임무 순서:

```text
WAIT_START
  -> GENERATOR_OUTBOUND
  -> GENERATOR_RETURN
  -> VERTIPORT_TRACKING
  -> MISSION_DONE
```

코드에는 `RESCUE_TRACKING` 상태와 관련 함수도 남아 있지만, 현재 `supervision.py`의 일반 control flow는 outbound 완료 후 바로 `GENERATOR_RETURN`으로 전환한다. 구조 단계를 다시 사용할 경우 supervision 전이를 명시적으로 수정해야 한다.

## 2. 파일별 역할

| 파일 | 역할 |
|---|---|
| `supervision.py` | 기존 임무 상태기계와 mux source 선택 |
| `setpoint_mux.py` | generator/vertiport/hold setpoint 선택과 PX4 최종 발행 |
| `generator_tracking.py` | MC 이륙, FW 전환, Dubins 경로, REP 접근, 복귀, MC 전환 |
| `vertiport_tracking.py` | 구조 지점 또는 버티포트 목표의 정밀 위치/속도 제어 |
| `fw_path_generator.py` | WP2~WP5 fixed-wing 경로 조립 |
| `dubins_path_wrapper.py` | Dubins Airplane 함수 호출, yaw 생성, 경로 downsample |
| `DubinsAirplaneFunctions_cleaned.py` | 3D Dubins Airplane 계산 구현 |
| `datatypes.py` | `Waypoint`, `PathPoint`, `SegmentType` 자료형 |
| `precision_landing_controller.py` | 별도 정밀 착륙 제어기 실험 코드 |
| `precision_mission_controller.py` | 별도 mission target 제어 실험 코드 |

## 3. 좌표계와 경로점

기존 계열도 PX4 local NED를 사용한다.

- North `x`: 북쪽 `+`, m
- East `y`: 동쪽 `+`, m
- Down `z`: 아래쪽 `+`, m
- 고도는 보통 `z=-altitude`로 표현
- yaw는 rad
- 속도는 m/s

`generator_tracking.py`의 현재 고정 waypoint 구조:

```python
self.wp1 = np.array([0.0,   8.0, -cruise_altitude])
self.wp2 = np.array([50.0,  0.0, -cruise_altitude])
self.wp3 = np.array([100.0, 40.0, -cruise_altitude])
self.wp4 = np.array([150.0, 40.0, -cruise_altitude])
self.wp5 = np.array([100.0, 0.0, -cruise_altitude])
self.rep = np.array([10.0, 30.0, -rep_altitude])
```

이 좌표는 임무 시작 자세를 기준으로 회전하는 상대 좌표가 아니라 local NED의 고정 좌표다. 다른 출발 위치에서도 같은 상대 경로를 원하면 `q_generator_tracking.py`의 `mission_origin_ned`, `mission_origin_yaw`, `body_offset_to_ned()` 패턴을 도입해야 한다.

권장 변수명:

| 종류 | 예시 |
|---|---|
| 위치/속도 | `current_pos`, `current_vel`, `current_yaw` |
| waypoint | `wp1`, `wp2`, `wp3`, `wp4`, `wp5`, `rep` |
| FW 경로 | `fw_generated_path`, `fw_return_path`, `fw_follower` |
| MC 경로 | `mc_path_to_rep`, `mc_path_to_wp1`, `mc_follower_to_rep` |
| 상태 | `mission_state`, `state`, `state_start_time` |
| 토픽 객체 | `trajectory_setpoint_pub`, `status_pub`, `local_position_sub` |

## 4. 토픽 계약

### supervision

| 방향 | 토픽 | 타입 | 의미 |
|---|---|---|---|
| subscribe | `/mission/start` | `std_msgs/String` | `START`로 임무 시작 |
| subscribe | `/mission/abort` | `std_msgs/String` | `ABORT`, `STOP`, `FAILSAFE` |
| subscribe | `/generator_tracking/status` | `std_msgs/String` | generator 완료 상태 |
| subscribe | `/vertiport_tracking/status` | `std_msgs/String` | 정밀 제어 완료 상태 |
| publish | `/mission/state` | `std_msgs/String` | 하위 노드 활성 단계 |
| publish | `/setpoint_mux/source` | `std_msgs/String` | `GENERATOR`, `VERTIPORT`, `HOLD` |
| publish | `/mission/status` | `std_msgs/String` | 상위 임무 상태 |

### generator_tracking

| 방향 | 토픽 | 타입 |
|---|---|---|
| subscribe | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` |
| subscribe | `/fmu/out/vehicle_status` | `VehicleStatus` |
| subscribe | `/mission/state` | `String` |
| publish | `/generator_tracking/trajectory_setpoint` | `TrajectorySetpoint` |
| publish | `/generator_tracking/status` | `String` |
| publish | `/fmu/in/vehicle_command` | `VehicleCommand` |

현재 `generator_tracking.py`는 `/fmu/in/offboard_control_mode` publisher도 생성한다. mux 중심 설계에서는 최종 heartbeat와 trajectory output을 mux 한 곳에 모으는 것이 제어권 충돌을 줄인다.

### vertiport_tracking

| 방향 | 토픽 | 타입 |
|---|---|---|
| subscribe | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` |
| subscribe | `/target/ned` | `Float32MultiArray` |
| subscribe | `/mission/state` | `String` |
| subscribe | `/mission/rescue_status` | `String` |
| publish | `/vertiport_tracking/trajectory_setpoint` | `TrajectorySetpoint` |
| publish | `/vertiport_tracking/status` | `String` |

### setpoint_mux

| 방향 | 토픽 | 타입 |
|---|---|---|
| subscribe | `/setpoint_mux/source` | `String` |
| subscribe | `/generator_tracking/trajectory_setpoint` | `TrajectorySetpoint` |
| subscribe | `/vertiport_tracking/trajectory_setpoint` | `TrajectorySetpoint` |
| subscribe | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` |
| publish | `/fmu/in/offboard_control_mode` | `OffboardControlMode` |
| publish | `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` |
| publish | `/setpoint_mux/status` | `String` |

## 5. QoS와 발행 주기

PX4 output subscription은 `BEST_EFFORT + VOLATILE + KEEP_LAST(1)`을 사용한다. PX4 input 및 tracking setpoint는 기존 코드에서 `BEST_EFFORT + TRANSIENT_LOCAL + KEEP_LAST(1)`을 사용한다.

generator와 mux의 주 제어 주기는 20 Hz(`0.05 s`)다. 기존 mux는 선택된 setpoint가 0.5초 이상 갱신되지 않으면 현재 위치 hold로 대체한다.

## 6. 임무 상태와 완료 status

`supervision.py`가 발행하는 `/mission/state`:

```text
INACTIVE
GENERATOR_OUTBOUND
RESCUE_APPROACH
GENERATOR_RETURN
VERTIPORT_LANDING
MISSION_DONE
FAILSAFE
```

주요 하위 status:

| producer | status 코드 | 의미 |
|---|---|---|
| generator | `GENERATOR_OUTBOUND_ACTIVE` | 출발 경로 진행 중 |
| generator | `GENERATOR_OUTBOUND_DONE` | 출발 경로 완료 |
| generator | `GENERATOR_RETURN_ACTIVE` | 복귀 경로 진행 중 |
| generator | `ARRIVED_WP1` | 복귀 완료 |
| vertiport | `RESCUE_RETURN_ALT_REACHED` | 구조 후 복귀 고도 도달 |
| vertiport | `RESCUE_DONE_HOLD` | 구조 단계 완료/hold |
| vertiport | `VERTIPORT_LANDING_TARGET_REACHED` | 착륙 목표 도달 |
| vertiport | `VERTIPORT_HOLD_AFTER_REACHED` | 목표 도달 후 hold |

문자열은 supervision이 직접 비교하므로 생산자와 소비자 철자가 완전히 일치해야 한다.

## 7. fixed-wing 경로 생성

`generate_fw_generated_path()`는 WP2~WP5를 fixed-wing용 3D Dubins 경로로 만든다.

```python
path = generate_fw_generated_path(
    wp2=self.wp2,
    wp3=self.wp3,
    wp4=self.wp4,
    wp5=self.wp5,
    cruise_speed_mps=12.0,
    max_bank_deg=35.0,
    max_flight_path_angle_deg=8.0,
    output_spacing_m=2.0,
)
```

경로 생성에는 순항 속도, 최대 bank, 최대 flight-path angle이 들어가며 이 값으로 최소 선회 반경과 상승·하강 가능한 geometry가 결정된다. fixed-wing은 정지하거나 제자리 회전할 수 없으므로 쿼드로터용 `generate_quadrotor_path()`로 단순 교체하면 안 된다.

경로 생성 후 시작과 끝이 waypoint에 충분히 가까운지 확인하고 필요하면 명시적으로 붙인다. return은 현재 `np.flip(fw_generated_path, axis=0)`로 만든다. 방향을 뒤집으면 yaw와 곡률의 물리적 타당성도 다시 확인해야 한다.

## 8. generator 내부 상태

기존 generator는 다음 작업을 하나의 상태기계에서 처리한다.

- Offboard heartbeat 사전 전송 및 arm
- MC 상태에서 WP1 이륙
- WP2 방향 이동 후 fixed-wing 전환
- WP2→WP3→WP4→WP5 Dubins 경로 추종
- WP5에서 multicopter 전환
- REP까지 MC 직선 경로 추종
- return 요청 시 반대 순서로 복귀

새 경로를 넣을 때 상태별 진입 시 follower를 `reset()`하고, VTOL transition command를 한 번만 보내기 위한 flag와 timeout을 둔다. PX4의 실제 `vehicle_type` 또는 `nav_state` 확인 없이 다음 상태로 넘어가지 않는다.

## 9. TrajectorySetpoint 규칙

```python
msg = TrajectorySetpoint()
msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
msg.position = [float(n), float(e), float(d)]
msg.velocity = [math.nan, math.nan, math.nan]
msg.acceleration = [math.nan, math.nan, math.nan]
msg.yaw = float(yaw_rad)
msg.yawspeed = math.nan
```

- 사용하지 않는 제어 필드는 `NaN`으로 둔다.
- NED의 down 부호를 확인한다.
- 모든 입력이 finite인지 검사한다.
- timestamp는 microseconds다.
- setpoint는 선택된 mission state에서만 지속 발행한다.
- 새 경로 producer는 mux 입력 토픽으로 발행한다.

## 10. 새 비접두사 경로 추가 절차

기존 generator 안에 새 leg를 추가하는 경우:

1. waypoint와 경로 배열을 `load_waypoints_and_paths()`에서 만든다.
2. 필요한 follower를 멤버로 저장한다.
3. 내부 `MissionState`에 상태를 추가한다.
4. 상태 진입 시 follower, timer, command flag를 초기화한다.
5. handler에서 setpoint와 진행 status를 발행한다.
6. 완료 조건에서 다음 상태로 전환한다.
7. supervision이 알아야 하는 완료 status라면 `supervision.py`의 비교 함수도 수정한다.

별도 노드로 만드는 경우:

1. 새 전용 setpoint/status 토픽을 만든다.
2. `setpoint_mux.py`에 source, subscription, freshness, 선택 분기를 추가한다.
3. `supervision.py`에 상위 상태와 source 전환을 추가한다.
4. `setup.py`에 entry point를 등록한다.
5. `launch/mission_system.launch.py`에 노드를 추가한다.

## 11. 안전·검증 체크리스트

- [ ] PX4 1.15 unversioned 토픽과 호환된다.
- [ ] 위치·속도·heading 수신 freshness를 검사한다.
- [ ] NED 좌표와 down 부호를 확인했다.
- [ ] fixed-wing 최소 선회 반경과 flight-path angle 제한을 지킨다.
- [ ] MC/FW 전환 완료를 PX4 상태로 확인한다.
- [ ] setpoint publish 주기가 mux stale timeout보다 빠르다.
- [ ] 비활성 mission state에서 publish하지 않는다.
- [ ] timeout, NaN, 큰 경로 오차 시 abort/hold 경로가 있다.
- [ ] completion status가 supervision의 문자열과 일치한다.
- [ ] `/fmu/in/trajectory_setpoint`의 최종 publisher가 하나인지 확인했다.

```bash
cd /workspace/ros2/ws
source /opt/ros/humble/setup.bash
colcon build --packages-select drone_control
source install/setup.bash

ros2 topic echo /mission/state
ros2 topic echo /generator_tracking/status
ros2 topic echo /setpoint_mux/status
ros2 topic info /fmu/in/trajectory_setpoint --verbose
```

---

# 조종면 없는 VTOL용 generator_tracking 변경

## 기존 파일·이름 유지

임무 상태와 경로 추종 구현은 모두 기존 `generator_tracking.py` 안에 통합했다.
기존 `VTOLMissionManager`, `MissionState`, WP1..WP5/REP, 명령·상태 처리 함수 이름을 유지한다.
출발·복귀용 handle 함수는 timer에서 호출하며 같은 파일 안의 공통 안전 판단을 실행한다.
`vtol_mission_logic.py`, `path_tracking.py`는 더 이상 별도 실행 소스가 아니다.
이 문서는 기존 `README_NON_Q.md`에 통합했다. launch/setup 실행 파일 이름도 유지한다.
`publish_offboard_mode_position()` 이름은 호환을 위해 남겨뒀지만,
PX4 heartbeat 발행은 중복을 막기 위해 setpoint_mux가 담당한다.
MC 경로/follower 이름은 참조용으로 유지하며 실제 접근은 MC 확인 후 위치 변화율을 제한한다.
천이 wait_time 이름의 현재 값은 성공 판정 시간이 아니라 실패 판정을 위한 최대 대기 시간이다.

## 적용 범위

ROS2 임무 관리 계층을 수정했다. PX4의 자세·각속도 제어, 천이 출력,
개별 모터 출력은 PX4가 담당한다. 이 변경이 수직 모터를 직접 켜두지는 않는다.
현재 로컬 Standard VTOL PX4는 전진 비행에서 수직 모터를 정지시키므로,
아래 펌웨어 작업이 완료되기 전에는 이 설정으로 ARM/고정익 임무를 시작할 수 없다.

## 변경한 실행 흐름

기존 WP1..WP5와 REP는 설정에 남아 있다. `generator_tracking`의
`wp1`..`wp5`, `rep` 속성으로 START 기준 위치가 확정된 뒤 좌표를 확인할 수 있다.
WP1은 `takeoff_offset_ne`, WP2..WP5는 `waypoint_offsets_ne`, REP는
`rescue_offset_ne`에서 읽는다. 모두 START 위치 기준 상대 NED이며,
START 위치가 확정되기 전 속성 값은 None이다. WP1의 순항 높이는 30 m,
복귀 접근 높이는 5 m가 기본값이며 실제 기체에서 검증된 값은 아니다.

출발: 실제 OFFBOARD/ARM 확인 → MC 상승 → 천이 시작점 이동·방향 정렬 →
PX4 전방 천이 요청 → 실제 FW 모드·천이 종료·속도 범위 연속 확인 → FW 경로 →
PX4 후방 천이 요청(고도 유지) → 실제 MC 모드·감속 확인 → 속도 제한 MC 접근 → 구조 인계.

복귀: 구조 종료 후 MC로 순항 높이와 복귀 천이 시작점 확보 → 방향 정렬 →
전방 천이 → 별도로 생성한 복귀 Dubins 경로 → 후방 천이·감속 → WP1 접근 → 착륙 인계.

* 7초/6초 경과만으로 천이 성공을 판단하던 코드를 제거했다.
* 모든 상태 진입에서 타이머·명령·안정 확인을 초기화한다.
* ACK 수락과 실제 완료는 다르게 취급한다. 명령은 최대 3회만 요청한다.
* 위치/속도 valid 플래그, 유한값, 자세 quaternion, 수신 시간, PX4 sample timestamp를 검사한다.
* EKF 기준 좌표·reset counter 변경, 제어 주기 공백, mission heartbeat 손실을 감지한다.
* PX4 status는 정상 2 Hz 발행을 고려해 1.5초 watchdog을 사용한다. 위치·자세는 0.5초다.
* FW의 대기속도 범위·경로 이탈·천이 구간 소진·고도·자세 제한을 감시한다.
* MC 목표 위치 변화율을 제한한다. 후방 천이 중 목표 고도를 저고도로 바꾸지 않는다.
* MC 상태가 확인되면 제동 목표 위치를 고정한다. 감속 완료를 무한정 기다리지 않는다.
* 센서 준비가 늦어져도 setpoint를 연속으로 1.5초 발행한 후 OFFBOARD를 요청한다.
* 경로 검색을 이전 진행거리 근처로 제한한다. 진행거리만으로 완료할 수 없다.
* 복귀 경로를 단순 반전하지 않고 진행 방향에 맞게 다시 생성한다.
* Dubins의 불가능한 내부 접선 후보를 제외한다. 이 노드에서는 직선 fallback을 금지한다.
* 경로는 ARM 전에 계산해 제어 루프에서 무거운 경로 생성을 하지 않는다.
* generator는 `/generator_tracking/trajectory_setpoint`만 발행한다. PX4 heartbeat/최종 setpoint는 mux 전담이다.
* 상태 문자열과 debug 정보를 별도 토픽으로 분리했다.
* mux는 MC에서 HOLD 진입 위치를 저장하고 유지한다. FW/천이 상태에 hover 목표를 만들지 않는다.
* 착륙 완료 상태의 debug 접미사를 supervision에서 제거하도록 수정했다.

## 실패 처리

건강한 OFFBOARD 상태에서 FW/천이 중 이상을 감지하면 현재 진행 방향·고도를
유지하는 목표를 보내면서 PX4에 MC 복귀를 요청한다. MC·감속이 확인되면
`/mission/abort`에 `FAILSAFE`를 보내 임무를 종료한다.
통신/자세 데이터가 유효하지 않거나 PX4 failsafe가 이미 활성화된 경우에는
목표를 지어내지 않고 출력을 중단한다. MC 복귀 요청이 거부되거나 시간 초과가
발생한 경우도 출력을 중단한다. mux는 FW 상태의 stale setpoint를 hover로
대체하지 않으므로 이후 PX4의 Offboard-loss failsafe가 동작한다.
이 동작을 사용하려면 PX4의 Offboard-loss 동작(COM_OF_LOSS_T 등)과 MC 복귀
능력도 SITL에서 검증해야 한다. ROS2가 모든 장애를 안전하게 복구한다는 의미는 아니다.

## 실제 기체 적용 전에 더 필요한 작업

1. PX4 `ActuatorEffectivenessStandardVTOL::setFlightPhase()`의 FW 수직 모터 정지 처리 변경.
2. PX4 `Standard::fill_actuator_outputs()`에서 FW 자세 토크를 수직 모터에 할당.
   정지 마스크만 없애거나 idle RPM만 올리는 것으로는 충분하지 않다.
3. 날개 양력과 수직 추력의 지지력 배분, 모터별 토크 여유·포화·yaw authority,
   gain scheduling과 FW 고도/속도 제어의 결합을 설계·검증.
4. Gazebo 모델의 elevon/elevator 조종면 효과를 제거하고 실제 질량·관성·CG·
   날개 공력·모터 위치·프로펠러 성능을 반영.
5. 실속/최소·순항·최대 대기속도, 전방 가속 및 후방 감속 거리,
   허용 선회·상승·하강 성능을 확인. 6 kg와 span 1 m만으로 확정할 수 없다.
6. PX4 FW_AIRSPD_MIN/TRIM/MAX, bank limit, VTOL transition 및 failsafe 설정을
   기체에 맞게 조정. `cruise_airspeed_mps`는 PX4에 전송하는 속도 명령이 아니다.
7. DDS 토픽·메시지 버전/QoS 확인. 현재 기본 토픽은 `/fmu/out/vehicle_status`,
   `/vehicle_local_position`, `/vehicle_attitude`, `/airspeed_validated`, `/vehicle_command_ack`이다.
   소스는 PX4 msg type과 일치해야 한다. 활성 토픽 이름에 버전 접미사가 있으면 맞춰야 한다.
8. 모터별 actuator 출력/ESC RPM, saturation, roll/pitch/yaw error, airspeed,
   고도 손실과 천이 거리 로그로 SITL 검증 후 실제 기체 시험 단계로 진행.

## 설정과 실행

`config/generator_tracking.yaml`은 기본적으로 차단 상태다.
`surfaceless_firmware_confirmed=false`, 최소/최대 속도와 천이 길이는 0(미설정)이다.
펌웨어 기능과 실제 기체 성능을 확인한 후 해당 값을 설정한다.
이 bool은 운영자가 확인했다는 선언이며, 코드가 모터 제어 기능을 자동 인증하는 것이 아니다.
나머지 숫자도 기존 임무를 위한 초기 설정이며 실제 기체의 안전값으로 검증된 값이 아니다.

```bash
cd /home/seojin/drone_stack/ros2/ws
colcon build --packages-select drone_control --symlink-install
source install/setup.bash
ros2 launch drone_control mission_system.launch.py
```

launch가 YAML을 자동 로드한다. 직접 실행할 때는 `--ros-args --params-file`로
같은 YAML을 지정한다. 실패 상태는 반복 START로 자동 재무장하지 않는다.
운영자가 원인을 확인하고 노드를 재시작해야 한다.

비행 없는 검증:

```bash
cd /home/seojin/drone_stack/ros2/ws/src/drone_control
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s test -p 'test_generator*.py' -v
```

단위 테스트는 상태/경로/메시지 adapter와 mux를 검증한다. ROS transport doubles는
실제 DDS 연결이나 비행 동역학을 검증하지 않는다. PX4/Gazebo 비행은 실행하지 않았다.
