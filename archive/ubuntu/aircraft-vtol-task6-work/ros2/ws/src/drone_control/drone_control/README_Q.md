# `q_` 계열 경로·임무 코드 가이드

이 문서는 이 폴더의 `q_*.py` 파일을 참고해 쿼드로터 경로 생성·추종 코드를 작성할 때 사용하는 개발자 참고서다. `q_` 계열은 현재 확장 중인 쿼드로터 임무, 시험, 안전, 시스템 식별 코드를 뜻한다.

## 1. 제어 구조

```text
/mission/start
    -> q_supervision.py
       -> /mission/state
       -> /setpoint_mux/source
    -> 활성화된 q_* 경로/시험/착륙 노드
       -> 각 노드의 trajectory_setpoint
       -> 각 노드의 status
    -> q_setpoint_mux.py
       -> /fmu/in/offboard_control_mode
       -> /fmu/in/trajectory_setpoint
    -> PX4
```

`q_setpoint_mux.py`가 PX4의 Offboard setpoint 입력을 최종 발행한다. 새 경로 노드는 `/fmu/in/trajectory_setpoint`에 직접 publish하지 말고 전용 setpoint 토픽을 만들어 mux를 거친다.

`/fmu/in/vehicle_command`는 arm, Offboard mode, PX4 LAND 같은 명령에 사용되므로 임무 노드와 `q_safety.py`가 직접 발행할 수 있다. 명령은 `VehicleStatus` 확인과 retry 간격을 함께 구현한다.

## 2. 파일별 역할

| 파일 | 역할 |
|---|---|
| `q_supervision.py` | 최상위 임무 상태, 시작 명령, 완료/실패 처리, mux source 선택 |
| `q_setpoint_mux.py` | 여러 setpoint 중 하나를 선택하고 freshness를 검사한 뒤 PX4에 최종 발행 |
| `q_generator_tracking.py` | 임무 시작 위치 기준의 왕복 쿼드로터 경로 추종 |
| `q_generator_tracking_new_half.py` | WP5까지 진행한 뒤 정밀 착륙 또는 PX4 LAND로 전환하는 half 임무 |
| `q_generator_trakcing_half.py` | WP5/REP까지 가는 이전 half 구현. 파일명에 `trakcing` 오타가 있음 |
| `q_quadrotor_path_generator.py` | Bézier corner를 사용하는 3D 경로 생성과 motion-profile follower |
| `q_vertiport_tracking.py` | 비전 NED 목표 정렬, 하강, 접지, auto-disarm 확인 |
| `q_safety.py` | 자세·각속도·상태·위치 freshness 감시와 emergency land |
| `q_wp1_test.py` | 수직 이륙, hover, 착륙 시험 |
| `q_wp2_test.py` | WP2 이동 및 착륙 시험 |
| `q_wp2_stop.py` | WP2/WP3 경로와 정지 특성 시험 |
| `q_wp3_test.py` | 부드러운 corner 통과 시험 |
| `q_system_identification.py` | 축별 doublet 입력, 복귀, 로그 저장 |
| `q_vtol_dashboard.py` | 비행 상태와 ROS 로그 표시 |

## 3. 좌표계와 변수명

PX4 local NED를 사용한다.

| 변수 | 의미 |
|---|---|
| `x`, `north`, `n` | 북쪽 `+`, m |
| `y`, `east`, `e` | 동쪽 `+`, m |
| `z`, `down`, `d` | 아래쪽 `+`, m |
| `vx`, `vy`, `vz` | NED 속도, m/s |
| `heading`, `yaw` | 북쪽 기준 yaw, rad |

지면 `z=0`에서 고도 5 m는 `z=-5.0`이다. 하강 속도는 `vz>0`이다.

권장 변수명:

| 종류 | 예시 |
|---|---|
| 현재 상태 | `current_pos`, `current_vel`, `current_yaw`, `nav_state`, `arming_state` |
| 임무 기준 | `mission_origin_ned`, `mission_origin_yaw`, `ground_z_ned` |
| waypoint/path | `wp1`, `wp2`, `rep`, `outbound_path`, `return_path` |
| follower | `outbound_follower`, `return_follower` |
| publisher | `trajectory_setpoint_pub`, `status_pub`, `vehicle_command_pub` |
| subscriber | `local_position_sub`, `vehicle_status_sub`, `mission_state_sub` |
| 시간 | `last_local_position_time`, `state_start_time`, `timeout_s` |
| 단위 | `_m`, `_mps`, `_mps2`, `_rad`, `_deg`, `_s`, `_hz` |

body `(forward, right)` offset을 NED로 바꾸는 식:

```python
north = math.cos(yaw) * forward - math.sin(yaw) * right
east = math.sin(yaw) * forward + math.cos(yaw) * right
```

## 4. subscribe 토픽

| 토픽 | 타입 | 사용하는 정보 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `px4_msgs/VehicleLocalPosition` | `x,y,z`, `vx,vy,vz`, `heading` |
| `/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | arm, navigation, vehicle 상태 |
| `/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | 착륙 여부 |
| `/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | safety의 roll/pitch 계산 |
| `/fmu/out/sensor_combined` | `px4_msgs/SensorCombined` | safety의 각속도 검사 |
| `/fmu/out/vehicle_command_ack` | `px4_msgs/VehicleCommandAck` | PX4 명령 응답 |
| `/mission/state` | `std_msgs/String` | 해당 노드의 활성 임무 상태 |
| `/mission/emergency` | `std_msgs/String` | 수동/자동 비상 명령 |

PX4 출력 구독 QoS:

```python
qos_sub = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)
```

## 5. publish 토픽과 mux source

| source | setpoint 토픽 | 주된 producer |
|---|---|---|
| `GENERATOR` | `/generator_tracking/trajectory_setpoint` | 기본/half generator, WP1 test |
| `VERTIPORT` | `/vertiport_tracking/trajectory_setpoint` | `q_vertiport_tracking` |
| `WP2_STOP` | `/wp2_stop/trajectory_setpoint` | `q_wp2_stop` |
| `WP3_TEST` | `/wp3_test/trajectory_setpoint` | `q_wp3_test` |
| `WP2_TEST` | `/wp2_test/trajectory_setpoint` | `q_wp2_test` |
| `SYSTEM` | `/system_identification/trajectory_setpoint` | `q_system_identification` |
| `HOLD` | mux 내부 생성 | 대기/완료 |
| `PX4_LAND` | Offboard 출력 중단 | PX4 NAV_LAND handoff |
| `SAFETY` | Offboard 출력 중단 | safety의 land 명령 사용 |

그 밖의 공통 publish 토픽:

| 토픽 | 타입 | 의미 |
|---|---|---|
| `/mission/status` | `std_msgs/String` | supervision 상태 |
| `/mission/abort` | `std_msgs/String` | `ABORT`, `STOP`, `FAILSAFE` 요청 |
| `/setpoint_mux/status` | `std_msgs/String` | 선택 또는 hold 이유 |
| `/fmu/in/vehicle_command` | `px4_msgs/VehicleCommand` | arm, Offboard, land 명령 |

새 source를 추가할 때 `q_setpoint_mux.py`에 `VALID_SOURCES`, setpoint 저장 변수, 수신 시각, subscription callback, `select_setpoint()` 분기를 모두 추가한다.

## 6. mission 상태 문자열

`q_supervision.py`가 받는 시작 명령에는 `VERTIPORT`, `START`, `WP1`, `WP1 TEST`, `WP2 TEST`, `WP2 STOP`, `WP3 TEST`, `WP1 HALF`, `NEW_HALF`, `START_HALF`, `SYSTEM`이 있다.

주요 `/mission/state` 문자열은 다음과 같다.

```text
INACTIVE
GENERATOR_OUTBOUND
GENERATOR_HALF
GENERATOR_NEW_HALF
GENERATOR_RETURN
VERTIPORT_LANDING
WP1_LANDING
WP1_TEST
WP2_TEST
WP2_STOP
WP3_TEST
SYSTEM_ID
SYSTEM_LAND
MISSION_DONE
FAILSAFE
```

상태 문자열은 API다. status는 `STABLE_CODE | debug details` 형태를 권장한다. `q_supervision.py`는 `|` 앞의 안정 코드만 비교한다.

```python
self.publish_status(
    f"CUSTOM_ROUTE_ACTIVE | progress={result.command_s:.1f} "
    f"cte={result.cross_track_error_m:.2f}"
)

if result.finished:
    self.publish_status("CUSTOM_ROUTE_COMPLETE")
```

## 7. TrajectorySetpoint 작성

```python
msg = TrajectorySetpoint()
msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
msg.position = [float(target_n), float(target_e), float(target_d)]
msg.velocity = [math.nan, math.nan, math.nan]
msg.acceleration = [math.nan, math.nan, math.nan]
msg.yaw = float(target_yaw_rad)
msg.yawspeed = math.nan
self.trajectory_setpoint_pub.publish(msg)
```

- 사용하지 않는 필드는 `0.0`이 아니라 `NaN`으로 둔다.
- infinity와 의도하지 않은 NaN을 publish 전에 차단한다.
- 기본 제어 주기는 20 Hz(`0.05 s`)다.
- mux setpoint stale timeout은 기본 0.5초다.
- source 전환 후 기본 0.10초 및 fresh setpoint 수신 전까지 mux가 hold한다.
- 최종 `/fmu/in/offboard_control_mode`와 `/fmu/in/trajectory_setpoint`는 mux만 발행한다.

## 8. 쿼드로터 경로 생성

```python
path = generate_quadrotor_path(
    waypoints,             # shape (N, 3), local NED
    spacing_m=0.30,
    corner_radius_m=2.0,
)
```

시작·끝 waypoint는 보존되고, 중간 waypoint는 Bézier corner로 완화된다. `corner_radius_m=0`이면 직선 구간 연결이 된다.

```python
self.follower = MotionProfilePathFollower(
    path,
    max_speed_xy_mps=2.0,
    max_speed_z_mps=1.0,
    max_accel_mps2=0.50,
    max_decel_mps2=0.70,
    max_corner_speed_mps=0.65,
    max_lateral_accel_mps2=0.30,
    max_target_lead_m=1.8,
    max_cross_track_error_m=1.5,
    finish_radius_m=0.40,
    finish_speed_mps=0.35,
)

result = self.follower.update(
    current_position=self.current_pos,
    current_velocity=self.current_vel,
    dt=dt,
)
```

`result`에는 `target`, `target_velocity`, `yaw`, `finished`, `command_s`, `closest_s`, `cross_track_error_m`, `remaining_distance_m`가 있다. 완료는 virtual target의 진행률뿐 아니라 실제 기체의 끝점 거리와 속도도 만족해야 한다.

## 9. 안전 조건

- callback에서 `time.monotonic()`으로 마지막 수신 시각을 저장한다.
- local position과 vehicle status가 stale이면 경로 진행을 멈춘다.
- 경로 배열과 파라미터의 shape, finite 여부, 양수 범위를 검증한다.
- cross-track error와 상태별 timeout 초과 시 `/mission/abort`를 발행한다.
- Offboard/armed 여부를 `VehicleStatus`로 확인한다.
- 비활성 mission state에서는 setpoint를 발행하지 않는다.
- 활성 노드는 status를 지속해서 발행한다. supervision은 기본 2초에 경고, 10초에 failsafe 판단을 한다.
- abort 이후에는 임의의 setpoint를 계속 발행하지 않고 supervision과 safety의 handoff를 따른다.

## 10. 새 q 경로 노드 추가 순서

1. `q_custom_route.py`에 Node 클래스와 `main()`을 만든다.
2. PX4 상태와 `/mission/state`를 subscribe한다.
3. `/custom_route/trajectory_setpoint`, `/custom_route/status`를 publish한다.
4. 임무 시작 위치/heading을 저장한 뒤 NED waypoint를 생성한다.
5. `generate_quadrotor_path()`와 `MotionProfilePathFollower`를 사용한다.
6. `setup.py`의 `console_scripts`에 등록한다.
7. `launch/q_mission_system.launch.py`에 Node를 추가한다.
8. `q_supervision.py`에 enum, 시작 명령, status subscriber, 상태 전환을 추가한다.
9. `q_setpoint_mux.py`에 source와 setpoint 입력을 추가한다.
10. 빌드 후 최종 PX4 setpoint publisher가 mux 하나인지 확인한다.

## 11. 현재 코드 주의사항

- `q_generator_trakcing_half.py`와 entry point에는 `trakcing` 오타가 있다.
- `q_quadrotor_path_generator.py`는 helper인데 `setup.py`에서 `:main`으로 등록되어 있다. 현재 실행용 `main()`은 없다.
- launch의 `auto_versioned_topic`과 구현의 `auto_versioned_topics`가 일치하지 않는다.
- 여러 generator 노드가 `/generator_tracking/*`를 공유하므로 mission state 활성 조건이 겹치면 안 된다.
- PX4 1.15의 unversioned 토픽을 전제로 한다.
- 카메라/body 변환에서 yaw만 쓰는 코드를 roll/pitch가 큰 상황에 그대로 쓰면 오차가 생긴다.

## 12. 확인 명령

```bash
cd /workspace/ros2/ws
source /opt/ros/humble/setup.bash
colcon build --packages-select drone_control
source install/setup.bash

ros2 topic echo /mission/state
ros2 topic echo /setpoint_mux/source
ros2 topic echo /setpoint_mux/status
ros2 topic hz /generator_tracking/trajectory_setpoint
ros2 topic info /fmu/in/trajectory_setpoint --verbose
```

