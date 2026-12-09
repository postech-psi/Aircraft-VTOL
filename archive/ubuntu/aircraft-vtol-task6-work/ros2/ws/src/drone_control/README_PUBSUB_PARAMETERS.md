# drone_control Publish · Subscribe · 파라미터 정리

기준: 2026-11-04 원본 `/home/seojin/drone_stack/ros2/ws/src/drone_control`의 Python 소스, launch, config와 로컬 `px4_msgs/msg`, PX4 `dds_topics.yaml`. 실행 중 ROS 그래프를 조회한 결과가 아니라 **소스에 선언된 인터페이스**를 정리한 문서다. 기존 README는 유지한다.

## 1. 읽는 방법과 출처 구분

| 분류 | 판별 기준 | 예시 |
|---|---|---|
| 드론 전용 | 파일명이 `q`로 시작하는 Python 파일 및 q launch | `q_supervision.py`, `q_mission_system.launch.py` |
| VTOL | 그 외 Python 파일. 유틸리티와 시험 코드도 포함 | `supervision.py`, `dtc_safety.py` |
| PX4 정의 | 로컬 px4_msgs 메시지 필드·명령 상수 및 PX4 입출력 인터페이스 | `VehicleLocalPosition.x`, `VehicleCommand.param1` |
| 사용자 정의 | 프로젝트 토픽명, ROS 노드 파라미터, 상태 문자열, 로컬 변수 | `/mission/state`, `marker_timeout_s`, `self.current_pos` |
| 혼합 | PX4 표준 메시지를 사용자 정의 토픽·규약으로 재사용 | `/generator_tracking/trajectory_setpoint`, DTC DebugArray |
| 공통 도구 | ROS/Gazebo 자체 토픽·메시지 | `/clock`, `/rosout` |

**토픽, 메시지 필드, ROS 파라미터, PX4 펌웨어 파라미터는 서로 다르다.** `publish/subscribe`는 토픽을 통해 메시지를 보내고 받는다. `declare_parameter()`는 이 프로젝트의 ROS 노드 설정을 만든다. `VehicleCommand.param1`~`param7`은 명령 메시지 인자이며 PX4 영구 설정 파라미터가 아니다. `/fmu/in/*`는 ROS 노드가 PX4로 보내는 방향, `/fmu/out/*`는 PX4에서 ROS 노드로 나오는 방향이다. 아래 PUB/SUB는 모두 **각 Python 노드 기준**이다.

로컬 변수 이름이 PX4 필드와 같아도 프로젝트 내부 저장 변수는 사용자 정의다. 예를 들어 `msg.x`는 PX4 정의, `self.current_pos = np.array([msg.x, msg.y, msg.z])`의 `self.current_pos`는 사용자 정의다. `String.data`나 `Float32MultiArray.data` 필드 자체는 ROS 정의이고 그 안에 담는 상태 문자열·배열 순서는 프로젝트 정의다.

찾아보기: [launch와 YAML](#2-launch-실행-구성과-실제-덮어쓰기) · [드론 파일별 통신](#3-파일별-publish--subscribe--드론-전용-q) · [VTOL 파일별 통신](#4-파일별-publish--subscribe--vtol-그-외-파일) · [PX4 필드와 사용자 변수](#5-px4-메시지-필드와-사용자-변수의-구분) · [비전](#6-비전-노드와-공통-토픽--launch-외부-패키지) · [연결 주의점](#7-소스-확인-시-발견한-연결-주의점)

## 2. launch 실행 구성과 실제 덮어쓰기

### mission_system.launch.py — VTOL

| launch 인자 | 기본값 (소스 표현식) | 근거 |
|---|---|---|
| `simulation` | `'true'` | [launch/mission_system.launch.py:20](launch/mission_system.launch.py#L20) |

| 패키지/실행 파일 | 노드 이름 | 소스 연결 | parameters 전달값 | 조건 | 근거 |
|---|---|---|---|---|---|
| `drone_control/safety` | `safety` | `drone_control/safety.py` | `[PathJoinSubstitution([FindPackageShare('drone_control'), 'config', 'safety.yaml']), {'simulation_mode': ParameterValue(simulation, value_type=bool), 'emergency_return_radius_m': ParameterValue(PythonExpression(["1000.0 if '", simulation, "' == 'true' else 400.0"]), value_type=float)}]` | `—` | [launch/mission_system.launch.py:24](launch/mission_system.launch.py#L24) |
| `drone_control/setpoint_mux` | `setpoint_mux` | `drone_control/setpoint_mux.py` | `—` | `—` | [launch/mission_system.launch.py:40](launch/mission_system.launch.py#L40) |
| `drone_control/mission_manager` | `mission_manager` | `drone_control/supervision.py` | `—` | `—` | [launch/mission_system.launch.py:49](launch/mission_system.launch.py#L49) |
| `drone_control/generator_tracking` | `generator_tracking` | `drone_control/generator_tracking.py` | `[PathJoinSubstitution([FindPackageShare('drone_control'), 'config', generator_config])]` | `—` | [launch/mission_system.launch.py:58](launch/mission_system.launch.py#L58) |
| `drone_control/vertiport_tracking` | `vertiport_tracking` | `drone_control/vertiport_tracking.py` | `—` | `—` | [launch/mission_system.launch.py:70](launch/mission_system.launch.py#L70) |
| `drone_vision/yolo_detector` | `yolo_detector` | `외부 패키지` | `—` | `—` | [launch/mission_system.launch.py:79](launch/mission_system.launch.py#L79) |
| `drone_vision/target_depth_estimator` | `target_depth_estimator` | `외부 패키지` | `—` | `—` | [launch/mission_system.launch.py:87](launch/mission_system.launch.py#L87) |
| `drone_vision/target_camera_to_ned` | `target_camera_to_ned` | `외부 패키지` | `—` | `—` | [launch/mission_system.launch.py:95](launch/mission_system.launch.py#L95) |
| `drone_dashboard/drone_dashboard` | `drone_dashboard_sim` | `외부 패키지` | `—` | `—` | [launch/mission_system.launch.py:104](launch/mission_system.launch.py#L104) |

### q_mission_system.launch.py — 드론 전용

| launch 인자 | 기본값 (소스 표현식) | 근거 |
|---|---|---|
| `sysid_simulation_clock` | `'true'` | [launch/q_mission_system.launch.py:13](launch/q_mission_system.launch.py#L13) |
| `sysid_status_timeout_s` | `PythonExpression(["'5.0' if '", simulation_clock, "'.lower() == 'true' else '1.5'"])` | [launch/q_mission_system.launch.py:17](launch/q_mission_system.launch.py#L17) |
| `one_yolo_marker_timeout_s` | `PythonExpression(["'2.5' if '", simulation_clock, "'.lower() == 'true' else '0.7'"])` | [launch/q_mission_system.launch.py:23](launch/q_mission_system.launch.py#L23) |

| 패키지/실행 파일 | 노드 이름 | 소스 연결 | parameters 전달값 | 조건 | 근거 |
|---|---|---|---|---|---|
| `ros_gz_bridge/parameter_bridge` | `sysid_clock_bridge` | `외부 패키지` | `—` | `IfCondition(simulation_clock)` | [launch/q_mission_system.launch.py:29](launch/q_mission_system.launch.py#L29) |
| `drone_control/q_setpoint_mux` | `setpoint_mux` | `drone_control/q_setpoint_mux.py` | `—` | `—` | [launch/q_mission_system.launch.py:38](launch/q_mission_system.launch.py#L38) |
| `drone_control/q_generator_tracking` | `generator_tracking` | `drone_control/q_generator_tracking.py` | `—` | `—` | [launch/q_mission_system.launch.py:46](launch/q_mission_system.launch.py#L46) |
| `drone_control/q_vertiport_tracking` | `vertiport_tracking` | `drone_control/q_vertiport_tracking.py` | `—` | `—` | [launch/q_mission_system.launch.py:54](launch/q_mission_system.launch.py#L54) |
| `drone_control/q_supervision` | `mission_manager` | `drone_control/q_supervision.py` | `—` | `—` | [launch/q_mission_system.launch.py:62](launch/q_mission_system.launch.py#L62) |
| `drone_vision/yolo_detector` | `yolo_detector` | `외부 패키지` | `[{'image_topic': '/vtol/camera', 'model_path': '/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt', 'confidence_threshold': 0.5, 'target_class_id': 0, 'secondary_target_class_id': 1, 'secondary_bbox_topic': '/two_yolo/large_bbox'}]` | `—` | [launch/q_mission_system.launch.py:74](launch/q_mission_system.launch.py#L74) |
| `drone_vision/target_depth_estimator` | `target_depth_estimator` | `외부 패키지` | `[{'bbox_topic': '/vision/yolo_bbox', 'depth_topic': '/vtol/depth', 'output_topic': '/vision/target_camera_xyz', 'horizontal_fov': 1.3962634, 'patch_radius': 3}]` | `—` | [launch/q_mission_system.launch.py:103](launch/q_mission_system.launch.py#L103) |
| `drone_vision/target_camera_to_ned` | `target_camera_to_ned` | `외부 패키지` | `—` | `—` | [launch/q_mission_system.launch.py:130](launch/q_mission_system.launch.py#L130) |
| `drone_vision/target_depth_estimator` | `large_target_depth_estimator` | `외부 패키지` | `[{'bbox_topic': '/two_yolo/large_bbox', 'depth_topic': '/vtol/depth', 'output_topic': '/two_yolo/large_camera_xyz', 'horizontal_fov': 1.3962634, 'patch_radius': 3}]` | `—` | [launch/q_mission_system.launch.py:139](launch/q_mission_system.launch.py#L139) |
| `drone_vision/target_camera_to_ned` | `large_target_camera_to_ned` | `외부 패키지` | `[{'camera_point_topic': '/two_yolo/large_camera_xyz', 'output_topic': '/two_yolo/large_target_ned'}]` | `—` | [launch/q_mission_system.launch.py:153](launch/q_mission_system.launch.py#L153) |
| `drone_control/q_wp1_test` | `wp1_test` | `drone_control/q_wp1_test.py` | `—` | `—` | [launch/q_mission_system.launch.py:165](launch/q_mission_system.launch.py#L165) |
| `drone_control/q_safety` | `safety` | `drone_control/q_safety.py` | `—` | `—` | [launch/q_mission_system.launch.py:173](launch/q_mission_system.launch.py#L173) |
| `drone_control/q_wp2_stop` | `wp2_stop` | `drone_control/q_wp2_stop.py` | `—` | `—` | [launch/q_mission_system.launch.py:179](launch/q_mission_system.launch.py#L179) |
| `drone_control/q_wp3_test` | `wp3_test` | `drone_control/q_wp3_test.py` | `—` | `—` | [launch/q_mission_system.launch.py:187](launch/q_mission_system.launch.py#L187) |
| `drone_control/q_wp2_test` | `wp2_test` | `drone_control/q_wp2_test.py` | `—` | `—` | [launch/q_mission_system.launch.py:195](launch/q_mission_system.launch.py#L195) |
| `drone_control/q_two_yolo_test` | `two_yolo_test` | `drone_control/q_two_yolo_test.py` | `—` | `—` | [launch/q_mission_system.launch.py:203](launch/q_mission_system.launch.py#L203) |
| `drone_control/q_one_yolo` | `one_yolo` | `drone_control/q_one_yolo.py` | `[{'vehicle_status_timeout_s': ParameterValue(LaunchConfiguration('sysid_status_timeout_s'), value_type=float), 'marker_timeout_s': ParameterValue(LaunchConfiguration('one_yolo_marker_timeout_s'), value_type=float)}]` | `—` | [launch/q_mission_system.launch.py:211](launch/q_mission_system.launch.py#L211) |
| `drone_control/q_generator_trakcing_half` | `generator_tracking_half` | `drone_control/q_generator_trakcing_half.py` | `—` | `—` | [launch/q_mission_system.launch.py:225](launch/q_mission_system.launch.py#L225) |
| `drone_control/q_generator_tracking_new_half` | `generator_tracking_new_half` | `drone_control/q_generator_tracking_new_half.py` | `—` | `—` | [launch/q_mission_system.launch.py:232](launch/q_mission_system.launch.py#L232) |
| `drone_control/q_system_identification` | `q_system_identification` | `drone_control/q_system_identification.py` | `[{'mode': 'SI_1', 'auto_arm_and_offboard': True, 'auto_land_after_finish': True, 'auto_versioned_topics': False, 'use_simulation_clock': ParameterValue(simulation_clock, value_type=bool), 'use_height_rate_for_settle': ParameterValue(simulation_clock, value_type=bool), 'status_timeout_s': ParameterValue(LaunchConfiguration('sysid_status_timeout_s'), value_type=float), 'yaw_setpoint_rad': 0.0}]` | `—` | [launch/q_mission_system.launch.py:240](launch/q_mission_system.launch.py#L240) |
| `drone_control/q_vtol_dashboard` | `vtol_dashboard` | `drone_control/q_vtol_dashboard.py` | `—` | `—` | [launch/q_mission_system.launch.py:261](launch/q_mission_system.launch.py#L261) |

### q_one_yolo.launch.py — 드론 전용

| launch 인자 | 기본값 (소스 표현식) | 근거 |
|---|---|---|
| `image_topic` | `'/vtol/camera'` | [launch/q_one_yolo.launch.py:11](launch/q_one_yolo.launch.py#L11) |
| `depth_topic` | `'/vtol/depth'` | [launch/q_one_yolo.launch.py:12](launch/q_one_yolo.launch.py#L12) |
| `status_timeout_s` | `'5.0'` | [launch/q_one_yolo.launch.py:13](launch/q_one_yolo.launch.py#L13) |
| `marker_timeout_s` | `'2.5'` | [launch/q_one_yolo.launch.py:15](launch/q_one_yolo.launch.py#L15) |
| `confidence_threshold` | `'0.5'` | [launch/q_one_yolo.launch.py:17](launch/q_one_yolo.launch.py#L17) |
| `model_path` | `'/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt'` | [launch/q_one_yolo.launch.py:19](launch/q_one_yolo.launch.py#L19) |

| 패키지/실행 파일 | 노드 이름 | 소스 연결 | parameters 전달값 | 조건 | 근거 |
|---|---|---|---|---|---|
| `drone_control/q_setpoint_mux` | `setpoint_mux` | `drone_control/q_setpoint_mux.py` | `—` | `—` | [launch/q_one_yolo.launch.py:23](launch/q_one_yolo.launch.py#L23) |
| `drone_control/q_supervision` | `mission_manager` | `drone_control/q_supervision.py` | `—` | `—` | [launch/q_one_yolo.launch.py:25](launch/q_one_yolo.launch.py#L25) |
| `drone_control/q_safety` | `safety` | `drone_control/q_safety.py` | `[{'vehicle_status_timeout_s': ParameterValue(LaunchConfiguration('status_timeout_s'), value_type=float), 'land_status_timeout_s': ParameterValue(LaunchConfiguration('status_timeout_s'), value_type=float)}]` | `—` | [launch/q_one_yolo.launch.py:27](launch/q_one_yolo.launch.py#L27) |
| `drone_control/q_one_yolo` | `one_yolo` | `drone_control/q_one_yolo.py` | `[{'vehicle_status_timeout_s': ParameterValue(LaunchConfiguration('status_timeout_s'), value_type=float), 'marker_timeout_s': ParameterValue(LaunchConfiguration('marker_timeout_s'), value_type=float), 'minimum_confidence': ParameterValue(LaunchConfiguration('confidence_threshold'), value_type=float)}]` | `—` | [launch/q_one_yolo.launch.py:32](launch/q_one_yolo.launch.py#L32) |
| `drone_vision/yolo_detector` | `yolo_detector` | `외부 패키지` | `[{'image_topic': LaunchConfiguration('image_topic'), 'model_path': LaunchConfiguration('model_path'), 'confidence_threshold': ParameterValue(LaunchConfiguration('confidence_threshold'), value_type=float), 'target_class_id': 0, 'secondary_target_class_id': -1, 'bbox_topic': '/vision/yolo_bbox'}]` | `—` | [launch/q_one_yolo.launch.py:38](launch/q_one_yolo.launch.py#L38) |
| `drone_vision/target_depth_estimator` | `target_depth_estimator` | `외부 패키지` | `[{'bbox_topic': '/vision/yolo_bbox', 'depth_topic': LaunchConfiguration('depth_topic'), 'output_topic': '/vision/target_camera_xyz', 'horizontal_fov': 1.3962634, 'patch_radius': 3}]` | `—` | [launch/q_one_yolo.launch.py:52](launch/q_one_yolo.launch.py#L52) |
| `drone_vision/target_camera_to_ned` | `target_camera_to_ned` | `외부 패키지` | `[{'camera_point_topic': '/vision/target_camera_xyz', 'output_topic': '/target/ned'}]` | `—` | [launch/q_one_yolo.launch.py:62](launch/q_one_yolo.launch.py#L62) |

`mission_system.launch.py`: `simulation=true`이면 `generator_tracking_sim.yaml`, false이면 `generator_tracking.yaml`을 선택한다. safety에는 항상 `safety.yaml`을 먼저 읽고 `simulation_mode`, `emergency_return_radius_m`을 launch 값으로 덮어쓴다(반경 true=1000 m, false=400 m). `common_env`의 `PYTHONOPTIMIZE=1`은 환경변수이며 ROS/PX4 파라미터가 아니다.

`q_mission_system.launch.py`: `sysid_simulation_clock`은 SYSID의 `use_simulation_clock`·`use_height_rate_for_settle`과 조건부 `/clock` bridge를 제어한다. ROS 내장 `use_sim_time`과 같은 이름의 설정이 아니다. SYSID는 기본 모드를 `SI_1`, auto arm/land를 true, auto versioned topics를 false로 덮어쓴다. ONE YOLO의 timeout도 launch 값을 받는다. launch 표의 `ParameterValue`는 값 타입 지정용 래퍼다.

### YAML 설정값 전체

아래는 launch에서 참조하는 원본 파일 내용이다. 노드 선언 기본값과 launch/YAML 적용값을 혼동하지 않도록 별도로 수록한다. 이 설정들은 ROS 노드 파라미터이며 PX4 펌웨어 파라미터가 아니다.

#### config/safety.yaml

```yaml
safety:
  ros__parameters:
    require_dtc_safety: true
    # Gravity-compensated acceleration vector magnitude, NOT raw IMU |a|.
    max_extra_acceleration_g: 0.3
    abort_extra_acceleration_g: 0.4
    # These are model bounds for necessary-distance screening. Validate actual
    # airframe braking/acceleration; a passing check does not prove feasibility.
    transition_max_deceleration_mps2: 2.0
    transition_max_acceleration_mps2: 2.0
    transition_reaction_s: 0.5
    transition_distance_margin_m: 10.0
    transition_completion_s: 1.0
    # Set a conservative measured tailwind bound for FRONT distance assessment.
    transition_tailwind_bound_mps: 0.0
    emergency_return_speed_mps: 3.0
    emergency_vertical_speed_mps: 0.6
    # Combined XYZ acceleration/jerk budget, not independent per-axis limits.
    emergency_acceleration_mps2: 2.0
    emergency_jerk_mps3: 2.0
    emergency_min_height_m: 5.0
    emergency_max_height_m: 60.0
    emergency_return_radius_m: 400.0
    emergency_mc_timeout_s: 20.0
    emergency_brake_timeout_s: 40.0
    emergency_return_timeout_s: 240.0
```

#### config/generator_tracking.yaml

```yaml
generator_tracking:
  ros__parameters:
    require_dtc_safety: true
    # BLOCKED BEFORE ARM by default. Set true only after PX4 firmware/allocator
    # and SITL have demonstrated motor-based attitude authority in forward flight.
    surfaceless_firmware_confirmed: false
    require_airspeed: true
    # Initial simulation assumptions: CLmax=1.2, rho=1.2041, wing S=0.425.
    # Replace with measured limits before hardware flight.
    min_airspeed_mps: 18.0
    max_airspeed_mps: 25.0
    # Geometry/monitoring value only. Match validated PX4 airspeed tuning.
    cruise_airspeed_mps: 20.0
    # Required verified acceleration/transition distance + completion margin.
    # Simulation budget: 250 m each; distance screening remains enabled.
    transition_corridor_length_m: 250.0
    # BACK corridor extends along the exit ground-track from transition entry.
    # Simulation budget; verify actual ground clearance separately.
    back_transition_corridor_length_m: 400.0
    cruise_altitude_m: 30.0
    approach_altitude_m: 5.0
    max_bank_deg: 15.0
    max_flight_path_angle_deg: 8.0
    max_roll_deg: 45.0
    max_pitch_deg: 35.0
    geofence_radius_m: 400.0
    max_altitude_m: 60.0
    sensor_timeout_s: 0.5
    status_timeout_s: 1.5
    mission_timeout_s: 1.0
    command_retry_s: 1.0
    command_max_attempts: 3
    front_transition_timeout_s: 30.0
    back_transition_timeout_s: 45.0
    preparation_timeout_s: 120.0
    path_timeout_s: 240.0
    stable_time_s: 1.0
    max_mc_entry_speed_mps: 2.0
    mc_command_speed_xy_mps: 1.5
    mc_command_speed_z_mps: 0.6
    fw_lookahead_m: 20.0
    fw_finish_radius_m: 12.0
    max_cross_track_m: 25.0
    transition_cross_track_m: 10.0
    # Relative N/E offsets in metres, anchored at the first valid START pose.
    # Reference altitude is the START pose, which must be on the takeoff site.
    # WP2 -> WP3 -> WP4 -> WP5, each at cruise_altitude_m.
    waypoint_offsets_ne: [
      50.0, 0.0,    # WP2: fixed-wing route entry
      100.0, 40.0,  # WP3
      150.0, 40.0,  # WP4
      100.0, 0.0    # WP5: fixed-wing route exit
    ]
    # WP1: takeoff at cruise altitude; return handoff at approach altitude.
    takeoff_offset_ne: [0.0, 8.0]
    # REP: rescue handoff at approach_altitude_m.
    rescue_offset_ne: [10.0, 30.0]
```

#### config/generator_tracking_sim.yaml

```yaml
generator_tracking:
  ros__parameters:
    require_dtc_safety: true
    # SIMULATION ONLY: paired with the modified PX4 Standard-VTOL SITL airframe.
    # Genuine /safety/ready firmware and propulsion feedback is still required.
    surfaceless_firmware_confirmed: true
    require_airspeed: true
    # Initial simulation assumptions: CLmax=1.2, rho=1.2041, wing S=0.425.
    # Replace with measured limits before hardware flight.
    min_airspeed_mps: 18.0
    max_airspeed_mps: 25.0
    # Geometry/monitoring value only. Match validated PX4 airspeed tuning.
    cruise_airspeed_mps: 20.0
    # Required verified acceleration/transition distance + completion margin.
    # Simulation budget: 250 m each; distance screening remains enabled.
    transition_corridor_length_m: 250.0
    # BACK corridor extends along the exit ground-track from transition entry.
    # Simulation budget; verify actual ground clearance separately.
    back_transition_corridor_length_m: 400.0
    cruise_altitude_m: 30.0
    approach_altitude_m: 5.0
    max_bank_deg: 15.0
    max_flight_path_angle_deg: 8.0
    max_roll_deg: 45.0
    max_pitch_deg: 35.0
    geofence_radius_m: 1000.0
    max_altitude_m: 60.0
    sensor_timeout_s: 0.5
    status_timeout_s: 1.5
    mission_timeout_s: 1.0
    command_retry_s: 1.0
    command_max_attempts: 3
    front_transition_timeout_s: 30.0
    back_transition_timeout_s: 45.0
    preparation_timeout_s: 120.0
    path_timeout_s: 240.0
    stable_time_s: 1.0
    max_mc_entry_speed_mps: 2.0
    mc_command_speed_xy_mps: 1.5
    mc_command_speed_z_mps: 0.6
    fw_lookahead_m: 20.0
    fw_finish_radius_m: 12.0
    max_cross_track_m: 25.0
    transition_cross_track_m: 10.0
    # Relative N/E offsets in metres, anchored at the first valid START pose.
    # Reference altitude is the START pose, which must be on the takeoff site.
    # WP2 -> WP3 -> WP4 -> WP5, each at cruise_altitude_m.
    waypoint_offsets_ne: [
      50.0, 0.0,    # WP2: fixed-wing route entry
      100.0, 40.0,  # WP3
      150.0, 40.0,  # WP4
      100.0, 0.0    # WP5: fixed-wing route exit
    ]
    # WP1: takeoff at cruise altitude; return handoff at approach altitude.
    takeoff_offset_ne: [0.0, 8.0]
    # REP: rescue handoff at approach_altitude_m.
    rescue_offset_ne: [10.0, 30.0]
```

## 3. 파일별 Publish / Subscribe — 드론 전용 (`q*`)

토픽별 연결 요약. 아래 표는 해당 계열 소스 전체에 선언된 연결이며, 한 launch에서 전부 실행된다는 뜻은 아니다. 빈 쪽은 이 계열 밖(PX4·비전·사용자 입력 등) 또는 현재 선언 범위 밖에서 공급/소비된다.

| 토픽 | 메시지 타입 | Publish 파일 | Subscribe 파일 |
|---|---|---|---|
| `/clock` | `Clock` | — | `q_system_identification.py` |
| `/fmu/in/offboard_control_mode` | `OffboardControlMode` | `q_setpoint_mux.py` | — |
| `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` | `q_setpoint_mux.py` | `q_system_identification.py` |
| `/fmu/in/vehicle_command` | `VehicleCommand` | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_safety.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` | — |
| `/fmu/out/airspeed_validated` | `AirspeedValidated` | — | `q_vtol_dashboard.py` |
| `/fmu/out/battery_status` | `BatteryStatus` | — | `q_vtol_dashboard.py` |
| `/fmu/out/sensor_combined` | `SensorCombined` | — | `q_safety.py` |
| `/fmu/out/vehicle_acceleration` | `VehicleAcceleration` | — | `q_vtol_dashboard.py` |
| `/fmu/out/vehicle_angular_velocity` | `VehicleAngularVelocity` | — | `q_system_identification.py` |
| `/fmu/out/vehicle_attitude` | `VehicleAttitude` | — | `q_safety.py`, `q_system_identification.py`, `q_vtol_dashboard.py` |
| `/fmu/out/vehicle_attitude_setpoint` | `VehicleAttitudeSetpoint` | — | `q_system_identification.py` |
| `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` | — | `q_safety.py` |
| `/fmu/out/vehicle_land_detected` | `VehicleLandDetected` | — | `q_safety.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` |
| `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` | — | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_precision_landing_test_input.py`, `q_safety.py`, `q_setpoint_mux.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_vtol_dashboard.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` |
| `/fmu/out/vehicle_status` | `VehicleStatus` | — | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_safety.py`, `q_setpoint_mux.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_vtol_dashboard.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` |
| `/fmu/out/vehicle_thrust_setpoint` | `VehicleThrustSetpoint` | — | `q_system_identification.py` |
| `/fmu/out/vehicle_torque_setpoint` | `VehicleTorqueSetpoint` | — | `q_system_identification.py` |
| `/generator_tracking/status` | `String` | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py` | `q_supervision.py` |
| `/generator_tracking/trajectory_setpoint` | `TrajectorySetpoint` | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_wp1_test.py` | `q_setpoint_mux.py` |
| `/mission/abort` | `String` | `q_one_yolo.py`, `q_safety.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` | `q_supervision.py` |
| `/mission/emergency` | `String` | `q_one_yolo.py`, `q_supervision.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` | `q_one_yolo.py`, `q_safety.py`, `q_supervision.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` |
| `/mission/start` | `String` | — | `q_one_yolo.py`, `q_supervision.py`, `q_two_yolo_test.py` |
| `/mission/state` | `String` | `q_precision_landing_test_input.py`, `q_supervision.py` | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_safety.py`, `q_setpoint_mux.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` |
| `/mission/status` | `String` | `q_supervision.py` | `q_vtol_dashboard.py` |
| `/one_yolo/status` | `String` | `q_one_yolo.py` | `q_supervision.py` |
| `/one_yolo/trajectory_setpoint` | `TrajectorySetpoint` | `q_one_yolo.py` | `q_setpoint_mux.py` |
| `/rosout` | `Log` | — | `q_vtol_dashboard.py` |
| `/safety_monitor/status` | `String` | `q_safety.py` | — |
| `/setpoint_mux/source` | `String` | `q_one_yolo.py`, `q_supervision.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` | `q_setpoint_mux.py` |
| `/setpoint_mux/status` | `String` | `q_setpoint_mux.py` | `q_system_identification.py` |
| `/sysid/command` | `String` | `q_supervision.py` | `q_system_identification.py` |
| `/sysid/event` | `String` | `q_system_identification.py` | `q_supervision.py` |
| `/system_identification/trajectory_setpoint` | `TrajectorySetpoint` | `q_system_identification.py` | `q_setpoint_mux.py` |
| `/target/ned` | `Float32MultiArray` | `q_precision_landing_test_input.py` | `q_one_yolo.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py` |
| `/two_yolo/large_bbox` | `Float32MultiArray` | — | `q_two_yolo_test.py` |
| `/two_yolo/large_target_ned` | `Float32MultiArray` | — | `q_two_yolo_test.py` |
| `/two_yolo_test/status` | `String` | `q_two_yolo_test.py` | `q_supervision.py` |
| `/two_yolo_test/trajectory_setpoint` | `TrajectorySetpoint` | `q_two_yolo_test.py` | `q_setpoint_mux.py` |
| `/vertiport_tracking/status` | `String` | `q_vertiport_tracking.py` | `q_supervision.py` |
| `/vertiport_tracking/trajectory_setpoint` | `TrajectorySetpoint` | `q_vertiport_tracking.py` | `q_setpoint_mux.py` |
| `/vision/yolo_bbox` | `Float32MultiArray` | — | `q_one_yolo.py`, `q_two_yolo_test.py` |
| `/wp1_test/status` | `String` | `q_wp1_test.py` | `q_supervision.py` |
| `/wp2_stop/status` | `String` | `q_wp2_stop.py` | `q_supervision.py` |
| `/wp2_stop/trajectory_setpoint` | `TrajectorySetpoint` | `q_wp2_stop.py` | `q_setpoint_mux.py` |
| `/wp2_test/status` | `String` | `q_wp2_test.py` | `q_supervision.py` |
| `/wp2_test/trajectory_setpoint` | `TrajectorySetpoint` | `q_wp2_test.py` | `q_setpoint_mux.py` |
| `/wp3_test/status` | `String` | `q_wp3_test.py` | `q_supervision.py` |
| `/wp3_test/trajectory_setpoint` | `TrajectorySetpoint` | `q_wp3_test.py` | `q_setpoint_mux.py` |

### q_generator_tracking.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_setpoint_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking.py:164](drone_control/q_generator_tracking.py#L164) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking.py:169](drone_control/q_generator_tracking.py#L169) |
| PUB | `/generator_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_generator_tracking.py:174](drone_control/q_generator_tracking.py#L174) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_position_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking.py:176](drone_control/q_generator_tracking.py#L176) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking.py:182](drone_control/q_generator_tracking.py#L182) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_sub` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_generator_tracking.py:188](drone_control/q_generator_tracking.py#L188) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `cruise_altitude_m` | `5.0` | [drone_control/q_generator_tracking.py:43](drone_control/q_generator_tracking.py#L43) |
| `approach_altitude_m` | `5.0` | [drone_control/q_generator_tracking.py:44](drone_control/q_generator_tracking.py#L44) |
| `path_spacing_m` | `0.3` | [drone_control/q_generator_tracking.py:45](drone_control/q_generator_tracking.py#L45) |
| `corner_radius_m` | `2.0` | [drone_control/q_generator_tracking.py:46](drone_control/q_generator_tracking.py#L46) |
| `max_speed_xy_mps` | `2.0` | [drone_control/q_generator_tracking.py:47](drone_control/q_generator_tracking.py#L47) |
| `max_speed_z_mps` | `1.0` | [drone_control/q_generator_tracking.py:48](drone_control/q_generator_tracking.py#L48) |
| `max_accel_mps2` | `0.5` | [drone_control/q_generator_tracking.py:49](drone_control/q_generator_tracking.py#L49) |
| `max_decel_mps2` | `0.7` | [drone_control/q_generator_tracking.py:50](drone_control/q_generator_tracking.py#L50) |
| `finish_radius_m` | `0.4` | [drone_control/q_generator_tracking.py:51](drone_control/q_generator_tracking.py#L51) |
| `takeoff_xy_tolerance_m` | `0.5` | [drone_control/q_generator_tracking.py:52](drone_control/q_generator_tracking.py#L52) |
| `takeoff_z_tolerance_m` | `0.25` | [drone_control/q_generator_tracking.py:53](drone_control/q_generator_tracking.py#L53) |
| `finish_speed_mps` | `0.15` | [drone_control/q_generator_tracking.py:54](drone_control/q_generator_tracking.py#L54) |
| `max_yaw_rate_deg_s` | `20.0` | [drone_control/q_generator_tracking.py:55](drone_control/q_generator_tracking.py#L55) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_generator_tracking.py:56](drone_control/q_generator_tracking.py#L56) |
| `rep_hover_duration_s` | `10.0` | [drone_control/q_generator_tracking.py:57](drone_control/q_generator_tracking.py#L57) |

### q_generator_tracking_new_half.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_setpoint_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking_new_half.py:178](drone_control/q_generator_tracking_new_half.py#L178) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking_new_half.py:183](drone_control/q_generator_tracking_new_half.py#L183) |
| PUB | `/generator_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_generator_tracking_new_half.py:188](drone_control/q_generator_tracking_new_half.py#L188) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_position_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking_new_half.py:190](drone_control/q_generator_tracking_new_half.py#L190) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_generator_tracking_new_half.py:196](drone_control/q_generator_tracking_new_half.py#L196) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_sub` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_generator_tracking_new_half.py:202](drone_control/q_generator_tracking_new_half.py#L202) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `cruise_altitude_m` | `5.0` | [drone_control/q_generator_tracking_new_half.py:57](drone_control/q_generator_tracking_new_half.py#L57) |
| `approach_altitude_m` | `5.0` | [drone_control/q_generator_tracking_new_half.py:58](drone_control/q_generator_tracking_new_half.py#L58) |
| `path_spacing_m` | `0.3` | [drone_control/q_generator_tracking_new_half.py:59](drone_control/q_generator_tracking_new_half.py#L59) |
| `corner_radius_m` | `2.0` | [drone_control/q_generator_tracking_new_half.py:60](drone_control/q_generator_tracking_new_half.py#L60) |
| `max_speed_xy_mps` | `2.0` | [drone_control/q_generator_tracking_new_half.py:61](drone_control/q_generator_tracking_new_half.py#L61) |
| `max_speed_z_mps` | `1.0` | [drone_control/q_generator_tracking_new_half.py:62](drone_control/q_generator_tracking_new_half.py#L62) |
| `max_accel_mps2` | `0.5` | [drone_control/q_generator_tracking_new_half.py:63](drone_control/q_generator_tracking_new_half.py#L63) |
| `max_decel_mps2` | `0.7` | [drone_control/q_generator_tracking_new_half.py:64](drone_control/q_generator_tracking_new_half.py#L64) |
| `finish_radius_m` | `0.4` | [drone_control/q_generator_tracking_new_half.py:65](drone_control/q_generator_tracking_new_half.py#L65) |
| `takeoff_xy_tolerance_m` | `0.5` | [drone_control/q_generator_tracking_new_half.py:66](drone_control/q_generator_tracking_new_half.py#L66) |
| `takeoff_z_tolerance_m` | `0.25` | [drone_control/q_generator_tracking_new_half.py:67](drone_control/q_generator_tracking_new_half.py#L67) |
| `finish_speed_mps` | `0.35` | [drone_control/q_generator_tracking_new_half.py:68](drone_control/q_generator_tracking_new_half.py#L68) |
| `max_yaw_rate_deg_s` | `20.0` | [drone_control/q_generator_tracking_new_half.py:69](drone_control/q_generator_tracking_new_half.py#L69) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_generator_tracking_new_half.py:70](drone_control/q_generator_tracking_new_half.py#L70) |
| `rep_hover_duration_s` | `10.0` | [drone_control/q_generator_tracking_new_half.py:71](drone_control/q_generator_tracking_new_half.py#L71) |

### q_generator_trakcing_half.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_setpoint_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_generator_trakcing_half.py:177](drone_control/q_generator_trakcing_half.py#L177) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_generator_trakcing_half.py:182](drone_control/q_generator_trakcing_half.py#L182) |
| PUB | `/generator_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_generator_trakcing_half.py:187](drone_control/q_generator_trakcing_half.py#L187) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_position_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_generator_trakcing_half.py:189](drone_control/q_generator_trakcing_half.py#L189) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_generator_trakcing_half.py:195](drone_control/q_generator_trakcing_half.py#L195) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_sub` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_generator_trakcing_half.py:201](drone_control/q_generator_trakcing_half.py#L201) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `cruise_altitude_m` | `5.0` | [drone_control/q_generator_trakcing_half.py:56](drone_control/q_generator_trakcing_half.py#L56) |
| `approach_altitude_m` | `5.0` | [drone_control/q_generator_trakcing_half.py:57](drone_control/q_generator_trakcing_half.py#L57) |
| `path_spacing_m` | `0.3` | [drone_control/q_generator_trakcing_half.py:58](drone_control/q_generator_trakcing_half.py#L58) |
| `corner_radius_m` | `2.0` | [drone_control/q_generator_trakcing_half.py:59](drone_control/q_generator_trakcing_half.py#L59) |
| `max_speed_xy_mps` | `2.0` | [drone_control/q_generator_trakcing_half.py:60](drone_control/q_generator_trakcing_half.py#L60) |
| `max_speed_z_mps` | `1.0` | [drone_control/q_generator_trakcing_half.py:61](drone_control/q_generator_trakcing_half.py#L61) |
| `max_accel_mps2` | `0.5` | [drone_control/q_generator_trakcing_half.py:62](drone_control/q_generator_trakcing_half.py#L62) |
| `max_decel_mps2` | `0.7` | [drone_control/q_generator_trakcing_half.py:63](drone_control/q_generator_trakcing_half.py#L63) |
| `finish_radius_m` | `0.4` | [drone_control/q_generator_trakcing_half.py:64](drone_control/q_generator_trakcing_half.py#L64) |
| `takeoff_xy_tolerance_m` | `0.5` | [drone_control/q_generator_trakcing_half.py:65](drone_control/q_generator_trakcing_half.py#L65) |
| `takeoff_z_tolerance_m` | `0.25` | [drone_control/q_generator_trakcing_half.py:66](drone_control/q_generator_trakcing_half.py#L66) |
| `finish_speed_mps` | `0.15` | [drone_control/q_generator_trakcing_half.py:67](drone_control/q_generator_trakcing_half.py#L67) |
| `max_yaw_rate_deg_s` | `20.0` | [drone_control/q_generator_trakcing_half.py:68](drone_control/q_generator_trakcing_half.py#L68) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_generator_trakcing_half.py:69](drone_control/q_generator_trakcing_half.py#L69) |
| `rep_hover_duration_s` | `10.0` | [drone_control/q_generator_trakcing_half.py:70](drone_control/q_generator_trakcing_half.py#L70) |

### q_one_yolo.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/one_yolo/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_one_yolo.py:152](drone_control/q_one_yolo.py#L152) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_one_yolo.py:154](drone_control/q_one_yolo.py#L154) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:156](drone_control/q_one_yolo.py#L156) |
| PUB | `/one_yolo/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:157](drone_control/q_one_yolo.py#L157) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:158](drone_control/q_one_yolo.py#L158) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:159](drone_control/q_one_yolo.py#L159) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_one_yolo.py:160](drone_control/q_one_yolo.py#L160) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_one_yolo.py:162](drone_control/q_one_yolo.py#L162) |
| SUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:164](drone_control/q_one_yolo.py#L164) |
| SUB | `/vision/yolo_bbox` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.bbox_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:165](drone_control/q_one_yolo.py#L165) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.mission_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:166](drone_control/q_one_yolo.py#L166) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:167](drone_control/q_one_yolo.py#L167) |
| SUB | `/mission/start` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_one_yolo.py:169](drone_control/q_one_yolo.py#L169) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.last_heading_var ← float(getattr(msg, 'heading_var', math.nan))`<br>`self.local_invalid_reason ← ','.join((f'{flag}=false' for flag in ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid') if not bool(getattr(msg, flag, False))))`<br>`self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | callback 내부 처리 또는 보조 함수 참조 |
| `/target/ned` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/vision/yolo_bbox` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/start` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `takeoff_height_m` | `3.0` | [drone_control/q_one_yolo.py:55](drone_control/q_one_yolo.py#L55) |
| `forward_distance_m` | `8.0` | [drone_control/q_one_yolo.py:56](drone_control/q_one_yolo.py#L56) |
| `offboard_prestream_s` | `1.2` | [drone_control/q_one_yolo.py:57](drone_control/q_one_yolo.py#L57) |
| `command_retry_s` | `1.0` | [drone_control/q_one_yolo.py:58](drone_control/q_one_yolo.py#L58) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_one_yolo.py:59](drone_control/q_one_yolo.py#L59) |
| `vehicle_status_timeout_s` | `5.0` | [drone_control/q_one_yolo.py:60](drone_control/q_one_yolo.py#L60) |
| `prepare_timeout_s` | `0.0` | [drone_control/q_one_yolo.py:61](drone_control/q_one_yolo.py#L61) |
| `waypoint_timeout_s` | `120.0` | [drone_control/q_one_yolo.py:62](drone_control/q_one_yolo.py#L62) |
| `acquire_timeout_s` | `15.0` | [drone_control/q_one_yolo.py:63](drone_control/q_one_yolo.py#L63) |
| `waypoint_tolerance_m` | `0.2` | [drone_control/q_one_yolo.py:64](drone_control/q_one_yolo.py#L64) |
| `waypoint_speed_tolerance_mps` | `0.2` | [drone_control/q_one_yolo.py:65](drone_control/q_one_yolo.py#L65) |
| `land_handoff_range_m` | `0.8` | [drone_control/q_one_yolo.py:66](drone_control/q_one_yolo.py#L66) |
| `land_handoff_xy_m` | `0.12` | [drone_control/q_one_yolo.py:67](drone_control/q_one_yolo.py#L67) |
| `target_class_id` | `0` | [drone_control/q_one_yolo.py:68](drone_control/q_one_yolo.py#L68) |
| `minimum_confidence` | `0.5` | [drone_control/q_one_yolo.py:69](drone_control/q_one_yolo.py#L69) |
| `max_heading_stddev_deg` | `30.0` | [drone_control/q_one_yolo.py:70](drone_control/q_one_yolo.py#L70) |
| `marker_timeout_s` | `2.0` | [drone_control/q_one_yolo.py:71](drone_control/q_one_yolo.py#L71) |
| `start_wait_timeout_s` | `0.0` | [drone_control/q_one_yolo.py:72](drone_control/q_one_yolo.py#L72) |
| `ready_stable_s` | `0.0` | [drone_control/q_one_yolo.py:73](drone_control/q_one_yolo.py#L73) |
| `takeoff_speed_mps` | `0.25` | [drone_control/q_one_yolo.py:74](drone_control/q_one_yolo.py#L74) |
| `max_z_accel_mps2` | `0.12` | [drone_control/q_one_yolo.py:74](drone_control/q_one_yolo.py#L74) |
| `hover_duration_s` | `10.0` | [drone_control/q_one_yolo.py:75](drone_control/q_one_yolo.py#L75) |
| `max_speed_xy_mps` | `1.0` | [drone_control/q_one_yolo.py:76](drone_control/q_one_yolo.py#L76) |
| `max_accel_xy_mps2` | `0.4` | [drone_control/q_one_yolo.py:76](drone_control/q_one_yolo.py#L76) |
| `max_decel_xy_mps2` | `0.35` | [drone_control/q_one_yolo.py:77](drone_control/q_one_yolo.py#L77) |
| `takeoff_z_tolerance_m` | `0.2` | [drone_control/q_one_yolo.py:78](drone_control/q_one_yolo.py#L78) |
| `takeoff_max_vz_mps` | `0.2` | [drone_control/q_one_yolo.py:78](drone_control/q_one_yolo.py#L78) |
| `forward_tolerance_m` | `0.3` | [drone_control/q_one_yolo.py:79](drone_control/q_one_yolo.py#L79) |
| `forward_arrival_speed_mps` | `0.15` | [drone_control/q_one_yolo.py:79](drone_control/q_one_yolo.py#L79) |
| `takeoff_timeout_s` | `30.0` | [drone_control/q_one_yolo.py:80](drone_control/q_one_yolo.py#L80) |
| `move_timeout_s` | `60.0` | [drone_control/q_one_yolo.py:80](drone_control/q_one_yolo.py#L80) |

### q_precision_landing_test_input.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_precision_landing_test_input.py:37](drone_control/q_precision_landing_test_input.py#L37) |
| PUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.target_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_precision_landing_test_input.py:38](drone_control/q_precision_landing_test_input.py#L38) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_sub` / `self.local_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_precision_landing_test_input.py:47](drone_control/q_precision_landing_test_input.py#L47) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `x`, `y`, `z` | `self.current_pos ← (float(msg.x), float(msg.y), float(msg.z))`<br>`self.current_heading ← float(msg.heading)` |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `Float32MultiArray` | `data` |
| `String` | `data` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `target_interval_s` | `5.0` | [drone_control/q_precision_landing_test_input.py:19](drone_control/q_precision_landing_test_input.py#L19) |
| `target_radius_m` | `5.0` | [drone_control/q_precision_landing_test_input.py:20](drone_control/q_precision_landing_test_input.py#L20) |
| `publish_mission_state` | `False` | [drone_control/q_precision_landing_test_input.py:21](drone_control/q_precision_landing_test_input.py#L21) |

### q_quadrotor_path_generator.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### q_safety.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_attitude` | `px4_msgs.msg.VehicleAttitude` | PX4 인터페이스 / 로컬 DDS 등록 | `self.attitude_sub` / `self.attitude_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:292](drone_control/q_safety.py#L292) |
| SUB | `/fmu/out/sensor_combined` | `px4_msgs.msg.SensorCombined` | PX4 인터페이스 / 로컬 DDS 등록 | `self.angular_velocity_sub` / `self.angular_velocity_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:299](drone_control/q_safety.py#L299) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:306](drone_control/q_safety.py#L306) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `self.land_detected_sub` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:313](drone_control/q_safety.py#L313) |
| SUB | `/fmu/out/vehicle_command_ack` | `px4_msgs.msg.VehicleCommandAck` | PX4 인터페이스 / 로컬 DDS 등록 | `self.command_ack_sub` / `self.command_ack_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:320](drone_control/q_safety.py#L320) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_position_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:327](drone_control/q_safety.py#L327) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_sub` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_safety.py:338](drone_control/q_safety.py#L338) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_command_sub` / `self.emergency_command_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_safety.py:345](drone_control/q_safety.py#L345) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_safety.py:357](drone_control/q_safety.py#L357) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_safety.py:364](drone_control/q_safety.py#L364) |
| PUB | `/safety_monitor/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_safety.py:371](drone_control/q_safety.py#L371) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_attitude` | `q` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/sensor_combined` | `gyro_rad` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_status` | `arming_state` | `self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |
| `/fmu/out/vehicle_command_ack` | `command`, `result` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_local_position` | `vz`, `z` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `land_status_timeout_s` | `2.0` | [drone_control/q_safety.py:36](drone_control/q_safety.py#L36) |
| `max_tilt_deg` | `40.0` | [drone_control/q_safety.py:46](drone_control/q_safety.py#L46) |
| `max_roll_pitch_rate_deg_s` | `120.0` | [drone_control/q_safety.py:52](drone_control/q_safety.py#L52) |
| `tilt_confirm_s` | `0.4` | [drone_control/q_safety.py:58](drone_control/q_safety.py#L58) |
| `rate_confirm_s` | `0.25` | [drone_control/q_safety.py:64](drone_control/q_safety.py#L64) |
| `arming_grace_s` | `2.0` | [drone_control/q_safety.py:70](drone_control/q_safety.py#L70) |
| `sensor_timeout_s` | `0.5` | [drone_control/q_safety.py:76](drone_control/q_safety.py#L76) |
| `land_retry_s` | `0.5` | [drone_control/q_safety.py:82](drone_control/q_safety.py#L82) |
| `status_period_s` | `1.0` | [drone_control/q_safety.py:88](drone_control/q_safety.py#L88) |
| `emergency_ground_z_ned` | `0.0` | [drone_control/q_safety.py:94](drone_control/q_safety.py#L94) |
| `emergency_disarm_z_error_m` | `0.2` | [drone_control/q_safety.py:100](drone_control/q_safety.py#L100) |
| `emergency_disarm_max_vz_mps` | `0.15` | [drone_control/q_safety.py:106](drone_control/q_safety.py#L106) |
| `emergency_disarm_confirm_s` | `0.25` | [drone_control/q_safety.py:111](drone_control/q_safety.py#L111) |
| `vehicle_status_timeout_s` | `1.5` | [drone_control/q_safety.py:116](drone_control/q_safety.py#L116) |

### q_setpoint_mux.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.source_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_setpoint_mux.py:118](drone_control/q_setpoint_mux.py#L118) |
| SUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.generator_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:119](drone_control/q_setpoint_mux.py#L119) |
| SUB | `/vertiport_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.vertiport_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:125](drone_control/q_setpoint_mux.py#L125) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:131](drone_control/q_setpoint_mux.py#L131) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:137](drone_control/q_setpoint_mux.py#L137) |
| SUB | `/system_identification/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.system_sp_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:144](drone_control/q_setpoint_mux.py#L144) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_setpoint_mux.py:151](drone_control/q_setpoint_mux.py#L151) |
| SUB | `/wp2_stop/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.wp2_stop_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:158](drone_control/q_setpoint_mux.py#L158) |
| SUB | `/wp3_test/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.wp3_test_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:165](drone_control/q_setpoint_mux.py#L165) |
| SUB | `/wp2_test/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.wp2_test_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:171](drone_control/q_setpoint_mux.py#L171) |
| SUB | `/two_yolo_test/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.two_yolo_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:177](drone_control/q_setpoint_mux.py#L177) |
| SUB | `/one_yolo/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `저장하지 않음` / `self.one_yolo_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:183](drone_control/q_setpoint_mux.py#L183) |
| PUB | `/fmu/in/offboard_control_mode` | `px4_msgs.msg.OffboardControlMode` | PX4 인터페이스 / 로컬 DDS 등록 | `self.offboard_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:190](drone_control/q_setpoint_mux.py#L190) |
| PUB | `/fmu/in/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.traj_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_setpoint_mux.py:193](drone_control/q_setpoint_mux.py#L193) |
| PUB | `/setpoint_mux/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_setpoint_mux.py:196](drone_control/q_setpoint_mux.py#L196) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/setpoint_mux/source` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/generator_tracking/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.generator_sp ← msg` |
| `/vertiport_tracking/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.vertiport_sp ← msg` |
| `/fmu/out/vehicle_local_position` | `heading`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `nav_state` | `self.nav_state ← int(msg.nav_state)` |
| `/system_identification/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.system_sp ← msg` |
| `/mission/state` | `data` | `self.mission_state ← msg.data.strip().upper()` |
| `/wp2_stop/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.wp2_stop_sp ← msg` |
| `/wp3_test/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.wp3_test_sp ← msg` |
| `/wp2_test/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.wp2_test_sp ← msg` |
| `/two_yolo_test/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.two_yolo_sp ← msg` |
| `/one_yolo/trajectory_setpoint` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.one_yolo_sp ← msg` |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `OffboardControlMode` | `acceleration`, `attitude`, `body_rate`, `direct_actuator`, `position`, `thrust_and_torque`, `timestamp`, `velocity` |
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `setpoint_timeout_s` | `0.5` | [drone_control/q_setpoint_mux.py:57](drone_control/q_setpoint_mux.py#L57) |
| `source_switch_hold_s` | `0.1` | [drone_control/q_setpoint_mux.py:58](drone_control/q_setpoint_mux.py#L58) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_setpoint_mux.py:59](drone_control/q_setpoint_mux.py#L59) |

### q_supervision.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:94](drone_control/q_supervision.py#L94) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_source_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:95](drone_control/q_supervision.py#L95) |
| PUB | `/mission/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:96](drone_control/q_supervision.py#L96) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:97](drone_control/q_supervision.py#L97) |
| PUB | `/sysid/command` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.sysid_command_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:98](drone_control/q_supervision.py#L98) |
| SUB | `/generator_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.generator_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:104](drone_control/q_supervision.py#L104) |
| SUB | `/vertiport_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.vertiport_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:110](drone_control/q_supervision.py#L110) |
| SUB | `/sysid/event` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.sysid_event_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:117](drone_control/q_supervision.py#L117) |
| SUB | `/wp1_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.wp1_test_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:124](drone_control/q_supervision.py#L124) |
| SUB | `/wp2_stop/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.wp2_stop_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:131](drone_control/q_supervision.py#L131) |
| SUB | `/wp3_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.wp3_test_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:138](drone_control/q_supervision.py#L138) |
| SUB | `/wp2_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.wp2_test_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:145](drone_control/q_supervision.py#L145) |
| SUB | `/two_yolo_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.two_yolo_test_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:151](drone_control/q_supervision.py#L151) |
| SUB | `/mission/start` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.start_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:158](drone_control/q_supervision.py#L158) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:159](drone_control/q_supervision.py#L159) |
| SUB | `/one_yolo/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.one_yolo_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:160](drone_control/q_supervision.py#L160) |
| SUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.abort_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_supervision.py:161](drone_control/q_supervision.py#L161) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/generator_tracking/status` | `data` | `self.generator_status ← msg.data.strip()` |
| `/vertiport_tracking/status` | `data` | `self.vertiport_status ← msg.data.strip()` |
| `/sysid/event` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/wp1_test/status` | `data` | `self.wp1_test_status ← msg.data.strip()` |
| `/wp2_stop/status` | `data` | `self.wp2_stop_status ← msg.data.strip()` |
| `/wp3_test/status` | `data` | `self.wp3_test_status ← msg.data.strip()` |
| `/wp2_test/status` | `data` | `self.wp2_test_status ← msg.data.strip()` |
| `/two_yolo_test/status` | `data` | `self.two_yolo_test_status ← msg.data.strip()` |
| `/mission/start` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/one_yolo/status` | `data` | `self.one_yolo_status ← msg.data.strip()` |
| `/mission/abort` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `status_warning_timeout_s` | `2.0` | [drone_control/q_supervision.py:47](drone_control/q_supervision.py#L47) |
| `status_failsafe_timeout_s` | `10.0` | [drone_control/q_supervision.py:48](drone_control/q_supervision.py#L48) |
| `failsafe_on_status_timeout` | `True` | [drone_control/q_supervision.py:49](drone_control/q_supervision.py#L49) |

### q_system_identification.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/system_identification/trajectory_setpoint (ROS parameter: topic_experiment_setpoint)` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.pub_sp` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:335](drone_control/q_system_identification.py#L335) |
| PUB | `/fmu/in/vehicle_command (ROS parameter: topic_vehicle_command; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.pub_cmd` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:339](drone_control/q_system_identification.py#L339) |
| PUB | `/sysid/event` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.pub_event` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_system_identification.py:345](drone_control/q_system_identification.py#L345) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.pub_mux_source` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_system_identification.py:346](drone_control/q_system_identification.py#L346) |
| SUB | `/sysid/command` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.sub_command` / `self.command_cb` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_system_identification.py:351](drone_control/q_system_identification.py#L351) |
| SUB | `/fmu/out/vehicle_local_position (ROS parameter: topic_vehicle_local_position; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_lpos` / `self.lpos_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:355](drone_control/q_system_identification.py#L355) |
| SUB | `/fmu/out/vehicle_status (ROS parameter: topic_vehicle_status; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_status` / `self.status_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:359](drone_control/q_system_identification.py#L359) |
| SUB | `/fmu/out/vehicle_attitude (ROS parameter: topic_vehicle_attitude; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleAttitude` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_att` / `self.att_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:363](drone_control/q_system_identification.py#L363) |
| SUB | `/fmu/out/vehicle_attitude_setpoint (ROS parameter: topic_vehicle_attitude_setpoint; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleAttitudeSetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_att_sp` / `self.att_sp_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:367](drone_control/q_system_identification.py#L367) |
| SUB | `/fmu/out/vehicle_thrust_setpoint (ROS parameter: topic_vehicle_thrust_setpoint; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleThrustSetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_thr_sp` / `self.thr_sp_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:371](drone_control/q_system_identification.py#L371) |
| SUB | `/fmu/out/vehicle_torque_setpoint (ROS parameter: topic_vehicle_torque_setpoint; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleTorqueSetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_tor_sp` / `self.tor_sp_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:375](drone_control/q_system_identification.py#L375) |
| SUB | `/fmu/out/vehicle_angular_velocity (ROS parameter: topic_vehicle_angular_velocity; 버전 접미사 선택 가능)` | `px4_msgs.msg.VehicleAngularVelocity` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_angvel` / `self.angvel_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:379](drone_control/q_system_identification.py#L379) |
| SUB | `/fmu/in/trajectory_setpoint (ROS parameter: topic_trajectory_setpoint; 버전 접미사 선택 가능)` | `px4_msgs.msg.TrajectorySetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.sub_px4_sp` / `self.px4_sp_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:383](drone_control/q_system_identification.py#L383) |
| SUB | `/setpoint_mux/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.sub_mux_status` / `self.mux_status_cb` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_system_identification.py:386](drone_control/q_system_identification.py#L386) |
| SUB | `/clock (ROS parameter: topic_simulation_clock)` | `rosgraph_msgs.msg.Clock` | ROS/Gazebo 공통 | `self.sub_sim_clock` / `self.sim_clock_cb` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_system_identification.py:389](drone_control/q_system_identification.py#L389) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/sysid/command` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_local_position (ROS parameter: topic_vehicle_local_position; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.lpos ← msg` |
| `/fmu/out/vehicle_status (ROS parameter: topic_vehicle_status; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.status ← msg` |
| `/fmu/out/vehicle_attitude (ROS parameter: topic_vehicle_attitude; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.att ← msg` |
| `/fmu/out/vehicle_attitude_setpoint (ROS parameter: topic_vehicle_attitude_setpoint; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.att_sp ← msg` |
| `/fmu/out/vehicle_thrust_setpoint (ROS parameter: topic_vehicle_thrust_setpoint; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.thr_sp ← msg` |
| `/fmu/out/vehicle_torque_setpoint (ROS parameter: topic_vehicle_torque_setpoint; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.tor_sp ← msg` |
| `/fmu/out/vehicle_angular_velocity (ROS parameter: topic_vehicle_angular_velocity; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.angvel ← msg` |
| `/fmu/in/trajectory_setpoint (ROS parameter: topic_trajectory_setpoint; 버전 접미사 선택 가능)` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.px4_sp ← msg` |
| `/setpoint_mux/status` | `data` | `self.mux_status ← msg.data.strip()` |
| `/clock (ROS parameter: topic_simulation_clock)` | `clock` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `jerk`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `mode` | `'SI_0A'` | [drone_control/q_system_identification.py:146](drone_control/q_system_identification.py#L146) |
| `axes` | `'N,E,D'` | [drone_control/q_system_identification.py:147](drone_control/q_system_identification.py#L147) |
| `repeats` | `3` | [drone_control/q_system_identification.py:148](drone_control/q_system_identification.py#L148) |
| `n_amplitude_mps` | `0.8` | [drone_control/q_system_identification.py:151](drone_control/q_system_identification.py#L151) |
| `e_amplitude_mps` | `0.8` | [drone_control/q_system_identification.py:152](drone_control/q_system_identification.py#L152) |
| `d_amplitude_mps` | `0.35` | [drone_control/q_system_identification.py:153](drone_control/q_system_identification.py#L153) |
| `positive_duration_s` | `1.5` | [drone_control/q_system_identification.py:155](drone_control/q_system_identification.py#L155) |
| `negative_duration_s` | `1.5` | [drone_control/q_system_identification.py:156](drone_control/q_system_identification.py#L156) |
| `zero_duration_s` | `1.0` | [drone_control/q_system_identification.py:157](drone_control/q_system_identification.py#L157) |
| `settle_duration_s` | `5.0` | [drone_control/q_system_identification.py:158](drone_control/q_system_identification.py#L158) |
| `prestream_duration_s` | `2.0` | [drone_control/q_system_identification.py:159](drone_control/q_system_identification.py#L159) |
| `ready_timeout_s` | `30.0` | [drone_control/q_system_identification.py:160](drone_control/q_system_identification.py#L160) |
| `takeoff_timeout_s` | `30.0` | [drone_control/q_system_identification.py:161](drone_control/q_system_identification.py#L161) |
| `settle_timeout_s` | `30.0` | [drone_control/q_system_identification.py:162](drone_control/q_system_identification.py#L162) |
| `recenter_timeout_s` | `30.0` | [drone_control/q_system_identification.py:163](drone_control/q_system_identification.py#L163) |
| `settled_horizontal_speed_mps` | `0.15` | [drone_control/q_system_identification.py:164](drone_control/q_system_identification.py#L164) |
| `settled_vertical_speed_mps` | `0.1` | [drone_control/q_system_identification.py:165](drone_control/q_system_identification.py#L165) |
| `use_height_rate_for_settle` | `False` | [drone_control/q_system_identification.py:166](drone_control/q_system_identification.py#L166) |
| `max_settled_vertical_rate_difference_mps` | `0.35` | [drone_control/q_system_identification.py:167](drone_control/q_system_identification.py#L167) |
| `mux_timeout_s` | `0.5` | [drone_control/q_system_identification.py:168](drone_control/q_system_identification.py#L168) |
| `start_from_hover` | `False` | [drone_control/q_system_identification.py:173](drone_control/q_system_identification.py#L173) |
| `takeoff_height_m` | `3.0` | [drone_control/q_system_identification.py:174](drone_control/q_system_identification.py#L174) |
| `takeoff_speed_mps` | `0.6` | [drone_control/q_system_identification.py:175](drone_control/q_system_identification.py#L175) |
| `takeoff_tolerance_m` | `0.15` | [drone_control/q_system_identification.py:176](drone_control/q_system_identification.py#L176) |
| `takeoff_settle_s` | `1.5` | [drone_control/q_system_identification.py:177](drone_control/q_system_identification.py#L177) |
| `auto_arm_and_offboard` | `False` | [drone_control/q_system_identification.py:181](drone_control/q_system_identification.py#L181) |
| `arm_request_interval_s` | `1.0` | [drone_control/q_system_identification.py:182](drone_control/q_system_identification.py#L182) |
| `hold_kp_xy` | `0.35` | [drone_control/q_system_identification.py:185](drone_control/q_system_identification.py#L185) |
| `hold_kp_z` | `0.45` | [drone_control/q_system_identification.py:186](drone_control/q_system_identification.py#L186) |
| `height_hold_ki` | `0.12` | [drone_control/q_system_identification.py:187](drone_control/q_system_identification.py#L187) |
| `height_hold_integral_limit_mps` | `0.25` | [drone_control/q_system_identification.py:188](drone_control/q_system_identification.py#L188) |
| `height_hold_integral_zone_m` | `0.75` | [drone_control/q_system_identification.py:189](drone_control/q_system_identification.py#L189) |
| `hold_vmax_xy_mps` | `0.5` | [drone_control/q_system_identification.py:190](drone_control/q_system_identification.py#L190) |
| `hold_vmax_z_mps` | `0.35` | [drone_control/q_system_identification.py:191](drone_control/q_system_identification.py#L191) |
| `recenter_kp_xy` | `0.45` | [drone_control/q_system_identification.py:194](drone_control/q_system_identification.py#L194) |
| `recenter_kp_z` | `0.55` | [drone_control/q_system_identification.py:195](drone_control/q_system_identification.py#L195) |
| `recenter_vmax_xy_mps` | `0.7` | [drone_control/q_system_identification.py:196](drone_control/q_system_identification.py#L196) |
| `recenter_vmax_z_mps` | `0.45` | [drone_control/q_system_identification.py:197](drone_control/q_system_identification.py#L197) |
| `recenter_tolerance_xy_m` | `0.25` | [drone_control/q_system_identification.py:198](drone_control/q_system_identification.py#L198) |
| `recenter_tolerance_z_m` | `0.2` | [drone_control/q_system_identification.py:199](drone_control/q_system_identification.py#L199) |
| `recenter_settle_s` | `2.0` | [drone_control/q_system_identification.py:200](drone_control/q_system_identification.py#L200) |
| `max_xy_displacement_m` | `8.0` | [drone_control/q_system_identification.py:203](drone_control/q_system_identification.py#L203) |
| `max_z_error_m` | `2.0` | [drone_control/q_system_identification.py:204](drone_control/q_system_identification.py#L204) |
| `max_horizontal_speed_mps` | `3.0` | [drone_control/q_system_identification.py:205](drone_control/q_system_identification.py#L205) |
| `max_vertical_speed_mps` | `2.0` | [drone_control/q_system_identification.py:206](drone_control/q_system_identification.py#L206) |
| `max_tilt_deg` | `30.0` | [drone_control/q_system_identification.py:207](drone_control/q_system_identification.py#L207) |
| `state_timeout_s` | `1.5` | [drone_control/q_system_identification.py:208](drone_control/q_system_identification.py#L208) |
| `status_timeout_s` | `1.5` | [drone_control/q_system_identification.py:211](drone_control/q_system_identification.py#L211) |
| `use_simulation_clock` | `False` | [drone_control/q_system_identification.py:212](drone_control/q_system_identification.py#L212) |
| `simulation_clock_timeout_s` | `1.5` | [drone_control/q_system_identification.py:213](drone_control/q_system_identification.py#L213) |
| `topic_simulation_clock` | `'/clock'` | [drone_control/q_system_identification.py:214](drone_control/q_system_identification.py#L214) |
| `control_rate_hz` | `50.0` | [drone_control/q_system_identification.py:216](drone_control/q_system_identification.py#L216) |
| `log_rate_hz` | `50.0` | [drone_control/q_system_identification.py:217](drone_control/q_system_identification.py#L217) |
| `auto_land_after_finish` | `False` | [drone_control/q_system_identification.py:218](drone_control/q_system_identification.py#L218) |
| `land_command_interval_s` | `1.0` | [drone_control/q_system_identification.py:219](drone_control/q_system_identification.py#L219) |
| `yaw_setpoint_rad` | `float('nan')` | [drone_control/q_system_identification.py:220](drone_control/q_system_identification.py#L220) |
| `log_directory` | `'/tmp/sysid_logs'` | [drone_control/q_system_identification.py:221](drone_control/q_system_identification.py#L221) |
| `auto_versioned_topics` | `True` | [drone_control/q_system_identification.py:225](drone_control/q_system_identification.py#L225) |
| `topic_experiment_setpoint` | `'/system_identification/trajectory_setpoint'` | [drone_control/q_system_identification.py:228](drone_control/q_system_identification.py#L228) |
| `topic_trajectory_setpoint` | `'/fmu/in/trajectory_setpoint'` | [drone_control/q_system_identification.py:229](drone_control/q_system_identification.py#L229) |
| `topic_vehicle_command` | `'/fmu/in/vehicle_command'` | [drone_control/q_system_identification.py:230](drone_control/q_system_identification.py#L230) |
| `topic_vehicle_local_position` | `'/fmu/out/vehicle_local_position'` | [drone_control/q_system_identification.py:232](drone_control/q_system_identification.py#L232) |
| `topic_vehicle_status` | `'/fmu/out/vehicle_status'` | [drone_control/q_system_identification.py:233](drone_control/q_system_identification.py#L233) |
| `topic_vehicle_attitude` | `'/fmu/out/vehicle_attitude'` | [drone_control/q_system_identification.py:234](drone_control/q_system_identification.py#L234) |
| `topic_vehicle_attitude_setpoint` | `'/fmu/out/vehicle_attitude_setpoint'` | [drone_control/q_system_identification.py:235](drone_control/q_system_identification.py#L235) |
| `topic_vehicle_thrust_setpoint` | `'/fmu/out/vehicle_thrust_setpoint'` | [drone_control/q_system_identification.py:236](drone_control/q_system_identification.py#L236) |
| `topic_vehicle_torque_setpoint` | `'/fmu/out/vehicle_torque_setpoint'` | [drone_control/q_system_identification.py:237](drone_control/q_system_identification.py#L237) |
| `topic_vehicle_angular_velocity` | `'/fmu/out/vehicle_angular_velocity'` | [drone_control/q_system_identification.py:238](drone_control/q_system_identification.py#L238) |

### q_two_yolo_test.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/two_yolo_test/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_two_yolo_test.py:138](drone_control/q_two_yolo_test.py#L138) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_two_yolo_test.py:141](drone_control/q_two_yolo_test.py#L141) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:144](drone_control/q_two_yolo_test.py#L144) |
| PUB | `/two_yolo_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:145](drone_control/q_two_yolo_test.py#L145) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:146](drone_control/q_two_yolo_test.py#L146) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:147](drone_control/q_two_yolo_test.py#L147) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_two_yolo_test.py:149](drone_control/q_two_yolo_test.py#L149) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_two_yolo_test.py:153](drone_control/q_two_yolo_test.py#L153) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.land_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_two_yolo_test.py:156](drone_control/q_two_yolo_test.py#L156) |
| SUB | `/mission/start` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.start_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:160](drone_control/q_two_yolo_test.py#L160) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:161](drone_control/q_two_yolo_test.py#L161) |
| SUB | `/vision/yolo_bbox` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.small_bbox_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:162](drone_control/q_two_yolo_test.py#L162) |
| SUB | `/two_yolo/large_bbox` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.large_bbox_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:165](drone_control/q_two_yolo_test.py#L165) |
| SUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.small_target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:168](drone_control/q_two_yolo_test.py#L168) |
| SUB | `/two_yolo/large_target_ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.large_target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_two_yolo_test.py:171](drone_control/q_two_yolo_test.py#L171) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.landed ← bool(msg.landed)` |
| `/mission/start` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/vision/yolo_bbox` | `data` | `self.small_confidence_value ← float(msg.data[2]) if valid else 0.0` |
| `/two_yolo/large_bbox` | `data` | `self.large_confidence ← float(msg.data[2]) if valid else 0.0` |
| `/target/ned` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | callback 내부 처리 또는 보조 함수 참조 |
| `/two_yolo/large_target_ned` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `takeoff_height_m` | `3.0` | [drone_control/q_two_yolo_test.py:51](drone_control/q_two_yolo_test.py#L51) |
| `forward_distance_m` | `5.0` | [drone_control/q_two_yolo_test.py:52](drone_control/q_two_yolo_test.py#L52) |
| `large_to_overlap_m` | `1.2` | [drone_control/q_two_yolo_test.py:53](drone_control/q_two_yolo_test.py#L53) |
| `force_small_below_m` | `0.8` | [drone_control/q_two_yolo_test.py:54](drone_control/q_two_yolo_test.py#L54) |
| `small_confidence` | `0.6` | [drone_control/q_two_yolo_test.py:55](drone_control/q_two_yolo_test.py#L55) |
| `small_confirm_frames` | `5` | [drone_control/q_two_yolo_test.py:56](drone_control/q_two_yolo_test.py#L56) |
| `detection_timeout_s` | `0.6` | [drone_control/q_two_yolo_test.py:57](drone_control/q_two_yolo_test.py#L57) |
| `acquire_timeout_s` | `15.0` | [drone_control/q_two_yolo_test.py:58](drone_control/q_two_yolo_test.py#L58) |
| `local_position_timeout_s` | `1.0` | [drone_control/q_two_yolo_test.py:59](drone_control/q_two_yolo_test.py#L59) |
| `offboard_prestream_s` | `1.2` | [drone_control/q_two_yolo_test.py:60](drone_control/q_two_yolo_test.py#L60) |
| `command_retry_s` | `1.0` | [drone_control/q_two_yolo_test.py:61](drone_control/q_two_yolo_test.py#L61) |
| `waypoint_tolerance_m` | `0.2` | [drone_control/q_two_yolo_test.py:62](drone_control/q_two_yolo_test.py#L62) |
| `waypoint_speed_tolerance_mps` | `0.2` | [drone_control/q_two_yolo_test.py:63](drone_control/q_two_yolo_test.py#L63) |
| `xy_gain` | `0.65` | [drone_control/q_two_yolo_test.py:64](drone_control/q_two_yolo_test.py#L64) |
| `max_xy_speed_mps` | `0.55` | [drone_control/q_two_yolo_test.py:65](drone_control/q_two_yolo_test.py#L65) |
| `descent_speed_mps` | `0.18` | [drone_control/q_two_yolo_test.py:66](drone_control/q_two_yolo_test.py#L66) |
| `descent_xy_gate_m` | `0.35` | [drone_control/q_two_yolo_test.py:67](drone_control/q_two_yolo_test.py#L67) |
| `land_handoff_range_m` | `0.25` | [drone_control/q_two_yolo_test.py:68](drone_control/q_two_yolo_test.py#L68) |
| `land_handoff_xy_m` | `0.12` | [drone_control/q_two_yolo_test.py:69](drone_control/q_two_yolo_test.py#L69) |

### q_vertiport_tracking.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_vertiport_tracking.py:462](drone_control/q_vertiport_tracking.py#L462) |
| SUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.target_sub` / `self.target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_vertiport_tracking.py:468](drone_control/q_vertiport_tracking.py#L468) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_sub` / `self.mission_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_vertiport_tracking.py:474](drone_control/q_vertiport_tracking.py#L474) |
| PUB | `/vertiport_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.traj_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_vertiport_tracking.py:481](drone_control/q_vertiport_tracking.py#L481) |
| PUB | `/vertiport_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_vertiport_tracking.py:486](drone_control/q_vertiport_tracking.py#L486) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_vertiport_tracking.py:491](drone_control/q_vertiport_tracking.py#L491) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_vertiport_tracking.py:514](drone_control/q_vertiport_tracking.py#L514) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `self.land_detected_sub` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_vertiport_tracking.py:521](drone_control/q_vertiport_tracking.py#L521) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_vertiport_tracking.py:528](drone_control/q_vertiport_tracking.py#L528) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/target/ned` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_status` | `arming_state` | `self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `wp1_landing_x` | `0.0` | [drone_control/q_vertiport_tracking.py:357](drone_control/q_vertiport_tracking.py#L357) |
| `wp1_landing_y` | `0.0` | [drone_control/q_vertiport_tracking.py:361](drone_control/q_vertiport_tracking.py#L361) |
| `wp1_landing_z` | `0.0` | [drone_control/q_vertiport_tracking.py:365](drone_control/q_vertiport_tracking.py#L365) |

### q_vtol_dashboard.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.cb_local_position` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=10` | [drone_control/q_vtol_dashboard.py:214](drone_control/q_vtol_dashboard.py#L214) |
| SUB | `/fmu/out/vehicle_attitude` | `px4_msgs.msg.VehicleAttitude` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.cb_attitude` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=10` | [drone_control/q_vtol_dashboard.py:216](drone_control/q_vtol_dashboard.py#L216) |
| SUB | `/fmu/out/vehicle_acceleration` | `px4_msgs.msg.VehicleAcceleration` | PX4 인터페이스 / 현재 DDS 활성 항목 없음 | `저장하지 않음` / `self.cb_accel` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=10` | [drone_control/q_vtol_dashboard.py:218](drone_control/q_vtol_dashboard.py#L218) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.cb_status` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=10` | [drone_control/q_vtol_dashboard.py:220](drone_control/q_vtol_dashboard.py#L220) |
| SUB | `/fmu/out/airspeed_validated` | `px4_msgs.msg.AirspeedValidated` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.cb_airspeed` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=10` | [drone_control/q_vtol_dashboard.py:222](drone_control/q_vtol_dashboard.py#L222) |
| SUB | `/fmu/out/battery_status` | `px4_msgs.msg.BatteryStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.cb_battery` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=10` | [drone_control/q_vtol_dashboard.py:224](drone_control/q_vtol_dashboard.py#L224) |
| SUB | `/mission/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.cb_mission_state` | `depth=10` | [drone_control/q_vtol_dashboard.py:229](drone_control/q_vtol_dashboard.py#L229) |
| SUB | `/rosout` | `rcl_interfaces.msg.Log` | ROS/Gazebo 공통 | `저장하지 않음` / `self.cb_rosout` | `depth=100 (rclpy 기본 정책)` | [drone_control/q_vtol_dashboard.py:232](drone_control/q_vtol_dashboard.py#L232) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.data.n ← safe_float(msg.x, self.data.n)`<br>`self.data.e ← safe_float(msg.y, self.data.e)`<br>`self.data.d ← safe_float(msg.z, self.data.d)`<br>`self.data.vn ← safe_float(msg.vx, self.data.vn)`<br>`self.data.ve ← safe_float(msg.vy, self.data.ve)`<br>`self.data.vd ← safe_float(msg.vz, self.data.vd)` |
| `/fmu/out/vehicle_attitude` | `q` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_acceleration` | `xyz` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_status` | `failsafe`, `in_transition_mode`, `in_transition_to_fw`, `nav_state`, `vehicle_type` | `self.data.vehicle_type ← int(msg.vehicle_type)`<br>`self.data.transition_active ← bool(msg.in_transition_mode)`<br>`self.data.transition_to_fw ← bool(msg.in_transition_to_fw)`<br>`self.data.failsafe ← bool(msg.failsafe)`<br>`self.data.nav_state ← int(msg.nav_state)`<br>`self.data.transition_pct ← 100.0 if msg.vehicle_type == fw_const else 0.0` |
| `/fmu/out/airspeed_validated` | `calibrated_airspeed_m_s`, `true_airspeed_m_s` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/battery_status` | `current_a`, `remaining`, `voltage_v` | `self.data.batt_v ← safe_float(msg.voltage_v)`<br>`self.data.batt_a ← safe_float(msg.current_a)` |
| `/mission/status` | `data` | `self.data.mission_state ← msg.data` |
| `/rosout` | `level`, `msg`, `name` | callback 내부 처리 또는 보조 함수 참조 |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### q_wp1_test.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp1_test.py:246](drone_control/q_wp1_test.py#L246) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp1_test.py:251](drone_control/q_wp1_test.py#L251) |
| PUB | `/wp1_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp1_test.py:256](drone_control/q_wp1_test.py#L256) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_source_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp1_test.py:261](drone_control/q_wp1_test.py#L261) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp1_test.py:266](drone_control/q_wp1_test.py#L266) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp1_test.py:271](drone_control/q_wp1_test.py#L271) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp1_test.py:277](drone_control/q_wp1_test.py#L277) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp1_test.py:283](drone_control/q_wp1_test.py#L283) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp1_test.py:289](drone_control/q_wp1_test.py#L289) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp1_test.py:295](drone_control/q_wp1_test.py#L295) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_command_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp1_test.py:301](drone_control/q_wp1_test.py#L301) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `takeoff_altitude_m` | `3.0` | [drone_control/q_wp1_test.py:54](drone_control/q_wp1_test.py#L54) |
| `hover_duration_s` | `10.0` | [drone_control/q_wp1_test.py:55](drone_control/q_wp1_test.py#L55) |
| `ground_z_ned` | `0.0` | [drone_control/q_wp1_test.py:56](drone_control/q_wp1_test.py#L56) |
| `takeoff_speed_mps` | `0.3` | [drone_control/q_wp1_test.py:58](drone_control/q_wp1_test.py#L58) |
| `takeoff_speed_min_mps` | `0.08` | [drone_control/q_wp1_test.py:59](drone_control/q_wp1_test.py#L59) |
| `takeoff_slow_zone_m` | `1.0` | [drone_control/q_wp1_test.py:60](drone_control/q_wp1_test.py#L60) |
| `descent_speed_max_mps` | `0.2` | [drone_control/q_wp1_test.py:61](drone_control/q_wp1_test.py#L61) |
| `descent_speed_min_mps` | `0.05` | [drone_control/q_wp1_test.py:62](drone_control/q_wp1_test.py#L62) |
| `descent_slow_zone_m` | `2.0` | [drone_control/q_wp1_test.py:63](drone_control/q_wp1_test.py#L63) |
| `max_z_accel_mps2` | `0.12` | [drone_control/q_wp1_test.py:64](drone_control/q_wp1_test.py#L64) |
| `takeoff_z_tolerance_m` | `0.2` | [drone_control/q_wp1_test.py:66](drone_control/q_wp1_test.py#L66) |
| `takeoff_max_vz_mps` | `0.2` | [drone_control/q_wp1_test.py:67](drone_control/q_wp1_test.py#L67) |
| `disarm_z_error_m` | `0.2` | [drone_control/q_wp1_test.py:69](drone_control/q_wp1_test.py#L69) |
| `disarm_max_vz_mps` | `0.15` | [drone_control/q_wp1_test.py:70](drone_control/q_wp1_test.py#L70) |
| `disarm_max_xy_error_m` | `0.5` | [drone_control/q_wp1_test.py:71](drone_control/q_wp1_test.py#L71) |
| `touchdown_commit_height_m` | `0.5` | [drone_control/q_wp1_test.py:75](drone_control/q_wp1_test.py#L75) |
| `touchdown_descent_speed_mps` | `0.15` | [drone_control/q_wp1_test.py:76](drone_control/q_wp1_test.py#L76) |
| `land_status_timeout_s` | `2.0` | [drone_control/q_wp1_test.py:77](drone_control/q_wp1_test.py#L77) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_wp1_test.py:79](drone_control/q_wp1_test.py#L79) |
| `offboard_prestream_s` | `1.0` | [drone_control/q_wp1_test.py:80](drone_control/q_wp1_test.py#L80) |
| `command_retry_s` | `1.0` | [drone_control/q_wp1_test.py:81](drone_control/q_wp1_test.py#L81) |
| `disarm_retry_s` | `0.5` | [drone_control/q_wp1_test.py:82](drone_control/q_wp1_test.py#L82) |
| `land_retry_s` | `0.5` | [drone_control/q_wp1_test.py:83](drone_control/q_wp1_test.py#L83) |

### q_wp2_stop.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/wp2_stop/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_stop.py:260](drone_control/q_wp2_stop.py#L260) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_stop.py:265](drone_control/q_wp2_stop.py#L265) |
| PUB | `/wp2_stop/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_stop.py:270](drone_control/q_wp2_stop.py#L270) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_source_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_stop.py:275](drone_control/q_wp2_stop.py#L275) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_stop.py:280](drone_control/q_wp2_stop.py#L280) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_stop.py:281](drone_control/q_wp2_stop.py#L281) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_stop.py:287](drone_control/q_wp2_stop.py#L287) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_stop.py:293](drone_control/q_wp2_stop.py#L293) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_stop.py:299](drone_control/q_wp2_stop.py#L299) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_stop.py:305](drone_control/q_wp2_stop.py#L305) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_command_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_stop.py:311](drone_control/q_wp2_stop.py#L311) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `flight_altitude_m` | `3.0` | [drone_control/q_wp2_stop.py:67](drone_control/q_wp2_stop.py#L67) |
| `wp2_north_m` | `5.0` | [drone_control/q_wp2_stop.py:68](drone_control/q_wp2_stop.py#L68) |
| `wp2_east_m` | `10.0` | [drone_control/q_wp2_stop.py:69](drone_control/q_wp2_stop.py#L69) |
| `wp3_north_m` | `18.0` | [drone_control/q_wp2_stop.py:70](drone_control/q_wp2_stop.py#L70) |
| `wp3_east_m` | `8.0` | [drone_control/q_wp2_stop.py:71](drone_control/q_wp2_stop.py#L71) |
| `hover_duration_s` | `10.0` | [drone_control/q_wp2_stop.py:72](drone_control/q_wp2_stop.py#L72) |
| `waypoint_settle_time_s` | `1.5` | [drone_control/q_wp2_stop.py:73](drone_control/q_wp2_stop.py#L73) |
| `path_spacing_m` | `0.25` | [drone_control/q_wp2_stop.py:76](drone_control/q_wp2_stop.py#L76) |
| `max_speed_xy_mps` | `1.0` | [drone_control/q_wp2_stop.py:77](drone_control/q_wp2_stop.py#L77) |
| `max_accel_mps2` | `0.4` | [drone_control/q_wp2_stop.py:78](drone_control/q_wp2_stop.py#L78) |
| `max_decel_mps2` | `0.35` | [drone_control/q_wp2_stop.py:79](drone_control/q_wp2_stop.py#L79) |
| `max_target_lead_m` | `1.2` | [drone_control/q_wp2_stop.py:80](drone_control/q_wp2_stop.py#L80) |
| `max_cross_track_error_m` | `1.0` | [drone_control/q_wp2_stop.py:81](drone_control/q_wp2_stop.py#L81) |
| `path_error_abort_m` | `2.0` | [drone_control/q_wp2_stop.py:82](drone_control/q_wp2_stop.py#L82) |
| `finish_radius_m` | `0.45` | [drone_control/q_wp2_stop.py:83](drone_control/q_wp2_stop.py#L83) |
| `finish_speed_mps` | `0.3` | [drone_control/q_wp2_stop.py:84](drone_control/q_wp2_stop.py#L84) |
| `velocity_feedforward_scale` | `0.25` | [drone_control/q_wp2_stop.py:85](drone_control/q_wp2_stop.py#L85) |
| `waypoint_settle_speed_mps` | `0.15` | [drone_control/q_wp2_stop.py:87](drone_control/q_wp2_stop.py#L87) |
| `yaw_tolerance_deg` | `5.0` | [drone_control/q_wp2_stop.py:93](drone_control/q_wp2_stop.py#L93) |
| `yaw_align_min_time_s` | `1.0` | [drone_control/q_wp2_stop.py:94](drone_control/q_wp2_stop.py#L94) |
| `max_yaw_rate_deg_s` | `20.0` | [drone_control/q_wp2_stop.py:95](drone_control/q_wp2_stop.py#L95) |
| `takeoff_speed_mps` | `0.3` | [drone_control/q_wp2_stop.py:98](drone_control/q_wp2_stop.py#L98) |
| `takeoff_z_tolerance_m` | `0.15` | [drone_control/q_wp2_stop.py:99](drone_control/q_wp2_stop.py#L99) |
| `takeoff_max_vz_mps` | `0.15` | [drone_control/q_wp2_stop.py:100](drone_control/q_wp2_stop.py#L100) |
| `descent_speed_max_mps` | `0.2` | [drone_control/q_wp2_stop.py:101](drone_control/q_wp2_stop.py#L101) |
| `descent_speed_min_mps` | `0.05` | [drone_control/q_wp2_stop.py:102](drone_control/q_wp2_stop.py#L102) |
| `descent_slow_zone_m` | `2.0` | [drone_control/q_wp2_stop.py:103](drone_control/q_wp2_stop.py#L103) |
| `max_z_accel_mps2` | `0.12` | [drone_control/q_wp2_stop.py:104](drone_control/q_wp2_stop.py#L104) |
| `disarm_z_error_m` | `0.2` | [drone_control/q_wp2_stop.py:107](drone_control/q_wp2_stop.py#L107) |
| `disarm_max_vz_mps` | `0.15` | [drone_control/q_wp2_stop.py:108](drone_control/q_wp2_stop.py#L108) |
| `disarm_max_xy_error_m` | `0.4` | [drone_control/q_wp2_stop.py:109](drone_control/q_wp2_stop.py#L109) |
| `touchdown_commit_height_m` | `0.5` | [drone_control/q_wp2_stop.py:111](drone_control/q_wp2_stop.py#L111) |
| `touchdown_descent_speed_mps` | `0.15` | [drone_control/q_wp2_stop.py:112](drone_control/q_wp2_stop.py#L112) |
| `land_status_timeout_s` | `2.0` | [drone_control/q_wp2_stop.py:113](drone_control/q_wp2_stop.py#L113) |
| `local_position_timeout_s` | `1.5` | [drone_control/q_wp2_stop.py:116](drone_control/q_wp2_stop.py#L116) |
| `offboard_prestream_s` | `1.2` | [drone_control/q_wp2_stop.py:117](drone_control/q_wp2_stop.py#L117) |
| `command_retry_s` | `1.0` | [drone_control/q_wp2_stop.py:118](drone_control/q_wp2_stop.py#L118) |
| `disarm_retry_s` | `0.5` | [drone_control/q_wp2_stop.py:119](drone_control/q_wp2_stop.py#L119) |
| `land_retry_s` | `0.5` | [drone_control/q_wp2_stop.py:120](drone_control/q_wp2_stop.py#L120) |
| `takeoff_timeout_s` | `60.0` | [drone_control/q_wp2_stop.py:121](drone_control/q_wp2_stop.py#L121) |
| `yaw_align_timeout_s` | `20.0` | [drone_control/q_wp2_stop.py:122](drone_control/q_wp2_stop.py#L122) |
| `path_timeout_s` | `90.0` | [drone_control/q_wp2_stop.py:123](drone_control/q_wp2_stop.py#L123) |
| `descent_timeout_s` | `60.0` | [drone_control/q_wp2_stop.py:124](drone_control/q_wp2_stop.py#L124) |

### q_wp2_test.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/wp2_test/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_test.py:364](drone_control/q_wp2_test.py#L364) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_test.py:369](drone_control/q_wp2_test.py#L369) |
| PUB | `/wp2_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_test.py:374](drone_control/q_wp2_test.py#L374) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_source_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_test.py:379](drone_control/q_wp2_test.py#L379) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_test.py:384](drone_control/q_wp2_test.py#L384) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_test.py:389](drone_control/q_wp2_test.py#L389) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_test.py:395](drone_control/q_wp2_test.py#L395) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_test.py:401](drone_control/q_wp2_test.py#L401) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp2_test.py:407](drone_control/q_wp2_test.py#L407) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_test.py:413](drone_control/q_wp2_test.py#L413) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_command_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp2_test.py:419](drone_control/q_wp2_test.py#L419) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `takeoff_altitude_m` | `3.0` | [drone_control/q_wp2_test.py:56](drone_control/q_wp2_test.py#L56) |
| `hover_duration_s` | `10.0` | [drone_control/q_wp2_test.py:57](drone_control/q_wp2_test.py#L57) |
| `ground_z_ned` | `0.0` | [drone_control/q_wp2_test.py:58](drone_control/q_wp2_test.py#L58) |
| `max_yaw_rate_deg_s` | `8.0` | [drone_control/q_wp2_test.py:59](drone_control/q_wp2_test.py#L59) |
| `wp2_x_m` | `5.0` | [drone_control/q_wp2_test.py:61](drone_control/q_wp2_test.py#L61) |
| `wp2_y_m` | `10.0` | [drone_control/q_wp2_test.py:62](drone_control/q_wp2_test.py#L62) |
| `wp2_tolerance_m` | `0.3` | [drone_control/q_wp2_test.py:63](drone_control/q_wp2_test.py#L63) |
| `wp2_arrival_speed_mps` | `0.15` | [drone_control/q_wp2_test.py:64](drone_control/q_wp2_test.py#L64) |
| `max_speed_xy_mps` | `1.0` | [drone_control/q_wp2_test.py:68](drone_control/q_wp2_test.py#L68) |
| `max_accel_xy_mps2` | `0.4` | [drone_control/q_wp2_test.py:69](drone_control/q_wp2_test.py#L69) |
| `max_decel_xy_mps2` | `0.35` | [drone_control/q_wp2_test.py:70](drone_control/q_wp2_test.py#L70) |
| `wp2_yaw_tolerance_deg` | `5.0` | [drone_control/q_wp2_test.py:72](drone_control/q_wp2_test.py#L72) |
| `takeoff_speed_mps` | `0.25` | [drone_control/q_wp2_test.py:76](drone_control/q_wp2_test.py#L76) |
| `descent_speed_max_mps` | `0.2` | [drone_control/q_wp2_test.py:77](drone_control/q_wp2_test.py#L77) |
| `descent_speed_min_mps` | `0.05` | [drone_control/q_wp2_test.py:78](drone_control/q_wp2_test.py#L78) |
| `descent_slow_zone_m` | `2.0` | [drone_control/q_wp2_test.py:79](drone_control/q_wp2_test.py#L79) |
| `max_z_accel_mps2` | `0.12` | [drone_control/q_wp2_test.py:80](drone_control/q_wp2_test.py#L80) |
| `takeoff_z_tolerance_m` | `0.2` | [drone_control/q_wp2_test.py:82](drone_control/q_wp2_test.py#L82) |
| `takeoff_max_vz_mps` | `0.2` | [drone_control/q_wp2_test.py:83](drone_control/q_wp2_test.py#L83) |
| `disarm_z_error_m` | `0.2` | [drone_control/q_wp2_test.py:85](drone_control/q_wp2_test.py#L85) |
| `disarm_max_vz_mps` | `0.15` | [drone_control/q_wp2_test.py:86](drone_control/q_wp2_test.py#L86) |
| `disarm_max_xy_error_m` | `0.5` | [drone_control/q_wp2_test.py:87](drone_control/q_wp2_test.py#L87) |
| `disarm_confirm_s` | `0.25` | [drone_control/q_wp2_test.py:88](drone_control/q_wp2_test.py#L88) |
| `touchdown_commit_height_m` | `0.5` | [drone_control/q_wp2_test.py:90](drone_control/q_wp2_test.py#L90) |
| `touchdown_descent_speed_mps` | `0.15` | [drone_control/q_wp2_test.py:91](drone_control/q_wp2_test.py#L91) |
| `land_status_timeout_s` | `2.0` | [drone_control/q_wp2_test.py:92](drone_control/q_wp2_test.py#L92) |
| `local_position_timeout_s` | `0.5` | [drone_control/q_wp2_test.py:94](drone_control/q_wp2_test.py#L94) |
| `offboard_prestream_s` | `1.0` | [drone_control/q_wp2_test.py:95](drone_control/q_wp2_test.py#L95) |
| `command_retry_s` | `1.0` | [drone_control/q_wp2_test.py:96](drone_control/q_wp2_test.py#L96) |
| `disarm_retry_s` | `0.5` | [drone_control/q_wp2_test.py:97](drone_control/q_wp2_test.py#L97) |
| `land_retry_s` | `0.5` | [drone_control/q_wp2_test.py:98](drone_control/q_wp2_test.py#L98) |
| `takeoff_timeout_s` | `30.0` | [drone_control/q_wp2_test.py:100](drone_control/q_wp2_test.py#L100) |
| `yaw_timeout_s` | `15.0` | [drone_control/q_wp2_test.py:105](drone_control/q_wp2_test.py#L105) |
| `move_timeout_s` | `60.0` | [drone_control/q_wp2_test.py:110](drone_control/q_wp2_test.py#L110) |
| `descent_timeout_s` | `60.0` | [drone_control/q_wp2_test.py:115](drone_control/q_wp2_test.py#L115) |

### q_wp3_test.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/wp3_test/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp3_test.py:256](drone_control/q_wp3_test.py#L256) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/q_wp3_test.py:261](drone_control/q_wp3_test.py#L261) |
| PUB | `/wp3_test/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp3_test.py:266](drone_control/q_wp3_test.py#L266) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_source_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp3_test.py:271](drone_control/q_wp3_test.py#L271) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp3_test.py:276](drone_control/q_wp3_test.py#L276) |
| PUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp3_test.py:277](drone_control/q_wp3_test.py#L277) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp3_test.py:283](drone_control/q_wp3_test.py#L283) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp3_test.py:289](drone_control/q_wp3_test.py#L289) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `저장하지 않음` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/q_wp3_test.py:295](drone_control/q_wp3_test.py#L295) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp3_test.py:301](drone_control/q_wp3_test.py#L301) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `저장하지 않음` / `self.emergency_command_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/q_wp3_test.py:307](drone_control/q_wp3_test.py#L307) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_yaw ← float(msg.heading)` |
| `/fmu/out/vehicle_status` | `arming_state`, `nav_state` | `self.nav_state ← int(msg.nav_state)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `flight_altitude_m` | `3.0` | [drone_control/q_wp3_test.py:63](drone_control/q_wp3_test.py#L63) |
| `wp2_north_m` | `5.0` | [drone_control/q_wp3_test.py:64](drone_control/q_wp3_test.py#L64) |
| `wp2_east_m` | `10.0` | [drone_control/q_wp3_test.py:65](drone_control/q_wp3_test.py#L65) |
| `wp3_north_m` | `18.0` | [drone_control/q_wp3_test.py:66](drone_control/q_wp3_test.py#L66) |
| `wp3_east_m` | `8.0` | [drone_control/q_wp3_test.py:67](drone_control/q_wp3_test.py#L67) |
| `hover_duration_s` | `10.0` | [drone_control/q_wp3_test.py:68](drone_control/q_wp3_test.py#L68) |
| `wp3_settle_time_s` | `1.5` | [drone_control/q_wp3_test.py:69](drone_control/q_wp3_test.py#L69) |
| `path_spacing_m` | `0.2` | [drone_control/q_wp3_test.py:72](drone_control/q_wp3_test.py#L72) |
| `corner_radius_m` | `2.0` | [drone_control/q_wp3_test.py:73](drone_control/q_wp3_test.py#L73) |
| `max_speed_xy_mps` | `0.9` | [drone_control/q_wp3_test.py:74](drone_control/q_wp3_test.py#L74) |
| `max_corner_speed_mps` | `0.55` | [drone_control/q_wp3_test.py:75](drone_control/q_wp3_test.py#L75) |
| `max_accel_mps2` | `0.22` | [drone_control/q_wp3_test.py:76](drone_control/q_wp3_test.py#L76) |
| `max_decel_mps2` | `0.32` | [drone_control/q_wp3_test.py:77](drone_control/q_wp3_test.py#L77) |
| `max_lateral_accel_mps2` | `0.2` | [drone_control/q_wp3_test.py:78](drone_control/q_wp3_test.py#L78) |
| `max_target_lead_m` | `1.0` | [drone_control/q_wp3_test.py:79](drone_control/q_wp3_test.py#L79) |
| `max_cross_track_error_m` | `1.0` | [drone_control/q_wp3_test.py:80](drone_control/q_wp3_test.py#L80) |
| `path_error_abort_m` | `2.0` | [drone_control/q_wp3_test.py:81](drone_control/q_wp3_test.py#L81) |
| `turn_preview_m` | `3.0` | [drone_control/q_wp3_test.py:82](drone_control/q_wp3_test.py#L82) |
| `turn_slowdown_gain` | `0.75` | [drone_control/q_wp3_test.py:83](drone_control/q_wp3_test.py#L83) |
| `finish_radius_m` | `0.3` | [drone_control/q_wp3_test.py:84](drone_control/q_wp3_test.py#L84) |
| `finish_speed_mps` | `0.15` | [drone_control/q_wp3_test.py:85](drone_control/q_wp3_test.py#L85) |
| `velocity_feedforward_scale` | `0.2` | [drone_control/q_wp3_test.py:86](drone_control/q_wp3_test.py#L86) |
| `yaw_tolerance_deg` | `7.0` | [drone_control/q_wp3_test.py:89](drone_control/q_wp3_test.py#L89) |
| `yaw_align_min_time_s` | `1.0` | [drone_control/q_wp3_test.py:90](drone_control/q_wp3_test.py#L90) |
| `max_yaw_rate_deg_s` | `12.0` | [drone_control/q_wp3_test.py:91](drone_control/q_wp3_test.py#L91) |
| `takeoff_speed_mps` | `0.3` | [drone_control/q_wp3_test.py:94](drone_control/q_wp3_test.py#L94) |
| `takeoff_z_tolerance_m` | `0.15` | [drone_control/q_wp3_test.py:95](drone_control/q_wp3_test.py#L95) |
| `takeoff_max_vz_mps` | `0.15` | [drone_control/q_wp3_test.py:96](drone_control/q_wp3_test.py#L96) |
| `descent_speed_max_mps` | `0.2` | [drone_control/q_wp3_test.py:97](drone_control/q_wp3_test.py#L97) |
| `descent_speed_min_mps` | `0.04` | [drone_control/q_wp3_test.py:98](drone_control/q_wp3_test.py#L98) |
| `descent_slow_zone_m` | `2.0` | [drone_control/q_wp3_test.py:99](drone_control/q_wp3_test.py#L99) |
| `max_z_accel_mps2` | `0.12` | [drone_control/q_wp3_test.py:100](drone_control/q_wp3_test.py#L100) |
| `disarm_z_error_m` | `0.2` | [drone_control/q_wp3_test.py:103](drone_control/q_wp3_test.py#L103) |
| `disarm_max_vz_mps` | `0.15` | [drone_control/q_wp3_test.py:104](drone_control/q_wp3_test.py#L104) |
| `disarm_max_xy_error_m` | `0.4` | [drone_control/q_wp3_test.py:105](drone_control/q_wp3_test.py#L105) |
| `touchdown_commit_height_m` | `0.5` | [drone_control/q_wp3_test.py:107](drone_control/q_wp3_test.py#L107) |
| `touchdown_descent_speed_mps` | `0.15` | [drone_control/q_wp3_test.py:108](drone_control/q_wp3_test.py#L108) |
| `land_status_timeout_s` | `2.0` | [drone_control/q_wp3_test.py:109](drone_control/q_wp3_test.py#L109) |
| `local_position_timeout_s` | `1.5` | [drone_control/q_wp3_test.py:112](drone_control/q_wp3_test.py#L112) |
| `offboard_prestream_s` | `1.2` | [drone_control/q_wp3_test.py:113](drone_control/q_wp3_test.py#L113) |
| `command_retry_s` | `1.0` | [drone_control/q_wp3_test.py:114](drone_control/q_wp3_test.py#L114) |
| `disarm_retry_s` | `0.5` | [drone_control/q_wp3_test.py:115](drone_control/q_wp3_test.py#L115) |
| `land_retry_s` | `0.5` | [drone_control/q_wp3_test.py:116](drone_control/q_wp3_test.py#L116) |
| `takeoff_timeout_s` | `30.0` | [drone_control/q_wp3_test.py:117](drone_control/q_wp3_test.py#L117) |
| `yaw_align_timeout_s` | `20.0` | [drone_control/q_wp3_test.py:118](drone_control/q_wp3_test.py#L118) |
| `path_timeout_s` | `120.0` | [drone_control/q_wp3_test.py:119](drone_control/q_wp3_test.py#L119) |
| `descent_timeout_s` | `120.0` | [drone_control/q_wp3_test.py:120](drone_control/q_wp3_test.py#L120) |

## 4. 파일별 Publish / Subscribe — VTOL (그 외 파일)

토픽별 연결 요약. 아래 표는 해당 계열 소스 전체에 선언된 연결이며, 한 launch에서 전부 실행된다는 뜻은 아니다. 빈 쪽은 이 계열 밖(PX4·비전·사용자 입력 등) 또는 현재 선언 범위 밖에서 공급/소비된다.

| 토픽 | 메시지 타입 | Publish 파일 | Subscribe 파일 |
|---|---|---|---|
| `/fmu/in/offboard_control_mode` | `OffboardControlMode` | `precision_landing_controller.py`, `precision_mission_controller.py`, `setpoint_mux.py` | — |
| `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` | `precision_landing_controller.py`, `precision_mission_controller.py`, `setpoint_mux.py` | — |
| `/fmu/in/vehicle_command` | `VehicleCommand` | `generator_tracking.py`, `precision_mission_controller.py`, `safety.py` | — |
| `/fmu/in/vtol_transition_safety` | `DebugArray` | `dtc_safety.py` | — |
| `/fmu/out/airspeed_validated` | `AirspeedValidated` | — | `generator_tracking.py`, `safety.py` |
| `/fmu/out/debug_array` | `DebugArray` | — | `dtc_safety.py` |
| `/fmu/out/sensor_combined` | `SensorCombined` | — | `safety.py` |
| `/fmu/out/vehicle_attitude` | `VehicleAttitude` | — | `generator_tracking.py`, `safety.py` |
| `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` | — | `generator_tracking.py`, `safety.py` |
| `/fmu/out/vehicle_land_detected` | `VehicleLandDetected` | — | `safety.py` |
| `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` | — | `generator_tracking.py`, `precision_landing_controller.py`, `precision_landing_test_input.py`, `precision_mission_controller.py`, `safety.py`, `setpoint_mux.py`, `vertiport_tracking.py` |
| `/fmu/out/vehicle_status` | `VehicleStatus` | — | `generator_tracking.py`, `precision_mission_controller.py`, `safety.py`, `setpoint_mux.py` |
| `/generator_tracking/debug` | `String` | `generator_tracking.py` | — |
| `/generator_tracking/status` | `String` | `generator_tracking.py` | `supervision.py` |
| `/generator_tracking/trajectory_setpoint` | `TrajectorySetpoint` | `generator_tracking.py` | `setpoint_mux.py` |
| `/generator_tracking/transition_plan` | `String` | `generator_tracking.py` | `safety.py` |
| `/mission/abort` | `String` | `generator_tracking.py`, `safety.py` | `supervision.py` |
| `/mission/emergency` | `String` | — | `safety.py` |
| `/mission/rescue_status` | `String` | — | `vertiport_tracking.py` |
| `/mission/start` | `String` | — | `supervision.py` |
| `/mission/state` | `String` | `precision_landing_test_input.py`, `supervision.py` | `generator_tracking.py`, `precision_landing_controller.py`, `precision_mission_controller.py`, `safety.py`, `vertiport_tracking.py` |
| `/mission/status` | `String` | `supervision.py` | — |
| `/mission/target_local_ned` | `PointStamped` | — | `precision_mission_controller.py` |
| `/precision_controller/status` | `String` | `precision_landing_controller.py` | — |
| `/safety/ready` | `String` | `dtc_safety.py` | `generator_tracking.py` |
| `/safety/trajectory_setpoint` | `TrajectorySetpoint` | `safety.py` | `setpoint_mux.py` |
| `/safety/transition_debug` | `String` | `safety.py` | — |
| `/safety/transition_status` | `String` | `safety.py` | `generator_tracking.py` |
| `/safety_monitor/status` | `String` | `safety.py` | `generator_tracking.py`, `setpoint_mux.py` |
| `/setpoint_mux/source` | `String` | `supervision.py` | `setpoint_mux.py` |
| `/setpoint_mux/status` | `String` | `setpoint_mux.py` | — |
| `/target/ned` | `Float32MultiArray` | `precision_landing_test_input.py` | `precision_landing_controller.py`, `vertiport_tracking.py` |
| `/vertiport_tracking/status` | `String` | `vertiport_tracking.py` | `supervision.py` |
| `/vertiport_tracking/trajectory_setpoint` | `TrajectorySetpoint` | `vertiport_tracking.py` | `setpoint_mux.py` |

### __init__.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### datatypes.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### dtc_reachability.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### dtc_safety.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/safety/ready` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.dtc_ready_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/dtc_safety.py:69](drone_control/dtc_safety.py#L69) |
| PUB | `/fmu/in/vtol_transition_safety` | `px4_msgs.msg.DebugArray` | 사용자 정의 PX4 연동 / PX4 DebugArray 형식 | `self.dtc_decision_pub` | `qos_pub` | [drone_control/dtc_safety.py:70](drone_control/dtc_safety.py#L70) |
| SUB | `/fmu/out/debug_array` | `px4_msgs.msg.DebugArray` | PX4 인터페이스 / 로컬 DDS 등록 | `self.dtc_feedback_sub` / `self.dtc_feedback_callback` | `qos_sub` | [drone_control/dtc_safety.py:71](drone_control/dtc_safety.py#L71) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/debug_array` | `data`, `id`, `name`, `timestamp` | `self.dtc_feedback_sample ← int(msg.timestamp)` |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `DebugArray` | `data`, `id`, `name`, `timestamp` |
| `String` | `data` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `require_dtc_safety` | `True` | [drone_control/dtc_safety.py:25](drone_control/dtc_safety.py#L25) |
| `dtc_model_file` | `''` | [drone_control/dtc_safety.py:26](drone_control/dtc_safety.py#L26) |
| `simulation_mode` | `False` | [drone_control/dtc_safety.py:27](drone_control/dtc_safety.py#L27) |
| `dtc_freeze_s` | `0.5` | [drone_control/dtc_safety.py:28](drone_control/dtc_safety.py#L28) |
| `dtc_warning_tilt_deg` | `20.0` | [drone_control/dtc_safety.py:29](drone_control/dtc_safety.py#L29) |
| `dtc_warning_rate_deg_s` | `60.0` | [drone_control/dtc_safety.py:30](drone_control/dtc_safety.py#L30) |

### dubins_path_wrapper.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### DubinsAirplaneFunctions_cleaned.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### fw_path_generator.py

이 파일에는 직접적인 `create_publisher()` / `create_subscription()` 선언이 없다. 경로 생성·자료형·계산 또는 공유 모듈로 사용된다.

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### generator_tracking.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.trajectory_setpoint_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:874](drone_control/generator_tracking.py#L874) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:876](drone_control/generator_tracking.py#L876) |
| PUB | `/generator_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:877](drone_control/generator_tracking.py#L877) |
| PUB | `/generator_tracking/transition_plan` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.transition_plan_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:878](drone_control/generator_tracking.py#L878) |
| SUB | `/safety/ready` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.safety_ready_sub` / `self.safety_ready_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:879](drone_control/generator_tracking.py#L879) |
| SUB | `/safety_monitor/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.safety_status_sub` / `self.safety_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:881](drone_control/generator_tracking.py#L881) |
| SUB | `/safety/transition_status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.safety_transition_sub` / `self.safety_transition_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:883](drone_control/generator_tracking.py#L883) |
| PUB | `/generator_tracking/debug` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.debug_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:885](drone_control/generator_tracking.py#L885) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:886](drone_control/generator_tracking.py#L886) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_position_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:887](drone_control/generator_tracking.py#L887) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:889](drone_control/generator_tracking.py#L889) |
| SUB | `/fmu/out/vehicle_attitude` | `px4_msgs.msg.VehicleAttitude` | PX4 인터페이스 / 로컬 DDS 등록 | `self.attitude_sub` / `self.attitude_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:891](drone_control/generator_tracking.py#L891) |
| SUB | `/fmu/out/airspeed_validated` | `px4_msgs.msg.AirspeedValidated` | PX4 인터페이스 / 로컬 DDS 등록 | `self.airspeed_sub` / `self.airspeed_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:893](drone_control/generator_tracking.py#L893) |
| SUB | `/fmu/out/vehicle_command_ack` | `px4_msgs.msg.VehicleCommandAck` | PX4 인터페이스 / 로컬 DDS 등록 | `self.ack_sub` / `self.command_ack_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/generator_tracking.py:895](drone_control/generator_tracking.py#L895) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_sub` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/generator_tracking.py:897](drone_control/generator_tracking.py#L897) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/safety/ready` | `data` | `self.safety_ready ← msg.data == 'READY'` |
| `/safety_monitor/status` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/safety/transition_status` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_local_position` | `heading_reset_counter`, `v_xy_valid`, `v_z_valid`, `vx`, `vy`, `vz`, `x`, `xy_reset_counter`, `xy_valid`, `y`, `z`, `z_reset_counter`, `z_valid` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_status` | `arming_state`, `failsafe`, `in_transition_mode`, `in_transition_to_fw`, `nav_state`, `vehicle_type` | `self._nav_state ← msg.nav_state`<br>`self._arming_state ← msg.arming_state` |
| `/fmu/out/vehicle_attitude` | `q` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/airspeed_validated` | `airspeed_sensor_measurement_valid`, `calibrated_airspeed_m_s`, `selected_airspeed_index` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_command_ack` | `command`, `result`, `timestamp` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `require_dtc_safety` | `True` | [drone_control/generator_tracking.py:847](drone_control/generator_tracking.py#L847) |
| `back_transition_corridor_length_m` | `0.0` | [drone_control/generator_tracking.py:857](drone_control/generator_tracking.py#L857) |
| `surfaceless_firmware_confirmed` | `False` | [drone_control/generator_tracking.py:196](drone_control/generator_tracking.py#L196) |
| `require_airspeed` | `True` | [drone_control/generator_tracking.py:197](drone_control/generator_tracking.py#L197) |
| `min_airspeed_mps` | `0.0` | [drone_control/generator_tracking.py:198](drone_control/generator_tracking.py#L198) |
| `max_airspeed_mps` | `0.0` | [drone_control/generator_tracking.py:199](drone_control/generator_tracking.py#L199) |
| `cruise_airspeed_mps` | `12.0` | [drone_control/generator_tracking.py:200](drone_control/generator_tracking.py#L200) |
| `transition_corridor_length_m` | `0.0` | [drone_control/generator_tracking.py:201](drone_control/generator_tracking.py#L201) |
| `cruise_altitude_m` | `30.0` | [drone_control/generator_tracking.py:202](drone_control/generator_tracking.py#L202) |
| `approach_altitude_m` | `5.0` | [drone_control/generator_tracking.py:203](drone_control/generator_tracking.py#L203) |
| `max_bank_deg` | `20.0` | [drone_control/generator_tracking.py:204](drone_control/generator_tracking.py#L204) |
| `max_flight_path_angle_deg` | `8.0` | [drone_control/generator_tracking.py:205](drone_control/generator_tracking.py#L205) |
| `max_roll_deg` | `45.0` | [drone_control/generator_tracking.py:206](drone_control/generator_tracking.py#L206) |
| `max_pitch_deg` | `35.0` | [drone_control/generator_tracking.py:207](drone_control/generator_tracking.py#L207) |
| `max_altitude_m` | `60.0` | [drone_control/generator_tracking.py:208](drone_control/generator_tracking.py#L208) |
| `geofence_radius_m` | `400.0` | [drone_control/generator_tracking.py:209](drone_control/generator_tracking.py#L209) |
| `sensor_timeout_s` | `0.5` | [drone_control/generator_tracking.py:210](drone_control/generator_tracking.py#L210) |
| `status_timeout_s` | `1.5` | [drone_control/generator_tracking.py:211](drone_control/generator_tracking.py#L211) |
| `mission_timeout_s` | `1.0` | [drone_control/generator_tracking.py:212](drone_control/generator_tracking.py#L212) |
| `command_retry_s` | `1.0` | [drone_control/generator_tracking.py:213](drone_control/generator_tracking.py#L213) |
| `command_max_attempts` | `3` | [drone_control/generator_tracking.py:214](drone_control/generator_tracking.py#L214) |
| `startup_timeout_s` | `20.0` | [drone_control/generator_tracking.py:215](drone_control/generator_tracking.py#L215) |
| `front_transition_timeout_s` | `20.0` | [drone_control/generator_tracking.py:216](drone_control/generator_tracking.py#L216) |
| `back_transition_timeout_s` | `20.0` | [drone_control/generator_tracking.py:217](drone_control/generator_tracking.py#L217) |
| `preparation_timeout_s` | `120.0` | [drone_control/generator_tracking.py:218](drone_control/generator_tracking.py#L218) |
| `path_timeout_s` | `240.0` | [drone_control/generator_tracking.py:219](drone_control/generator_tracking.py#L219) |
| `stable_time_s` | `1.0` | [drone_control/generator_tracking.py:220](drone_control/generator_tracking.py#L220) |
| `airspeed_fault_delay_s` | `1.0` | [drone_control/generator_tracking.py:221](drone_control/generator_tracking.py#L221) |
| `max_mc_entry_speed_mps` | `2.0` | [drone_control/generator_tracking.py:222](drone_control/generator_tracking.py#L222) |
| `arrival_speed_mps` | `0.6` | [drone_control/generator_tracking.py:223](drone_control/generator_tracking.py#L223) |
| `arrival_xy_m` | `1.5` | [drone_control/generator_tracking.py:224](drone_control/generator_tracking.py#L224) |
| `arrival_z_m` | `0.8` | [drone_control/generator_tracking.py:225](drone_control/generator_tracking.py#L225) |
| `preparation_yaw_tolerance_deg` | `10.0` | [drone_control/generator_tracking.py:226](drone_control/generator_tracking.py#L226) |
| `mc_command_speed_xy_mps` | `1.5` | [drone_control/generator_tracking.py:227](drone_control/generator_tracking.py#L227) |
| `mc_command_speed_z_mps` | `0.6` | [drone_control/generator_tracking.py:228](drone_control/generator_tracking.py#L228) |
| `fw_lookahead_m` | `20.0` | [drone_control/generator_tracking.py:229](drone_control/generator_tracking.py#L229) |
| `fw_finish_radius_m` | `12.0` | [drone_control/generator_tracking.py:230](drone_control/generator_tracking.py#L230) |
| `max_cross_track_m` | `25.0` | [drone_control/generator_tracking.py:231](drone_control/generator_tracking.py#L231) |
| `transition_cross_track_m` | `10.0` | [drone_control/generator_tracking.py:232](drone_control/generator_tracking.py#L232) |
| `telemetry_gap_s` | `0.3` | [drone_control/generator_tracking.py:233](drone_control/generator_tracking.py#L233) |
| `waypoint_offsets_ne` | `((50.0, 0.0), (100.0, 40.0), (150.0, 40.0), (100.0, 0.0))` | [drone_control/generator_tracking.py:234](drone_control/generator_tracking.py#L234) |
| `takeoff_offset_ne` | `(0.0, 8.0)` | [drone_control/generator_tracking.py:235](drone_control/generator_tracking.py#L235) |
| `rescue_offset_ne` | `(10.0, 30.0)` | [drone_control/generator_tracking.py:236](drone_control/generator_tracking.py#L236) |

`MissionConfig`의 tuple 값은 ROS 파라미터 등록 시 1차원 배열로 펼쳐지고 로드할 때 원래 shape로 복원된다.

### precision_landing_controller.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_landing_controller.py:266](drone_control/precision_landing_controller.py#L266) |
| SUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.target_sub` / `self.target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_controller.py:273](drone_control/precision_landing_controller.py#L273) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_sub` / `self.mission_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_controller.py:280](drone_control/precision_landing_controller.py#L280) |
| PUB | `/fmu/in/offboard_control_mode` | `px4_msgs.msg.OffboardControlMode` | PX4 인터페이스 / 로컬 DDS 등록 | `self.offboard_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_controller.py:287](drone_control/precision_landing_controller.py#L287) |
| PUB | `/fmu/in/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.traj_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_controller.py:293](drone_control/precision_landing_controller.py#L293) |
| PUB | `/precision_controller/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_controller.py:299](drone_control/precision_landing_controller.py#L299) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_pos ← np.array([msg.x, msg.y, msg.z], dtype=float)`<br>`self.current_vel ← np.array([msg.vx, msg.vy, msg.vz], dtype=float)`<br>`self.current_yaw ← float(msg.heading)` |
| `/target/ned` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `OffboardControlMode` | `acceleration`, `attitude`, `body_rate`, `direct_actuator`, `position`, `thrust_and_torque`, `timestamp`, `velocity` |
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### precision_landing_test_input.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_test_input.py:28](drone_control/precision_landing_test_input.py#L28) |
| PUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.target_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_landing_test_input.py:29](drone_control/precision_landing_test_input.py#L29) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_sub` / `self.local_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_landing_test_input.py:38](drone_control/precision_landing_test_input.py#L38) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `x`, `y`, `z` | `self.current_pos ← (float(msg.x), float(msg.y), float(msg.z))`<br>`self.current_heading ← float(msg.heading)` |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `Float32MultiArray` | `data` |
| `String` | `data` |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### precision_mission_controller.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/fmu/in/offboard_control_mode` | `px4_msgs.msg.OffboardControlMode` | PX4 인터페이스 / 로컬 DDS 등록 | `self.offboard_control_mode_publisher` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_mission_controller.py:26](drone_control/precision_mission_controller.py#L26) |
| PUB | `/fmu/in/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.trajectory_setpoint_publisher` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_mission_controller.py:32](drone_control/precision_mission_controller.py#L32) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_command_publisher` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_mission_controller.py:38](drone_control/precision_mission_controller.py#L38) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_subscriber` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_mission_controller.py:44](drone_control/precision_mission_controller.py#L44) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_local_position_subscriber` / `self.vehicle_local_position_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/precision_mission_controller.py:51](drone_control/precision_mission_controller.py#L51) |
| SUB | `/mission/target_local_ned` | `geometry_msgs.msg.PointStamped` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.target_subscriber` / `self.target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_mission_controller.py:58](drone_control/precision_mission_controller.py#L58) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_subscriber` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/precision_mission_controller.py:68](drone_control/precision_mission_controller.py#L68) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_status` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.vehicle_status ← msg` |
| `/fmu/out/vehicle_local_position` | 직접 필드 접근 없음; 메시지 보관/보조 함수 참조 | `self.vehicle_local_position ← msg` |
| `/mission/target_local_ned` | `point` | `self.target_position ← (msg.point.x, msg.point.y, msg.point.z)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `OffboardControlMode` | `acceleration`, `attitude`, `body_rate`, `direct_actuator`, `position`, `thrust_and_torque`, `timestamp`, `velocity` |
| `TrajectorySetpoint` | `position`, `timestamp`, `yaw` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### safety.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_attitude` | `px4_msgs.msg.VehicleAttitude` | PX4 인터페이스 / 로컬 DDS 등록 | `self.attitude_sub` / `self.attitude_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:296](drone_control/safety.py#L296) |
| SUB | `/fmu/out/sensor_combined` | `px4_msgs.msg.SensorCombined` | PX4 인터페이스 / 로컬 DDS 등록 | `self.angular_velocity_sub` / `self.angular_velocity_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:303](drone_control/safety.py#L303) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:310](drone_control/safety.py#L310) |
| SUB | `/fmu/out/vehicle_land_detected` | `px4_msgs.msg.VehicleLandDetected` | PX4 인터페이스 / 로컬 DDS 등록 | `self.land_detected_sub` / `self.land_detected_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:317](drone_control/safety.py#L317) |
| SUB | `/fmu/out/vehicle_command_ack` | `px4_msgs.msg.VehicleCommandAck` | PX4 인터페이스 / 로컬 DDS 등록 | `self.command_ack_sub` / `self.command_ack_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:324](drone_control/safety.py#L324) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_position_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:331](drone_control/safety.py#L331) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_sub` / `self.mission_state_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:342](drone_control/safety.py#L342) |
| SUB | `/mission/emergency` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.emergency_command_sub` / `self.emergency_command_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:349](drone_control/safety.py#L349) |
| PUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:361](drone_control/safety.py#L361) |
| PUB | `/fmu/in/vehicle_command` | `px4_msgs.msg.VehicleCommand` | PX4 인터페이스 / 로컬 DDS 등록 | `self.command_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/safety.py:368](drone_control/safety.py#L368) |
| PUB | `/safety_monitor/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:375](drone_control/safety.py#L375) |
| PUB | `/safety/transition_status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.transition_status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:1464](drone_control/safety.py#L1464) |
| PUB | `/safety/transition_debug` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.transition_debug_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:1465](drone_control/safety.py#L1465) |
| PUB | `/safety/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.safety_trajectory_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/safety.py:1466](drone_control/safety.py#L1466) |
| SUB | `/generator_tracking/transition_plan` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.transition_plan_sub` / `self.transition_plan_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/safety.py:1468](drone_control/safety.py#L1468) |
| SUB | `/fmu/out/airspeed_validated` | `px4_msgs.msg.AirspeedValidated` | PX4 인터페이스 / 로컬 DDS 등록 | `self.airspeed_sub` / `self.airspeed_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/safety.py:1470](drone_control/safety.py#L1470) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_attitude` | `q`, `timestamp` | `self.attitude_sample_us ← int(msg.timestamp)` |
| `/fmu/out/sensor_combined` | `gyro_rad` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_status` | `arming_state`, `failsafe`, `in_transition_mode`, `in_transition_to_fw`, `nav_state`, `vehicle_type` | `self.vehicle_type ← int(msg.vehicle_type)`<br>`self.in_transition_mode ← bool(msg.in_transition_mode)`<br>`self.in_transition_to_fw ← bool(msg.in_transition_to_fw)`<br>`self.nav_state ← int(msg.nav_state)`<br>`self.px4_failsafe ← bool(msg.failsafe)`<br>`self.arming_state ← int(msg.arming_state)` |
| `/fmu/out/vehicle_land_detected` | `landed` | `self.vehicle_landed ← bool(msg.landed)` |
| `/fmu/out/vehicle_command_ack` | `command`, `result` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/vehicle_local_position` | `heading_reset_counter`, `v_xy_valid`, `v_z_valid`, `vz`, `xy_reset_counter`, `xy_valid`, `z`, `z_reset_counter`, `z_valid` | `self.local_valid ← bool(msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid)` |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/emergency` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/generator_tracking/transition_plan` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/fmu/out/airspeed_validated` | `airspeed_sensor_measurement_valid`, `selected_airspeed_index`, `true_airspeed_m_s` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |
| `VehicleCommand` | `command`, `from_external`, `param1`, `param2`, `param3`, `param4`, `param5`, `param6`, `param7`, `source_component`, `source_system`, `target_component`, `target_system`, `timestamp` |

ROS 파라미터 — 모두 프로젝트 정의. 아래 값은 **선언 기본값**이며 앞의 launch/YAML이 덮어쓸 수 있다.

| 이름 | 선언 기본값 / 표현식 | 근거 |
|---|---|---|
| `land_status_timeout_s` | `2.0` | [drone_control/safety.py:40](drone_control/safety.py#L40) |
| `max_tilt_deg` | `40.0` | [drone_control/safety.py:50](drone_control/safety.py#L50) |
| `max_roll_pitch_rate_deg_s` | `120.0` | [drone_control/safety.py:56](drone_control/safety.py#L56) |
| `tilt_confirm_s` | `0.4` | [drone_control/safety.py:62](drone_control/safety.py#L62) |
| `rate_confirm_s` | `0.25` | [drone_control/safety.py:68](drone_control/safety.py#L68) |
| `arming_grace_s` | `2.0` | [drone_control/safety.py:74](drone_control/safety.py#L74) |
| `sensor_timeout_s` | `0.5` | [drone_control/safety.py:80](drone_control/safety.py#L80) |
| `land_retry_s` | `0.5` | [drone_control/safety.py:86](drone_control/safety.py#L86) |
| `status_period_s` | `1.0` | [drone_control/safety.py:92](drone_control/safety.py#L92) |
| `emergency_ground_z_ned` | `0.0` | [drone_control/safety.py:98](drone_control/safety.py#L98) |
| `emergency_disarm_z_error_m` | `0.2` | [drone_control/safety.py:104](drone_control/safety.py#L104) |
| `emergency_disarm_max_vz_mps` | `0.15` | [drone_control/safety.py:110](drone_control/safety.py#L110) |
| `emergency_disarm_confirm_s` | `0.25` | [drone_control/safety.py:115](drone_control/safety.py#L115) |
| `vehicle_status_timeout_s` | `1.5` | [drone_control/safety.py:120](drone_control/safety.py#L120) |
| `max_extra_acceleration_g` | `0.3` | [drone_control/safety.py:1383](drone_control/safety.py#L1383) |
| `abort_extra_acceleration_g` | `0.4` | [drone_control/safety.py:1384](drone_control/safety.py#L1384) |
| `g_hysteresis` | `0.02` | [drone_control/safety.py:1385](drone_control/safety.py#L1385) |
| `acceleration_attitude_skew_s` | `0.1` | [drone_control/safety.py:1386](drone_control/safety.py#L1386) |
| `transition_max_deceleration_mps2` | `2.0` | [drone_control/safety.py:1387](drone_control/safety.py#L1387) |
| `transition_max_acceleration_mps2` | `2.0` | [drone_control/safety.py:1388](drone_control/safety.py#L1388) |
| `transition_reaction_s` | `0.5` | [drone_control/safety.py:1389](drone_control/safety.py#L1389) |
| `transition_distance_margin_m` | `10.0` | [drone_control/safety.py:1390](drone_control/safety.py#L1390) |
| `transition_completion_s` | `1.0` | [drone_control/safety.py:1391](drone_control/safety.py#L1391) |
| `transition_tailwind_bound_mps` | `0.0` | [drone_control/safety.py:1392](drone_control/safety.py#L1392) |
| `transition_max_altitude_loss_m` | `5.0` | [drone_control/safety.py:1393](drone_control/safety.py#L1393) |
| `emergency_return_speed_mps` | `3.0` | [drone_control/safety.py:1394](drone_control/safety.py#L1394) |
| `emergency_vertical_speed_mps` | `0.6` | [drone_control/safety.py:1395](drone_control/safety.py#L1395) |
| `emergency_acceleration_mps2` | `2.0` | [drone_control/safety.py:1396](drone_control/safety.py#L1396) |
| `emergency_jerk_mps3` | `2.0` | [drone_control/safety.py:1397](drone_control/safety.py#L1397) |
| `emergency_min_height_m` | `5.0` | [drone_control/safety.py:1398](drone_control/safety.py#L1398) |
| `emergency_max_height_m` | `60.0` | [drone_control/safety.py:1399](drone_control/safety.py#L1399) |
| `emergency_return_radius_m` | `400.0` | [drone_control/safety.py:1400](drone_control/safety.py#L1400) |
| `emergency_arrival_xy_m` | `2.0` | [drone_control/safety.py:1401](drone_control/safety.py#L1401) |
| `emergency_arrival_z_m` | `1.0` | [drone_control/safety.py:1402](drone_control/safety.py#L1402) |
| `emergency_arrival_speed_mps` | `0.5` | [drone_control/safety.py:1403](drone_control/safety.py#L1403) |
| `emergency_stable_s` | `1.0` | [drone_control/safety.py:1404](drone_control/safety.py#L1404) |
| `emergency_mc_timeout_s` | `20.0` | [drone_control/safety.py:1405](drone_control/safety.py#L1405) |
| `emergency_brake_timeout_s` | `40.0` | [drone_control/safety.py:1406](drone_control/safety.py#L1406) |
| `emergency_return_timeout_s` | `240.0` | [drone_control/safety.py:1407](drone_control/safety.py#L1407) |
| `emergency_command_retry_s` | `1.0` | [drone_control/safety.py:1408](drone_control/safety.py#L1408) |
| `emergency_offboard_prestream_s` | `1.1` | [drone_control/safety.py:1409](drone_control/safety.py#L1409) |

`safety.py`는 `DtcSafetyMethods`를 상속하며 `init_dtc_safety()`를 호출한다. 따라서 `dtc_safety.py` 절의 토픽과 파라미터도 같은 safety 노드에 추가된다.

### setpoint_mux.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/safety_monitor/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.safety_status_sub` / `self.safety_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/setpoint_mux.py:39](drone_control/setpoint_mux.py#L39) |
| SUB | `/safety/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.safety_sp_sub` / `self.safety_sp_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:44](drone_control/setpoint_mux.py#L44) |
| SUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.source_sub` / `self.source_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/setpoint_mux.py:113](drone_control/setpoint_mux.py#L113) |
| SUB | `/generator_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.generator_sp_sub` / `self.generator_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:122](drone_control/setpoint_mux.py#L122) |
| SUB | `/vertiport_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.vertiport_sp_sub` / `self.vertiport_sp_callback` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:130](drone_control/setpoint_mux.py#L130) |
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:139](drone_control/setpoint_mux.py#L139) |
| SUB | `/fmu/out/vehicle_status` | `px4_msgs.msg.VehicleStatus` | PX4 인터페이스 / 로컬 DDS 등록 | `self.vehicle_status_sub` / `self.vehicle_status_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:145](drone_control/setpoint_mux.py#L145) |
| PUB | `/fmu/in/offboard_control_mode` | `px4_msgs.msg.OffboardControlMode` | PX4 인터페이스 / 로컬 DDS 등록 | `self.offboard_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:150](drone_control/setpoint_mux.py#L150) |
| PUB | `/fmu/in/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | PX4 인터페이스 / 로컬 DDS 등록 | `self.traj_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/setpoint_mux.py:158](drone_control/setpoint_mux.py#L158) |
| PUB | `/setpoint_mux/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/setpoint_mux.py:166](drone_control/setpoint_mux.py#L166) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/safety_monitor/status` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/safety/trajectory_setpoint` | `timestamp` | `self.last_safety_sample ← msg.timestamp`<br>`self.safety_sp ← msg` |
| `/setpoint_mux/source` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/generator_tracking/trajectory_setpoint` | `timestamp` | `self.last_generator_sample ← msg.timestamp`<br>`self.generator_sp ← msg` |
| `/vertiport_tracking/trajectory_setpoint` | `timestamp` | `self.last_vertiport_sample ← msg.timestamp`<br>`self.vertiport_sp ← msg` |
| `/fmu/out/vehicle_local_position` | `heading`, `heading_reset_counter`, `timestamp`, `x`, `xy_reset_counter`, `xy_valid`, `y`, `z`, `z_reset_counter`, `z_valid` | `self.last_local_sample ← msg.timestamp`<br>`self.current_pos ← np.array([msg.x, msg.y, msg.z], dtype=float)`<br>`self.current_yaw ← float(msg.heading)`<br>`self.local_ready ← bool(msg.xy_valid and msg.z_valid) and np.all(np.isfinite(self.current_pos)) and math.isfinite(self.current_yaw)` |
| `/fmu/out/vehicle_status` | `failsafe`, `in_transition_mode`, `timestamp`, `vehicle_type` | `self.last_status_sample ← msg.timestamp`<br>`self.px4_failsafe ← bool(msg.failsafe)`<br>`self.vehicle_is_mc ← msg.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING and (not msg.in_transition_mode) and (not msg.failsafe)` |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `OffboardControlMode` | `acceleration`, `attitude`, `body_rate`, `direct_actuator`, `position`, `thrust_and_torque`, `timestamp`, `velocity` |
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### supervision.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| PUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_state_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:67](drone_control/supervision.py#L67) |
| PUB | `/setpoint_mux/source` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mux_source_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:74](drone_control/supervision.py#L74) |
| PUB | `/mission/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:81](drone_control/supervision.py#L81) |
| SUB | `/generator_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.generator_status_sub` / `self.generator_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:88](drone_control/supervision.py#L88) |
| SUB | `/vertiport_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.vertiport_status_sub` / `self.vertiport_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:96](drone_control/supervision.py#L96) |
| SUB | `/mission/start` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.start_sub` / `self.start_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:104](drone_control/supervision.py#L104) |
| SUB | `/mission/abort` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.abort_sub` / `self.abort_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/supervision.py:113](drone_control/supervision.py#L113) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/generator_tracking/status` | `data` | `self.generator_status ← msg.data.strip()` |
| `/vertiport_tracking/status` | `data` | `self.vertiport_status ← msg.data.strip()` |
| `/mission/start` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/abort` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

### vertiport_tracking.py

| 방향 | 토픽 (설정 가능 항목은 기본값) | 메시지 타입 | 출처 | 코드 변수 / callback | QoS | 근거 |
|---|---|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | PX4 인터페이스 / 로컬 DDS 등록 | `self.local_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` | [drone_control/vertiport_tracking.py:264](drone_control/vertiport_tracking.py#L264) |
| SUB | `/target/ned` | `std_msgs.msg.Float32MultiArray` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.target_sub` / `self.target_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/vertiport_tracking.py:271](drone_control/vertiport_tracking.py#L271) |
| SUB | `/mission/state` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.mission_sub` / `self.mission_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/vertiport_tracking.py:278](drone_control/vertiport_tracking.py#L278) |
| PUB | `/vertiport_tracking/trajectory_setpoint` | `px4_msgs.msg.TrajectorySetpoint` | 사용자 정의 토픽 / PX4 메시지 재사용 | `self.traj_pub` | `reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1` | [drone_control/vertiport_tracking.py:286](drone_control/vertiport_tracking.py#L286) |
| PUB | `/vertiport_tracking/status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.status_pub` | `depth=10 (rclpy 기본 정책)` | [drone_control/vertiport_tracking.py:292](drone_control/vertiport_tracking.py#L292) |
| SUB | `/mission/rescue_status` | `std_msgs.msg.String` | 사용자 정의 토픽 / ROS 메시지 사용 | `self.rescue_status_sub` / `self.rescue_status_callback` | `depth=10 (rclpy 기본 정책)` | [drone_control/vertiport_tracking.py:303](drone_control/vertiport_tracking.py#L303) |

수신 필드와 내부 변수 연결(콜백에서 직접 확인되는 대입):

| 구독 토픽 | callback에서 직접 읽는 필드 | 사용자 정의 저장 변수 ← 입력값 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | `heading`, `vx`, `vy`, `vz`, `x`, `y`, `z` | `self.current_pos ← np.array([msg.x, msg.y, msg.z], dtype=float)`<br>`self.current_vel ← np.array([msg.vx, msg.vy, msg.vz], dtype=float)`<br>`self.current_yaw ← float(msg.heading)` |
| `/target/ned` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/state` | `data` | callback 내부 처리 또는 보조 함수 참조 |
| `/mission/rescue_status` | `data` | callback 내부 처리 또는 보조 함수 참조 |

이 파일의 메시지 생성 함수에서 직접 대입하는 발행 필드(같은 타입의 여러 함수 합집합):

| 발행 메시지 타입 | 대입 필드 |
|---|---|
| `String` | `data` |
| `TrajectorySetpoint` | `acceleration`, `position`, `timestamp`, `velocity`, `yaw`, `yawspeed` |

이 파일에서 직접 선언하는 ROS 파라미터 없음. 코드 상수·dataclass 설정은 ROS 파라미터와 구별한다.

## 5. PX4 메시지 필드와 사용자 변수의 구분

다음은 이 패키지가 PUB/SUB 타입으로 사용하는 PX4 메시지의 **로컬 `.msg` 실제 필드 정의**다. 각 노드가 모든 필드를 사용하는 것은 아니다. 실제 수신 사용 필드는 파일별 callback 표를 함께 본다. 상수 선언(`=` 포함)은 필드와 구별해 별도 표에 정리한다.

### px4_msgs/msg/AirspeedValidated

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `indicated_airspeed_m_s` | `float32` | indicated airspeed in m/s (IAS), set to NAN if invalid |
| `calibrated_airspeed_m_s` | `float32` | calibrated airspeed in m/s (CAS, accounts for instrumentation errors), set to NAN if invalid |
| `true_airspeed_m_s` | `float32` | true filtered airspeed in m/s (TAS), set to NAN if invalid |
| `calibrated_ground_minus_wind_m_s` | `float32` | CAS calculated from groundspeed - windspeed, where windspeed is estimated based on a zero-sideslip assumption, set to NAN if invalid |
| `true_ground_minus_wind_m_s` | `float32` | TAS calculated from groundspeed - windspeed, where windspeed is estimated based on a zero-sideslip assumption, set to NAN if invalid |
| `airspeed_sensor_measurement_valid` | `bool` | True if data from at least one airspeed sensor is declared valid. |
| `selected_airspeed_index` | `int8` | 1-3: airspeed sensor index, 0: groundspeed-windspeed, -1: airspeed invalid |

### px4_msgs/msg/BatteryStatus

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `connected` | `bool` | Whether or not a battery is connected, based on a voltage threshold |
| `voltage_v` | `float32` | Battery voltage in volts, 0 if unknown |
| `voltage_filtered_v` | `float32` | Battery voltage in volts, filtered, 0 if unknown |
| `current_a` | `float32` | Battery current in amperes, -1 if unknown |
| `current_filtered_a` | `float32` | Battery current in amperes, filtered, 0 if unknown |
| `current_average_a` | `float32` | Battery current average in amperes (for FW average in level flight), -1 if unknown |
| `discharged_mah` | `float32` | Discharged amount in mAh, -1 if unknown |
| `remaining` | `float32` | From 1 to 0, -1 if unknown |
| `scale` | `float32` | Power scaling factor, >= 1, or -1 if unknown |
| `time_remaining_s` | `float32` | predicted time in seconds remaining until battery is empty under previous averaged load, NAN if unknown |
| `temperature` | `float32` | temperature of the battery. NaN if unknown |
| `cell_count` | `uint8` | Number of cells, 0 if unknown |
| `source` | `uint8` | Battery source |
| `priority` | `uint8` | Zero based priority is the connection on the Power Controller V1..Vn AKA BrickN-1 |
| `capacity` | `uint16` | actual capacity of the battery |
| `cycle_count` | `uint16` | number of discharge cycles the battery has experienced |
| `average_time_to_empty` | `uint16` | predicted remaining battery capacity based on the average rate of discharge in min |
| `serial_number` | `uint16` | serial number of the battery pack |
| `manufacture_date` | `uint16` | manufacture date, part of serial number of the battery pack. Formatted as: Day + Month×32 + (Year–1980)×512 |
| `state_of_health` | `uint16` | state of health. FullChargeCapacity/DesignCapacity, 0-100%. |
| `max_error` | `uint16` | max error, expected margin of error in % in the state-of-charge calculation with a range of 1 to 100% |
| `id` | `uint8` | ID number of a battery. Should be unique and consistent for the lifetime of a vehicle. 1-indexed. |
| `interface_error` | `uint16` | interface error counter |
| `voltage_cell_v` | `float32[14]` | Battery individual cell voltages, 0 if unknown |
| `max_cell_voltage_delta` | `float32` | Max difference between individual cell voltages |
| `is_powering_off` | `bool` | Power off event imminent indication, false if unknown |
| `is_required` | `bool` | Set if the battery is explicitly required before arming |
| `faults` | `uint16` | Smart battery supply status/fault flags (bitmask) for health indication. |
| `custom_faults` | `uint32` | Bitmask indicating smart battery internal manufacturer faults, those are not user actionable. |
| `warning` | `uint8` | Current battery warning |
| `mode` | `uint8` | Battery mode. Note, the normal operation mode |
| `average_power` | `float32` | The average power of the current discharge |
| `available_energy` | `float32` | The predicted charge or energy remaining in the battery |
| `full_charge_capacity_wh` | `float32` | The compensated battery capacity |
| `remaining_capacity_wh` | `float32` | The compensated battery capacity remaining |
| `design_capacity` | `float32` | The design capacity of the battery |
| `average_time_to_full` | `uint16` | The predicted remaining time until the battery reaches full charge, in minutes |
| `over_discharge_count` | `uint16` | Number of battery overdischarge |
| `nominal_voltage` | `float32` | Nominal voltage of the battery pack |

### px4_msgs/msg/DebugArray

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `id` | `uint16` | unique ID of debug array, used to discriminate between arrays |
| `name` | `char[10]` | name of the debug array (max. 10 characters) |
| `data` | `float32[58]` | data |

### px4_msgs/msg/OffboardControlMode

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `position` | `bool` | — |
| `velocity` | `bool` | — |
| `acceleration` | `bool` | — |
| `attitude` | `bool` | — |
| `body_rate` | `bool` | — |
| `thrust_and_torque` | `bool` | — |
| `direct_actuator` | `bool` | — |

### px4_msgs/msg/SensorCombined

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `gyro_rad` | `float32[3]` | average angular rate measured in the FRD body frame XYZ-axis in rad/s over the last gyro sampling period |
| `gyro_integral_dt` | `uint32` | gyro measurement sampling period in microseconds |
| `accelerometer_timestamp_relative` | `int32` | timestamp + accelerometer_timestamp_relative = Accelerometer timestamp |
| `accelerometer_m_s2` | `float32[3]` | average value acceleration measured in the FRD body frame XYZ-axis in m/s^2 over the last accelerometer sampling period |
| `accelerometer_integral_dt` | `uint32` | accelerometer measurement sampling period in microseconds |
| `accelerometer_clipping` | `uint8` | bitfield indicating if there was any accelerometer clipping (per axis) during the integration time frame |
| `gyro_clipping` | `uint8` | bitfield indicating if there was any gyro clipping (per axis) during the integration time frame |
| `accel_calibration_count` | `uint8` | Calibration changed counter. Monotonically increases whenever accelermeter calibration changes. |
| `gyro_calibration_count` | `uint8` | Calibration changed counter. Monotonically increases whenever rate gyro calibration changes. |

### px4_msgs/msg/TrajectorySetpoint

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `position` | `float32[3]` | in meters |
| `velocity` | `float32[3]` | in meters/second |
| `acceleration` | `float32[3]` | in meters/second^2 |
| `jerk` | `float32[3]` | in meters/second^3 (for logging only) |
| `yaw` | `float32` | euler angle of desired attitude in radians -PI..+PI |
| `yawspeed` | `float32` | angular velocity around NED frame z-axis in radians/second |

### px4_msgs/msg/VehicleAcceleration

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `timestamp_sample` | `uint64` | the timestamp of the raw data (microseconds) |
| `xyz` | `float32[3]` | Bias corrected acceleration (including gravity) in the FRD body frame XYZ-axis in m/s^2 |

### px4_msgs/msg/VehicleAngularVelocity

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `timestamp_sample` | `uint64` | timestamp of the data sample on which this message is based (microseconds) |
| `xyz` | `float32[3]` | Bias corrected angular velocity about the FRD body frame XYZ-axis in rad/s |
| `xyz_derivative` | `float32[3]` | angular acceleration about the FRD body frame XYZ-axis in rad/s^2 |

### px4_msgs/msg/VehicleAttitude

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `timestamp_sample` | `uint64` | the timestamp of the raw data (microseconds) |
| `q` | `float32[4]` | Quaternion rotation from the FRD body frame to the NED earth frame |
| `delta_q_reset` | `float32[4]` | Amount by which quaternion has changed during last reset |
| `quat_reset_counter` | `uint8` | Quaternion reset counter |

### px4_msgs/msg/VehicleAttitudeSetpoint

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `roll_body` | `float32` | body angle in NED frame (can be NaN for FW) |
| `pitch_body` | `float32` | body angle in NED frame (can be NaN for FW) |
| `yaw_body` | `float32` | body angle in NED frame (can be NaN for FW) |
| `yaw_sp_move_rate` | `float32` | rad/s (commanded by user) |
| `q_d` | `float32[4]` | Desired quaternion for quaternion control |
| `thrust_body` | `float32[3]` | Normalized thrust command in body NED frame [-1,1] |
| `reset_integral` | `bool` | Reset roll/pitch/yaw integrals (navigation logic change) |
| `fw_control_yaw_wheel` | `bool` | control heading with steering wheel (used for auto takeoff on runway) |

### px4_msgs/msg/VehicleCommand

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `param1` | `float32` | Parameter 1, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `param2` | `float32` | Parameter 2, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `param3` | `float32` | Parameter 3, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `param4` | `float32` | Parameter 4, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `param5` | `float64` | Parameter 5, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `param6` | `float64` | Parameter 6, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `param7` | `float32` | Parameter 7, as defined by MAVLink uint16 VEHICLE_CMD enum. |
| `command` | `uint32` | Command ID |
| `target_system` | `uint8` | System which should execute the command |
| `target_component` | `uint8` | Component which should execute the command, 0 for all components |
| `source_system` | `uint8` | System sending the command |
| `source_component` | `uint16` | Component / mode executor sending the command |
| `confirmation` | `uint8` | 0: First transmission of this command. 1-255: Confirmation transmissions (e.g. for kill command) |
| `from_external` | `bool` | — |

### px4_msgs/msg/VehicleCommandAck

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `command` | `uint32` | Command that is being acknowledged |
| `result` | `uint8` | Command result |
| `result_param1` | `uint8` | Also used as progress[%], it can be set with the reason why the command was denied, or the progress percentage when result is MAV_RESULT_IN_PROGRESS |
| `result_param2` | `int32` | Additional parameter of the result, example: which parameter of MAV_CMD_NAV_WAYPOINT caused it to be denied. |
| `target_system` | `uint8` | — |
| `target_component` | `uint16` | Target component / mode executor |
| `from_external` | `bool` | Indicates if the command came from an external source |

### px4_msgs/msg/VehicleLandDetected

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `freefall` | `bool` | true if vehicle is currently in free-fall |
| `ground_contact` | `bool` | true if vehicle has ground contact but is not landed (1. stage) |
| `maybe_landed` | `bool` | true if the vehicle might have landed (2. stage) |
| `landed` | `bool` | true if vehicle is currently landed on the ground (3. stage) |
| `in_ground_effect` | `bool` | indicates if from the perspective of the landing detector the vehicle might be in ground effect (baro). This flag will become true if the vehicle is not moving horizontally and is descending (crude assumption that user is landing). |
| `in_descend` | `bool` | — |
| `has_low_throttle` | `bool` | — |
| `vertical_movement` | `bool` | — |
| `horizontal_movement` | `bool` | — |
| `rotational_movement` | `bool` | — |
| `close_to_ground_or_skipped_check` | `bool` | — |
| `at_rest` | `bool` | — |

### px4_msgs/msg/VehicleLocalPosition

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `timestamp_sample` | `uint64` | the timestamp of the raw data (microseconds) |
| `xy_valid` | `bool` | true if x and y are valid |
| `z_valid` | `bool` | true if z is valid |
| `v_xy_valid` | `bool` | true if vx and vy are valid |
| `v_z_valid` | `bool` | true if vz is valid |
| `x` | `float32` | North position in NED earth-fixed frame, (metres) |
| `y` | `float32` | East position in NED earth-fixed frame, (metres) |
| `z` | `float32` | Down position (negative altitude) in NED earth-fixed frame, (metres) |
| `delta_xy` | `float32[2]` | Amount of lateral shift of position estimate in latest reset (in x and y) [m] |
| `xy_reset_counter` | `uint8` | Index of latest lateral position estimate reset |
| `delta_z` | `float32` | Amount of vertical shift of position estimate in latest reset [m] |
| `z_reset_counter` | `uint8` | Index of latest vertical position estimate reset |
| `vx` | `float32` | North velocity in NED earth-fixed frame, (metres/sec) |
| `vy` | `float32` | East velocity in NED earth-fixed frame, (metres/sec) |
| `vz` | `float32` | Down velocity in NED earth-fixed frame, (metres/sec) |
| `z_deriv` | `float32` | Down position time derivative in NED earth-fixed frame, (metres/sec) |
| `delta_vxy` | `float32[2]` | Amount of lateral shift of velocity estimate in latest reset (in x and y) [m/s] |
| `vxy_reset_counter` | `uint8` | Index of latest vertical velocity estimate reset |
| `delta_vz` | `float32` | Amount of vertical shift of velocity estimate in latest reset [m/s] |
| `vz_reset_counter` | `uint8` | Index of latest vertical velocity estimate reset |
| `ax` | `float32` | North velocity derivative in NED earth-fixed frame, (metres/sec^2) |
| `ay` | `float32` | East velocity derivative in NED earth-fixed frame, (metres/sec^2) |
| `az` | `float32` | Down velocity derivative in NED earth-fixed frame, (metres/sec^2) |
| `heading` | `float32` | Euler yaw angle transforming the tangent plane relative to NED earth-fixed frame, -PI..+PI,  (radians) |
| `heading_var` | `float32` | — |
| `unaided_heading` | `float32` | Same as heading but generated by integrating corrected gyro data only |
| `delta_heading` | `float32` | Heading delta caused by latest heading reset [rad] |
| `heading_reset_counter` | `uint8` | Index of latest heading reset |
| `heading_good_for_control` | `bool` | — |
| `tilt_var` | `float32` | — |
| `xy_global` | `bool` | true if position (x, y) has a valid global reference (ref_lat, ref_lon) |
| `z_global` | `bool` | true if z has a valid global reference (ref_alt) |
| `ref_timestamp` | `uint64` | Time when reference position was set since system start, (microseconds) |
| `ref_lat` | `float64` | Reference point latitude, (degrees) |
| `ref_lon` | `float64` | Reference point longitude, (degrees) |
| `ref_alt` | `float32` | Reference altitude AMSL, (metres) |
| `dist_bottom` | `float32` | Distance from from bottom surface to ground, (metres) |
| `dist_bottom_valid` | `bool` | true if distance to bottom surface is valid |
| `dist_bottom_sensor_bitfield` | `uint8` | bitfield indicating what type of sensor is used to estimate dist_bottom |
| `eph` | `float32` | Standard deviation of horizontal position error, (metres) |
| `epv` | `float32` | Standard deviation of vertical position error, (metres) |
| `evh` | `float32` | Standard deviation of horizontal velocity error, (metres/sec) |
| `evv` | `float32` | Standard deviation of vertical velocity error, (metres/sec) |
| `dead_reckoning` | `bool` | True if this position is estimated through dead-reckoning |
| `vxy_max` | `float32` | maximum horizontal speed - set to 0 when limiting not required (meters/sec) |
| `vz_max` | `float32` | maximum vertical speed - set to 0 when limiting not required (meters/sec) |
| `hagl_min` | `float32` | minimum height above ground level - set to 0 when limiting not required (meters) |
| `hagl_max` | `float32` | maximum height above ground level - set to 0 when limiting not required (meters) |

### px4_msgs/msg/VehicleStatus

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `armed_time` | `uint64` | Arming timestamp (microseconds) |
| `takeoff_time` | `uint64` | Takeoff timestamp (microseconds) |
| `arming_state` | `uint8` | — |
| `latest_arming_reason` | `uint8` | — |
| `latest_disarming_reason` | `uint8` | — |
| `nav_state_timestamp` | `uint64` | time when current nav_state activated |
| `nav_state_user_intention` | `uint8` | Mode that the user selected (might be different from nav_state in a failsafe situation) |
| `nav_state` | `uint8` | Currently active mode |
| `executor_in_charge` | `uint8` | Current mode executor in charge (0=Autopilot) |
| `valid_nav_states_mask` | `uint32` | Bitmask for all valid nav_state values |
| `can_set_nav_states_mask` | `uint32` | Bitmask for all modes that a user can select |
| `failure_detector_status` | `uint16` | — |
| `hil_state` | `uint8` | — |
| `vehicle_type` | `uint8` | — |
| `failsafe` | `bool` | true if system is in failsafe state (e.g.:RTL, Hover, Terminate, ...) |
| `failsafe_and_user_took_over` | `bool` | true if system is in failsafe state but the user took over control |
| `failsafe_defer_state` | `uint8` | one of FAILSAFE_DEFER_STATE_* |
| `gcs_connection_lost` | `bool` | datalink to GCS lost |
| `gcs_connection_lost_counter` | `uint8` | counts unique GCS connection lost events |
| `high_latency_data_link_lost` | `bool` | Set to true if the high latency data link (eg. RockBlock Iridium 9603 telemetry module) is lost |
| `is_vtol` | `bool` | True if the system is VTOL capable |
| `is_vtol_tailsitter` | `bool` | True if the system performs a 90° pitch down rotation during transition from MC to FW |
| `in_transition_mode` | `bool` | True if VTOL is doing a transition |
| `in_transition_to_fw` | `bool` | True if VTOL is doing a transition from MC to FW |
| `system_type` | `uint8` | system type, contains mavlink MAV_TYPE |
| `system_id` | `uint8` | system id, contains MAVLink's system ID field |
| `component_id` | `uint8` | subsystem / component id, contains MAVLink's component ID field |
| `safety_button_available` | `bool` | Set to true if a safety button is connected |
| `safety_off` | `bool` | Set to true if safety is off |
| `power_input_valid` | `bool` | set if input power is valid |
| `usb_connected` | `bool` | set to true (never cleared) once telemetry received from usb link |
| `open_drone_id_system_present` | `bool` | — |
| `open_drone_id_system_healthy` | `bool` | — |
| `parachute_system_present` | `bool` | — |
| `parachute_system_healthy` | `bool` | — |
| `avoidance_system_required` | `bool` | Set to true if avoidance system is enabled via COM_OBS_AVOID parameter |
| `avoidance_system_valid` | `bool` | Status of the obstacle avoidance system |
| `rc_calibration_in_progress` | `bool` | — |
| `calibration_enabled` | `bool` | — |
| `pre_flight_checks_pass` | `bool` | true if all checks necessary to arm pass |

### px4_msgs/msg/VehicleThrustSetpoint

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `timestamp_sample` | `uint64` | timestamp of the data sample on which this message is based (microseconds) |
| `xyz` | `float32[3]` | thrust setpoint along X, Y, Z body axis [-1, 1] |

### px4_msgs/msg/VehicleTorqueSetpoint

| PX4 정의 필드 | 타입 | 로컬 메시지 정의의 설명 |
|---|---|---|
| `timestamp` | `uint64` | time since system start (microseconds) |
| `timestamp_sample` | `uint64` | timestamp of the data sample on which this message is based (microseconds) |
| `xyz` | `float32[3]` | torque setpoint about X, Y, Z body axis (normalized) |

### 코드에서 참조하는 PX4 상수

| PX4 상수 | 로컬 정의값 | 참조 파일 |
|---|---|---|
| `VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM` | `400` | `generator_tracking.py`, `precision_mission_controller.py`, `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_safety.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py`, `safety.py` |
| `VehicleCommand.VEHICLE_CMD_DO_SET_MODE` | `176` | `dtc_safety.py`, `generator_tracking.py`, `precision_mission_controller.py`, `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py`, `safety.py` |
| `VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION` | `3000` | `dtc_safety.py`, `generator_tracking.py`, `safety.py` |
| `VehicleCommand.VEHICLE_CMD_NAV_LAND` | `21` | `q_one_yolo.py`, `q_safety.py`, `q_system_identification.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py`, `safety.py` |
| `VehicleStatus.ARMING_STATE_ARMED` | `2` | `dtc_safety.py`, `generator_tracking.py`, `precision_mission_controller.py`, `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_safety.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py`, `safety.py` |
| `VehicleStatus.ARMING_STATE_DISARMED` | `1` | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_safety.py`, `q_two_yolo_test.py`, `q_vertiport_tracking.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py`, `safety.py` |
| `VehicleStatus.NAVIGATION_STATE_MAX` | `31` | `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_setpoint_mux.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py` |
| `VehicleStatus.NAVIGATION_STATE_OFFBOARD` | `14` | `dtc_safety.py`, `generator_tracking.py`, `precision_mission_controller.py`, `q_generator_tracking.py`, `q_generator_tracking_new_half.py`, `q_generator_trakcing_half.py`, `q_one_yolo.py`, `q_two_yolo_test.py`, `q_wp1_test.py`, `q_wp2_stop.py`, `q_wp2_test.py`, `q_wp3_test.py`, `safety.py` |
| `VehicleStatus.VEHICLE_TYPE_FIXED_WING` | `2` | `dtc_safety.py`, `generator_tracking.py` |
| `VehicleStatus.VEHICLE_TYPE_ROTARY_WING` | `1` | `dtc_safety.py`, `generator_tracking.py`, `safety.py`, `setpoint_mux.py` |

### 사용자 정의 데이터 규약과 변수

PX4 펌웨어 설정명으로 코드 주석에 등장하는 `COM_DISARM_LAND`는 PX4 자동 disarm 설정을 가리킨다. 이 패키지의 `declare_parameter()`로 만드는 ROS 설정과는 별개이며, 분석한 제어 코드에서 이 값을 직접 설정하는 호출은 없다. 반면 `FW_RECOVERY`, `FW_LOITER`, `MC_RECOVERY`, `VT_DTC_IN`, `VT_DTC_OU`는 여기서 사용하는 사용자 상태/프로토콜 문자열이다. 이름의 대문자나 접두사만으로 PX4 파라미터로 분류하지 않는다.

| 프로젝트 항목 | 형식 / 의미 | PX4와의 관계 |
|---|---|---|
| `self.current_pos`, `self.current_vel`, `self.current_yaw` | PX4 local position/velocity/heading을 저장하거나 변환한 내부 상태 | 변수명은 프로젝트 정의, 입력 필드는 PX4 정의 |
| `mission_origin_ned`, `origin`, `hover_ref`, `takeoff_target`, `forward_target` | 임무 원점·hover 기준·이륙/전진 목표 | 사용자 정의 계산 상태 |
| `ControllerConfig`, `MissionConfig`, `MotionProfilePathFollower`, `Vec3`, `AxisPlan` | 제어 설정·경로·NED 벡터·축별 시험 계획 | 사용자 정의 Python 자료형/알고리즘 |
| `/mission/start`, `/mission/state`, `/mission/status`, `/mission/abort`, `/mission/emergency` | String.data에 임무 명령·상태·비상 요청 | ROS String 사용, 문자열 규약은 사용자 정의 |
| `/setpoint_mux/source`, `/setpoint_mux/status` | String.data에 선택 source와 mux 상태 | source 문자열은 사용자 정의 |
| `/target/ned`, `/two_yolo/large_target_ned` | Float32MultiArray.data: 비전 NED 위치·마커 정보, 아래 비전 코드 근거 참조 | 배열 순서·단위·유효성 규약은 사용자 정의 |
| `/generator_tracking/trajectory_setpoint` 및 각 임무 setpoint | TrajectorySetpoint를 mux로 전달 | 토픽명은 사용자 정의, 필드는 PX4 정의 |
| `/safety/ready`, `/safety/transition_status`, `/generator_tracking/transition_plan` | String 기반 safety 준비/상태/전환 계획 | 프로젝트 규약 |
| `dtc_action`, `dtc_sequence`, `dtc_remaining`, `dtc_required`, `dtc_mc_safe`, `dtc_fw_safe` | DTC 의사결정·sequence·도달가능성 내부 상태 | 사용자 정의 |

### DTC: PX4 형식에 실은 사용자 정의 프로토콜

`dtc_safety.py`는 PX4 `DebugArray`의 표준 필드 `timestamp`, `id`, `name`, `data`를 사용하지만 토픽과 data 슬롯의 의미는 프로젝트 정의다. 입력 `/fmu/in/vtol_transition_safety`는 `id=38100`, `name=VT_DTC_IN`; 출력 `/fmu/out/debug_array`는 `id=38101`, `name=VT_DTC_OU`를 검사한다. `/fmu/out/debug_array`라는 일반 PX4 통로와 그 위의 DTC payload를 구별한다.

`dtc_publish_decision`의 실제 슬롯 처리:

```python
    def dtc_publish_decision(self, now):
        msg = DebugArray()
        msg.timestamp = self.now_us()
        msg.id = 38100
        msg.name = list(b'VT_DTC_IN\x00')
        data = [0.0]*58
        self.dtc_sequence += 1
        # float32 is exact for these sequence integers; exhausted sessions block.
        if self.dtc_sequence >= 8_000_000:
            self.dtc_action = 5
        data[0:3] = [1.,float(self.dtc_action),float(self.dtc_sequence)]
        p = self.transition_plan
        data[3] = float(1 if p and p['kind'] == 'FRONT' else 2 if p else 0)
        data[4] = float(p['target_speed_mps']) if p else 0.
        data[5] = self.dtc_remaining
        data[6] = self.dtc_required if math.isfinite(self.dtc_required) else 1e6
        data[7:9] = [float(self.dtc_mc_safe),float(self.dtc_fw_safe)]
        data[9] = self.dtc_collective_target()
        data[11] = self.dtc_feedback[4] if self.dtc_feedback else 0.
        data[12] = clamp(self.pitch,-.25,.25)
        if self.dtc_results:
            result = self.dtc_results[0 if self.dtc_action in (2,3) or p and p['kind'] == 'BACK' else 1]
            if result.reachable:
                data[9],data[11],data[12] = result.rotor_target,result.pusher_target,result.pitch_target_rad
                data[10] = 1.0  # valid common-policy pusher/pitch target
        data[13] = float(not self.dtc_model_error and self.local_position_is_fresh(now)
                         and self.sensors_are_fresh(now) and self.last_airspeed_stamp > 0
                         and now-self.last_airspeed_stamp < self.sensor_timeout_s)
        msg.data = [float(value) for value in data]
        self.dtc_decision_pub.publish(msg)
        debug = String()
        debug.data = json.dumps(dict(action=int(self.dtc_action),region=self.dtc_region,reason=self.dtc_reason,
                        mc_safe=bool(self.dtc_mc_safe),fw_safe=bool(self.dtc_fw_safe),
                        remaining_m=finite_json_float(self.dtc_remaining),required_m=finite_json_float(data[6]),
                        extra_g=finite_json_float(self.extra_acceleration_g),
                        rotor_collective=finite_json_float(data[9]),pusher=finite_json_float(data[11]),
                        pitch=finite_json_float(data[12]),sequence=int(self.dtc_sequence),
                        model_error=self.dtc_model_error,health=tuple(bool(v) for v in self.dtc_health(now))),
                        allow_nan=False)
        self.transition_debug_pub.publish(debug)
```

`dtc_feedback_callback`의 실제 슬롯 처리:

```python
    def dtc_feedback_callback(self, msg):
        if msg.id != 38101 or bytes(msg.name).rstrip(b'\x00') != b'VT_DTC_OU':
            return
        # ROS float32 arrays may expose numpy.float32 elements. list() preserves
        # those scalars, which json.dumps cannot encode in the debug payload.
        data = [float(value) for value in msg.data]
        if len(data) < 29 or data[0] != 1 or not all(math.isfinite(v) for v in data[:29]):
            return
        if int(msg.timestamp) <= self.dtc_feedback_sample:
            # A reboot invalidates every old reachability/health result.
            if int(msg.timestamp) < self.dtc_feedback_sample:
                self.dtc_feedback = None
                self.dtc_sequence = 0
                self.dtc_feedback_sample = 0
                self.dtc_results = None
            return
        self.dtc_feedback_sample = int(msg.timestamp)
        self.dtc_feedback = data
        self.dtc_feedback_at = time.monotonic()
        self.dtc_sequence = max(self.dtc_sequence, int(data[10]))
```

## 6. 비전 노드와 공통 토픽 — launch 외부 패키지

파일 분류 규칙은 drone_control 파일에 적용했다. 아래 drone_vision은 드론/VTOL launch가 참조하는 별도 패키지다. launch가 값을 지정하지 않은 입력·출력 기본값은 실제 drone_vision 소스를 확인했다.

### yolo_detector.py

| 방향 | 기본 토픽 | 타입 | 코드 변수 / callback | QoS |
|---|---|---|---|---|
| SUB | `/vtol/camera (ROS parameter: image_topic)` | `sensor_msgs.msg.Image` | `저장하지 않음` / `self.image_callback` | `reliability=BEST_EFFORT, history=KEEP_LAST, depth=1` |
| PUB | `/vision/yolo_bbox (ROS parameter: bbox_topic)` | `std_msgs.msg.Float32MultiArray` | `self.bbox_pub` / `—` | `depth=10 (rclpy 기본 정책)` |
| PUB | `/two_yolo/large_bbox (ROS parameter: secondary_bbox_topic)` | `std_msgs.msg.Float32MultiArray` | `self.secondary_bbox_pub` / `—` | `depth=10 (rclpy 기본 정책)` |
| PUB | `/vision/yolo_status (ROS parameter: status_topic)` | `std_msgs.msg.String` | `self.status_pub` / `—` | `depth=10 (rclpy 기본 정책)` |
| PUB | `/vision/yolo_annotated_image (ROS parameter: annotated_image_topic)` | `sensor_msgs.msg.Image` | `self.annotated_pub` / `—` | `depth=10 (rclpy 기본 정책)` |

| ROS 파라미터 (사용자 정의) | 노드 선언 기본값 |
|---|---|
| `image_topic` | `'/vtol/camera'` |
| `model_path` | `'/workspace/ros2/ws/src/drone_vision/models/aruco_best.pt'` |
| `confidence_threshold` | `0.5` |
| `target_class_id` | `0` |
| `bbox_topic` | `'/vision/yolo_bbox'` |
| `status_topic` | `'/vision/yolo_status'` |
| `annotated_image_topic` | `'/vision/yolo_annotated_image'` |
| `secondary_target_class_id` | `-1` |
| `secondary_bbox_topic` | `'/two_yolo/large_bbox'` |

payload 구성: `out.data = [1.0, float(detection['cls_id']), float(detection['conf']), 0.5 * (detection['x1'] + detection['x2']), 0.5 * (detection['y1'] + detection['y2']), detection['x2'] - detection['x1'], detection['y2'] - detection['y1'], float(width), float(height)]` (`bbox_message`)

payload 구성: `out.data = [0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(width), float(height)]` (`bbox_message`)

payload 구성: `status.data = 'DETECTED ' + ', '.join(found) if found else 'NO_DETECTION'` (`image_callback`)

### target_depth_estimator.py

| 방향 | 기본 토픽 | 타입 | 코드 변수 / callback | QoS |
|---|---|---|---|---|
| SUB | `/vision/yolo_bbox (ROS parameter: bbox_topic)` | `std_msgs.msg.Float32MultiArray` | `self.bbox_sub` / `self.bbox_callback` | `depth=10 (rclpy 기본 정책)` |
| SUB | `/vtol/depth (ROS parameter: depth_topic)` | `sensor_msgs.msg.Image` | `self.depth_sub` / `self.depth_callback` | `reliability=BEST_EFFORT, history=KEEP_LAST, depth=1` |
| PUB | `/vision/target_camera_xyz (ROS parameter: output_topic)` | `geometry_msgs.msg.PointStamped` | `self.point_pub` / `—` | `depth=10 (rclpy 기본 정책)` |

| ROS 파라미터 (사용자 정의) | 노드 선언 기본값 |
|---|---|
| `bbox_topic` | `'/vision/yolo_bbox'` |
| `depth_topic` | `'/vtol/depth'` |
| `output_topic` | `'/vision/target_camera_xyz'` |
| `horizontal_fov` | `1.3962634` |
| `patch_radius` | `3` |

### target_camera_to_ned.py

| 방향 | 기본 토픽 | 타입 | 코드 변수 / callback | QoS |
|---|---|---|---|---|
| SUB | `/fmu/out/vehicle_local_position` | `px4_msgs.msg.VehicleLocalPosition` | `self.local_sub` / `self.local_position_callback` | `reliability=BEST_EFFORT, durability=VOLATILE, history=KEEP_LAST, depth=1` |
| SUB | `/vision/target_camera_xyz (ROS parameter: camera_point_topic)` | `geometry_msgs.msg.PointStamped` | `self.camera_sub` / `self.camera_point_callback` | `depth=10 (rclpy 기본 정책)` |
| PUB | `/target/ned (ROS parameter: output_topic)` | `std_msgs.msg.Float32MultiArray` | `self.target_pub` / `—` | `depth=10 (rclpy 기본 정책)` |

| ROS 파라미터 (사용자 정의) | 노드 선언 기본값 |
|---|---|
| `camera_point_topic` | `'/vision/target_camera_xyz'` |
| `output_topic` | `'/target/ned'` |
| `camera_forward_offset_m` | `0.35` |
| `camera_right_offset_m` | `0.0` |
| `camera_down_offset_m` | `0.08` |

payload 구성: `out.data = [float(target_x), float(target_y), float(target_z), float(yaw), 1.0]` (`camera_point_callback`)

## 7. 소스 확인 시 발견한 연결 주의점

- `q_*`와 VTOL 계열은 `/mission/*`, `/setpoint_mux/*`, `/fmu/in/*` 등 여러 이름을 공유한다. 두 mission launch의 선언을 한 시스템의 동시 실행 구성으로 합치지 않는다.
- `precision_mission_controller.py`, `precision_landing_controller.py`에는 `/fmu/in/offboard_control_mode`와 `/fmu/in/trajectory_setpoint` 직접 PUB가 있다. 기본 `mission_system.launch.py`에는 포함되지 않지만 별도로 실행하면 mux 최종 출력과 겹칠 수 있다.
- `q_precision_landing_test_input.py`는 이름 규칙상 드론 전용으로 분류했지만, 실제 파일 내용과 토픽 선언으로 역할을 판단해야 한다. 파일명만으로 launch 실행 여부를 추정하지 않았다.
- `q_system_identification.py`는 `auto_versioned_topics=True`일 때 일부 PX4 토픽에 MESSAGE_VERSION 기반 `_vN`을 붙인다. q mission launch에서는 false로 덮어쓴다. 표의 토픽은 선언 기본값이며 실행 시 remap/파라미터에 따라 달라질 수 있다.
- 로컬 PX4 `dds_topics.yaml`에는 `/fmu/out/vehicle_acceleration` 활성 등록이 없는데 `q_vtol_dashboard.py`는 이를 구독한다. 메시지 타입이 존재하는 것과 DDS에서 실제 발행하는 것은 다르다.
- 로컬 `dds_topics.yaml`의 DTC 입력 줄은 `# Create uORB::PublicationMulti  - topic: /fmu/in/vtol_transition_safety`처럼 주석 한 줄에 붙어 있다. 따라서 현재 파일에서 이 토픽은 활성 topic 항목으로 확인되지 않는다. 이 문서는 해당 파일을 수정하거나 실제 펌웨어의 연결 성공을 주장하지 않는다.
- launch는 노드 생성과 설정 전달을 담당한다. 자체가 `rclpy` publisher/subscriber를 만드는 것은 아니며, `/clock` bridge는 별도 ros_gz_bridge 실행으로 제공한다.
- 파라미터 표는 `declare_parameter`, MissionConfig 반복 선언, safety defaults 반복 선언을 포함한다. 일반 Python 상수/모든 임시 지역변수의 사전은 아니며, 통신 필드와 내부 상태의 대응을 중심으로 정리했다.

## 8. 범위와 검증

`drone_control/*.py` 32개, launch 3개, config YAML 3개, drone_vision Python 4개 및 로컬 PX4 메시지 정의와 DDS 등록을 대조했다. Python AST로 모든 직접 PUB/SUB 선언 241개를 수집했고 파일별 표에 근거 줄을 표시했다. 조건문 안의 선언도 포함한다. `safety.py`의 mixin 추가 선언은 `dtc_safety.py` 절과 함께 본다. 런타임 상태·네트워크·비행 동작은 시험하지 않았다. 원본 코드·launch·설정은 변경하지 않았다.
