# Task 6 비행 시험

기본 코스는 중앙에서 20 m까지 수직 이륙한 뒤 멀티콥터 모드로 **WP1 → WP2 → 중앙**을 비행한다. 지상속도 목표는 3 m/s다. 호버 시험과 고정익 천이 시험은 독립적으로 실행할 수 있다. 시험 구역은 동서 100 m × 남북 80 m이고, 좌표는 이륙점을 기준으로 한 `[북쪽 m, 동쪽 m]`이다.

Task 6는 공통 실행기의 [비행 계획 파일](flight.yaml) 하나다. 임의의 동작 목록을 직접 만드는 방법과 다른 지점에서 착륙하는 예제는 [비행 계획 작성과 실행](../flight_plans/README.md)에 있다.

## 실행

저장소 루트의 PowerShell에서 다음 명령을 실행한다. WSL에서는 `wsl -d Ubuntu-24.04 --`를 생략한다.

| 비행 | 명령 |
|---|---|
| 기본 경로 추종 | `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh` |
| 5 m 이륙, 6초 호버, 착륙 | `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh hover` |
| 5 m 이륙, 동쪽 10 m 왕복 | `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh move` |
| 30 m 이륙, 대각선 직선에서 고정익 천이와 역천이 | `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh transition` |
| 호버 → 왕복 → 기본 코스 → 천이를 새 시뮬레이터에서 차례로 실행 | `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh all` |

기본 코스는 [flight.yaml](flight.yaml), 이름으로 실행하는 시험의 추가 설정은 [config.yaml](config.yaml)에 있다. 예를 들어 아래 한 줄을 `my-route.yaml`에 저장한 뒤 `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh task6 my-route.yaml`를 실행하면 세 점을 순서대로 돈다. 이륙점과 마지막 복귀 구간은 자동으로 붙는다. 같은 파일에서 `track_height_m`, `track_speed_mps`, `waypoint_radius_m`도 바꿀 수 있다. 긴 시험은 WSL에서 `SITL_TIMEOUT=600 bash task6_minimal/sitl.sh task6 my-route.yaml`처럼 실행 제한 시간(기본 180초)을 늘린다.

```yaml
waypoints_ne_m: [[20, 16], [8, -20], [-18, 6]]
```

고정익 천이 속도와 순항 목표는 따로 바꿀 수 있다. 아래 예제를 `my-transition.yaml`로 저장하고 `wsl -d Ubuntu-24.04 -- bash task6_minimal/sitl.sh transition my-transition.yaml`를 실행한다. 필요한 항목만 적으면 나머지는 [기체의 천이 기본값](../psi_vtol/airframes/psi_1119.yaml)을 쓴다. 이 예제에서는 순항 목표 13 m/s를 포함하도록 순항 설정의 상한도 올렸다. 기본 멀티콥터 코스의 3 m/s는 `flight.yaml`의 `track.speed_mps` 또는 기존 설정 파일의 `track_speed_mps`로 바꾼다.

```yaml
transition_px4:
  VT_ARSP_TRANS: 11.6
  FW_AIRSPD_TRIM: 13.0
  FW_AIRSPD_MAX: 13.5
```

필요한 환경은 WSL Ubuntu 24.04, Gazebo Harmonic, ROS 2 Jazzy와 colcon, Micro XRCE-DDS Agent, PX4 SITL 빌드 도구, NumPy·PyYAML·pyulog다. 스크립트가 PX4와 일치하는 공식 `px4_msgs`를 `~/.cache/psi-task6-minimal/`에 받아 빌드한다. 이미 빌드한 v1.15 메시지를 사용하려면 `PX4_MSGS_SETUP`에 해당 `install/setup.bash` 경로를 준다.

## 비행 중 실제로 검사하는 조건

| 단계 | 다음 단계로 넘어가는 조건 |
|---|---|
| 연결과 이륙 | 유효한 PX4 위치와 기체 상태를 수신하면 현재 위치를 20 Hz로 보낸다. 1.5초 뒤부터 Offboard 진입과 무장을 차례로 요청한다. 둘 다 확인한 시점의 위치를 이착륙점으로 기록한다. |
| 상승 | 측정 고도가 목표 고도보다 0.5 m 낮은 지점에 도달하면 선택한 동작을 시작한다. 기본 코스에서는 19.5 m에서 바로 WP1을 향해 가속한다. |
| 기본 경로 | 웨이포인트 목록은 처음에 정해진다. 매 주기마다 현재 위치를 해당 선분에 투영한 뒤 3 m 앞을 향하는 수평 속도와 목표 고도를 보낸다. 지령 속력은 1 m/s²로 3 m/s까지 올라간다. 순서상 다음 웨이포인트의 수평 3 m 안에 들어가면 즉시 다음 구간을 추종한다. |
| 기본 코스의 착륙 | 마지막 점에서 중앙까지도 같은 추종기가 담당한다. 원점에 가까워질수록 남은 거리에 맞춰 지령 속력을 낮춘다. 수평 반경 1 m에 들어오면 PX4에 착륙을 요청한다. 자동 착륙 모드 진입과 무장 해제를 차례로 확인하면 끝난다. |
| 호버 시험 | 5 m 상승 단계가 끝나면 이륙점 상공에 6초간 위치 목표를 보낸 뒤 착륙을 요청한다. 타이머는 시작 후 계속 흐른다. 유지 시간과 위치 오차는 비행 후 ULog로 측정한다. |
| 10 m 왕복 시험 | 동쪽 목표의 수평 반경 1 m에 들어가면 원점을 지령한다. 원점 반경 1 m에서 착륙을 요청한다. |
| 천이 시험 | 30 m에서 정한 출발점의 수평 반경 1 m에 들어가면 대각선 방향으로 고정익 천이를 요청한다. PX4가 고정익 모드를 보고한 뒤 2초 동안 직선을 비행하고 역천이를 요청한다. 멀티콥터 복귀를 확인하면 원점으로 향한다. |

정확한 지점에 도착해야 하는 세 동작은 모두 `arrival_radius_m` 하나를 사용한다. 통과만 하는 웨이포인트의 반경은 `waypoint_radius_m`로 조절한다. 비행 중 위치·기체 상태 수신이 2초 이상 끊기거나 위치 추정이 무효가 되면 시험을 중단한다. 처음부터 무장된 기체, PX4 failsafe, 예기치 않은 Offboard 이탈이나 무장 해제도 실패로 기록한다. 천이가 시작됐다가 취소된 경우에도 같은 요청을 반복하지 않는다. [비행 단계와 실패 사유](../psi_vtol/flight/mission.py) · [PX4 통신 처리](../psi_vtol/flight/px4_io.py)

## 고정익 천이와 모터

네 시험 모두 PX4 v1.15 기반 커스텀 SITL 빌드를 쓴다. ROS 노드 하나가 항로와 시험 단계를 담당하고, PX4가 아래와 같이 모터 지령을 만든다. 팀 보관본의 DTC는 이 비행 경로에서 실행하지 않는다. [비행 단계](../psi_vtol/flight/mission.py) · [기체 설정](../simulation/psi_1119/10404_psi_task6) · [조종면 없는 기체를 위한 PX4 수정](../simulation/psi_1119/surfaceless.patch)

| 비행 상태 | 푸셔 지령과 제어 방식 |
|---|---|
| 멀티콥터 | PX4가 지상속도 오차로 필요한 가속도를 계산한다. 기수 방향 가속을 위해 요구되는 피치가 `VT_PITCH_MIN = 0°`보다 낮으면 해당 전진 성분을 푸셔가 받는다. 예를 들어 정면 가속에 −10°가 필요하면 `0.7 × (sin 0° − sin(−10°)) ≈ 0.12`를 지령한다. 옆으로 기울이거나 제동할 때에는 다른 자세가 나올 수 있다. 자동 착륙의 피치 기준은 별도 파라미터다. [PX4 푸셔 보조 계산](https://github.com/PX4/PX4-Autopilot/blob/85df8c2281c2466b30a121b22b0bf33dc69bcfe4/src/modules/vtol_att_control/vtol_type.cpp#L538) |
| 전진 천이 | 직전 푸셔 지령에서 시작한다. 기본 설정에서 지령이 `0.32`보다 낮으면 매 제어 주기 `0.08 × 경과 초`만큼 더해 `0.32`에 도달한 뒤 유지한다. 두 값은 정규화된 지령 증가율과 목표치다. 이 구간에서 푸셔 출력은 미리 정한 방식으로 올라가고, 보정대기속도(CAS) 피드백은 멀티콥터와 고정익 제어의 비중 및 천이 완료 시점을 결정한다. [PX4 전진 천이 소스](https://github.com/PX4/PX4-Autopilot/blob/85df8c2281c2466b30a121b22b0bf33dc69bcfe4/src/modules/vtol_att_control/standard.cpp#L196) |
| 고정익 | TECS(Total Energy Control System)가 목표·측정 고도와 대기속도를 받아 푸셔 추력과 기수 피치를 함께 조절한다. 스로틀로 단위 질량당 총에너지 `g h + V²/2`를 조절하고, 피치로 고도와 속도 사이의 에너지 배분을 조절한다. 전방 추력 지령은 기체 전방을 향한 다섯 번째 모터가 받는다. 조종면이 없는 이 기체는 `VT_FW_LIFT = 0.36`을 기준으로 리프트 로터도 돌리고, 네 로터의 차등 추력으로 자세를 제어한다. [PX4 TECS](https://docs.px4.io/v1.15/en/flight_stack/controller_diagrams#total-energy-control-system-tecs) · [리프트 로터의 추력과 토크](../simulation/psi_1119/surfaceless.patch#L97) |

기본 전진 천이에서 공기 밀도로 보정한 최소 4초가 지나고 CAS가 10 m/s에 이르면 제어 비중을 바꾸기 시작한다. 비행 중 대기속도를 사용하는 현재 설정에서 완료 조건은 **경과 시간 > 보정된 최소 시간**과 **CAS ≥ 11.9 m/s** 두 가지다. 유효한 대기속도를 쓸 수 없을 때는 PX4가 별도 개방루프 시간(기본 6초, 공기 밀도 보정)을 쓴다. 역천이 완료 조건은 기체 전방 속도 < 2 m/s 또는 경과 시간 > 18초다. [PX4 전진 천이 완료 조건](https://github.com/PX4/PX4-Autopilot/blob/85df8c2281c2466b30a121b22b0bf33dc69bcfe4/src/modules/vtol_att_control/vtol_type.cpp#L207) · [PX4 역천이](https://github.com/PX4/PX4-Autopilot/blob/85df8c2281c2466b30a121b22b0bf33dc69bcfe4/src/modules/vtol_att_control/standard.cpp#L98)

`0.08/s`와 `0.32`는 이 최소 버전에 설정한 시뮬레이션 시험값이다. 모터 추력 측정이나 양력식으로 유도한 기록은 없다. `4초`, `11.9 m/s`, 순항 `12 m/s`는 팀의 4.4 kg 시험 설정에서 가져왔다. 팀 DTC 모델의 가정대로 주익이 중량의 70%를 지지하고 `C_L = 1.08`이라고 두면 약 11.91 m/s의 진대기속도가 나온다. 이 계산은 11.9의 크기를 이해하는 참고값이다. 보관본도 이 공력 모델을 `validated: false`로 표시한다. [팀 파라미터](../out/team_task6_early_back/PSI-vtol-team-orange-fix/team_setup/px4_overlay/ROMFS/px4fmu_common/init.d-posix/airframes/4004_gz_standard_vtol#L143) · [팀 공력 가정](../out/team_task6_early_back/PSI-vtol-team-orange-fix/ros2/ws/src/drone_control/config/dtc_airframe_task6_200.json) · [팀 DTC의 70% 판정](../out/team_task6_early_back/PSI-vtol-team-orange-fix/ros2/ws/src/drone_control/drone_control/dtc_reachability.py#L299)

Gazebo에서 주익은 상대풍과 받음각에 따라 `L = ½ ρ V² S C_L`의 양력을 낸다. 주익 설정은 `S = 0.3275 m²`, `ρ = 1.2041 kg/m³`다. 예를 들어 `C_L = 1.08`을 가정하면 주익 양력은 진대기속도 3 m/s에서 1.92 N, 12 m/s에서 30.66 N이다. 기체 중량은 43.15 N이다. 시뮬레이터는 비행 중 바뀌는 받음각과 다른 날개의 공력도 반영한다. PX4는 그 결과로 달라지는 고도·속도·자세를 센서로 읽는다. 현재 리프트 로터 명령은 기준 추력과 기울기에 따른 수직 성분 보상으로 계산한다. 비행 중 `중량 − 순간 날개 양력`을 계산해 리프트 로터에 보내는 기능은 없다. [Gazebo 공력 계수](../simulation/psi_1119/reality_vtol_1119.sdf#L516) · [PX4 로터 보상](../simulation/psi_1119/surfaceless.patch#L103) · [NASA의 양력식](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/lift-equation/)

다른 구현에서도 천이 제어 방식은 모드에 따라 달라진다. PX4 Standard VTOL은 푸셔 출력을 올리는 동안 대기속도로 제어권을 넘긴다. ArduPilot의 리프트 로터와 푸셔가 분리된 QuadPlane은 FBWA/STABILIZE에서 전방 스로틀을 직접 제어하고, FBWB/CRUISE에서는 대기속도 센서를 쓰면 속도 제어에 천이용 최소 푸셔 출력을 함께 적용한다. [PX4 Standard VTOL 설정](https://docs.px4.io/v1.15/en/config_vtol/vtol_quad_configuration) · [ArduPilot QuadPlane 천이](https://ardupilot.org/plane/docs/quadplane-transitions.html)

## 기존 코드와 비교

- 저장소의 기존 3 m/s 미션은 이미 멀티콥터로 가속하면서 경로를 추종했다. 상승 종료 시 고도와 수직속도를 확인하고, 첫 호버는 경과 시간과 필요한 기수 정렬을 확인했다. 앞선 새 버전에서 제가 추가한 ‘수평 위치·고도·3차원 속력이 동시에 맞는 동안 6초를 다시 세기’는 기본 코스에서 제거했다. 기존 큰 삼각형의 실측 순항 속도는 3.00 m/s였다. [기존 비행 프로파일](../psi_vtol/profile.py#L116) · [기존 저속 설정](../missions/2026_task6_mc_200/mission.yaml) · [기존 저속 비행 결과](../out/task6_mc_200_slow.json)
- 팀 보관본의 고정익 미션에는 위치·고도·속도를 함께 보는 도착 판정이 있다. DTC, generator, supervisor, mux가 각자 판단을 수행한다. DTC에는 호스트 단조 시각과 시뮬레이션 시각을 빼서 신선도를 판단하는 분기가 있고, mux는 축별 위치·속도가 섞인 목표를 거부할 수 있다. 새 버전에서는 한 ROS 노드가 PX4에 목표를 보내고, 항로 진행과 실제 모드 확인을 비행 로그에 남긴다. [팀의 도착 판정](../out/team_task6_early_back/PSI-vtol-team-orange-fix/ros2/ws/src/drone_control/drone_control/generator_tracking.py#L557) · [DTC 시각 처리](../out/team_task6_early_back/PSI-vtol-team-orange-fix/ros2/ws/src/drone_control/drone_control/dtc_safety.py#L168) · [mux 목표 판정](../out/team_task6_early_back/PSI-vtol-team-orange-fix/ros2/ws/src/drone_control/drone_control/setpoint_mux.py#L531)
- 이전 100 × 80 m 버전은 WP1 추종 앞에 천이 준비점 이동과 고정익 모드 확인을 넣었다. 아래 그림은 같은 두 웨이포인트를 비행한 두 PX4 로그다. 현재 기본 코스는 중앙에서 WP1으로 바로 향한다. 팀 보관본의 200 × 160 m 고정익 결과와 별개다. [이전 100 × 80 m 결과](../out/task6_minimal/20261123-205451-task6-b6lG/result.json) · [팀 보관본 결과](../out/team_task6_early_back/earlyback_trial3/flight_result.json) · [기존 팀 노드 재실행 로그](../out/task6_minimal/20261123-201728-baseline-L7sd/observer.log)

![같은 웨이포인트에서 고정익 천이가 포함된 이전 비행과 현재 멀티콥터 비행의 실측 궤적](../out/task6_minimal/20261123-221848-task6-WUsF/route_comparison.png)

앞서 같은 200 × 160 m 고정익 코스에서 비교했을 때 두 웨이포인트 사이의 횡오차 RMS는 팀 보관본과 당시 새 버전 모두 1.26 m였다. 착륙 오차는 각각 0.06 m와 1.04 m였다. 팀 보관본은 성공한 기록도 있고, 재실행 중 역천이에서 `DTC_HARD_ABORT`와 `FAILSAFE_HOLD`를 기록한 경우도 있다. [팀 성공 기록](../out/team_task6_early_back/earlyback_trial3/flight_result.json) · [당시 새 버전](../out/task6_minimal/20261123-203121-task6-iSNJ/result.json) · [팀 재실행 기록](../out/task6_minimal/20261123-201728-baseline-L7sd/ros.log)

이전 100 × 80 m 고정익 코스는 세 번 완주했다. 역천이 최대 추가가속도는 0.322–0.369 g로 팀 DTC의 경고 기준 0.30 g를 넘었다. 이 수치는 당시 고정익 실험 결과다. [1회](../out/task6_minimal/20261123-204214-task6-d27H/result.json) · [2회](../out/task6_minimal/20261123-204703-task6-8gh0/result.json) · [3회](../out/task6_minimal/20261123-205451-task6-b6lG/result.json) · [당시 비교 그림](flight_comparison.png)

## 확장과 디버깅

| 바꾸거나 확인할 내용 | 위치 |
|---|---|
| 점의 개수·순서·좌표, 비행 높이·속도 | [flight.yaml](flight.yaml) |
| 다음 점 선택, 속도 목표 생성 | [route.py](../psi_vtol/flight/route.py) · [기존 미션과 공유하는 선분 추종 계산](../psi_vtol/path_tracking.py) |
| 비행 동작과 단계 전환 | [공통 실행기](../psi_vtol/flight/mission.py) · [기존 시험 불러오기](mission.py) |
| ROS 메시지 발행과 PX4 상태 수신 | [px4_io.py](../psi_vtol/flight/px4_io.py) |
| ULog에서 실측값과 시험 합격 판정 계산 | [evaluate.py](evaluate.py) |

매번 `out/task6_minimal/`에 새 폴더가 생긴다. `mission.yaml`에는 시험 설정, `events.jsonl`에는 단계와 웨이포인트 번호, `result.json`에는 실제 모드·속도·통과 거리·착륙 오차가 있다. 천이 시험에서는 ULog에서 읽은 PX4 파라미터, 첫 푸셔 지령과 목표 출력 도달 시간, 고정익 구간의 측정 CAS 범위와 TECS 최종 속도 목표도 `result.json`에 기록한다. PX4 명령 수락 여부와 경고는 `px4.log`와 `mission.log`에서 확인한다. 비행 로직만 검사할 때는 `python3 -m pytest -q tests/test_task6_minimal.py`를 사용한다.

## 2026-11-23 PX4·Gazebo 시험 결과

### 피치 기준 0°와 천이 설정 변경 후

기본 코스는 처음부터 끝까지 멀티콥터 모드였고 실측 지상속도 중앙값은 3.00 m/s였다. WP1·WP2에는 각각 1.44 m와 1.52 m까지 접근했다. 추종을 시작하고 3초가 지난 시점부터 WP1을 통과하기 전까지 실측 피치 중앙값은 −0.004°였다. 그 구간의 ESC 표본 40개 중 28개에서 푸셔가 회전했다. 별도 5 m 호버와 10 m 왕복 시험도 통과했다. [기본 코스](../out/task6_minimal/20261123-224820-task6-ZP1x/result.json) · [기본 코스 ULog](../out/task6_minimal/20261123-224820-task6-ZP1x/log/2026-11-23/13_48_45.ulg) · [호버](../out/task6_minimal/20261123-224644-hover-tGW1/result.json) · [왕복](../out/task6_minimal/20261123-224732-move-XObg/result.json)

| 전진 천이 설정 | 푸셔 증가율 / 목표 | 첫 푸셔 지령 | 푸셔 목표 도달 | 고정익 진입 |
|---|---:|---:|---:|---:|
| [기본](../out/task6_minimal/20261123-224349-transition-NRfm/result.json) | 0.08/s / 0.32 | 0.194 | 1.55초 | 5.75초 |
| [증가율만 낮춤](../out/task6_minimal/pusher_comparison/20261123-225246-transition-ncxy/result.json) | 0.04/s / 0.32 | 0.213 | 2.66초 | 6.18초 |
| [목표 출력만 낮춤](../out/task6_minimal/pusher_comparison/20261123-225415-transition-Kvfr/result.json) | 0.08/s / 0.26 | 0.207 | 0.69초 | 6.73초 |

세 비행 모두 같은 천이 기준 11.9 m/s와 순항 목표 12 m/s를 사용했고 구역 안에서 비행·착륙했다. 시간은 `vehicle_status`가 보고한 전진 천이 시작부터 쟀다. 설정당 한 번씩이어서 기체의 최적 증가율이나 목표 출력을 결정하기에는 자료가 부족하다. 아래 그래프의 대기속도는 센서가 기록한 CAS이며 천이 초기의 음수 표본도 포함한다.

![기본 천이의 푸셔 지령과 측정 대기속도](../out/task6_minimal/20261123-224349-transition-NRfm/front_transition.png)

위의 `my-transition.yaml` 예제에서는 PX4가 천이 기준 11.6 m/s와 순항 목표 13.0 m/s를 읽었고 5.55초에 고정익으로 들어갔다. 고정익 구간의 마지막 TECS 등가대기속도 목표는 13.0 m/s, 측정 CAS 범위는 12.01~12.72 m/s였다. 2.14초의 고정익 구간으로 확인한 것은 설정 적용과 천이 동작이다. 순항 속도에 수렴하는 시간은 이 시험으로 측정할 수 없다. [속도 변경 시험](../out/task6_minimal/speed_change/20261123-224519-transition-82A8/result.json)

### 이전 피치 기준 −5°에서의 비교 기록

아래 비행도 모두 지정 구역 안에서 이착륙하고 무장을 해제했다. 거리는 PX4의 실제 위치 추정치로 계산했다.

| 시험 | 실측값 | 중앙 착륙 오차 |
|---|---|---:|
| [호버](../out/task6_minimal/20261123-221707-hover-qkkd/result.json) | 5 m 목표에서 6.00초 유지, 최대 수평 오차 0.14 m | 0.09 m |
| [10 m 왕복](../out/task6_minimal/20261123-221757-move-aMJ7/result.json) | 동쪽 목표에 0.77 m까지 접근 | 0.50 m |
| [기본 코스 1회](../out/task6_minimal/20261123-221848-task6-WUsF/result.json) | 실측 속도 중앙값 3.00 m/s, WP1·WP2 최근접 거리 1.52 m와 1.55 m | 0.83 m |
| [기본 코스 2회](../out/task6_minimal/20261123-222257-task6-r3FJ/result.json) | 실측 속도 중앙값 2.99 m/s, WP1·WP2 최근접 거리 1.42 m와 1.54 m | 0.74 m |
| [웨이포인트 3개](../out/task6_minimal/extensions/20261123-222138-task6-P1Qx/result.json) | 위 예제 설정 사용, 세 점에 각각 1.64 m·1.67 m·1.67 m까지 접근 | 0.69 m |
| [고정익 천이](../out/task6_minimal/20261123-222006-transition-X0mr/result.json) | 전진 천이 5.80초, 고정익 모드 2.19초, 역천이 5.20초. 고정익 중 리프트 로터 4개와 푸셔 모두 9/9개 표본에서 회전 | 0.78 m |

기본 코스의 두 비행 모두 처음부터 끝까지 멀티콥터였고 천이 명령은 0회였다. 지령 속력이 3 m/s여도 WP1 직후 선회에서 실측 속력은 순간적으로 약 4.19 m/s에 도달했다. 세 점 예제의 최고 속력은 4.27 m/s였다.
