# 비행 계획 작성과 실행

비행 계획은 이륙 시점을 기준으로 한 로컬 좌표와 동작 목록을 담는 YAML 파일이다. [실행기](../psi_vtol/flight/mission.py)는 목록 순서대로 진행한다. 시험 영역, 경유점 수와 최종 착륙점은 각 계획에서 정한다.

저장소 루트의 PowerShell에서 실행한다.

```powershell
wsl -d Ubuntu-24.04 -- bash simulation/run_flight.sh flight_plans/offset_landing.yaml
wsl -d Ubuntu-24.04 -- bash simulation/run_flight.sh task6_minimal/flight.yaml
```

첫 번째 계획은 5 m 이륙 후 동쪽 8 m에서 2초 호버하고, 한 점을 경유해 북쪽 6 m·동쪽 3 m에서 2초 호버한 뒤 그곳에 착륙한다. 두 번째 계획은 중앙에서 출발해 WP1·WP2를 지나 중앙으로 돌아간다. 파일 경로를 바꾸면 같은 실행기가 새 계획을 읽는다. [다른 지점에 착륙하는 예제](offset_landing.yaml) · [Task 6 계획](../task6_minimal/flight.yaml)

공통 실행기는 계획이 끝날 때까지 기다린다. 시험 시간을 제한하려면 WSL에서 `SITL_TIMEOUT=300 bash simulation/run_flight.sh flight_plans/offset_landing.yaml`처럼 초 단위로 지정한다.

## 사용할 수 있는 동작

한 비행은 `takeoff`로 시작하고 멀티콥터 모드에서 `land`로 끝난다. 수평 좌표 순서는 북쪽과 동쪽이며 단위는 m다. 높이는 이륙점에서 위로 잰다.

| YAML | 동작과 완료 조건 |
|---|---|
| `takeoff: 5` | 수직 상승한다. 일반 이륙은 목표 높이 0.5 m 아래에서 다음 단계로 넘어간다. 1 m보다 낮은 시험은 목표의 절반 이상 상승해야 한다. |
| `goto: [0, 8]` | 현재 지령 고도를 유지하며 지정 좌표로 간다. 수평 거리가 `arrival_radius_m` 이내면 완료한다. 기본 반경은 1 m다. `[0, 8, 7]`처럼 높이도 주면 고도 오차 0.5 m 이내까지 확인한다. |
| `hold: 2` | 직전 목표 위치와 고도를 2초간 유지한다. 연속 호버도 각각의 시간을 센다. |
| `track: {via: [[6, 8]], to: [6, 3], speed_mps: 2}` | 직전 목표에서 출발해 경유점을 순서대로 통과한다. 마지막 `to` 근처에서 감속하고 도착 반경에 들어가면 끝난다. `via`는 생략할 수 있다. 속도는 지상속도 지령이다. |
| `transition_fw: 52` | 북쪽을 0°, 동쪽을 90°로 하는 방위에서 전진 천이를 요청한다. PX4가 고정익 상태를 보고하면 완료한다. |
| `cruise: 2` | 진입 방위로 지정한 초 동안 고정익 직선 비행을 한다. 속도는 `transition_px4.FW_AIRSPD_TRIM`을 사용한다. |
| `transition_mc` | 역천이를 요청한다. PX4에서 멀티콥터 복귀를 확인하면 다음 동작으로 넘어간다. |
| `land` | 마지막 목표에서 PX4 자동 착륙을 요청한다. 자동 착륙 진입과 무장 해제를 확인하면 끝난다. 출발점 착륙은 앞 동작의 목적지에 `[0, 0]`을 지정한다. |

`track`의 기본 증가율은 1 m/s², 선분을 따라 내다보는 거리는 3 m, 중간점 통과 반경은 3 m다. 각 `track`에서 `accel_mps2`, `lookahead_m`, `radius_m`로 바꾼다. 위치가 선분에서 벗어나면 고정된 경로 위의 앞점을 향해 속도 방향을 보정한다. [경로 추종](../psi_vtol/flight/route.py) · [선분 투영](../psi_vtol/path_tracking.py)

SITL은 고정익 동작이 있는 계획에서 [4.4 kg 기체의 천이 설정](../psi_vtol/airframes/psi_1119.yaml)을 읽는다. 순항 목표를 바꾸려면 계획의 `transition_px4.FW_AIRSPD_TRIM`을 m/s로 지정한다. 명시한 설정은 기체 기본값을 덮어쓰며 ULog에서 적용 여부를 확인한다. `heading_deg`를 주면 첫 천이 전의 멀티콥터 위치 비행에서도 해당 기수 방향을 지령한다. 현재 고정익 동작은 직선 비행을 지원한다. 로터 배치와 기체 모델은 [시뮬레이션 기체 설정](../simulation/psi_1119/10404_psi_task6)에서 확인할 수 있다.

## 실행 중에 일어나는 일

1. [계획 로더](../psi_vtol/flight/plan.py)가 좌표·속도와 동작 순서를 확인한다. 예를 들어 고정익 순항 전에는 전진 천이가 필요하다.
2. [ROS 2 노드](../psi_vtol/flight/px4_io.py)가 PX4의 위치·모드·무장 상태를 받아 실행기에 전달한다. 20 Hz로 목표를 보내고 Offboard 진입, 무장, 천이, 착륙 명령은 PX4의 실제 상태로 확인한다.
3. 멀티콥터 경로 추종에서 실행기는 수평 속도, 목표 고도, 진행 방위를 보낸다. PX4가 지령과 측정 상태를 바탕으로 자세·추력과 모터별 출력을 계산한다. Gazebo는 그 출력에 따른 기체 운동과 센서 값을 계산한다.
4. [비행 후 평가](../psi_vtol/flight/evaluate.py)는 단계 순서와 PX4 ULog에서 관측한 모드 전환·이착륙·이동을 검사한다. `field_size_ne_m`를 주면 지정한 전체 남북·동서 길이 내에서 비행했는지도 검사한다.

새 실행 폴더는 `out/flights/` 아래에 생긴다. `plan.yaml`은 기체 기본값을 반영한 실행 계획, `events.jsonl`은 비행 중 단계별 기록, `flight_result.json`은 실측 결과다. 호버 편차와 착륙 오차는 숫자로 보고한다. `events.jsonl`의 `step`은 0부터 시작하므로 같은 동작을 여러 번 넣어도 각 구간을 찾을 수 있다. 기존 이름으로 실행한 시험은 `out/task6_minimal/`에 해당 과제의 `result.json`도 남긴다.

## 2026-11-24 시뮬레이션 결과

Task 6는 멀티콥터로 두 경유점을 지나 중앙에서 0.62 m 떨어진 곳에 착륙했다. 같은 실행기로 비행한 다른 착륙점 예제는 북쪽 6 m·동쪽 3 m 목표에서 0.58 m 떨어진 곳에 착륙했다. [Task 6 기록](../out/flights/20261124-023841-flight-6Z2i/flight_result.json) · [다른 착륙점 기록](../out/flights/20261124-023711-flight-y2hW/flight_result.json)

기존 호버·왕복·천이 시험도 공통 실행기에서 통과했다. 별도 천이 계획에서 완료 속도와 순항 목표 두 값만 11.6 m/s와 12.2 m/s로 바꿨을 때 ULog에 변경값과 나머지 기체 기본값이 함께 기록됐다. [호버](../out/task6_minimal/20261124-010028-hover-ME42/result.json) · [왕복](../out/task6_minimal/20261124-010121-move-nd2w/result.json) · [천이](../out/task6_minimal/20261124-023420-transition-50dj/result.json) · [속도를 바꾼 계획](../out/flights/20261124-023548-flight-JSV1/flight_result.json)
