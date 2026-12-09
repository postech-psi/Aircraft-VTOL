# Aircraft-VTOL

PSI VTOL 기체의 제어 설계, 시뮬레이션, 탑재 소프트웨어입니다. 기체에는 리프트 로터 4개와 푸셔 1개가 있습니다.
기존 Docker 구성의 기본 임무는 2026 연말 비행이며, 이륙부터 착륙까지 멀티콥터 모드를 사용합니다.

실제 비행은 하지 않았습니다. 현재 `aeroprop-v2`는 공력·추진 모델과 판정을 개선한 버전입니다.
2026-10-13 Docker에서 PX4/Gazebo 및 플러그인을 빌드하고 nominal 임무의 통과를 확인했습니다.
시험 수치·실패 case와 해석 범위는 [새 실행 보고서](missions/2026_year_end/revised_simulation_report.md)에 있습니다.

비행 동작을 YAML로 조합하는 공통 실행기는 `psi_vtol/flight/`에 있습니다. 호버, 이동, 웨이포인트 추종, 전진·역천이와 착륙을 원하는 순서로 배치할 수 있습니다. 아래 명령은 두 곳에서 호버한 뒤 이륙점과 다른 위치에 착륙하는 시뮬레이션입니다. [비행 계획 작성과 실행](flight_plans/README.md)

```powershell
wsl -d Ubuntu-24.04 -- bash simulation/run_flight.sh flight_plans/offset_landing.yaml
```

Task 6의 기본 시험은 4.4 kg 기체가 100 × 80 m 구역 중앙에서 이륙해 멀티콥터 모드로 웨이포인트를 3 m/s로 따라가는 비행입니다. 설정 파일에 웨이포인트를 원하는 순서로 추가할 수 있습니다. 호버, 10 m 왕복, 고정익 천이는 각각 따로 실행할 수 있습니다. [Task 6 실행 방법과 비행 결과](task6_minimal/README.md)

## 11월 19일 기체로 기존 미션 실행

`--vehicle psi_qp_1119`를 지정하면 연말 비행의 경로·속도·PX4 설정에 4.4 kg 기체 모델을 사용합니다.

```bash
bash simulation/docker_run.sh python3 -m psi_vtol.sim.run_case \
  --mission 2026_year_end --vehicle psi_qp_1119 --case year_end_1119
```

## 읽는 순서

1. [기체](docs/01_vehicle.md): 무엇을 제어할 수 있는가
2. [제어 설계](docs/02_control_concept.md): 임무, 제어 방법, PX4 설정
3. [시뮬레이션](docs/03_simulation.md): 물리 모델, 포함·제외 항목, 준비·실행·판정
4. [탑재 소프트웨어](docs/04_onboard.md): ROS 2 노드, Jetson
5. [해야 할 일과 향후 과제](docs/05_roadmap.md): vision VTOL로 가는 길 포함
6. [연말 비행 시뮬레이션 결과](missions/2026_year_end/report.md)
7. [제어 개념·시뮬레이션 타당성 평가](docs/06_feasibility_review.md): 연구 근거, 검증 한계, 우선 과제
8. [추가 연구와 custom PX4](docs/07_research_and_custom_px4.md): 5로터 실험 근거, stock 한계와 구현 단계
9. [개선 모델 Docker 실행 결과](missions/2026_year_end/revised_simulation_report.md): 실제 실행, 수정 근거와 남은 한계

## 폴더

| 폴더 | 내용 |
|---|---|
| `vehicle/` | 기체 수치. 기체마다 파일 하나 |
| `px4/` | PX4 버전(v1.17.0)과 파라미터 |
| `missions/` | 임무마다 폴더 하나: 비행 프로파일, 시뮬레이션 범위, 결과 보고서와 그림 |
| `flight_plans/` | 공통 실행기가 읽는 비행 계획의 예제와 작성 방법 |
| `psi_vtol/flight/` | YAML 계획, 비행 상태 실행기, 경로 추종, ROS 2 통신과 로그 평가 |
| `psi_vtol/` | Python 코드. 임무 프로파일(`profile.py`)과 시뮬레이션(`sim/`). ROS에 의존하지 않음 |
| `simulation/gazebo/` | all-angle 공력·추진 손실 C++ 플러그인과 빌드 설정 |
| `ros2/ws/src/vtol_mission/` | Companion computer에서 도는 ROS 2 미션 노드 |
| `deploy/` | Jetson용 Docker 구성 |
| `tests/` | PX4 없이 도는 단위 시험 |
| `docs/` | 문서 |

## 빨리 돌려 보기

Docker가 실행 중이어야 합니다([준비](simulation/README.md)). PX4/Gazebo/Python은 이미지 안에서
설치·실행합니다. repo 최상위에서 실행합니다.

```bash
docker build -f simulation/Dockerfile -t psi-vtol-sitl:v1.17.0-harmonic simulation
bash simulation/docker_run.sh cmake -S simulation/gazebo -B simulation/gazebo/build
bash simulation/docker_run.sh cmake --build simulation/gazebo/build -j2
bash simulation/docker_run.sh python3 -m pytest -q
bash simulation/docker_run.sh              # 기준 기체로 임무 한 번 비행
```

## 고칠 때

숫자는 종류마다 한 곳에만 있습니다. 문서의 표는 설명이고, 코드가 읽는 값은 아래 파일입니다.

| 바꾸려는 것 | 고칠 파일 |
|---|---|
| 기체 치수, 질량, 모터 | `vehicle/psi_qp.yaml` |
| PX4 파라미터 | `px4/params.yaml` |
| 고도, 순항 속도, 가속 한계 | `missions/<임무>/mission.yaml` |
| 스윕 범위 | `missions/<임무>/study.yaml` |
| 비행 순서, 속도 ramp | `psi_vtol/profile.py` (시뮬레이션과 ROS 2 노드가 함께 씀) |
| 공력·추진 손실 수식 | `simulation/gazebo/AeroPhysics.hh` |
| PX4 토픽 이름 | `ros2/ws/src/vtol_mission/vtol_mission/px4.py` |
| 임무 단계 | `ros2/ws/src/vtol_mission/launch/mission.launch.py`의 `STEPS` |

- 새 임무는 `missions/<이름>/` 폴더를 추가합니다.
- 코드와 주석은 영어로, 문서는 한국어로 씁니다.
- 고친 뒤에는 `bash simulation/docker_run.sh python3 -m pytest`를 돌리고, 비행 로직을 건드렸으면
  `bash simulation/docker_run.sh`로 한 번 비행시켜 봅니다.

## 출처

[PSI-vtol-team](https://github.com/devkyber/PSI-vtol-team)의 `year-end-flight` 브랜치(`c21c169`)에서
옮겼습니다. 시뮬레이션은 `year_end_flight/`에서, `mission_manager`와 `setpoint_mux`는
`ros2/ws/src/drone_control/`의 `supervision.py`와 `setpoint_mux.py`에서 왔습니다. Vision, RL,
고정익 경로 코드는 그 repo에 남아 있습니다.
