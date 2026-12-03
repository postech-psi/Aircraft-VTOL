# VTOL 작업 인수인계 패키지 (2026-12-04)

이 zip 하나로 지금까지의 코드, 비행 기록, 분석을 그대로 이어받아 작업할 수 있습니다.
**먼저 이 파일을 읽고, 다음으로 `HANDOFF_20261204_KO.md`를 읽으세요.**

## 1. 지금 상황 3줄

1. **미션 4(멀티콥터 + 푸셔 보조 직진)는 실기체에서 잘 됩니다.** 12/4 01:09에 3 → 5 → 7 m/s, 100 m 직진 후 착륙했습니다.
2. **천이는 지금 하드웨어로는 불가능합니다.**
   - 푸셔 순가속이 0.5 m/s²로, 모델 가정의 11%입니다.
   - 대기속도 센서가 로터 후류를 재고 있습니다.
   - 질량을 모릅니다.
3. **바로 할 일:** 저울로 기체 무게 측정, 날개 시위 측정, 푸셔 정적 추력 실측. 자세한 내용은 아래 5장에 있습니다.

## 2. 폴더 구성

| 폴더/파일 | 내용 |
|---|---|
| `HANDOFF_20261204_KO.md` | **본문.** 기체·젯슨 상태, 바꾼 코드, 비행 기록, 분석, 다음 할 일, 자주 쓰는 명령 |
| `PSI-vtol-team/` | 젯슨 코드 저장소(git 이력 포함). 브랜치 `jetson-snapshot-2026-12-02`. ROS 패키지는 `ros2/ws/src/drone_control` |
| `PSI-vtol-team/ros2/ws/src/drone_control/MISSION4_README_KO.md` | 미션 4 현장 사용법: 실행, 단계 바꾸기, 비상 명령 |
| `analysis/` | 분석 문서(`2026-11-30_*`, `2026-12-03_*`, `2026-12-04_vehicle_id.md`), 스크립트, ULog 4개, 젯슨 비행 기록(bag), 파라미터 백업 |
| `analysis/scripts/` | `vehicle_id.py`(기체 식별), `ulog_pusher_step.py`, `ulog_timeseries.py`, `fake_px4_mc.py`(가짜 PX4), `sim_mission4.sh`(가짜 PX4로 미션 4 전체 시험) |
| `firmware/thrust_map_MC_20261203/` | 리프트 모터 벤치 추력 곡선(`thrust_anchors.csv`), MC 매핑 파라미터, 펌웨어 패치. `.px4` 파일은 이전 배포본이니 아래 주의 참고 |
| `firmware/px4-changes/` | PX4 1.17 수정사항 패치(피치 수정 포함) |
| `firmware/dtc/` | DTC 관련 PX4 패치와 소스 아카이브 |
| `firmware/px4_1_17_port_kit/`, `firmware/px4_v117_mc_mapping_only.patch` | 1.17 포팅 도구, MC 매핑 단독 패치 |
| `testbench_code/` | 모터 추력 벤치(HX711 load cell) 코드. 가상환경(.venv)과 측정 원본(data)은 빠져 있습니다 |

**주의: 현재 기체에 올라간 펌웨어**는 팀원이 만든 DTC 빌드(젯슨 `~/PX4-Autopilot-1.17-dtc`, 12/3 22:36)입니다. `firmware/`의 `.px4` 파일은 그 이전 배포본이니 확인 없이 플래시하지 마세요.

## 3. 처음 설정 (노트북)

### 코드 저장소

`PSI-vtol-team/`는 git 저장소 그대로입니다. 이 브랜치는 **아직 GitHub에 올리지 않았습니다.**

```bash
cd PSI-vtol-team && git log --oneline -8
```

GitHub에 올리려면 팀과 상의한 뒤 별도 브랜치로 push하세요. `main`에 직접 올리지 마세요.

```bash
git push origin jetson-snapshot-2026-12-02
```

### 분석 환경 (ULog)

```bash
python3 -m venv ~/ulogenv && ~/ulogenv/bin/python -m pip install pyulog numpy
```

```bash
~/ulogenv/bin/python analysis/scripts/vehicle_id.py analysis/ulog/*.ulg
```

### 젯슨 접속

접속 정보(Tailscale 주소, 계정, SSH 키)는 이 zip에 넣지 않았습니다. 팀 채널에서 받으세요.

- 컨테이너: `ros2-vision`
- 컨테이너의 `/workspace/ros2`가 호스트의 `~/PSI-vtol-team/ros2`입니다.

## 4. 작업 이어가기

### A. 미션 4 비행

`MISSION4_README_KO.md`와 `HANDOFF` 8장을 순서대로 따르세요. 착륙 직후 젯슨 컨테이너에서 다음을 실행하면 비행 요약이 나옵니다.

```bash
ros2 run drone_control flight_report
```

### B. 코드 수정 → 시험 → 젯슨 반영

1. **노트북에서 수정하고 커밋합니다.** 대상은 `PSI-vtol-team/ros2/ws/src/drone_control/...`입니다.
2. **젯슨에 복사합니다.** 컨테이너 안 파일은 root 소유라 `docker cp`를 씁니다. 먼저 백업하고, 두 사람이 동시에 올리지 않도록 서로 알려 주세요.
   ```bash
   scp drone_control/mission4_mc_pusher.py psi@<젯슨>:/tmp/
   ```
   ```bash
   ssh psi@<젯슨> 'docker exec ros2-vision cp /workspace/ros2/ws/src/drone_control/drone_control/mission4_mc_pusher.py /workspace/ros2/mission4_mc_pusher.py.bak && docker cp /tmp/mission4_mc_pusher.py ros2-vision:/workspace/ros2/ws/src/drone_control/drone_control/'
   ```
3. **빌드합니다.** 두 install 폴더를 모두 빌드해야 합니다.
   ```bash
   ssh psi@<젯슨> 'docker exec ros2-vision bash -c "cd /workspace/ros2/ws && source /opt/ros/humble/setup.bash && colcon --log-base log_v117 build --build-base build_v117 --install-base install_v117 --packages-select drone_control && colcon build --packages-select drone_control"'
   ```
4. **가짜 PX4로 미션 전체를 시험합니다.** 도메인 77에 localhost 전용이라 실기체와 섞이지 않습니다.
   ```bash
   scp analysis/scripts/fake_px4_mc.py analysis/scripts/sim_mission4.sh psi@<젯슨>:/tmp/
   ```
   ```bash
   ssh psi@<젯슨> 'docker cp /tmp/fake_px4_mc.py ros2-vision:/tmp/ && docker cp /tmp/sim_mission4.sh ros2-vision:/tmp/ && docker exec ros2-vision bash /tmp/sim_mission4.sh 110'
   ```
   - 느린 기체를 흉내 내려면 끝에 `-p forward_cap_mps:=5.0`을 붙입니다.
   - 시험이 끝나면 `/workspace/ros2/flight_bags/`에 생긴 시험용 bag을 지우세요.
   - `sim_mission4.sh`는 기존 시험 절차를 스크립트로 묶은 것입니다. 젯슨이 꺼져 있어서 스크립트 형태로는 아직 실행해 보지 못했습니다.
5. Pixhawk를 재부팅하거나 플래시한 뒤에는 젯슨 호스트에서 `docker restart microxrce-agent`를 해야 합니다.

### C. 미션 4 속도 단계 바꾸기

`config/transition_hardware_profiles.json`의 `"4"` → `parameters`를 고치면 됩니다. 항목은 `speed_steps_mps`, `step_holds_s`, `acceleration_mps2`, `brake_deceleration_mps2`, `max_forward_distance_m` 등입니다. 미션 코드는 속도 단계가 8 m/s를 넘으면 시작을 거부합니다. 10~12 m/s를 시험하려면 다음을 바꿔야 합니다(HANDOFF 6장 1단계 참고).
- `mission4_mc_pusher.py`의 속도 상한 검사
- PX4 `MPC_XY_VEL_MAX`(현재 8)
- `VT_FWD_THRUST_SC`

## 5. 다음 할 일 (우선순위)

1. **기체 무게(배터리 포함)와 날개 시위를 측정합니다.**
   - `analysis/2026-12-04_vehicle_id.md`의 B 표와 HANDOFF 7장의 천이 속도 표가 하나의 값으로 확정됩니다.
2. **벤치를 재검증하고 푸셔를 실측합니다.**
   - 추력 방향으로 알고 있는 추를 걸어 교정을 확인합니다.
   - 측정 중 전압을 기록합니다.
   - 푸셔는 단독으로 한 번, 기체에 장착한 상태로 한 번 측정합니다.
   - 지금 푸셔 표(`VT_PSH_T*`)는 실측값이 아닙니다.
3. **대기속도 센서를 정비합니다.** 피토관을 로터 후류 밖으로 옮기고, blow test를 하고, 차압 기록률을 올립니다.
4. **`SDLOG_PROFILE=25`로 바꿉니다.** 호버 중 롤·피치·요를 짧게 툭 쳐 주는 기동을 하면 관성과 모터 시정수를 식별할 수 있습니다. 지금은 액추에이터 로그가 10 Hz라 불가능합니다.
5. **요 트림을 점검합니다.** 대각선 모터 차이가 10~23%이니 모터 마운트 기울기를 봐야 합니다.
6. 위 항목이 끝난 뒤에 HANDOFF 6장의 1단계(10~12 m/s), 그다음 2단계(천이)로 넘어갑니다.

## 6. 안전 규칙 (지금까지 지킨 것)

- `VT_ARSP_TRANS`가 7 m/s로 실속보다 훨씬 낮습니다. **고치기 전에는 천이(`4 DTC` 포함)를 시도하지 마세요.**
- DTC 모델 `hardware_airframe_mission4.json`의 `validated: false`는 그대로 두세요. 이 값이 시작을 막는 것이 맞는 동작입니다.
- 파라미터를 바꾸기 전에 QGC나 SiK로 백업하세요. 백업은 `analysis/params/`에 있습니다.
- 펌웨어 플래시는 팀 합의 후에만 합니다.
- 젯슨에서 시험할 때는 반드시 `ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1`을 씁니다.
