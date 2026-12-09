# Mission 4: 멀티콥터 직진 + 푸셔 보조 시험 (12/3 기준)

PX4는 끝까지 **멀티콥터 모드**입니다. 천이 명령(`DO_VTOL_TRANSITION`)을 한 번도 보내지 않습니다.
젯슨은 "앞으로 천천히 가라"고만 명령하고, 푸셔는 펌웨어의 PSI 기능(`VT_PSI_MC_ONLY=1`)이 돌립니다.

12/3 기준 기체(펌웨어·파라미터)와 젯슨(코드·빌드) 모두 바로 비행할 수 있는 상태입니다.

## 비행 순서

| 단계 | 내용 | 기본값 |
|---|---|---|
| PRESTREAM | setpoint 미리 보내기 → safety READY → Offboard → ARM | |
| TAKEOFF | 천천히 상승 | 5 m, 0.6 m/s |
| HOVER | 제자리 정지 확인 | 3 s |
| FORWARD | 속도를 단계적으로 올림. 기체가 실제로 단계 속도의 85 %에 도달한 뒤부터 유지 시간을 셈 (8 s 안에 못 가면 다음 단계로). 마지막 7 m/s는 거리 제한까지 계속 유지 | 3 m/s 3 s → 5 m/s 3 s → 7 m/s 2 s 이상, 가속 1.0 m/s² |
| BRAKE | 실제 속도에서 1.5 m/s²로 감속 | 100 m 전에 멈추도록 약 79 m에서 감속 시작 |
| SETTLE | 멈춘 자리 유지 | 2 s |
| LAND | **멈춘 자리(약 91~96 m)에서 바로** PX4 LAND. 출발점으로 돌아오지 않음 | |

가짜 PX4로 젯슨에서 시험했습니다 (12/4 01시):

- 최고 속도 기체: 3 → 5 → 7 m/s (62 m에서 7 m/s 도달) → 78.8 m에서 감속 → 96 m에서 착륙. 전체 69 s.
- 5 m/s까지만 나가는 기체: 78.7 m에서 감속 → 91 m에서 착륙.
- 3.5 m/s까지만 나가는 기체: 86 m에서 착륙.

## 운동장 배치 (100 m × 60 m, 대각선 약 117 m)

- 기체를 한 모서리에서 약 5 m 안쪽에 놓고 **기수를 대각선 반대쪽 모서리로** 맞춥니다.
  미션은 이륙 순간의 기수 방향으로 직진합니다.
- 100 m 전에 멈추므로 반대쪽 모서리까지 10 m 이상 남습니다.
- 대각선 양 끝 근처는 옆 여유가 좁습니다. 옆으로 5 m 이상 벗어나면 감속·착륙합니다.
- **멈춘 자리(출발점에서 약 91~96 m)에 착륙합니다.** 반대쪽 모서리까지 약 20 m 남습니다. 다음 비행 전에 기체를 들고 와야 합니다.

| 지점 (지령 기준) | 거리 |
|---|---|
| 1~4 m/s 가속·유지 끝 | 약 45 m |
| 5 m/s 도달 | 약 55 m |
| 감속 시작 | 약 70 m |
| 정지 | 약 95 m |

## 시험 순서 (속도 단계 늘리기)

`speed_steps_mps`는 앞으로 가는 속도 목록입니다. 목록의 속도를 차례로 `step_holds_s`만큼 유지한 뒤 멈추고 그 자리에 착륙합니다.
12/4 첫 비행(1~5 m/s)에서 문제없이 날고 돌아왔으므로, 이제 기본은 낮은 속도를 빼고 2 m/s씩 올리는 `[3, 5, 7]`입니다.

| 비행 | 단계 | 최고 속도 | 정지 위치 (대략) |
|---|---|---|---|
| 0 | 지상: 프롭 없이 QGC Actuators에서 푸셔(MAIN5) 회전 확인 | | |
| 1 (12/4 00:11) | `[1, 2, 3, 4, 5]`, 각 3 s | 5 m/s 명령 (실제는 못 미침) | 39 m에서 감속 |
| 2 | `[3, 5, 7]`, 3 s / 3 s / 2 s 이상 (기본) | 7 m/s | 약 91~96 m에 착륙 |

비행마다 착지 후 `ros2 run drone_control flight_report`로 단계별 실제 속도·피치·푸셔를 확인합니다 (아래 "비행 기록과 현장 분석"). 더 자세히는 ULog의 `vtol_mc_assist_status`(푸셔 throttle, inhibit flag).
특히 푸셔가 켜졌다 꺼졌다 반복하는지 봅니다 (아래 펌웨어 참고).

**단계 바꾸는 법** (컨테이너 안, 빌드 불필요, 다음 START부터 적용. 다시 빌드하면 기본값으로 돌아감):

```bash
python3 - "[3.0, 5.0]" "[3.0, 3.0]" <<'EOF'
import json, sys
for i in ('install_v117', 'install'):
    p = f'/workspace/ros2/ws/{i}/drone_control/share/drone_control/config/transition_hardware_profiles.json'
    d = json.load(open(p)); q = d['4']['parameters']
    q['speed_steps_mps'] = json.loads(sys.argv[1]); q['step_holds_s'] = json.loads(sys.argv[2])
    json.dump(d, open(p, 'w'), indent=2); print(p, q['speed_steps_mps'], q['step_holds_s'])
EOF
```

첫 번째는 속도, 두 번째는 단계별 유지 시간입니다 (개수가 같아야 함). 기본값으로 되돌리려면 `"[3.0, 5.0, 7.0]" "[3.0, 3.0, 2.0]"`.

## 이상할 때 (자동)

| 상황 | 동작 |
|---|---|
| 앞으로 못 감 (지령 속도의 30% 미만이 6 s) | `NO_FORWARD_PROGRESS` → 감속 → 그 자리 착륙 |
| 기울기 30° 초과 0.5 s | 감속 → 착륙 |
| 고도 오차 1.5 m 초과 0.5 s | 감속 → 착륙 |
| 직선에서 옆으로 5 m 초과 0.5 s | 감속 → 착륙 |
| `/mission/abort` 수동 중단 | 감속 → 착륙 |
| 조종기로 모드 전환 (Offboard 해제) | 젯슨은 손을 뗌. 조종사가 조종 |
| 젯슨 텔레메트리 끊김 / 젯슨 꺼짐 | 1 s 뒤 PX4 Offboard-loss failsafe → 착륙 (`COM_OBL_RC_ACT=4`) |
| safety 기울기 40° / 각속도 120°/s 초과 | safety 비상: 멈춤 → 출발점 복귀 → 착륙 |
| `/mission/emergency "LAND NOW"` | safety 비상 착륙 |

## 비행 전 체크

1. Pixhawk USB를 뽑습니다.
2. 기체 전원을 넣은 뒤 젯슨 호스트에서 PX4 연결을 확인합니다. 60 이상이면 정상:

```bash
docker exec ros2-vision bash -c "source /opt/ros/humble/setup.bash; ros2 topic list | grep -c fmu"
```

3. 0이면 agent를 재시작합니다. `UXRCE_DDS_RX_TO=-1`이라 PX4가 agent 재시작 후 스스로 다시 붙지 않습니다
   (Pixhawk 재부팅으로도 안 붙음. 12/3에 여러 번 겪음):

```bash
docker restart microxrce-agent
```

4. GPS가 잡혀야 시작합니다. 그 전에는 `/mission4/status`가 `WAIT_TELEMETRY`입니다.

## 실행

```bash
docker exec -it ros2-vision bash
```

```bash
source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install_v117/setup.bash
```

```bash
ros2 launch drone_control mission_system.launch.py
```

다른 터미널에서 (같은 source 후) 시작합니다. 선택기가 safety·mux·mission 노드를 띄우고,
지상·DISARM·READY가 3 s 안정되면 START를 보냅니다:

```bash
ros2 topic pub --once /mission/start std_msgs/msg/String "{data: '4'}"
```

`ros2 run drone_control mission4_mc_pusher`만 단독 실행하면 안 됩니다. safety·mux가 없어 PX4에 명령이 안 갑니다.

## 비행 중 명령

중단 (감속 → 그 자리 착륙):

```bash
ros2 topic pub --once /mission/abort std_msgs/msg/String "{data: 'ABORT'}"
```

비상 착륙 (safety가 맡음):

```bash
ros2 topic pub --once /mission/emergency std_msgs/msg/String "{data: 'LAND NOW'}"
```

상태:

```bash
ros2 topic echo /mission4/status
```

```bash
ros2 topic echo /safety/ready
```

`/safety/ready`가 `BLOCKED|...`이면 뒤에 적힌 항목(VEHICLE_STATUS, ATTITUDE_OR_RATES, LOCAL_POSITION)의
PX4 토픽이 안 들어오는 것입니다. 위 "비행 전 체크" 2~3번을 하세요.

## 펌웨어와 파라미터

**펌웨어 (12/3 23시 USB 플래시):** 팀원 DTC 빌드 (젯슨 `~/PX4-Autopilot-1.17-dtc`, 12/3 22:36, sha256 `73dbe142…90e9`).
피치 수정 + 추력 맵 + DTC가 모두 들어 있어서, **USB 플래시 없이 SiK로 파라미터만 바꿔** mission 4와 4 DTC를 오갑니다.

| 파라미터 | mission 4 (지금 설정) | 4 DTC (팀원 미션, 원래 값) |
|---|---|---|
| `VT_PSI_MC_ONLY` | 1 | 0 |
| `VT_FWD_THRUST_EN` | 1 | 4 |
| `VT_PSI_ARSP_MAX` | 0 | 12 |
| `VT_DTC_EN` | 0 | 1 |

mission 4 값의 이유:

- `VT_PSI_MC_ONLY=1`: 멀티콥터 유지 + 푸셔 보조 켜기.
- `VT_FWD_THRUST_EN=1`: 4는 `MPC_LAND_ALT1`(10 m) 아래에서 푸셔를 끕니다. 5 m 시험이면 푸셔가 절대 안 돕니다. 1은 LAND 때만 끕니다.
- `VT_PSI_ARSP_MAX=0`: 0보다 크면 대기속도 값이 없을 때 푸셔를 막습니다 (11/30 로그에서 36~49% 구간이 대기속도 없음). 지상속도 5 m/s 이하라 과속 제한 불필요.
- `VT_DTC_EN=0`: DTC 안전 로직과 출력 덮어쓰기가 MC 비행에서 작동하지 않습니다.

그 밖에 알아둘 것:

- `VT_MAP_EN` / `VT_MAP_MC` / `VT_MAP_PSH` = 1 / 15 / 5 (추력 맵 켜짐). 이 DTC 빌드는 기체 파일에 이 기본값이 없어서
  플래시 후 0이 되었고, 직접 다시 넣었습니다. **다시 플래시하면 꼭 확인하세요.**
- 나머지 DTC 파라미터 8개(`VT_DTC_CMIN`, `G_LIM` 등)는 펌웨어 기본값이 원래 값과 같습니다.
- 이 빌드는 `VT_DTC_EN`과 무관하게, MC_ONLY에서 기수가 1° 이상 들리면(감속 등) 푸셔를 바로 0으로 끕니다.
- **`VT_FWD_THRUST_SC`: 0.7 → 2.0 (12/4 01시 SiK로 바꿈, 기체에서 2.0 확인).**
  - MC_ONLY에서 펌웨어는 요청 피치(기수 내림)를 `푸셔 throttle = -sin(피치) × SC`로 바꾸고, 그만큼 피치를 없앱니다.
  - 0.7이면 "푸셔 70 %가 기체 무게만큼 민다"고 가정하는 셈입니다. 그래서 기수는 수평이 되는데 실제 푸셔 힘은 그보다 훨씬 약해서 느리게 가속합니다 (12/4 첫 비행: 5 m/s 명령에 39 m 지점에서 감속).
  - 2.0이면 푸셔 최대(0.9)가 약 27° 피치만 대신하고, 그보다 큰 요청은 기체가 멀티콥터처럼 기울여서 냅니다.
  - 비행 후 `flight_report`의 pusher·pitch를 보고 조정합니다. 푸셔가 0.9에 붙어 있으면 더 키우고, 속도가 넘치거나 흔들리면 줄입니다.
  - 0이면 푸셔가 꺼집니다.
- 그대로 두는 값: `COM_OBL_RC_ACT=4` (Offboard 끊기면 착륙).

`VT_FWD_THRUST_SC` 바꾸는 법 (기체 전원 켜고 DISARM 상태):

- QGC: Parameters에서 `VT_FWD_THRUST_SC`를 찾아 `2.0`으로 저장. 재부팅은 필요 없습니다.
- 또는 SiK가 꽂힌 Mac에서:

```bash
/private/tmp/claude-501/mavtools/venv/bin/python /private/tmp/claude-501/mavtools/pset.py /dev/cu.usbserial-D30B0MA3 VT_FWD_THRUST_SC:f:2.0
```
- SiK: `MAV_0_CONFIG=101`(TELEM1), 57600. 펌웨어는 USB로만 올라갑니다 (부트로더가 USB만 받음).

백업:

- 바꾸기 전 전체 파라미터: `vtol-jetson/analysis/params/vtol_before_mission4_20261203.params` (QGC에서 Load)
- 지금 상태: `vtol-jetson/analysis/params/vtol_after_dtc_flash_20261203.params`
- 피치 수정만 있는 펌웨어 (DTC 없음): 젯슨 `~/px4_firmware_backup/PSI_PX4_1.17_V6C_thrustmap_pitchfix_20261203.px4`

## 바뀐 코드 (`drone_control`)

`install_v117`과 `install` 둘 다 빌드돼 있습니다. 기존 미션 동작은 그대로입니다.

| 파일 | 내용 |
|---|---|
| `drone_control/mission4_mc_pusher.py` | 새 mission 4 노드 |
| `config/transition_hardware_profiles.json` | `"4"` → 새 노드 (운동장 대각선 설정). `"4 DTC"`는 팀원 설정(`hardware_airframe_mission4.json`, 5 m/s) |
| `launch/transition_hardware_profile.launch.py` | 미션별 safety 설정 적용. yaml(`safety:` 범위)이 launch 값을 덮어쓰던 버그 수정 (전에는 `BLOCKED\|DTC_MODEL_UNVALIDATED`로 시작 불가) |
| `drone_control/dtc_safety.py` | DTC를 끄면 기본 텔레메트리로 `/safety/ready` READY (전에는 READY가 안 나와 어떤 미션도 시작 불가) |
| `drone_control/safety.py` | 0.3/0.4 g 가속도 제한을 천이 중에만 적용 (MC 비행 중 진동·돌풍으로 비상 걸리는 것 방지) |
| `drone_control/hardware_mission_router.py` | `4 DTC` 추가, START 후 60 s 안에 ARM 안 되면 미션 닫기 |
| `setup.py` | `mission4_mc_pusher`, `flight_report` 실행 파일 등록 |
| `drone_control/flight_report.py` | 비행 기록 요약 (아래 "비행 기록과 현장 분석") |

되돌리기: 젯슨 `~/drone_control_backup_20261203_mission4/`.

**주의:** 12/3에 두 사람이 같은 시간에 젯슨 코드를 올려서 프로필 파일이 한 번 덮어써졌습니다 (복구함). 올리기 전에 서로 알려 주세요.

## 비행 기록과 현장 분석

mission 4는 START를 누르면 젯슨이 자동으로 rosbag을 기록합니다. 착지와 DISARM 후 미션이 닫히면 기록도 끝납니다. 따로 할 일은 없습니다.

- 위치: 젯슨 `~/PSI-vtol-team/ros2/flight_bags/m4_<한국시간>/`. 컨테이너 안에서는 `/workspace/ros2/flight_bags/`
- 내용:
  - PX4: 위치·속도, 자세, 상태, 착지, failsafe, 대기속도, 바람, 배터리, GPS, DTC 상태(`debug_array`: 푸셔·리프트·피치 setpoint), 명령 ack
  - 우리가 보낸 setpoint·명령
  - mission4·safety 상태, abort·비상 명령
- 크기: 약 2 MB/분

착지 후 바로 (컨테이너 안에서):

```bash
ros2 run drone_control flight_report
```

가장 최근 기록을 요약합니다:

- 단계 시간
- 속도 단계별 명령 속도와 실제 속도(마지막 2 s 평균, 최대)
- 피치, 피치 setpoint, 푸셔, 리프트, 대기속도
- abort·비상 이벤트

다른 기록을 보려면 경로를 붙이고, `--csv`를 붙이면 `summary.csv`(시계열)도 만듭니다.

```bash
ros2 run drone_control flight_report /workspace/ros2/flight_bags/m4_20261204_xxxxxx --csv
```

노트북으로 가져오기:

```bash
scp -r psi@100.69.101.29:~/PSI-vtol-team/ros2/flight_bags/m4_20261204_xxxxxx .
```

푸셔 값은 펌웨어가 계산한 푸셔 명령입니다. 기수가 1° 넘게 들리거나(감속) 착지 상태이면 펌웨어가 그 뒤에 0으로 자르므로, 감속 중에는 실제보다 높게 보일 수 있습니다.

`metadata.yaml`이 없다고 나오는 경우:

- 기록이 아직 진행 중입니다 (미션이 안 닫힘).
- 미션이 닫혔는데도 없으면 `ros2 bag reindex <경로> -s sqlite3`로 복구합니다.

## 주요 파라미터 (`mission4_mc_pusher`)

| 이름 | 기본 | 설명 |
|---|---|---|
| `altitude_m` | 5.0 | 시험 높이 (출발점 기준) |
| `speed_steps_mps` | [3, 5, 7] | 속도 단계 |
| `step_holds_s` | [3, 3, 2] | 단계별 유지 시간 (기체가 실제로 그 속도에 도달한 뒤부터). 단계 개수와 같아야 함 |
| `hold_last_until_limit` | true | 마지막 단계 속도를 거리 제한까지 유지 |
| `acceleration_mps2` | 1.0 | 가속 |
| `brake_deceleration_mps2` | 1.5 | 감속 |
| `reach_fraction` | 0.85 | 실제 속도가 단계의 이 비율에 닿으면 유지 시간 시작 |
| `step_reach_timeout_s` | 8.0 | 그 속도에 못 닿아도 이 시간 뒤 다음 단계 |
| `max_forward_distance_m` | 100 | 이 거리 전에 멈추도록 감속 |
| `return_to_start` | false | false: 멈춘 자리에 착륙 / true: 출발점으로 돌아와 착륙 |
| `return_speed_mps` | 2.5 | 복귀 속도 |
| `max_tilt_deg` | 30 | 넘으면 감속·착륙 |
| `max_altitude_error_m` | 1.5 | 넘으면 감속·착륙 |
| `max_cross_track_m` | 5.0 | 넘으면 감속·착륙 |
| `no_progress_s` | 6.0 | 이만큼 못 따라가면 감속·착륙 |
| `max_lead_m` | 3.0 | 목표점이 기체보다 이 이상 앞서지 않음 |

## 코드를 젯슨에 다시 올릴 때

파일이 root 소유라 컨테이너를 통해 복사합니다 (sudo 불필요). 먼저 백업:

```bash
cp -r ~/PSI-vtol-team/ros2/ws/src/drone_control ~/drone_control_backup_$(date +%Y%m%d_%H%M)
```

새 코드가 있는 `ros2/ws/src` 폴더에서:

```bash
docker cp ./drone_control/. ros2-vision:/workspace/ros2/ws/src/drone_control/
```

컨테이너 안에서 빌드 (두 install 모두):

```bash
cd /workspace/ros2/ws && source /opt/ros/humble/setup.bash && colcon --log-base log_v117 build --build-base build_v117 --install-base install_v117 --packages-select drone_control && colcon build --packages-select drone_control
```
