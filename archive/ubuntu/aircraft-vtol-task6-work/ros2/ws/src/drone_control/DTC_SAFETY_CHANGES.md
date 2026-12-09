# 조종면 없는 Standard VTOL — 천이 안전/DTC 추가 (2026-10-06)

## 이번 변경의 범위

기존 `safety.py`, `generator_tracking.py`, waypoint·왕복 상태·기존 함수명은 유지했다. 기존 비상 MC 복구 → 감속/안정화 → ARM 때 저장한 시작점으로 복귀 → NAV_LAND 순서도 유지했다. `q_safety.py`와 다른 q 코드에는 이번 변경을 적용하지 않았다.

이전 ROS 감시만으로 할 수 없던 실제 천이 freeze와 출력 완화는 PX4 `standard.cpp`에 연결했다. `mission_system.launch.py`에는 이미 safety 실행이 있으므로 launch 파일을 다시 바꾸지 않아도 새 기능이 실행된다. ROS 패키지와 PX4를 **각각 다시 빌드**해야 한다. 실행 중인 펌웨어/ROS 바이너리에 자동으로 적용하거나 ARM/비행을 실행하지 않았다.

## 한글 문서의 항목을 반영한 동작

| 조건 | 처리 |
|---|---|
| 추가 가속도 0.3G 초과 또는 작은 자세 진동 | MC/FW blend 진행, pusher 목표 증가, pitch ramp를 최대 0.5초 freeze |
| 추가 가속도 0.28G 아래에서 0.2초 안정 | freeze 해제, 출력 필터를 거쳐 천이 재개 |
| freeze 후 안정되지 않음 | MC/FW 모델 복구 가능성, 추진/전원/allocator 상태, 예측 여유를 비교 |
| MC 복구 가능 | soft abort: 현재 출력에서 수직 collective·pusher·MC authority를 완화하며 MC 복구 |
| 늦은 FRONT 천이에서 FW 여유가 더 크고 필요한 출력 변경이 더 작음 | 0.3G 이하이고 FW 계통이 정상일 때 FW commit; 양쪽 가능하면 margin 0.1·변경량 0.05 차이도 요구 |
| FW만 모델상 복구 가능 | 0.3G 이하의 경미한 불안정에서 FW commit |
| 추가 가속도 0.4G 초과, 지정 구간 거리 부족, 데이터 유효성 상실 | MC 복구 가능하면 hard MC recovery 우선. FW commit으로 이 조건을 무시하지 않음 |
| pusher ESC failure/온라인 상태 이상/요구 출력이 있는데 RPM 0 지속 | pusher 즉시 off. 정상 pusher의 감속은 rate/jerk 제한 적용 |
| lift motor/전원/MC torque 제어가 정상임을 확인할 수 없음 | 조종면 없는 기체에서는 MC와 FW 모두 rotor torque가 필요하므로 FW도 정상이라고 간주하지 않음. MC 강제 명령 대신 PX4 native failsafe에 인계 |
| 정상 MC 복구 확인 | 출력 blend와 감속/자세 안정화가 끝난 뒤 기존 시작점 복귀·착륙 |
| FW commit 확정 | PX4 FW LOITER 요청. 실제 FW+LOITER 확인 전까지 forward setpoint 유지. 이 예외에서는 MC로 착륙할 수 없으므로 자동 home landing을 강제하지 않음 |
| PX4 quad-chute | 기존 최후 안전 계층 그대로 유지. 정상 출력 완화보다 native quad-chute 우선 |

Freeze는 목표 출력 증가를 즉시 멈춘다. 정상 천이/soft recovery의 collective 및 pusher 출력에는 기본 rate 0.3/s, rate 변화 0.6/s² 제한을 둔다. MC authority와 모터 collective는 별개다. authority 1이 모터 출력 100%를 뜻하지 않는다. native quad-chute와 고장 pusher 차단은 연속 출력 완화의 예외다.

**0.3G는 중력 1G를 제외한 가속도 벡터의 크기 제한**이다. `a_extra = a_specific_body + R_NED_to_body [0,0,g]`, `G_extra = norm(a_extra)/g`를 사용한다. 축별 ±0.3G와 같은 정의가 아니다. 모델의 가속도 제약과 실시간 감시/중단을 넣었지만 돌풍·모델오차·추력 지연으로 실제 0.3G를 절대 넘지 않는다고 보장할 수 없다. 0.4G 중단은 초과를 관측한 뒤 작동한다.

## 논문에서 읽고 가져온 것

1. [May, Milz, Looye (2024), Towards the Determination of the Dynamic Transition Corridor for Tandem Tilt-Wing Aircraft — 공개 전문](https://elib.dlr.de/205904/1/2024%20Aviation%20May.pdf), DOI [10.2514/6.2024-4417](https://doi.org/10.2514/6.2024-4417): 전문의 reachability 구성, 동역학, 제약, DFOG 및 경계 탐색을 읽었다. hover에서 출발하여 cruise에 도달 가능한 영역에, hover로 돌아갈 수 있는 영역을 추가하면 reversible corridor를 구성할 수 있다는 개념을 가져왔다.
2. 한글 파일 [7]에 해당하는 [May, Milz, Armanini (2026), Transition Corridor Estimation for a Tilt-Wing Aircraft with Optimal Control-based Reachability Analysis — DLR 초록](https://elib.dlr.de/222559/), DOI [10.2514/6.2026-2068](https://doi.org/10.2514/6.2026-2068): 초록만 확인 가능했다. 전진/후진 천이의 한계가 다르며, 후진에서는 항력·실속·수직 운동을 같이 봐야 한다는 점을 반영했다. 전문을 읽었다고 주장하지 않는다.
3. 한글 파일 [6]의 [Yue 등, Transition planning and control methods for a tilt-wing VTOL UAV](https://doi.org/10.1016/j.ast.2025.111265): 출판사 전문은 접근되지 않아 [저자 연구 소개](https://haifengyue.github.io/skytrans-vtol/)를 읽었다. DTC 안에서 계획하고 제어 권한을 단계적으로 넘기는 구성을 참고했다. DOI에는 2025가 있지만 출판 권호는 2026년이다.

세 연구의 틸트 각도·속도·G 한계는 우리 lift+cruise 기체에 복사하지 않았다. 아래 구현은 논문 DFOG/OCP/Hamilton–Jacobi solver의 재현물이 아니다.

## 우리 기체용 DTC 계산과 한계

`dtc_reachability.py`가 현재 TAS, 진행 방향 ground speed, 고도, 수직속도, pitch, rotor/pusher collective, 출력 변화율, 남은 거리를 사용한다. 양력·항력, rotor/pusher 응답 지연, 출력 rate/jerk, pitch rate를 적분하여 MC 및 FW terminal state에 도달하는 후보 feedback policy를 찾는다. 각 후보가 설정한 공력·추력·바람 불확실성의 **모든 꼭짓점**에서 제약을 만족해야 후보를 승인한다.

계산 결과는 `OVERLAP`, `MC_ONLY`, `FW_ONLY_COMMITTED`, `OUTSIDE_OR_UNKNOWN`으로 기록한다. FRONT 최초 승인은 FW 도달 후보와 MC 복구 후보가 모두 필요하다. 단순 `v²/(2a)` 거리 검사는 여전히 별도로 유지한다. **경로 길이와 DTC는 다른 조건**이다.

사용 식은 `q = rho Va²/2`, `CL = CL0 + CLalpha alpha`, `CD = CD0 + k CL²`, `L = q S CL`, `D = q S CD`이다. 종방향 pitch를 theta, 경로각을 gamma라고 할 때:

```
m ax = Tp cos(theta) - Tr sin(theta) - D - L sin(gamma)
m az = Tr cos(theta) + Tp sin(theta) + L cos(gamma) - mg
T_eff_dot = (T_cmd - T_eff) / tau
sqrt(ax² + az²) <= 0.3 g
```

수직 출력은 `L + Tr cos(theta) + Tp sin(theta) ≈ m(g + az_target)`으로 보충한다. wing lift가 증가해도 rotor 자세 제어에 필요한 collective floor는 남긴다.

이 계산은 **유한 개 정책과 이산 시간·불확실성 꼭짓점에 대한 후보 탐색**이다. 해를 못 찾았다고 물리적으로 반드시 복구 불가능한 것은 아니다. 반대로 꼭짓점을 모두 통과했다고 연속 불확실성 전체·시점 사이·6DOF 실제 항공기에서 안전이 증명되는 것도 아니다. roll/yaw moment, 관성·CG, 추력 배분 포화의 상세 6DOF 모델과 논문의 forward-reachable set 전체는 계산하지 않는다. 측면 이동·큰 roll/각속도는 종방향 모델의 입력 범위에서 제외한다. runtime allocator/자세 감시가 이를 보완하지만 완전한 DTC 인증이 아니다.

계산은 5Hz, 한 번에 0.15초 예산을 두고 결과를 0.35초 이후 폐기한다. PX4는 500ms decision watchdog을 따로 적용한다. 모델의 가정은 normalized collective가 실제 추력에 맞게 보정되어 있다는 것이다. `THR_MDL_FAC`, 실제 추력 곡선, MC/FW 자세/rate gain, 모터 배치와 spin 방향을 검증해야 한다.

## 수정/추가 파일

ROS `/home/seojin/drone_stack/ros2/ws/src/drone_control/`:

- `drone_control/safety.py`: 기존 함수에 DTC 감시/비상 분기 hook 추가. 기존 q_safety 함수명 유지.
- `drone_control/dtc_safety.py`: 모델 로드, FW/MC viability, 상태·건강 감시, freeze/commit/recovery, packet/log 생성.
- `drone_control/dtc_reachability.py`: ROS에 독립적인 종방향 예측/후보 탐색.
- `drone_control/generator_tracking.py`: fresh `/safety/ready` 확인 후 자동 OFFBOARD/ARM, 기존 waypoint와 상태·함수 유지.
- `drone_control/setpoint_mux.py`: `FW_RECOVERY` streaming 추가; `FW_LOITER`/`PX4_FAILSAFE`에서는 heartbeat 인계.
- `config/safety.yaml`, `config/generator_tracking.yaml`: `require_dtc_safety: true`.
- `config/dtc_airframe.json`: 입력해야 할 실제 기체 모델. 주어진 mass/wing area/예측 rotor 추력 포함. **validated=false**.
- `setup.py`, `package.xml`: JSON 설치와 ament_index_python 의존성.
- `tools/build_dtc_corridor.py`: 오프라인 grid 후보 계산. unsafe hole을 보간해 safe로 바꾸지 않음.
- `test/test_dtc.py`: 신규 합성 모델·실제 safety/mux callback 검사. 기존 transport 테스트에도 새 메시지 stub을 추가했으며 legacy behavior 검사는 DTC interlock을 끄고 수행한다.

PX4 `/home/seojin/drone_stack/px4/PX4-Autopilot/`:

- `src/modules/vtol_att_control/standard.cpp/.h`: 실제 상태/출력에 supervisor 연결, abrupt FRONT abort를 back-transition 경로로 변경.
- `src/modules/vtol_att_control/transition_safety.h`: standalone 상태 머신·출력 filter.
- `src/modules/vtol_att_control/vtol_att_control_main.h`: safety 전환 요청 helper.
- `src/modules/vtol_att_control/vtol_att_control_params.c`: 전용 parameter 추가.
- `src/modules/control_allocator/ActuatorEffectiveness/ActuatorEffectivenessStandardVTOL.cpp`: SF 옵션에서 FW로 가도 lift motor 정지 금지.
- `src/modules/mc_rate_control/MulticopterRateControl.cpp`: SF 옵션에서 FW 상태에도 MC rate controller integral 유지.
- `msg/DebugArray.msg`, `src/modules/uxrce_dds_client/dds_topics.yaml`: decision 입력을 `vtol_transition_safety` uORB alias로 분리; DebugArray wire layout은 그대로여서 px4_msgs 새 custom type은 필요 없음.
- `src/modules/logger/logged_topics.cpp`: 기본 ULog에 decision/status 추가.
- `src/modules/vtol_att_control/test/transition_safety_test.cpp`: standalone C++ 동작 검사.

기존 PX4 FW attitude controller가 만드는 body-rate 목표를 MC rate controller가 토크로 만들고 lift motor allocator에 전달한다. 조종면 없는 FW 상태에서도 자세 토크 권한을 유지하며, FW surface matrix 토크는 0으로 처리한다. 이것은 기체의 실제 moment/관성 및 actuator 성능 검증을 대신하지 않는다.

## 모델에서 아직 필요한 측정값

현재 mass 7kg, 주익 면적 0.425m²는 입력했다. `rotor_max_thrust_n=130.428445`는 첨부 eCalc T/W 1.9를 이용한 예측치이므로 실측 보정이 필요하다. 다음은 아직 알 수 없어 0/미검증 값으로 남겼다:

- 전진 모터의 속도별 최대 추력·추력 곡선, rotor/pusher response time constant.
- 익형/날개의 CL0, CLalpha, CLmax, 실속 받음각, CD0, induced drag와 측정 오차 범위.
- 사용 고도/기온의 rho 범위, 추력 오차, 바람 가속도 범위.
- 실제 FW 최소/최대 TAS와 여유, collective 보정, rotor attitude floor, pitch/rate controller 성능.
- 최종 6DOF 검증용 정확한 CG·관성·tail/body 공력·각 모터 추력/회전 방향.

미측정 값을 임의로 넣거나 `validated`만 true로 바꾸면 검증이 되지 않는다. 기본 파일은 정상적으로 오류 이유를 출력하고, safety 노드는 계속 실행되지만 자동 ARM/천이 준비 완료를 내지 않는다.

## 펌웨어 설정/실행 순서

새 PX4 기능은 `VT_DTC_EN=1`, `VT_DTC_SF_EN=1`에서 작동한다. 기본값 0은 기존 다른 기체에 영향을 주지 않기 위한 것이다. 설정은 재부팅이 필요하다. 여기서 실제 기체 parameter를 변경하거나 펌웨어를 flash하지 않았다.

| Parameter | 기본값 | 의미 |
|---|---:|---|
| VT_DTC_G_LIM / G_ABT | 0.3 / 0.4 | 추가 G 제한/중단 |
| VT_DTC_SLEW / JERK | 0.3 / 0.6 | normalized collective rate / rate 변화 |
| VT_DTC_FREEZE | 0.5 | 최대 freeze 초 |
| VT_DTC_CMIN | 0.15 | FW에서도 남길 lift collective floor, 실제 torque margin으로 검증 필요 |
| VT_DTC_PSH_FN | 105 | Motor5 pusher actuator function |

Lift motor는 Motor1..4(function101..104), pusher는 기본 Motor5(105)로 가정했다. ESC telemetry가 function별로 제공되고 online/failure/RPM 상태를 보고해야 한다. 모델과 실제 firmware의 slew/jerk/floor/freeze/G/pitch rate가 다르면 준비 완료를 내지 않는다. rotor RPM 0 판정은 on-demand 0.5초 이후 적용하며, RPM이 0보다 크다고 충분한 추력이 증명되는 것은 아니다.

실제 환경에서 필요한 순서는 모델 보정 → PX4 build/DDS 재생성 → ROS `colcon build --packages-select drone_control` → 설치환경 source → simulation fault injection → bench/HIL 검증이다. 기존 `surfaceless_firmware_confirmed`와 BACK corridor 길이 설정도 여전히 필요하다. 표준 Gazebo 모델의 조종면/모터·질량·공력 설정도 실제 기체와 맞춰야 한다.

ROS 실행 명령은 기존과 같다:

```bash
ros2 launch drone_control mission_system.launch.py
```

오프라인 계산 도구:

```bash
cd /home/seojin/drone_stack/ros2/ws/src/drone_control
python3 tools/build_dtc_corridor.py --model config/dtc_airframe.json --remaining 300 --output /tmp/dtc_grid.json
```

현재 기본 모델은 미완성이므로 이 명령은 누락된 측정값을 알려주며 계산을 거절한다. 합성 테스트 모델은 `test/fixtures/dtc_synthetic.json`에 별도로 두었다. 그 모델은 실기용 설정이 아니다.

## DDS/로그 계약

입력 `/fmu/in/vtol_transition_safety`, DebugArray id38100, name `VT_DTC_IN`:

`data[0]=version1`, `[1]=action(0 normal,1 freeze,2 softMC,3 hardMC,4 commitFW,5 critical)`, `[2]=sequence`, `[3]=plan kind`, `[4]=target speed`, `[5]=remaining`, `[6]=required`, `[7]/[8]=MC/FW witness+health`, `[9]=rotor target`, `[10]=pusher/pitch witness valid`, `[11]=pusher target`, `[12]=pitch target`, `[13]=model/state usable`.

입력 sequence는 새로운 상태 회신의 last accepted sequence부터 재개한다. NaN·오래되거나 미래 timestamp·잘못된 version/name/flags/ranges·중복 sequence는 거절한다. 입출력 topic을 분리하여 ROS 입력의 echo가 firmware status로 오인되지 않게 했다.

출력 `/fmu/out/debug_array`, id38101, name `VT_DTC_OU`: action/reason, native blend weights, 실제 pusher/rotor collective, extra G, enabled/SF flags, accepted sequence, mode, MC torque freshness, power/allocator/ESC health, motor failure mask, pitch, output rates, 실제 filter/G 설정. 실제 SF 자세 권한은 FW에서도 rotor torque 100% 경로로 유지되므로 native blend weight를 실제 자세 권한 감소로 해석하면 안 된다. ULog에 두 packet을 넣고 ROS `/safety/transition_debug`에 region/거리/모델 오류/선택 이유를 남긴다.

## 검증 결과와 남은 검증

기존 임무/adapter/safety 96개 + 신규 DTC/복구 35개, 총 **131개** unittest 통과. C++ freeze/resume/recovery/health/stale/native quad-chute/output rate·jerk 검사 통과. 변경된 Standard, vtol main, allocator, MC rate, logger translation unit을 기존 SITL compile flags(`-Wall -Wextra -Werror`)로 syntax 검사했다. 이 검사에서는 전체 build가 수행할 DebugArray alias 생성에 대응하는 임시 header 선언만 추가했다.

이 환경에는 ROS/colcon/px4_msgs 실행환경 및 완전한 PX4 build 도구가 없어서 **전체 firmware/DDS 빌드, 실제 ROS 통신, Gazebo/SITL 비행은 검증하지 못했다**. 이 결과를 실기 안전 보증이나 비행 허가로 해석하면 안 된다. 실제 모델/모터 mapping/ESC telemetry/gain을 채우고 SITL/HIL에서 G·출력·고도·실속·return/landing·통신 단절과 고장을 검증해야 한다.

원본 백업: /home/seojin/drone_stack/ros2/ws/src/drone_control/.safety_backups/dtc_20261006_154301
