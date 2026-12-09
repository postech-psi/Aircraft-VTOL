# PX4 1.17 커스텀 소스 통합 키트 (검증 전)

**중요: 이것은 완성된 PX4 1.17 펌웨어(.px4)가 아닙니다.** 제공된 두 자료(`FlightTaskAuto.cpp`, `vtol_transition_prototype.zip`)의 원본을 보존하고, PX4 1.17.0 소스에 병합하는 자동화 도구입니다. 실제 1.17 환경에서 컴파일 또는 비행 검증한 결과는 아닙니다.

## Step 1 — Ubuntu 터미널에서 PX4 1.17.0 원본 준비

```bash
git clone --recursive https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
git fetch --tags
git checkout v1.17.0
git submodule update --init --recursive
```

실기체가 1.17.0 **정확한 릴리스가 아니라 1.17 개발/수정 빌드라면** 원본 커밋을 먼저 확인하고 이 스크립트를 수정하거나 별도의 3-way 병합을 해야 합니다.

## Step 2 — 이 키트 압축 해제

이 `README_KO.md`가 들어 있는 폴더에 `port_to_px4_1_17.py`와 `source_overlay/`가 함께 있어야 합니다.

## Step 3 — 소스 병합 시뮬레이션(원본 PX4는 변경하지 않음)

```bash
python3 /path/to/px4_1_17_port_kit/port_to_px4_1_17.py \
  --repo /path/to/PX4-Autopilot \
  --out /tmp/px4_1_17_stage
```

`/tmp/px4_1_17_stage/port_report.json`을 열어 `CONFLICT` 및 `FAILED` 상태가 **없는지** 확인하세요. 에러가 하나라도 있으면 절대 `--install`을 실행하지 마세요. `files/` 아래에 병합 결과를 보관합니다.

## Step 4 — 검토 후 소스 설치

```bash
python3 /path/to/px4_1_17_port_kit/port_to_px4_1_17.py \
  --repo /path/to/PX4-Autopilot \
  --out /tmp/px4_1_17_stage \
  --install
```

이 명령은 *충돌이 없을 때만* 1.17 checkout 파일을 수정합니다. Pixhawk에 펌웨어를 쓰거나 Jetson에 변경을 적용하지는 않습니다.

## Step 5 — 소스 차이 검토

```bash
cd /path/to/PX4-Autopilot
git diff --check
git status --short
git diff -- src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp \
  src/modules/vtol_att_control/standard.cpp
```

## Step 6 — 보드 확인 후 빌드

먼저 QGC로 Pixhawk의 **정확한 보드 및 FMU 타깃**을 확인하세요. 빌드 타깃은 예시일 뿐입니다.

```bash
# 예시: 실제 보드가 FMUv3임을 확인한 경우에만
make px4_fmu-v3_default
```

빌드 오류·펌웨어 이미지 크기·전환 및 착륙 동작의 안전 검증을 수행해야 합니다. **1.15 SITL에서 성공한 것만으로 1.17 실기체 적용 가능 판정 불가**입니다. 우선 1.17 SITL 및 프로펠러 제거 지상 시험을 진행하세요.

## Step 7 — 펌웨어 업로드

검증된 `.px4`가 생성되고 보드 타깃이 확인되면, 프로펠러 제거·배터리 분리·파라미터 백업 후 QGC `Vehicle Setup → Firmware → Advanced settings → Custom Firmware file`로 업로드합니다.

## 추가 유의사항

- `VtolMcAssistStatus.msg`는 PX4 내부 uORB 메시지이며, Jetson ROS 2로 보내려면 `dds_topics.yaml`, `px4_msgs` 동기화 및 Micro XRCE-DDS 브리지 설정을 별도 검토해야 합니다.
- `FlightTaskAuto.cpp`는 자동 비행 경로의 착륙 로직이며, ROS 2 Offboard 모드의 착륙 setpoint에는 그대로 적용되지 않을 수 있습니다.
- 새 `VT_PSI_*` 파라미터의 동작과 pusher 출력 매핑은 설정 후 지상 검증이 필요합니다.
- 이 키트의 목적은 **원본 변경 보존과 이식 충돌 탐지**이며, 비행 안전성의 인증이 아닙니다.

공식 문서:
- https://docs.px4.io/v1.17/en/dev_setup/building_px4
- https://docs.px4.io/v1.17/en/config/firmware
- https://docs.px4.io/v1.17/en/middleware/uorb
- https://github.com/PX4/PX4-Autopilot/releases/tag/v1.17.0
