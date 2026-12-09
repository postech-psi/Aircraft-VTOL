# Jetson 및 Pixhawk 6C 업데이트

이 패키지는 WSL의 drone_stack에서 시험한 비상착륙 변경과 PX4 v1.17.0용 자동착륙 패치를 담고 있습니다. 실기체 ULog의 PX4 식별자는 v1.17.0 태그의 d6f12ad1입니다. Downloads의 ThrustMap 이미지 식별자는 492322ac입니다. QGC MAVLink Console에서 현재 보드의 `ver all`을 확인하고 그 빌드의 커스텀 소스를 기준으로 삼으세요.

## Jetson의 ROS 2 코드

1. 압축을 Jetson에 옮겨 풉니다. 아래 명령은 `~/jetson_px4_v117_update`와 기존 `~/drone_stack` 경로를 기준으로 합니다. 미션 런치를 종료한 후 진행합니다.
2. 기존 Jetson의 px4_msgs를 현재 탑재 펌웨어의 메시지 정의와 맞춥니다. 공식 v1.17.0 정의와 비교하는 명령입니다. 불일치가 나오면 탑재 커스텀 소스의 정의와 비교하고, Jetson의 기존 커스텀 메시지가 있으면 보존합니다. 공식 펌웨어와 정의가 같은 경우 공식 px4_msgs의 release/1.17을 기준으로 사용합니다.

```bash
bundle=~/jetson_px4_v117_update
repo=~/drone_stack
python3 "$bundle/jetson/check_px4_msgs.py" "$repo/ros2/ws/src/px4_msgs"
```

공식 메시지 정의로 확인된 경우 아래 명령으로 후보를 별도 경로에 받아 검사할 수 있습니다. 검사가 성공하고 기존에 필요한 커스텀 메시지까지 보존한 뒤에만 Jetson의 기존 px4_msgs 소스를 백업 경로로 옮기고 검증한 소스를 workspace에 배치합니다. 커스텀 정의가 있으면 현재 Pixhawk 빌드의 정의를 사용하세요.

```bash
msg_candidate=$(mktemp -d "$repo/px4-msgs-v117.XXXXXX")
git clone --branch release/1.17 --depth 1 https://github.com/PX4/px4_msgs.git "$msg_candidate"
python3 "$bundle/jetson/check_px4_msgs.py" "$msg_candidate"
```

3. 메시지 정의를 확인한 뒤 현재 파일을 백업하고 소스만 복사합니다.

```bash
pkg="$repo/ros2/ws/src/drone_control"
backup=$(mktemp -d "$repo/jetson-safety-backup.XXXXXX")
for name in safety q_safety setpoint_mux q_setpoint_mux emergency_descent; do
  if [ -f "$pkg/drone_control/$name.py" ]; then
    cp -a "$pkg/drone_control/$name.py" "$backup/"
  fi
  cp "$bundle/jetson/drone_control/$name.py" "$pkg/drone_control/"
done
cp "$bundle/jetson/px4_v117_missions.launch.py" "$pkg/launch/"
```

4. Jetson의 기존 ros2-vision 컨테이너에서 Jetson용으로 빌드합니다. 이 신규 install overlay는 기존 설치를 덮어쓰지 않습니다.

```bash
docker exec -it ros2-vision bash
cd /workspace/ros2/ws
source /opt/ros/humble/setup.bash
colcon --log-base log_v117 build --build-base build_v117 --install-base install_v117 --packages-up-to drone_control
source install_v117/setup.bash
```

5. 실행 전 `ros2 topic list -t`로 해당 Pixhawk가 발행하는 토픽을 확인합니다. 공식 v1.17.0은 `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_local_position_v1`을 사용합니다. 실제 값이 들어오는지 확인합니다.

```bash
ros2 topic echo --once --qos-reliability best_effort /fmu/out/vehicle_status_v1
ros2 topic echo --once --qos-reliability best_effort /fmu/out/vehicle_local_position_v1
```

6. Q 미션 또는 일반 미션 중 하나를 선택합니다. 이미 번역 노드나 커스텀 펌웨어를 통해 기존 이름으로 발행하는 환경이라면, 토픽 이름과 인터페이스를 확인한 뒤 `versioned_topics:=false`를 붙입니다.

```bash
ros2 launch drone_control px4_v117_missions.launch.py q_missions:=true
# 일반 미션을 쓰는 경우 위 런치 대신 아래 런치
ros2 launch drone_control px4_v117_missions.launch.py q_missions:=false
```

일반 천이 미션은 커스텀 DDS의 `/fmu/in/vtol_transition_safety`와 `/fmu/out/debug_array`에 의존합니다. 해당 빌드의 토픽과 실제 DTC 피드백을 확인한 뒤 사용합니다. Offboard heartbeat와 setpoint를 각각 하나의 mux가 발행하는지도 확인합니다. Jetson에서 이 작업을 하면 safety 기반 비상착륙 코드가 업데이트됩니다.

## Pixhawk의 자동착륙 변경

- `FlightTaskAuto-existing-custom.patch`는 다운로드 폴더의 v1.17 포팅 키트가 만든 기존 착륙 소스에 대한 변경입니다. 현재 사용 중인 커스텀 소스에서 적용 검사를 먼저 실행합니다.
- `FlightTaskAuto-v1.17.0.patch`는 공식 v1.17.0 트리와 대조하기 위한 전체 착륙 diff입니다. 현재 비행 중인 커스텀 펌웨어는 모터 매핑·보조추력·DDS 변경까지 보존해야 하므로, 그 빌드의 소스가 필요합니다.

```bash
cd /path/to/actual-custom-PX4-Autopilot
git apply --check ~/jetson_px4_v117_update/FlightTaskAuto-existing-custom.patch
git apply ~/jetson_px4_v117_update/FlightTaskAuto-existing-custom.patch
git diff --check
make px4_fmu-v6c_default
```

적용 검사에 실패하면 해당 소스의 기존 착륙 코드와 비교해 병합해야 합니다. 성공하면 `build/px4_fmu-v6c_default/px4_fmu-v6c_default.px4`가 생성됩니다. 실제 탑재 후보는 검증된 커스텀 소스에서 빌드한 이미지입니다. QGC에서 파라미터를 내보내고 기존 펌웨어를 보관한 뒤, 검증을 마친 이미지를 Vehicle Setup → Firmware → Advanced settings → Custom firmware file에서 선택합니다. 재부팅 후 모터 매핑과 DDS 연결, Offboard 손실 시 동작은 프로펠러를 제거한 상태에서 점검합니다.
