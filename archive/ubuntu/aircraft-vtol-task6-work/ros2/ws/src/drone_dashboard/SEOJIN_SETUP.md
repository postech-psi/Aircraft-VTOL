# seojin 드론 작업공간 연결 안내

## 배치

이 폴더 전체를 `/home/seojin/drone_stack/ros2/ws/src/drone_dashboard`로 복사한다.
`package.xml`과 `setup.py`가 해당 경로 바로 아래에 있어야 한다.

## 현재 환경에서 필요한 준비

현재 Ubuntu-22.04 WSL 호스트에는 `/opt/ros/humble`, `ros2`, `gz`,
`MicroXRCEAgent`가 없다. 따라서 `simulation_mission.launch.py`는 현재
호스트에서 실행할 수 없다. 기존 `drone_stack`의 Docker 컨테이너를 사용한다.
현재 WSL에서 `docker` 명령도 찾지 못하므로 Docker Desktop의
Ubuntu-22.04 WSL 통합을 활성화한 뒤 `docker compose version`을 확인한다.

### 기존 프로젝트 파일 수정 1: `ros2/requirements.txt`

현재 마지막 줄:

```text
pyyaml
```

변경 후:

```text
pyyaml
PySide6==6.6.3
```

`PySide6`에는 이 GUI가 쓰는 QtWebEngine 위젯이 포함되어야 한다.
`ros2-vision` 이미지를 다시 빌드해야 설치된다.

### 기존 프로젝트 파일 수정 2: `ros2/ws/src/drone_control/launch/mission_system.launch.py`

기존 launch 끝의 다음 노드는 이전 `q_vtol_dashboard` GUI를 함께 실행한다.
새 GUI만 사용하려면 이 블록을 삭제한다. 비행 제어 노드와 `/mission/status`
발행 노드는 그대로 둔다.

```python
Node(
    package="drone_control",
    executable="q_vtol_dashboard",
    name="vtol_dashboard",
    output="screen",
    emulate_tty=True,
),
```

## 첫 실행: 임무 노드 대기 및 데이터 수신 확인

```bash
cd /home/seojin/drone_stack
docker compose -f compose.yaml -f compose.cpu.yaml up -d --build
docker exec -i ros2-vision bash -lc 'source /opt/ros/humble/setup.bash && cd /workspace/ros2/ws && colcon build --packages-select drone_dashboard && source install/setup.bash && ros2 pkg prefix drone_dashboard'
```

첫 터미널에서 카메라 브리지를 실행한다.

```bash
docker exec -i ros2-vision bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install/setup.bash && exec ros2 run ros_gz_bridge parameter_bridge /vtol/camera@sensor_msgs/msg/Image@gz.msgs.Image /vtol/depth@sensor_msgs/msg/Image@gz.msgs.Image'
```

두 번째 터미널에서 새 GUI를 실행한다.

```bash
docker exec -i ros2-vision bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install/setup.bash && exec ros2 launch drone_dashboard dashboard.launch.py mode:=sim'
```

세 번째 터미널에서 토픽을 확인한다.

```bash
docker exec -i ros2-vision bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install/setup.bash && ros2 topic list | grep -E "/fmu/out/vehicle_(status|odometry|gps_position)|/vtol/camera"'
docker exec -i ros2-vision bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install/setup.bash && ros2 topic hz /fmu/out/vehicle_odometry'
```

GUI가 열리지만 값이 비어 있으면 `ros2 topic info -v
/fmu/out/vehicle_odometry`로 메시지 타입과 QoS를 확인한다. 토픽 자체가
없으면 PX4, Micro XRCE-DDS Agent, ROS 컨테이너의 연결부터 확인한다.
카메라만 비어 있으면 `ros2 topic hz /vtol/camera`를 확인한다.

아래의 GUI 단독 실행 절차에서는 임무 노드를 아직 실행하지 않는다.
데이터 수신을 확인한 뒤 별도 터미널에서
`ros2 launch drone_control mission_system.launch.py`를 실행하면 임무 노드가
`WAIT_START`로 대기한다. `/mission/start`에 `START`를 발행하면 임무가 진행된다.
Docker 방식에서 발행 명령은 다음과 같다.

```bash
docker exec -i ros2-vision bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/ros2/ws/install/setup.bash && ros2 topic pub --once /mission/start std_msgs/msg/String "{data: START}"'
```

호스트에 ROS 2와 Gazebo를 설치해 `simulation_mission.launch.py`를 사용하는
경우에는 임무 노드가 기본적으로 함께 시작되며, `START`만 별도로 발행하면 된다.

## 실기체

실기체에는 같은 PX4 토픽이 ROS 2에 실제로 들어와야 한다. `real_vehicle.launch.py`
자체는 기체와 Micro XRCE-DDS Agent의 통신을 설정하지 않는다.
기체 연결과 메시지 버전, 카메라 토픽을 먼저 확인한 후 `mode:=real`로
실행한다. 실기체에서 화면만 확인하는 단계에서는 임무 시작 명령을 발행하지 않는다.
