젯슨 실기체 천이 미션 업데이트

이 묶음은 기존 drone_control 소스에 변경분을 병합합니다.
대상은 4, 5, 6, SJ1, SJ1 LEGACY, FW MISSION입니다.
각 미션의 목표 고도는 출발 지상 위치 기준 5m입니다.

현재 상태

- ROS Humble 컨테이너에서 빌드와 모든 프로필의 시작·종료를 확인했습니다.
- 실제 기체 및 PX4와의 통합 비행 시험은 수행하지 않았습니다.
- 기체 모델 수치는 사용자가 실기체에 맞춰 구성했다고 설명한 로컬 모델에서 가져왔습니다.
- 모델의 validated=false를 유지했습니다. 기존 DTC의 실기체 검증 조건이 이 모델을 차단합니다.
- 이 상태에서는 /safety/ready가 READY가 되지 않아 미션 시작이 진행되지 않습니다.
- 모델이 실기체와 대응한다는 설명만으로 측정·검증 완료 표시를 변경하지 않았습니다.
- validated 값만 바꿔 시작을 강제하지 말고 실제 모델 근거와 펌웨어 피드백을 확인해야 합니다.
- 안전 가속도 한도는 기존 실기체 safety.yaml의 0.3g 경고·0.4g 중단을 사용합니다.
  시뮬레이션의 0.5g·0.7g 완화 조건을 사용하지 않으므로 동작 결과가 달라질 수 있습니다.
- 기본 emergency_descent와 Offboard 불가 시 PX4 착륙 대체 경로를 유지합니다.
- 정상 미션 착륙은 기존 코드대로 PX4 LAND를 사용합니다.
- Task6는 기존 실기체용 공통 DTC 경로를 사용합니다. SITL 전용 예측기를 실행하지 않습니다.
- 펌웨어 파일, 모터 매핑, PX4 파라미터를 자동 변경하는 파일은 포함하지 않았습니다.
- start.sh, Docker 설정, 카메라 브리지는 이 업데이트에 포함하지 않았습니다.
- 4·5·SJ1의 경로는 최근 로컬 시험 경로입니다. 6과 SJ1 LEGACY의 경로가 운동장 안에
  들어가는지 이번 배포 작업에서 검증하지 않았습니다. 6의 좌표축은 NED입니다.

파일 변경

- 기존 sj1_field_control.py, field_trial.py, mission_test_tr_legacy.py의
  시뮬레이션 전용 시작 제한을 실제 VTOL·MC·지상·시동 해제·위치/yaw 상태 확인으로 변경했습니다.
- 모든 실기체 프로필에서 simulation_mode=False, use_sim_time=False를 사용합니다.
- 기존 mission_system.launch.py를 실기체 선택기로 연결합니다.
- hardware_mission_router.py와 transition_hardware_profile.launch.py를 추가합니다.
  로컬 소켓 감독 프로그램이나 Gazebo 없이 기존 PX4 DDS 연결을 사용합니다.
- DTC와 리프트·푸셔 보조 제어는 현재 safety/emergency_descent에 연결합니다.
  enable_rotor_supported_fw=True를 명시적으로 사용하며 모델·펌웨어 상태 검사를 유지합니다.
- DTC_MODEL_UNVALIDATED 검사와 강건 도달 가능성 평가를 해제하지 않았습니다.
- 모델 스키마에 기존 시험 프로필의 front_pitch_limit_rad,
  cruise_pitch_limit_rad, cruise_target_mps 필드를 추가했습니다.
- Task6 착륙 시 범위를 벗어난 event 참조와 종료 예외를 수정했습니다.
- Dubins 직선 샘플러의 반복 배열 복사를 동일한 간격의 일괄 계산으로 변경했습니다.
- 기존 q 파이썬 파일을 덮어쓰지 않습니다. setup.py의 기존 실행 등록을 보존합니다.
- 기존 패키지의 q 런치도 수정하지 않습니다.

1. PC PowerShell에서 전송

$bundle = 'C:\Users\주서진\OneDrive\Tài liệu\ChatGPT\주서진\output\jetson_transition_update.zip'
scp "$bundle" psi@100.69.101.29:/home/psi/

젯슨 주소가 바뀌었다면 실제 주소를 사용하세요.

2. 젯슨 호스트의 psi@ubuntu 터미널에서 풀기

cd ~
unzip ~/jetson_transition_update.zip -d ~

3. 기존 미션·q 런치 터미널을 Ctrl+C로 종료한 뒤 소스에 적용

기체 지상·시동 해제 상태에서 진행하세요.
마이크로 XRCE Agent 자체는 기존 연결 설정을 사용합니다.

sudo python3 ~/jetson_transition_update/apply_update.py \
  --package ~/PSI-vtol-team/ros2/ws/src/drone_control

적용 전에 패키지 전체를 아래 위치에 백업하며, 정확한 경로를 출력합니다.

~/jetson_transition_update/backups/<적용 시각>/

manifest.json의 체크섬 확인 및 setup.py 병합 검증을 먼저 수행합니다.
적용 도중 실패했다면 출력된 백업이 복원 기준입니다.

4. 젯슨 호스트에서 기존 ROS 컨테이너로 접속

docker exec -it ros2-vision bash

5. 컨테이너에서 기존 PX4 1.17 설치본을 기준으로 빌드

cd /workspace/ros2/ws
source /opt/ros/humble/setup.bash
source install_v117/setup.bash

colcon --log-base log_v117 build \
  --build-base build_v117 \
  --install-base install_v117 \
  --packages-select drone_control

source install_v117/setup.bash
ros2 pkg prefix drone_control

출력은 /workspace/ros2/ws/install_v117/drone_control이어야 합니다.
기존 install/setup.bash를 나중에 다시 source하면 다른 설치본이 선택될 수 있습니다.

6. 적용된 노드의 지상 연결 확인

ros2 launch drone_control mission_system.launch.py simulation:=false

이 명령은 미션 선택기를 시작합니다.
Gazebo를 실행하거나 자동으로 특정 미션을 선택하지 않습니다.

현재 모델은 validated=false이므로 비행 시작 준비가 완료되지 않습니다.
미션 선택 시 이유가 런치 터미널에 출력됩니다. 실기체 모델·펌웨어·메시지 호환성 확인과
검증 완료 후 비행 여부를 판단해야 합니다.

검증된 모델을 사용하는 단계의 선택 명령 형식은 기존과 같습니다.

ros2 topic pub --once /mission/start std_msgs/msg/String "{data: '4'}"

다른 선택 문자열은 5, 6, SJ1, SJ1 LEGACY, FW MISSION입니다.
이 명령은 준비 조건이 충족되면 시동·이륙 절차를 시작하므로 단순 연결 확인용으로 보내지 마세요.
미션 중단 명령은 기존 /mission/abort의 std_msgs/msg/String "{data: 'ABORT'}"입니다.
Offboard 통신 상실 시 최종 동작은 실기체 PX4의 설정을 따릅니다.

코드 검증 범위

- 별도 복사본에서 drone_control 빌드 성공
- 파일 해시 확인, 적용·재적용, 기존 q 모듈 17개 보존 확인
- 모든 모델 JSON의 DTC 스키마 검증
- 실제 시간·5m 목표·시뮬레이션 모드 해제 확인
- 4·5·SJ1·FW MISSION·SJ1 LEGACY·6 프로필 노드 시작·종료 확인
- 가상 지상 상태 입력으로 실기체 시작 조건 수락 및 failsafe 상태 거부 확인
- 실제 모델 검증 차단 조건 유지 확인

이 검증은 실기체 비행 안정성 검증을 대체하지 않습니다.
PX4 공식 참고 자료
https://docs.px4.io/main/en/ros2/user_guide
https://docs.px4.io/main/en/ros/ros2_offboard_control
