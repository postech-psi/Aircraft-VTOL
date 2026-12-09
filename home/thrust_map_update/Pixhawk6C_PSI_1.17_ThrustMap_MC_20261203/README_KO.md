# Pixhawk 6C — 2026-12-03 MC 매핑 업데이트

이번 펌웨어는 `lift1_2026-12-03`의 MC 모터 재측정을 반영합니다. 설치할 파일은 `PSI_Pixhawk6C_v1.17.0_ThrustMap_MC_20261203.px4`이고, 빌드 대상은 `px4_fmu-v6c_default`입니다. 기존 배포본의 천이·자동 착륙 코드에 새 MC 곡선을 적용했습니다.

새 MC 값과 기존 푸셔 값을 각각 독립된 파라미터 표로 저장합니다. 푸셔의 기준은 제공받은 이전 배포본 `Pixhawk6C_PSI_1.17_ThrustMap`의 펌웨어입니다.

`MC_mapping_20261203.params`는 이 폴더의 새 펌웨어와 함께 사용합니다. 이전 펌웨어에 이 파일만 불러오면 기존 코드가 푸셔 곡선도 MC 값에서 다시 계산합니다.

## 설치 순서

1. QGC에서 현재 기체 파라미터를 파일로 백업합니다. 프로펠러와 추진 배터리를 분리한 상태에서 `Vehicle Setup → Firmware → Advanced settings → Custom firmware file`을 열어 이번 `.px4` 파일을 선택합니다.
2. 설치와 재연결이 끝나면 `Vehicle Setup → Parameters`의 파일 불러오기 메뉴에서 **`MC_mapping_20261203.params`**를 선택합니다. 화면의 변경 대상이 `VT_MC_T0`부터 `VT_MC_T15`까지의 MC 파라미터 16개인지 확인하고 적용합니다. 이 과정으로 기체에 저장돼 있던 이전 MC 값도 이번 곡선으로 갱신합니다.
3. Pixhawk를 재부팅합니다. `VT_MC_T0=0.344678`, `VT_MC_T13=35.403626`, `VT_MC_T15=40.541232`인지 확인합니다. `VT_PSH_SCALE`의 기존 값 0.65와 새 푸셔 표의 `VT_PSH_T15≈19.654804`도 확인할 수 있습니다.
4. QGC Actuators에서 실제 양력 모터와 푸셔의 Motor 기능 번호를 확인합니다. 기존 Generic Standard VTOL(13000) 기본 배정은 양력 Motor 1~4, 푸셔 Motor 5이며, `VT_MAP_MC=15`, `VT_MAP_PSH=5`, `VT_MAP_EN=1`을 사용합니다. 현재 기체의 실제 배정에 맞는 값을 적용합니다.

MAIN의 적용 채널은 QGC MAVLink Console의 `px4io status`, PWM AUX는 `pwm_out status`에서 확인합니다. `Measured PWM thrust map channels` 뒤 숫자는 각 드라이버의 물리 출력 채널입니다. QGC의 Actuator Test는 직접 PWM 시험 경로를 사용합니다. 정상 제어 경로에서는 Control Allocator의 모터별 정규화 명령이 이번 추력 표를 거쳐 출력됩니다.

## MC 측정값을 반영한 방법

원본 CSV와 JSON 20쌍에서 `completed`로 끝난 14회, 총 1,400개 표본을 사용했습니다. 각 PWM에서 표본 100개의 평균을 다시 계산하고 JSON과 대조했습니다. 실패한 시행 6회의 표본은 분석에서 제외했습니다. 다시 측정한 1350 µs는 평균 6.996011 N, 표준편차 약 0.02994 N인 완료 기록입니다.

1150~1800 µs는 50 µs 간격의 실측 평균입니다. 이 지점 사이는 기존 선형 보간·역보간으로 계산합니다. 1100 µs에는 기존 제어 하한인 0 N을 할당합니다.

요청한 MC 최대 출력 1900 µs를 사용하기 위해, 미측정 지점 1850·1900 µs에는 1750~1800 µs 직선을 연장한 **선형 외삽**을 적용했습니다. `thrust_anchors.csv`의 `mc_source`가 `linear_extrapolated`인 두 행이 해당합니다.

| PWM | MC 추력 | 근거 |
|---|---:|---|
| 1750 µs | 32.834823 N | 완료된 실측 100개 평균 |
| 1800 µs | 35.403626 N | 완료된 실측 100개 평균 |
| 1850 µs | 37.972429 N | 마지막 실측 구간의 직선 연장 |
| 1900 µs | 40.541232 N | 마지막 실측 구간의 직선 연장 |

측정 기록상 안정화 시간은 1150~1400 µs에서 10초, 1450~1800 µs에서 4초입니다. 기록된 PWM은 명령값이며, HX711의 물리 파형 검증 표시는 미확인으로 저장돼 있습니다. 전압과 비행 속도에 따른 보정은 이 자료에 포함돼 있지 않습니다.

## 기존 푸셔 곡선을 보존한 방법

기존 펌웨어는 MC 파라미터에 0.65를 곱해 푸셔 표를 만들었습니다. MC 곡선을 교체할 때 푸셔 표도 함께 바뀌는 결합을 해소하기 위해, 이전 펌웨어의 MC 파라미터와 0.65 비율로 계산된 푸셔 추력 16개를 **`VT_PSH_T0`~`VT_PSH_T15`**에 별도로 저장했습니다. 저장값은 이전 펌웨어가 사용한 단정밀도 float 계산 결과와 일치하도록 추출했습니다.

`VT_PSH_SCALE`은 기본값 0.65를 사용합니다. 독립 표에 이미 이전 0.65 비율이 포함돼 있으므로, 실행 시 표에 곱하는 보정계수는 `VT_PSH_SCALE / 0.65`입니다. 기본 설정에서 이 계수는 1입니다. 앞으로 MC 파라미터를 갱신해도 푸셔 표는 자체 파라미터로 계산됩니다.

`thrust_anchors.csv`의 `pusher_n`은 이전 펌웨어에서 추출한 추력입니다. 푸셔의 1150~1900 µs 구간을 1 µs 간격으로 대조하고, 정규화 명령 100,001개를 두 출력 범위에서 비교하는 회귀 검사를 포함했습니다.

## 수정 파일과 소스 재현

| 파일 | 변경 내용 |
|---|---|
| `source/src/lib/mixer_module/pwm_thrust_map.yaml` | 새 MC 추력 기본값 16개와 독립 푸셔 파라미터 16개 |
| `source/src/lib/mixer_module/mixer_module.cpp` | MC·푸셔 표를 각각 읽어 적용 |
| `source/src/lib/mixer_module/mixer_module_tests.cpp` | 실제 출력 모듈에서 MC 값을 바꿔도 푸셔 출력이 유지되는 회귀 시험 |
| `MC_mapping_20261203.params` | QGC에서 이번 MC 파라미터 16개를 적용하는 파일 |
| `source/mc-update-20261203.patch` | 이전 배포본 소스에 적용할 이번 변경분 |
| `source/team-v1.17.0.patch` | 공식 v1.17.0부터 이번 배포본까지 적용할 전체 변경분 |
| `source/calibration_provenance.json` | 채택·제외한 시행, 외삽 근거, 이전 푸셔 float 값 |
| `source/verification.json` | 보드 ID, 바이너리 크기, SHA-256, 검증 결과 |

공식 PX4 `v1.17.0` 소스에 전체 패치를 적용해 같은 버전을 만들 수 있습니다.

```bash
git am /path/to/source/team-v1.17.0.patch
make px4_fmu-v6c_default
```

검증 범위와 실제 실행 결과는 `source/verification.json`에 기록합니다. 실제 Pixhawk 설치와 비행 시험은 별도로 수행해야 합니다.
