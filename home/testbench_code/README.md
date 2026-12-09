# 모터의 PWM과 정적 추력 측정

이 시험대는 **모터에 주는 PWM에 따라 정적 추력(N)이 얼마나 달라지는지** 측정합니다. 모터와 프로펠러를 시험대에 고정하고, 일정한 PWM에서 Load cell에 걸리는 힘을 기록합니다. 모터를 멈췄다가 다른 PWM으로 측정을 반복하면 해당 조합의 PWM–추력 곡선을 얻습니다. 양력을 만드는 Lift 모터와 전진 추력을 만드는 Pusher 모터는 각각 측정합니다.

**측정하려면** [시험대 실행 가이드](Implementation%20guide.md)를 여세요. 새 장비는 [최초 설치](Implementation%20guide.md#installation)부터, 설정이 끝난 장비는 [측정 전 점검](Implementation%20guide.md#session)부터 시작합니다.

[한 번의 측정 순서](#run) · [파일별 역할](#files) · [결과 파일 읽기](#results) · [반복 측정과 보간](#mapping)

<a id="hardware"></a>
## 1. 모터 제어와 추력 측정

**모터 제어.** Jetson은 USB-to-TTL adapter를 통해 Pixhawk의 `TELEM3` 포트로 MAVLink 명령을 보냅니다. Pixhawk가 `I/O PWM OUT`의 `MAIN 1`으로 PWM 신호를 출력하면 ESC(Electronic Speed Controller)가 그 신호에 따라 모터를 구동합니다. 예를 들어 PWM을 1400 µs로 지정하면 결과 파일의 `pwm_us`에도 1400이 기록됩니다. 이 값은 요청한 펄스 폭이며, 실제 출력 파형은 계측기로 확인할 수 있습니다.

**추력 측정.** 모터가 추력을 내면 고정부를 통해 Load cell에 힘이 걸립니다. HX711은 Load cell의 전기 신호를 디지털 값(**raw counts**)으로 변환합니다. Jetson은 이 값에 영점과 교정 계수를 적용해 추력을 뉴턴(N) 단위로 계산합니다.

![Jetson, Pixhawk, ESC, Load cell 사이의 신호선과 전원선](docs/images/hardware_overview.png)

노트북의 QGroundControl(QGC)은 Pixhawk 설정과 출력 확인에 사용합니다. Power module이 Pixhawk에 전원을 공급하는 구성에서는 실제 측정 중 노트북의 USB-C를 분리할 수 있습니다. 이때 **Jetson과 TELEM3 사이의 연결**은 계속 필요합니다. 이 시험대에서 6S 배터리는 ESC와 Power module에 전원을 공급합니다. 현재 분석 대상은 PWM과 추력이며, 프로그램은 배터리 전압을 수집하거나 저장하지 않습니다.

<a id="run"></a>
## 2. 고정 PWM에서의 측정 순서

`main.py --pwm 1400 --samples 100`을 실행하면 **PWM을 1400 µs로 유지하면서 유효한 추력 측정값 100개를 저장합니다.** 한 번의 실행을 **Run**, 저장한 측정값 하나를 **Sample**이라고 합니다. 기본 설정에서는 다음 순서로 측정합니다.

1. **장비와 설정을 대조합니다.** `main.py`가 설정과 입력을 검사합니다. 사용자가 `MEASURE`를 입력하면 HX711을 준비하고, Pixhawk에서 Disarmed 상태와 MAIN 출력 설정을 읽어 옵니다. 선택한 Motor 기능을 다른 출력에도 할당했으면 시작을 중단합니다.
2. **모터를 멈춘 상태에서 Tare(영점)를 구합니다.** 처음 읽은 5개를 버리고, 다음 20개의 평균을 이번 Run의 기준값으로 삼습니다. 모터와 고정부는 장착한 채로 두고, 손을 얹거나 기준 추를 올리지 않습니다. 이렇게 해야 장착물 자체의 무게를 영점에 반영하고 모터가 추가로 가한 힘을 측정할 수 있습니다.
3. **PWM을 주고 안정될 때까지 기다립니다.** Pixhawk에 1400 µs에 해당하는 출력을 요청하고 기본 10초간 유지합니다. 모터는 이 구간부터 회전할 수 있습니다. 대기가 끝나면 HX711 값 5개를 더 버립니다.
4. **추력 측정값 100개를 저장합니다.** 이후 유효한 값이 들어올 때마다 경과 시간, PWM, 추력, raw counts를 CSV 한 행에 씁니다. 앞선 영점 측정과 버린 값은 100개에 포함하지 않습니다.
5. **출력을 멈추고 파일을 마무리합니다.** 프로그램은 Disarmed 출력 요청과 시험 제어권 반환 요청을 차례로 보내고 각각의 ACK(명령 수락 응답)를 확인합니다. 실제 회전 정지는 작업자가 확인합니다. 실행 결과를 JSON에 쓰고 같은 결과 폴더의 요약 CSV 세 개를 다시 계산합니다.

**1100 µs와 정지의 차이.** 이 장비의 PWM 범위는 1100~1900 µs이고 Disarmed 출력은 1000 µs입니다. 프로그램은 요청한 PWM을 `(PWM − 최솟값) / (최댓값 − 최솟값)`으로 바꿔 PX4의 `ACTUATOR_TEST`에 전달합니다. 따라서 명령값 `0`은 최소 출력인 1100 µs를 뜻하며, 이때 실제 회전 여부는 ESC와 모터에 달려 있습니다. 정지할 때는 `NaN`으로 Disarmed 출력을 요청한 뒤 시험 제어권을 반환합니다.

<a id="files"></a>
## 3. 파일별 역할과 함수 호출 순서

[main.py](main.py)는 장치를 연결하고 결과 파일을 준비한 뒤 `runner.run(...)`을 호출합니다. 이 함수의 구현은 [experiment/runner.py](experiment/runner.py)의 `ExperimentRunner.run()`에 있습니다. 영점을 구하고, PWM 출력을 시작하고, 추력을 기록하는 순서를 확인하려면 이 함수를 보세요.

![main.py가 실험 순서, 센서, Pixhawk 제어, 기록을 연결하는 구조](docs/images/software_flow.png)

### 설정 확인과 실험 시작

`main.py`는 작업자가 입력한 PWM, Sample 수, 모터 이름을 받습니다. [settings.py](settings.py)는 [config.yaml](config.yaml)에서 이 시험대의 핀, 포트, 교정 계수, 한계를 읽어 누락된 값이나 서로 맞지 않는 설정을 알려 줍니다. 검사를 통과하면 `main.py`가 장치와 기록 파일을 준비합니다.

`experiment/runner.py`는 영점을 구한 뒤 모터 출력을 시작합니다. 설정된 안정화 시간이 지나면 요청한 수만큼 Sample을 수집합니다. 측정 도중 오류가 나면 정지 요청을 먼저 시도한 뒤 오류와 그때까지의 기록을 남깁니다.

### Pixhawk 명령 전송과 응답 확인

[control/pixhawk.py](control/pixhawk.py)는 MAVLink 연결을 관리합니다. `runner.py`가 모터 시작을 요청하면 이 파일이 설정 범위에 맞는 `ACTUATOR_TEST` 값을 보냅니다. PX4 시험 명령에는 만료 시간이 있으므로 측정 중에는 명령을 주기적으로 갱신합니다. Pixhawk의 상태 신호(`HEARTBEAT`), 명령 응답(ACK), 측정 프로그램의 진행 상태를 확인해 갱신을 계속할지 결정합니다.

### 센서 읽기, 추력 환산, CSV 저장

1. [sensors/hx711.py](sensors/hx711.py)가 Jetson GPIO를 설정합니다. `runner.py`가 `read_raw()`를 호출하면 HX711에서 값 하나를 읽습니다.
2. 실제 읽기에 필요한 SCK 펄스 25개는 [sensors/hx711_native.c](sensors/hx711_native.c)가 처리합니다. Jetson에서 빌드하면 `sensors/_hx711_native.so`가 생깁니다. Python이 이 라이브러리를 프로세스 안에서 직접 호출하므로 펄스마다 Python을 거치는 시간을 줄일 수 있습니다.
3. [sensors/calibration.py](sensors/calibration.py)가 raw counts에서 이번 Run의 Tare 평균을 빼고 교정 계수와 중력가속도를 적용해 N으로 환산합니다.
4. `runner.py`가 추력 한계를 검사한 뒤 [data/csv_logger.py](data/csv_logger.py)에 값을 넘깁니다. 이 파일은 원본 CSV에 한 줄을 씁니다. 마지막에는 평균 행을 쓰고, Run의 설정·성공 여부·오류·정지 응답을 같은 Run의 JSON에 남깁니다.

### 설치, 진단, 분석에 사용하는 파일

| 파일 | 용도 |
|---|---|
| [requirements.txt](requirements.txt) | Jetson의 Python 가상환경을 만들 때 사용합니다. MAVLink, YAML, 그래프용 의존성 등이 들어 있고, Jetson.GPIO는 가이드의 별도 명령으로 설치합니다. |
| [bench_mode.py](bench_mode.py) / [ros_mode.py](ros_mode.py) | 비행용 ROS와 시험대가 같은 USB serial port를 쓸 때 사용합니다. 전자는 기존 `microxrce-agent` 컨테이너를 멈추고 포트를 확보합니다. 후자는 기록해 둔 같은 컨테이너를 다시 시작해 포트 점유를 확인합니다. PX4 파라미터 복원은 QGC에서 별도로 합니다. |
| [support/read_loadcell.py](support/read_loadcell.py) | 모터 출력을 보내기 전에 HX711만 시험하는 도구입니다. `--build-native`로 C 라이브러리를 만들고, `--timing`으로 raw counts와 SCK HIGH 시간의 소프트웨어 추정 상한을 봅니다. |
| [arduino_calibration/arduino_calibration.ino](arduino_calibration/arduino_calibration.ino) | 질량을 아는 추와 Arduino Uno를 사용해 Load cell의 `counts_per_kg`를 구합니다. 나온 값을 Jetson 설정에 입력합니다. [Arduino 교정 설명](arduino_calibration/README.md) |
| [support/analyze_mapping.py](support/analyze_mapping.py) | 같은 폴더의 Run 원본을 읽고, 사용할 Run을 고르고, PWM별 평균과 1 µs 간격 보간표를 만듭니다. 명령으로 직접 실행하면 Matplotlib 그래프도 저장합니다. |
| [support/simulation/fake_devices.py](support/simulation/fake_devices.py) | `--simulate`로 실행했을 때 Pixhawk와 HX711 대신 모의 응답과 측정값을 제공합니다. 장비 없이 저장과 분석을 연습할 때 사용합니다. |
| [support/test_system.py](support/test_system.py) / [support/test_mapping.py](support/test_mapping.py) | 전자는 제어·센서 읽기·오류 종료를, 후자는 Run 선별·통계·보간을 시험합니다. [support/validate_project.py](support/validate_project.py)는 소스 문법과 문서 링크를 검사합니다. 검증 환경과 결과는 [support/TEST_RESULTS.md](support/TEST_RESULTS.md)에 있습니다. |

`data/results/`는 측정 결과의 기본 저장 위치입니다. `docs/images/`에는 이 문서의 연결도와 가이드의 QGC 화면이 있습니다.

<a id="configuration"></a>
<a id="step2"></a>
## 4. Load cell 교정과 추력 계산

**Calibration(교정)**에서는 질량을 아는 추를 올려 하중이 1 kg 늘 때 센서 값이 얼마나 변하는지 구합니다. 이 값이 `calibration.counts_per_kg`입니다. **Tare(영점 설정)**에서는 모터와 고정부를 장착하고 모터를 멈춘 상태에서 센서 값의 평균을 구합니다. 프로그램은 이 평균을 이번 Run의 `tare_offset_counts`로 저장하고, 다음 식으로 추력을 계산합니다.

```text
thrust_n = (raw_counts - tare_offset_counts) / counts_per_kg * gravity_m_s2
```

현재 장비의 교정 계수는 437966.593750 counts/kg입니다. 장착 방향과 교정 계수가 맞는지 확인하려면 기준 추를 올렸다가 내려 보세요. 예를 들어 교정한 방향으로 0.5 kg의 추를 올리면 표시값이 약 4.90 N 증가해야 합니다. Tare를 하면 정지 상태의 표시값은 0 N에 가까워집니다. 모터와 고정부의 무게는 여전히 정격 5 kg인 Load cell에 걸려 있습니다. [교정 절차](Implementation%20guide.md#calibration)

`config.yaml`에서 `pixhawk`는 **명령을 보낼 대상과 PWM 범위**, `hx711`은 **핀과 읽기 조건**, `calibration`은 **힘 환산**, `experiment`는 **대기 시간과 중단 한계**, `logging`은 **결과 폴더**를 담당합니다. 실측을 마친 Jetson의 설정에는 그 장비에 맞춘 값이 들어 있으므로 코드 업데이트 때 보존하세요. 정확한 입력 항목과 확인 방법은 [장비 설정](Implementation%20guide.md#configuration)에 있습니다.

<a id="results"></a>
## 5. 결과 파일의 종류와 용도

**방금 측정이 성공했는지**는 `<run_id>.summary.json`에서, **PWM별 대표 추력이 얼마인지**는 `mapping_summary.csv`에서 확인합니다. `run_id`는 UTC 시각과 임의 문자열로 만든 실행 식별자입니다. 파일명에서 `<run_id>`가 같은 CSV와 JSON은 같은 Run의 기록입니다.

![실행마다 쌓이는 원본에서 PWM 요약과 보간표를 만드는 과정](docs/images/results_pipeline.png)

### 실행마다 보관하는 원본

| 파일 | 기록하는 내용 | 확인할 때 |
|---|---|---|
| `<run_id>.csv` | 유효한 Sample마다 한 행을 쓰고, 마지막에 평균을 `mean` 행으로 기록합니다. | 측정 중 추력이 계속 오르거나 내려갔는지 보려면 `record_type=sample`인 행의 `elapsed_s`와 `thrust_n`을 비교하세요. |
| `<run_id>.summary.json` | Run이 끝날 때 성공·실패 여부, Sample 수, Tare, 교정 계수, 오류, 정지 응답을 기록합니다. | 수집이 중단됐다면 `status`, `error`, `valid_samples`를 보세요. 기록을 시작하기 전에 실패한 경우에는 파일이 없을 수 있습니다. |

원본 CSV에서 `sample_index`는 1부터 시작하는 표본 번호입니다. `elapsed_s`는 안정화와 초기값 폐기를 마치고 본 측정을 시작한 뒤의 경과 시간입니다. `pwm_us`에는 요청한 펄스 폭, `raw_counts`에는 HX711이 읽은 값, `thrust_n`에는 환산한 추력이 들어갑니다. 평균을 직접 계산할 때는 `sample` 행만 사용합니다.

### 여러 실행을 모아 만드는 결과

프로그램은 한 Run을 마무리할 때마다 **선택한 Session 폴더 바로 안에 있는 원본**을 읽어 아래 세 CSV를 다시 만듭니다. 원본 파일은 실행할 때마다 한 쌍씩 추가됩니다. 그래프는 분석 명령을 실행할 때 갱신합니다.

| 파일 | 한 행 또는 그림의 의미 |
|---|---|
| `run_summary.csv` | 한 행이 한 Run입니다. 한 번 실행하는 동안의 추력 평균·표준편차·최솟값·최댓값을 확인합니다. `eligible_for_mapping`이 0이면 `exclusion_reason`에서 빠진 이유를 볼 수 있습니다. |
| `mapping_summary.csv` | 같은 모터·조건에서 같은 PWM으로 측정한 Run들을 한 행으로 합칩니다. `n_runs`는 채택된 Run 수, `n_samples_total`은 그 Run들의 전체 Sample 수입니다. `mean_thrust_n`은 각 Run의 평균을 다시 평균 낸 값입니다. 실측과 모의 측정은 별도로 집계합니다. |
| `parametr.csv` | 같은 그룹의 측정 범위 안에서 1 µs당 한 행을 씁니다. `point_type`으로 실측값(`measured`)과 보간값(`interpolated`)을 구분합니다. `pwm_left_us`와 `pwm_right_us`는 그 값의 근거가 된 측정 지점입니다. |
| `mapping_graph.png` | 점은 PWM별 대표 추력, 오차막대는 Run 평균 사이의 표준편차, 선은 선형 보간 결과입니다. 측정을 추가한 뒤에는 [분석 명령](Implementation%20guide.md#analysis)을 다시 실행해 그림을 갱신하세요. |

**1400 µs와 1450 µs를 각각 세 번 측정한 예.** 한 번에 Sample 100개를 저장하고 여섯 Run이 모두 분석에 포함됐다면, 원본 여섯 쌍에 측정값 600개가 담깁니다. 같은 데이터라도 `run_summary.csv`에는 실행 횟수만큼 **6행**, `mapping_summary.csv`에는 실제 시험한 PWM 수만큼 **2행**, `parametr.csv`에는 1400부터 1450까지 양 끝을 포함해 **51행**이 생깁니다. 모두 헤더를 제외한 수입니다.

첫 Run에서도 요약 파일이 생깁니다. 전체 측정이 끝났는지는 `mapping_summary.csv`에 계획한 PWM이 모두 있고 각 PWM의 `n_runs`가 목표에 도달했는지로 판단하세요. [Session 폴더 선택과 반복 측정](Implementation%20guide.md#mapping-session)

<a id="mapping"></a>
## 6. 반복 측정의 편차와 선형 보간

`std_thrust_n`은 **한 Run 안에서 추력이 얼마나 변했는지** 나타냅니다. 예를 들어 100개를 저장했다면 그 100개 측정값의 표준편차입니다. `between_run_sd_n`은 **같은 PWM으로 여러 번 측정했을 때 Run별 평균 추력이 얼마나 달랐는지** 나타냅니다. 예를 들어 세 Run의 평균이 3.9, 4.0, 4.1 N이면 대표값은 4.0 N, Run 평균 사이의 표본 표준편차는 0.1 N입니다. 한 Run만 있으면 이 표준편차는 비워 둡니다. 그래프의 오차막대는 이 표준편차를 표시합니다.

![가상의 두 측정점 사이에서 1425 µs의 추력을 구하는 선형 보간 예시](docs/images/interpolation_example.png)

그림의 숫자는 계산 예시입니다. 1400 µs에서 4 N, 1450 µs에서 5 N이라면 가운데인 1425 µs의 예상 추력은 4.5 N입니다. 프로그램은 각 측정점 사이에 같은 방식으로 직선을 긋고, 그 위의 값을 1 µs마다 표에 씁니다(**Linear interpolation**, 선형 보간). 1 µs는 표의 간격입니다. 측정점이 한 개면 결과도 한 행이고, 계획한 중간 PWM이 빠지면 더 멀리 떨어진 두 점을 연결합니다. 표를 사용하기 전에 `mapping_summary.csv`에서 실제 측정 위치와 반복 수를 확인하세요.

**측정 계획 예시.** 이 시험대에서 1100~1900 µs 전체를 사용할 수 있다면 50 µs 간격으로 17개 지점을 측정합니다. 지점마다 세 번씩, 한 번에 Sample 100개를 기록하면 한 조합에 51회(5,100개), Lift와 Pusher 두 조합에 102회(10,200개)입니다. 센서 속도가 초당 10개일 때 한 번의 영점·안정화·수집에 약 23초가 걸립니다. 51회면 약 20분이고, 조작·냉각·재측정을 포함하면 조합당 약 1~2시간을 잡을 수 있습니다. 프로펠러, 장착 방향, 전원 상태를 기록하고 조건을 일정하게 맞추세요. 실험 범위는 고정부와 구동계의 실제 허용 범위에서 정합니다.

**천이 펌웨어에 전달할 값.** `parametr.csv`에서 PWM 값을 찾으면 그 조건의 예상 정적 추력(N)을 확인할 수 있습니다. 반대로 목표 추력에서 제어 명령을 고르려면 사용할 범위에서 추력 증가 방향과 재현성을 확인하고, Lift와 Pusher 각각에 맞는 역변환을 펌웨어에 구현해야 합니다. PX4의 `THR_MDL_FAC`는 단일 모델 계수입니다. 현재 프로젝트가 제공하는 산출물은 CSV까지이며 QGC에서 이 파일을 바로 import하는 절차는 없습니다. [PX4 추력 모델 설명](https://docs.px4.io/v1.17/en/config_mc/pid_tuning_guide_multicopter#thrust-curve)

<a id="troubleshooting"></a>
<a id="verification"></a>
## 7. 장비 시험 결과와 측정 한계

현재 장비에서 HX711 단독 읽기와 Pixhawk의 Disarmed 상태 수신을 확인했습니다. 프로펠러를 제거한 상태에서 QGC로 Motor 1을 구동했고, 시험 스위치를 끄자 모터가 멈췄습니다. 프로펠러 없이 진행한 Python 시험에서는 Sample 20개를 저장하고 정지 명령에 대한 ACK를 받았습니다. **프로펠러를 장착한 Lift·Pusher의 실제 추력 곡선은 각 조합의 측정 원본으로 검증해야 합니다.**

**센서 통신.** HX711의 50 µs 검사는 소프트웨어가 추정한 SCK HIGH 시간 상한에 적용됩니다. 실제 파형은 계측기로 확인합니다. 일반 읽기 오류는 기본 설정에서 누적 5회까지 해당 값을 건너뜁니다. 시간 상한을 초과하거나 Tare를 구하지 못하면 해당 Run을 중단합니다.

**과하중.** `max_abs_thrust_n`은 본 측정 중 환산한 Sample에서 검사합니다. 출력 직후의 안정화 대기와 폐기 구간에는 이 방법으로 과하중을 감지할 수 없습니다. 실험 전에 고정부의 허용 하중을 확인하고, 프로그램과 별도로 ESC 전원을 차단할 수 있게 준비하세요. [증상별 복구 절차](Implementation%20guide.md#recovery)

<a id="references"></a>
코드를 수정한 뒤에는 프로젝트 폴더에서 다음 명령으로 문서와 소프트웨어 동작을 검사할 수 있습니다. 첫 명령은 문서 링크와 소스 문법을 확인하고, 두 번째는 자동 테스트를 실행합니다. 이전 실행의 환경과 결과는 [검증 기록](support/TEST_RESULTS.md)에 있습니다.

```bash
.venv/bin/python support/validate_project.py
.venv/bin/python -m unittest discover -s support -p 'test_*.py'
```

배선·출력·센서 규격을 대조할 때는 [Pixhawk 6C 포트 도면](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports), [PX4 Actuators](https://docs.px4.io/v1.17/en/config/actuators), [HX711 Datasheet](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/hx711_english.pdf)를 참고하세요.
