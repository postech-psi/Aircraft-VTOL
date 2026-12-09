# PWM별 추력 측정 가이드

이 가이드는 Jetson에서 모터 한 개의 PWM을 지정하고, Load cell로 추력을 측정한 뒤 그래프로 확인하는 절차입니다. **한 번 실행하면 한 PWM에서만 측정합니다.** 아래에서는 1100 µs에서 100개를 기록한 뒤, 같은 조건에서 세 번 측정하는 예를 사용합니다.

| 현재 상태 | 시작할 곳 |
|---|---|
| 처음 설치하거나 새 장비로 교체했다 | [최초 설치와 장비 설정](#installation) |
| 설정을 마친 벤치에서 오늘 측정을 시작한다 | [1. Jetson 접속과 포트 전환](#session) |
| 이번 작업에서 포트·센서·무프로펠러 시험까지 확인했다 | [3. 모터와 저장 폴더 선택](#mapping-session) |
| 기존 측정 파일로 그래프만 만든다 | [6. 분석과 백업](#analysis) |
| 벤치를 비행용 ROS로 되돌린다 | [7. ROS 복귀](#restore) |

**사용할 터미널.** 노트북에서 PowerShell을 열고 SSH로 접속하면 같은 창이 Jetson 터미널로 바뀝니다. `psi@ubuntu:…$`가 보이면 Jetson에 접속한 상태입니다. 아래에서는 노트북에서 실행할 명령에만 **Windows PowerShell**이라고 표시했습니다. 장비의 역할과 파일 구조는 [README](README.md)에 있습니다.

<a id="session"></a>
## 1. Jetson에 접속하고 시험용 포트 확보하기

**Windows PowerShell**에서 다음 명령으로 접속합니다. 이미 Jetson 터미널을 열었다면 다음 코드 블록부터 실행하세요.

```powershell
ssh psi@100.69.101.29
```

비행용 ROS 작업을 마친 뒤 **Jetson 터미널**에서 실행합니다. 비행용 `microxrce-agent`와 벤치 프로그램이 같은 USB adapter를 사용하므로, 측정을 시작하기 전에 Agent를 정지합니다.

```bash
cd /home/psi/testbench_code
sudo .venv/bin/python bench_mode.py --config config.yaml
```

`벤치 전환 완료`와 `port0 사용 가능`이 표시되면 포트가 준비됐습니다. 이어서 나오는 `모터 측정은 시작하지 않았습니다`도 정상입니다. 이 가이드에서는 4단계에서 모터를 구동합니다. 포트를 확보하지 못했다면 [포트 점유 확인](#port-owner)으로 이동하세요.

<a id="sensor-check"></a>
## 2. 모터를 멈춘 상태에서 센서 확인하기

ESC에 연결된 배터리 전원(추진 전원)을 분리하고 Jetson과 HX711에 전원을 공급합니다. 아래 명령은 Pixhawk에 모터 명령을 보내지 않고 센서 값 20개만 읽습니다.

```bash
sudo chrt -r 10 .venv/bin/python support/read_loadcell.py --config config.yaml --samples 20 --timing
```

출력 첫 부분에 `수집 방식: native-c`가 나오고, 번호가 `1`부터 `20`까지 올라가는지 확인하세요. 마지막 줄의 `최대 SCK HIGH 상한 추정`이 50 µs 이내이고 오류 없이 끝나면 다음 단계로 진행합니다. 숫자 옆의 raw counts는 장착 하중에 따라 달라집니다.

- **BOARD 15가 input이라는 경고가 뜨면** [이 벤치의 pinmux 설정](#pinmux)을 적용하고 같은 센서 명령을 다시 실행하세요. 이 임시 설정은 Jetson을 재부팅하면 풀립니다.
- **교정값 또는 장착 방향을 바꿨다면** 기준 추를 올리기 전과 올린 후의 읽기 평균을 비교하세요. `(추를 올린 평균 − 처음 평균) / counts_per_kg`가 기준 추의 질량(kg)에 해당해야 합니다. 추를 내린 뒤 값이 처음 수준으로 돌아오는지도 확인합니다.

<a id="no-prop"></a>
### 처음 설치했거나 출력 배선을 바꿨다면 · 무프로펠러 점검

이미 같은 구성에서 이 점검을 마쳤다면 [3단계](#mapping-session)로 진행하세요. 처음에는 **프로펠러를 제거하고**, 시험할 ESC와 Pixhawk에 전원을 공급합니다. Pixhawk는 Disarmed, QGC의 Actuator Testing은 OFF로 둡니다.

```bash
sudo chrt -r 10 .venv/bin/python main.py --pwm 1100 --samples 20 \
  --motor-id lift_1 --condition-id no_prop_6s --results-dir data/results/no_prop_check
```

화면에서 `MEASURE`를 요청하면 입력합니다. `[3/4] 측정 20/20`과 `[4/4]` 결과 파일 경로를 확인하고 모터가 실제로 멈췄는지 확인하세요. ESC에 따라 1100 µs에서는 모터가 돌지 않을 수 있습니다. Python 명령에 따른 회전·정지를 확인할 때는 프로펠러를 제거한 상태에서 이 장비의 회전 시작을 이미 확인한 PWM을 사용합니다. 통신 단절 시 실제 정지도 프로펠러를 제거한 상태에서 확인하세요. 이 점검의 결과는 별도 폴더 `no_prop_check`에 저장됩니다.

<a id="measurement"></a>
<a id="mapping-session"></a>
## 3. 모터와 저장 폴더 선택하기

ESC 전원을 분리하고 시험할 모터와 프로펠러를 시험대에 고정합니다. 케이블이 Load cell을 당기지 않는지, 힘이 교정한 방향으로 전달되는지 확인하세요. 시험대의 허용 하중과 중단값(`max_abs_thrust_n`)을 확인하고 회전 영역을 비운 뒤, ESC 전원을 바로 차단할 수 있을 때 추진 전원을 연결합니다. 출력 직후의 안정화 시간과 초기값을 버리는 동안에는 소프트웨어가 추력 한계를 검사하지 않습니다.

**같은 모터·프로펠러 조합으로 여러 번 측정해 모을 폴더 하나를 정합니다.** 이 폴더가 한 Session입니다. 아래에서 시험할 조합의 코드 블록 **하나만** 실행하세요. 이름은 예시이므로 실제 모터와 프로펠러에 맞게 지정합니다.

**Lift 모터 · 프로펠러 A**

```bash
cd /home/psi/testbench_code
bench_motor=lift_1
bench_condition=lift_propA_6s
bench_results="$PWD/data/results/lift_propA_session01"
```

**Pusher 모터 · 프로펠러 B**

```bash
cd /home/psi/testbench_code
bench_motor=pusher_1
bench_condition=pusher_propB_6s
bench_results="$PWD/data/results/pusher_propB_session01"
```

선택한 폴더를 만들고 내용을 확인합니다.

```bash
sudo mkdir -p "${bench_results:?측정 폴더를 먼저 선택하세요}"
ls -la "$bench_results"
```

새 실험이면 이전 측정 원본이 없는 폴더를 사용하세요. 이어서 측정하는 경우에는 이전과 같은 폴더·모터·조건을 선택합니다. 같은 SSH 창에서는 이 선택을 한 번만 하면 됩니다. **새로 접속하거나 모터를 교체하면 이 단계에서 다시 선택**하세요. 모터와 조건 ID는 영문자·숫자로 시작하며 영문자, 숫자, `_`, `-`, `.`을 사용할 수 있습니다(최대 64자). 프로펠러 규격, 장착 방향, ESC 설정, 사용한 배터리 상태는 실험 노트에 기록합니다. 프로그램은 전압을 기록하지 않습니다.

<a id="one-run"></a>
## 4. 한 PWM에서 추력 측정값 100개 기록하기

아래 명령을 **한 번** 실행합니다. `--samples 100`은 본 측정에서 저장할 개수입니다. PWM은 프로그램이 물을 때 입력합니다.

```bash
sudo chrt -r 10 .venv/bin/python main.py --samples 100 \
  --motor-id "${bench_motor:?3단계에서 모터를 선택하세요}" \
  --condition-id "${bench_condition:?3단계에서 조건을 선택하세요}" \
  --results-dir "${bench_results:?3단계에서 폴더를 선택하세요}"
```

1. `고정 PWM [us]:`가 나오면 첫 시험값을 입력합니다. 예시에서는 `1100`을 입력하고 Enter를 누릅니다.
2. 화면에 표시된 모터 ID, 조건 ID, PWM, 반복 번호를 확인합니다. 새 Lift 폴더의 첫 실행이라면 `측정: lift_1 / lift_propA_6s / PWM 1100 us / 1회`입니다. 값이 맞고 장비가 준비됐으면 확인 문구에 `MEASURE`를 입력합니다.
3. `[1/4]`에서 영점(Tare)을 구하는 동안 손이나 기준 추를 시험대에 올리지 마세요. `[2/4]`에서 모터 출력을 유지하며 기본 10초를 기다린 뒤, `[3/4]`에서 Sample 수가 올라갑니다.
4. `[3/4] 측정 100/100`, `[4/4]`의 결과 경로, `요약 갱신`을 차례로 확인합니다. **실제 모터 정지까지 확인하면 한 번의 측정(Run)이 끝납니다.**

도중에 중단하려면 Ctrl+C를 누릅니다. 모터가 멈췄는지 확실하지 않으면 ESC 전원을 차단하세요. `실패` 또는 `정리 실패`가 표시됐다면 다음 PWM으로 올리기 전에 [해당 오류](#recovery)를 확인합니다.

<a id="repeat"></a>
## 5. 반복 횟수를 확인하고 다음 PWM 측정하기

Jetson 터미널에서 아래 파일을 확인하세요. 각 행의 `pwm_us`는 측정한 PWM, `n_runs`는 **분석에 포함된 Run 수**입니다.

```bash
sudo cat "${bench_results:?3단계에서 폴더를 선택하세요}/mapping_summary.csv"
```

| 지금 보이는 결과 | 다음에 할 일 |
|---|---|
| 1100 µs 행의 `n_runs`가 1 또는 2 | 정지와 냉각을 확인하고 [4단계 명령](#one-run)을 다시 실행합니다. PWM을 물으면 같은 값 `1100`을 입력합니다. |
| 1100 µs 행의 `n_runs`가 3 | 3회 반복 계획을 충족했습니다. 다음 시험값이 허용 범위 안의 1150 µs라면 같은 명령을 실행하고 이번에는 `1150`을 입력합니다. |
| Run을 마쳤는데 해당 PWM 행이 없거나 횟수가 늘지 않음 | 아래 `run_summary.csv`에서 해당 Run의 `eligible_for_mapping`과 `exclusion_reason`을 확인합니다. 실패한 시도에도 반복 번호가 붙을 수 있습니다. |
| 계획한 모든 PWM에서 필요한 `n_runs`를 채움 | 측정을 마치고 6단계에서 그래프를 만듭니다. 별도의 Session 종료 명령은 없습니다. |

```bash
sudo cat "${bench_results:?3단계에서 폴더를 선택하세요}/run_summary.csv"
```

한 Run을 자세히 보려면 `[4/4]`에 나온 `.summary.json`을 여세요. 100개 측정 예에서 정상 기록은 `status=completed`, `valid_samples=100`, `stop.nan_ack=true`, `stop.release_ack=true`입니다. ACK는 Pixhawk가 명령을 수락했다는 응답입니다. 같은 이름의 원본 CSV에서는 `sample` 행의 `elapsed_s`와 `thrust_n`을 함께 보세요. 측정 내내 추력이 오르거나 내려갔다면 고정부, 안정화 시간, 전원 상태를 확인한 뒤 다음 측정을 진행하세요.

계획을 50 µs 간격으로 잡았다면 **허용 범위 안에서만** 위 절차를 반복합니다. 1100~1900 µs 전체가 허용되는 예에서는 17개 PWM × 3회 = 모터 조합당 51 Run입니다. [측정 수와 예상 소요 시간](README.md#mapping)

<a id="analysis"></a>
## 6. 그래프 만들고 노트북에 결과 보관하기

**새로 접속해서 기존 결과만 분석할 때**는 먼저 실제 Session 폴더를 선택하세요. 아래 두 줄은 Lift 예시입니다. **방금 측정하던 터미널에서는 이 블록을 건너뛰고 다음 분석 명령부터** 실행합니다.

```bash
cd /home/psi/testbench_code
bench_results="$PWD/data/results/lift_propA_session01"
```

선택한 폴더의 원본으로 그래프를 만듭니다. 모터를 구동할 필요는 없습니다.

```bash
sudo .venv/bin/python support/analyze_mapping.py \
  --results-dir "${bench_results:?분석할 Session 폴더를 선택하세요}"
```

출력의 `mapping_rows`는 실제 측정한 그룹별 PWM 행 수이고, `plot`은 저장한 PNG 경로입니다. 예를 들어 한 조합에서 1100 µs와 1150 µs를 세 번씩 모두 성공했다면 `mapping_rows`는 **2**, `parameter_rows`는 **51**입니다. 결과가 비어 있다면 원본 CSV·JSON이 **바로 안에** 들어 있는 폴더를 선택했는지 확인하세요. 부모 폴더인 `data/results`의 하위 폴더까지 검색하지 않습니다.

원본 없이 `mapping_summary.csv`만 받은 경우에는 [요약 CSV로 분석하기](#summary-only)를 사용하세요.

**노트북으로 복사하기.** `sudo`로 측정하면 요약 CSV 일부는 일반 계정에서 바로 복사할 수 없습니다. Jetson에서 아래 명령으로 **Session 폴더와 사용한 `config.yaml`**을 ZIP 하나에 담습니다. ZIP은 현재 계정이 읽을 수 있고, 복사할 때마다 새 파일명으로 저장됩니다.

```bash
cd /home/psi/testbench_code
bench_zip=$(mktemp --suffix=.zip "$HOME/bench-results-XXXXXXXX")
sudo .venv/bin/python -m zipfile -c "$bench_zip" "${bench_results:?분석한 Session 폴더를 선택하세요}" config.yaml &&
  printf 'scp psi@100.69.101.29:%s .\n' "$bench_zip"
```

**노트북에서 새 Windows PowerShell 창**을 열고 다운로드 폴더로 이동합니다.

```powershell
Set-Location (Join-Path $env:USERPROFILE 'Downloads')
```

Jetson이 출력한 `scp psi@…` 명령 전체를 이 PowerShell 창에 붙여넣고 실행하세요. 복사가 끝나면 다운로드한 ZIP의 압축을 풀고 Session 폴더를 엽니다. 다음 세 파일부터 보면 됩니다.

- **`mapping_graph.png`**에서 PWM별 추력 곡선을 봅니다. 점은 측정한 PWM의 대표 추력, 오차막대는 반복 측정 평균 사이의 표준편차입니다. 추가로 측정했다면 분석 명령을 다시 실행해 그림을 갱신합니다.
- **`mapping_summary.csv`**에서 PWM별 실측 평균과 반복 횟수를 확인합니다.
- **`parametr.csv`**에서 원하는 PWM의 예상 추력을 찾습니다. `point_type=measured`는 실측 지점, `interpolated`는 두 실측 지점 사이의 보간값입니다. 표는 **PWM → 추력(N)** 방향입니다. 천이 펌웨어에 적용하려면 목표 추력에서 명령을 찾는 역변환을 별도로 구현해야 합니다. [결과 파일별 설명](README.md#results)

<a id="restore"></a>
## 7. 비행용 ROS로 복귀하기

모터가 멈췄는지 확인하고 ESC 전원을 분리합니다. QGC의 시험 스위치를 OFF로 둡니다. 비행과 벤치에 같은 Pixhawk를 쓴다면 백업한 비행용 PX4 설정으로 DDS 포트, 속도, 변경한 출력 파라미터를 복원하고 필요한 경우 Pixhawk를 재부팅합니다.

**Jetson 터미널**에서 기존 Agent를 다시 시작합니다.

```bash
cd /home/psi/testbench_code
sudo .venv/bin/python ros_mode.py --config config.yaml
sudo docker logs --tail 30 microxrce-agent
```

`ROS Agent 실행 복구`와 저장된 포트 경로가 나오면 Jetson의 Agent가 해당 포트를 다시 사용하고 있는 것입니다. 비행용 ROS에서 평소 사용하던 topic을 실제로 수신하는지 확인합니다.

<a id="installation"></a>
## 처음 설치할 때 · A부터 E까지

### A. Jetson에 프로그램 설치하기

먼저 노트북에 프로젝트 소스가 있고 Jetson에 SSH로 접속할 수 있는지 확인하세요. 아래 복사·압축 해제 명령은 **새로 설치하는 빈 폴더에만** 사용합니다. 이미 설치된 벤치에는 장비별 `config.yaml`과 측정 기록이 있습니다. 이전 버전에서 바꾸는 경우 [기존 설치 업데이트](#pwm-only-update)를 따르세요.

새로 설치할 때는 **Windows PowerShell**에서 아래를 실행합니다. `$repo`는 노트북에 소스가 있는 폴더입니다.

```powershell
$repo = "$env:USERPROFILE\OneDrive\PSI\testbench\testbench_code"
$archive = "$env:TEMP\testbench_source.tar"
tar.exe -C $repo --exclude=.venv --exclude=.git --exclude=__pycache__ --exclude=*.so --exclude=data/results -cf $archive .
scp $archive psi@100.69.101.29:/tmp/testbench_source.tar
ssh psi@100.69.101.29
```

이제 **Jetson 터미널**에서 파일을 풀고 필요한 프로그램을 설치합니다. 첫 두 줄은 빈 설치 경로에만 사용하세요.

```bash
mkdir -p /home/psi/testbench_code
tar -xf /tmp/testbench_source.tar -C /home/psi/testbench_code
cd /home/psi/testbench_code
sudo apt update
sudo apt install python3-venv build-essential busybox psmisc util-linux
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip install Jetson.GPIO==2.1.13
.venv/bin/python support/read_loadcell.py --build-native
```

마지막 명령이 **C 수집기 빌드 완료**와 `sensors/_hx711_native.so` 경로를 출력하면 설치가 끝났습니다. 이 파일은 바로 이 Jetson에서 컴파일합니다. C 소스나 실행 장비가 바뀌면 다시 빌드하세요. 가이드의 Python 명령은 이 프로젝트에 설치된 `.venv/bin/python`을 사용합니다.

**선택 사항 · 장비 없이 연습하기.** 첫 명령으로 모의 측정값 20개를 저장하고, 두 번째 명령으로 그래프를 만듭니다. 끝나면 `data/simulation_results/mapping_graph.png`가 생깁니다.

```bash
.venv/bin/python main.py --simulate --pwm 1500 --samples 20 --results-dir data/simulation_results
.venv/bin/python support/analyze_mapping.py --results-dir data/simulation_results --include-simulated
```

<a id="connections"></a>
### B. 전원과 신호선 연결하기

배선할 때는 배터리에서 ESC로 들어가는 전원(추진 전원)을 분리하고 프로펠러를 제거합니다. 다른 모터의 ESC 전원도 분리해 시험할 모터 한 개만 구동될 수 있게 하세요.

![노트북과 Jetson의 연결 경로, Pixhawk와 ESC의 전원 경로](docs/images/hardware_overview.png)

| 연결할 곳 | 이 시험대의 연결 |
|---|---|
| Jetson USB ↔ Pixhawk `TELEM3` | CP2102 USB-to-TTL adapter를 씁니다. TELEM3 **2번 TX → adapter RX**, **3번 RX → adapter TX**, **6번 GND → adapter GND**를 연결합니다. 3.3 V UART를 사용하고 1·4·5번은 비워 둡니다. 커넥터 방향은 [제조사 핀 도면](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports)에서 확인하세요. |
| Pixhawk → ESC | `I/O PWM OUT` 확장 보드의 **MAIN 1 신호와 GND**를 시험할 ESC에 연결합니다. `FMU PWM OUT`은 AUX입니다. ESC 전원과 BEC 배선은 해당 ESC 사양을 따릅니다. |
| Load cell → HX711 → Jetson | Load cell의 여자·신호선을 모듈 표기와 센서 사양에 맞춥니다. HX711의 **DOUT → Jetson BOARD 7**, **SCK → BOARD 15**, **GND → 공통 GND**입니다. BOARD 번호는 40핀 헤더의 물리 번호입니다. 모듈의 디지털 전원과 DOUT 레벨이 Jetson의 3.3 V 로직에 맞는지 확인합니다. |
| 배터리 → ESC와 Pixhawk | 6S에 맞는 ESC와 Power module을 사용하고 모듈 출력은 Pixhawk 전원 커넥터에 연결합니다. 배터리 전압이 직접 걸리는 단자와 TELEM3·GPIO 신호핀을 구별하세요. |
| 노트북 → Pixhawk | USB-C 데이터 케이블로 QGC를 연결합니다. 설정 후 Power module이 Pixhawk에 전원을 공급하면 측정 중에는 이 케이블을 분리해도 됩니다. |

HX711은 이 구성에서 **채널 A, Gain 128, RATE 10 Sample/s**를 사용합니다. RATE는 모듈의 실제 설정을 확인해 두세요. YAML에 숫자를 쓰는 것만으로 센서 속도가 바뀌지는 않습니다.

<a id="calibration"></a>
### C. Load cell 교정하기

같은 배선·장착 상태에서 이미 교정했다면 기존 `counts_per_kg`를 보존하고 D로 진행하세요. 계수는 나중에 [센서 점검](#sensor-check)에서 기준 추로 확인합니다. 처음 교정하거나 Load cell·장착 방향·여자 전원·Gain이 달라졌다면 아래 순서로 확인합니다.

1. HX711과 Jetson 사이의 신호선을 분리합니다. HX711의 **DOUT는 Arduino Uno의 3번 핀**, **SCK는 4번 핀**에 연결합니다. 모듈 전원과 공통 GND는 Uno와 해당 HX711 모듈에 맞춥니다.
2. Arduino IDE에서 [교정 Sketch](arduino_calibration/arduino_calibration.ino)를 열고 **bogde의 HX711 라이브러리**를 설치합니다. Uno와 실제 COM port를 선택한 뒤 업로드합니다.
3. **Serial Monitor**에서 `115200 baud`, 줄 끝 `Newline`을 선택합니다. 기준 추를 치우고 고정부가 안정되면 `ZERO`를 입력합니다.
4. 기준 추를 올리고 안정된 뒤 **지금 올라간 추의 총질량(g)**을 입력합니다. 예를 들어 500 g을 얹고 `500`, 여기에 500 g을 더 얹고 `1000`을 입력합니다. 허용 하중 안에서 여러 점을 측정하고 각 점의 기록 완료를 기다립니다.
5. `STOP`을 입력하고 출력된 `counts_per_kg`를 부호까지 그대로 적어 둡니다. 기준 추를 올린 상태와 내린 상태에서 각각 `CHECK`를 입력해 표시값을 확인합니다. 측정점과 계수는 Serial Monitor에서 따로 보관하세요.
6. Uno를 분리하고 HX711을 Jetson에 다시 연결합니다. E에서 계수를 `config.yaml`에 입력합니다. 매 Run의 영점은 Jetson이 직접 구합니다.

<a id="qgc"></a>
### D. QGC에서 TELEM3와 MAIN 1 설정하기

비행에도 쓰는 Pixhawk라면 먼저 **기존 PX4 파라미터를 내보내 보관**하세요. 벤치로 전환하기 전의 TELEM3 용도와 속도, 출력 설정을 함께 기록합니다. 기체는 Disarmed 상태로 둡니다.

**D-1. 통신 포트 설정**

`Vehicle Setup → Parameters`에서 아래 이름을 검색합니다. 여기서 `MAV_1`은 MAVLink 연결의 번호이고 `TELEM 3`은 실제로 케이블을 꽂은 포트입니다.

| QGC 파라미터 | 현재 장비에서 설정할 값 |
|---|---|
| `MAV_1_CONFIG` / `MAV_1_MODE` | `TELEM 3` / `Onboard` |
| `MAV_1_FLOW_CTRL` | `Force off`. TX·RX·GND 세 선으로 통신합니다. |
| `SER_TEL3_BAUD` | `115200`. Jetson 쪽 `pixhawk.baud`와 같아야 합니다. |
| `MAV_1_RATE` | `0 B/s`. MAVLink 송신량을 자동으로 정합니다. UART 속도 115200은 위 항목에 입력합니다. |
| `MAV_SYS_ID` / `MAV_COMP_ID` | 이 Pixhawk는 `1` / `1`입니다. Jetson의 수신 대상 ID와 맞춥니다. |

기존 TELEM1 설정은 그대로 사용합니다. 다른 MAVLink 연결이나 비행용 DDS가 TELEM3를 쓰고 있으면 저장해 둔 비행 설정을 기준으로 해당 포트를 먼저 비웁니다. 변경 사항을 저장하고 재부팅이 요구되면 **Pixhawk**를 재부팅하세요. QGC에서 재부팅 실패가 뜨면 추진 전원을 분리하고 USB와 Power module을 포함한 Pixhawk 전원을 모두 분리합니다. LED가 꺼진 뒤 설정용 전원을 다시 연결해 값이 유지됐는지 확인합니다.

**D-2. ESC 출력 설정**

`Vehicle Setup → Actuators → PWM MAIN` 또는 Parameters에서 아래 값을 확인합니다. 이 표는 현재 장비 기준입니다. 다른 ESC를 쓰면 지원하는 PWM 주파수와 펄스 범위를 확인하세요.

| QGC 파라미터 | 현재 값 | 확인할 내용 |
|---|---|---|
| `PWM_MAIN_FUNC1` | `Motor 1` (101) | Motor 1 명령이 실제 MAIN 1으로 갑니다. 같은 Motor 1을 다른 MAIN/AUX에도 중복 배정하지 않습니다. |
| `PWM_MAIN_DIS1` / `PWM_MAIN_MIN1` / `PWM_MAIN_MAX1` | `1000` / `1100` / `1900` µs | 차례로 Disarmed, 최소 운전, 최대 운전 펄스 폭입니다. |
| `PWM_MAIN_TIM0` | `PWM 400 Hz` | MAIN 1과 2가 공유하는 타이머입니다. MAIN 1만 사용해도 이 설정이 적용됩니다. MAIN 2에 ESC를 추가할 필요는 없습니다. |
| `PWM_MAIN_REV` / `CA_R_REV` | `0` / `0` | 이 장비는 선택한 채널의 출력 반전과 양방향 모터 기능을 사용하지 않습니다. |
| `THR_MDL_FAC` / `COM_MOT_TEST_EN` | `0.0` / `Enabled` (1) | 벤치의 추력 모델 설정과 Actuator testing 허용 값입니다. 프로그램이 연결할 때 읽어 확인합니다. |

![QGC에서 MAIN 1을 Motor 1에 배정한 화면](docs/images/qgc_main1_function.png)

위 화면의 `PWM_MAIN_FUNC1` 값이 `Motor 1`인지 확인하세요. 펄스 폭과 주파수는 다음 QGC 화면에서 확인할 수 있습니다. [Disarmed](docs/images/qgc_main1_disarmed.png) · [Minimum](docs/images/qgc_main1_minimum.png) · [Maximum](docs/images/qgc_main1_maximum.png) · [MAIN 1–2 타이머](docs/images/qgc_main12_timer.png)

**D-3. Motor 1 회전 및 정지 확인**

프로펠러를 제거하고 시험할 ESC에만 추진 전원이 연결됐는지 확인한 뒤 QGC의 Actuator Testing을 켭니다. `Motor 1` 슬라이더만 움직여 선택한 모터가 회전하는지 확인합니다. 슬라이더를 내리고 시험 스위치를 **OFF**로 바꾼 뒤 실제 정지를 확인합니다. 확인을 마친 뒤 Python 측정 중에는 이 스위치를 OFF로 둡니다. 비행용 기체의 모터 개수와 다른 Motor 기능 배정을 바꿀 필요는 없습니다.

<a id="configuration"></a>
### E. Jetson의 config.yaml에 장비 설정 입력하기

Jetson에서 아래 명령으로 현재 설정을 백업하고 편집합니다. 목록에서 **Silicon Labs CP2102**의 이름을 찾아 복사해 두세요. 같은 목록의 Quectel EC25는 모뎀입니다.

```bash
cd /home/psi/testbench_code
cp config.yaml "config.yaml.backup.$(date +%Y%m%d_%H%M%S)"
ls -l /dev/serial/by-id/
```

`nano config.yaml`로 설정 파일을 엽니다. 편집기에서 Ctrl+W로 항목 이름을 검색하고 기존 줄의 값만 고치세요. `null`은 아직 입력하지 않은 값입니다. 예를 들어 `pixhawk.port`는 `pixhawk:` 아래의 `port:` 줄입니다. 이 시험대의 배선과 QGC 설정을 사용했다면 다음과 같이 입력합니다.

| YAML 구역 | 실제로 채우거나 확인할 항목 |
|---|---|
| `pixhawk` | `port`에 `/dev/serial/by-id/`와 복사한 CP2102 이름을 이어 붙인 경로, `baud: 115200`. 현재 `target_system / target_component = 1 / 1`, `source_system / source_component = 245 / 191`입니다. |
| `pixhawk` 출력 | `output_channel: 1`, `motor_function: 101`. `pwm_disarmed_us / pwm_min_us / pwm_max_us = 1000 / 1100 / 1900`. D-3에서 회전과 OFF 후 정지를 직접 확인한 다음 `bench_verified: true`로 설정합니다. |
| `hx711` | `dout_pin: 7`, `sck_pin: 15`, `gain: 128`, `rate_sps: 10`. 실제 3.3 V 호환과 공통 GND를 확인한 뒤 `logic_3v3_verified: true`로 설정합니다. |
| `hx711` 시간 검사 | `max_sck_high_us: 50.0`. 계측기로 파형을 확인하지 않은 현재 구성은 `timing_verified: false`입니다. 소프트웨어 시간 검사를 유지하면서 진행할 때 `allow_unverified_timing: true`를 사용합니다. |
| `calibration` | `counts_per_kg`에 C에서 확인한 계수를 부호까지 입력합니다. 기본값은 `tare_samples: 20`, `gravity_m_s2: 9.80665`입니다. |
| `experiment` | `max_abs_thrust_n`에 시험을 중단할 **힘의 절댓값(N)**을 입력합니다. Load cell 정격, 이미 걸린 하중, 고정부 허용 하중을 고려해 해당 장비에서 정합니다. 5 kg은 센서 정격이므로 여기에 그대로 적을 숫자가 아닙니다. |
| `logging` | `results_dir: data/results`는 기본 저장 위치입니다. 정식 측정 때는 `--results-dir`로 Session 폴더를 지정합니다. |

기본 설정은 PWM 출력 후 10초 대기(`stabilization_s`), 초기값 5개 폐기(`discard_after_start`), 일반 읽기 오류 누적 5회 허용(`max_invalid_samples`), 실험 시간 상한 300초(`max_duration_s`)입니다. 예전 YAML에 남은 `battery` 구역은 현재 프로그램이 읽지 않습니다.

Ctrl+O, Enter, Ctrl+X 순으로 눌러 저장하고 편집기를 닫습니다. 아래 명령으로 입력값을 검사하세요.

```bash
.venv/bin/python -c "from settings import load_config, validate; validate(load_config('/home/psi/testbench_code/config.yaml')); print('config OK')"
```

`config OK`가 나오면 [1단계](#session)의 Jetson 명령인 `bench_mode.py`부터 진행하세요. 필드 이름이 포함된 오류가 나오면 `nano config.yaml`로 그 항목을 고친 뒤 같은 검사를 다시 실행합니다.

<a id="recovery"></a>
## 문제가 생겼을 때

추진 전원을 분리하고 화면에 나온 증상부터 찾으세요.

| 화면에 보이는 증상 | 먼저 확인할 것 |
|---|---|
| 핀·Gain·RATE·3.3 V 설정 필요 | 실행 중인 Jetson의 `config.yaml`을 열고 [E의 입력값](#configuration)과 실제 배선을 대조합니다. |
| `/dev/mem` 권한 경고, 또는 채널 15가 pinmux에서 input | 전자는 pinmux 읽기 권한이 없다는 뜻입니다. 가이드의 `sudo`와 가상환경으로 다시 확인합니다. 후자는 핀 자체의 모드 문제입니다. 현재 보드에서 [BOARD 15 임시 설정](#pinmux)을 적용합니다. |
| `_hx711_native.so` 누락·버전 불일치 | 현재 Jetson에서 `.venv/bin/python support/read_loadcell.py --build-native`를 다시 실행하고 Jetson.GPIO 2.1.13을 확인합니다. |
| `DOUT 고정 LOW`, `다음 변환 HIGH 전환 미확인` | HX711 연결과 전원, 공통 GND, DOUT/SCK 방향, BOARD 핀 번호를 확인합니다. [2단계 센서 점검](#sensor-check)을 다시 실행해 값 20개가 들어오는지 봅니다. |
| `SCK high 상한 추정 57.8 us 초과` 등 | `native-c` 사용 여부와 pinmux를 확인하고, `sudo chrt -r 10`으로 경쟁 작업을 줄인 상태에서 단독 읽기를 반복합니다. 계속 실패하면 파형과 부하를 조사하세요. 50 µs 시간 제한을 유지합니다. |
| `device reports readiness ... returned no data` | CP2102 연결과 포트 점유를 확인합니다. 아래 명령에서 `microxrce-agent`가 포트를 점유하면 [1단계](#session)에서 포트를 전환합니다. |
| PX4 `HEARTBEAT` 시간 초과 | CP2102 경로, 교차 연결한 TX/RX와 공통 GND, TELEM3 할당, 양쪽의 115200 baud, 대상 ID를 확인합니다. |
| PX4 파라미터 불일치, `ACTUATOR_TEST ACK` 시간 초과 | 오류에 나온 MAIN 출력 값을 QGC와 대조합니다. Disarmed 상태, `COM_MOT_TEST_EN`, Motor 1 중복 할당, QGC 시험 OFF, 포트를 쓰는 다른 프로그램을 확인합니다. 정지 ACK 수신만으로 이전 구동 명령의 성공 여부를 판단할 수 없습니다. |
| 유효하지 않은 표본 누계 초과, 추력 한계 초과 | 센서 단독 읽기와 교정을 먼저 확인하고 고정부의 하중을 점검합니다. 원인이 확인되기 전에 허용 횟수나 힘 한계를 올려 재시도하지 마세요. |
| Mapping에 쓸 행이 없거나 그래프의 점이 빠짐 | 올바른 Session 폴더인지 확인하고 `run_summary.csv`의 `exclusion_reason`, `mapping_summary.csv`의 PWM과 `n_runs`를 봅니다. 반복이 하나면 오차막대가 비어 있습니다. |

<a id="port-owner"></a>
### CP2102 포트 점유 확인

Jetson 터미널에서 실행하세요. 아무 프로세스도 점유하지 않으면 `fuser`가 아무것도 출력하지 않을 수 있습니다.

```bash
bench_port="/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
ls -l "$bench_port"
sudo fuser -v "$bench_port"
```

<a id="pinmux"></a>
### BOARD 15 pinmux 임시 설정

이 시험대의 Orin Nano에서는 재부팅 후 Jetson.GPIO가 `User requested output for channel "15", but it is set to input in pinmux`라는 경고와 함께 아래 명령을 제시했습니다. **같은 보드·핀 구성에서 같은 경고와 주소를 확인한 경우에만** Jetson에서 적용합니다.

```bash
sudo busybox devmem 0x2440020 w 0x5
```

적용한 뒤 [2단계 센서 읽기](#sensor-check)를 다시 실행합니다. 임시 설정은 재부팅하면 풀립니다. 다른 보드나 핀에서는 해당 보드와 BSP의 안내에 따라 설정하세요. [NVIDIA pinmux 문서](https://docs.nvidia.com/jetson/archives/r36.3/DeveloperGuide/HR/JetsonModuleAdaptationAndBringUp/JetsonOrinNxNanoSeries.html#generating-the-pinmux-dtsi-files)

<a id="pwm-only-update"></a>
## 부록 · 이전 데이터와 선택 작업

### 전압을 기록하던 버전 업데이트

전압을 기록하던 버전에서 현재 버전으로 바꿀 때 기존 배포본 `testbench_pwm_only_update_20261122.zip`을 사용할 수 있습니다. ZIP은 `config.yaml`, native 라이브러리와 측정 원본을 포함하지 않습니다. 먼저 측정을 끝내고, Windows의 Downloads에 둔 ZIP을 **PowerShell**에서 전송합니다.

```powershell
scp "$env:USERPROFILE\Downloads\testbench_pwm_only_update_20261122.zip" psi@100.69.101.29:/tmp/
```

**Jetson 터미널**에서 소스와 설정을 백업한 뒤 적용합니다. 아래 백업의 제외 대상인 측정 데이터는 기존 결과 폴더에 계속 보관됩니다.

```bash
cd /home/psi/testbench_code
bench_backup="/home/psi/testbench_before_pwm_only_$(date +%Y%m%d_%H%M%S).tar.gz"
tar --exclude=.venv --exclude=.git --exclude=__pycache__ --exclude=data/results -czf "$bench_backup" .
sudo .venv/bin/python -m zipfile -e /tmp/testbench_pwm_only_update_20261122.zip .
.venv/bin/python -m pip install -r requirements.txt
```

이전 ZIP의 문서는 영어판입니다. Jetson에서도 이 한국어판을 보려면 코드 업데이트 후 **Windows PowerShell**에서 현재 소스의 문서 두 개를 전송하세요. 기존 설치 파일이 `sudo`로 생성된 경우를 고려해 임시 폴더를 거쳐 설치합니다.

```powershell
$repo = "$env:USERPROFILE\OneDrive\PSI\testbench\testbench_code"
scp "$repo\README.md" "$repo\Implementation guide.md" psi@100.69.101.29:/tmp/
ssh -t psi@100.69.101.29 'cd /home/psi/testbench_code && sudo cp /tmp/README.md /tmp/Implementation\ guide.md .'
```

기존 실행 명령에 `--voltage-bin-width`가 있으면 제거합니다. 이전 데이터는 CSV·JSON 원본이 들어 있는 Session 폴더에서 [6단계 분석](#analysis)을 실행하세요. 예전 전압 열은 건너뛰고 새 기준으로 요약합니다. 전압 구간별로 나뉜 이전 `mapping_summary.csv`에는 동일 PWM이 여러 행일 수 있어 원본에서 다시 집계해야 합니다.

### ESC endpoint calibration

제조사가 high/low PWM 방식의 교정을 지정한 ESC에만 적용합니다. 일반 측정과 [Load cell 교정](#calibration)은 이 모드를 사용하지 않습니다. 필요한 경우 프로펠러를 제거하고 ESC 전원을 분리한 상태에서 제조사의 두 endpoint와 유지 시간을 확인합니다. `main.py --mode esc-calibrate`가 요구하는 high/low PWM을 입력하고 확인 문구 `ESC_CALIBRATE` 이후 화면의 전원 연결 안내를 따릅니다. 완료 여부는 제조사의 표시·동작으로 확인하세요.

<a id="summary-only"></a>
### 원본 없이 보간표와 그래프 다시 만들기

`mapping_summary.csv`만 받은 경우에는 해당 파일이 들어 있는 **실제 폴더**를 `bench_results`로 지정하고 아래 명령을 실행하세요. `parametr.csv`와 `mapping_graph.png`가 같은 폴더에 생성됩니다. 그래프가 필요 없으면 `--no-plot`을 붙이세요.

```bash
sudo .venv/bin/python support/analyze_mapping.py \
  --mapping-summary "${bench_results:?요약 CSV가 있는 폴더를 선택하세요}/mapping_summary.csv"
```
