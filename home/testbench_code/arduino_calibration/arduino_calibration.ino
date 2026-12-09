/*
 * Arduino Uno + bogde/HX711: 원하는 개수의 기준 추 측정 후 STOP으로 교정.
 * 시리얼 모니터 115200 baud / 새 줄(Newline). 모터를 제어하지 않습니다.
 *
 * 추 제거 → ZERO → 총무게 g 입력을 원하는 만큼 반복 → STOP → CHECK.
 * 예: ZERO, 500, 1000, 1500, ... 4500, STOP. 각 입력 사이 실제 추를 바꿉니다.
 * 결과 counts_per_kg를 config.yaml에 복사합니다. 음수 부호도 보존하세요.
 */
#include <HX711.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <limits.h>
#include <float.h>

// 사용자 설정을 보존했습니다. 실제 Uno 배선과 반드시 같아야 합니다.
// DOUT/SCK는 서로 다른 2~19번 핀을 씁니다. 0/1은 USB 시리얼에 사용됩니다.
const int DOUT_PIN = 3;
const int SCK_PIN = 4;
const byte SAMPLE_COUNT = 20;
const unsigned long READY_TIMEOUT_MS = 1000;
const byte COMMAND_CAPACITY = 32;

enum CalibrationStep { WAIT_ZERO, COLLECT_POINTS, READY_TO_CHECK };
CalibrationStep step = WAIT_ZERO;
HX711 scale;
bool sensorReady = false;
double offsetCounts = 0.0;
double countsPerKg = 0.0;

// 점마다 배열을 늘리지 않고 합계만 보관합니다. 측정 개수를 미리 정하지 않습니다.
// m=기준 추 kg, d=평균 raw-영점일 때 최종 계수 k = 합(m*d) / 합(m*m).
// 영점은 ZERO에서 고정합니다. 점별 계수의 단순 평균이나 절편까지 구하는 회귀와 다릅니다.
unsigned long pointCount = 0;
double sumMassSquared = 0.0;
double sumMassDelta = 0.0;
double minimumMassKg = 0.0;
double maximumMassKg = 0.0;

// 짧은 고정 버퍼로 입력받아 긴 붙여넣기나 반복 입력이 Uno RAM을 잠식하지 않게 합니다.
char commandBuffer[COMMAND_CAPACITY];
byte commandLength = 0;
bool discardLongLine = false;

void resetSession() {
  step = WAIT_ZERO;
  offsetCounts = 0.0;
  countsPerKg = 0.0;
  pointCount = 0;
  sumMassSquared = 0.0;
  sumMassDelta = 0.0;
  minimumMassKg = 0.0;
  maximumMassKg = 0.0;
}

void printStep() {
  if (step == WAIT_ZERO) {
    Serial.println(F("[1/3] 기준 추를 제거하고 안정되면 ZERO 입력 후 Enter."));
  } else if (step == COLLECT_POINTS) {
    Serial.println(F("[2/3] 현재 올라간 추의 총무게 g를 입력하세요. 예: 500, 1000, 1500."));
    Serial.print(F("기록된 점 수: "));
    Serial.println(pointCount);
    Serial.println(F("개수 제한을 미리 정하지 않습니다. 원하는 만큼 기록한 뒤 STOP으로 계산합니다."));
  } else {
    Serial.println(F("[3/3] CHECK로 무게 확인. STOP으로 결과 재표시. 새 실행은 RESET → ZERO."));
  }
}

bool meanRaw(double &result) {
  // 한 무게를 입력할 때 새 raw 20개를 평균냅니다. 실패한 점은 합계에 넣지 않습니다.
  // 20개의 signed 24bit 숫자 합은 32bit long에 들어가므로 합산 중 반올림을 줄입니다.
  long total = 0;
  for (byte sampleIndex = 0; sampleIndex < SAMPLE_COUNT; ++sampleIndex) {
    if (!scale.wait_ready_timeout(READY_TIMEOUT_MS)) {
      Serial.println(F("오류: HX711 응답 시간 초과. 전원/접지/DT/CLK를 확인하고 다시 입력하세요."));
      return false;
    }
    long raw = scale.read();
    if (raw == -8388608L || raw == 8388607L) {
      Serial.println(F("오류: ADC 포화. 과부하/로드셀 배선/전원을 확인하세요."));
      return false;
    }
    total += raw;
  }
  result = (double)total / SAMPLE_COUNT;
  return true;
}

void recordPoint(double massGrams) {
  double massKg = massGrams / 1000.0;
  double squaredMass = massKg * massKg;
  if (!isfinite(massKg) || massKg <= 0.0 || !isfinite(squaredMass) || squaredMass <= 0.0 || pointCount == ULONG_MAX) {
    Serial.println(F("오류: 입력값/점 수가 계산 범위를 벗어납니다. 현재 데이터는 유지합니다."));
    return;
  }
  double loadedCounts = 0.0;
  if (!meanRaw(loadedCounts)) {
    return;
  }
  double deltaCounts = loadedCounts - offsetCounts;
  double nextSquared = sumMassSquared + squaredMass;
  double nextProduct = sumMassDelta + massKg * deltaCounts;
  if (!isfinite(nextSquared) || !isfinite(nextProduct)) {
    Serial.println(F("오류: 누적 계산 범위 초과. 이 점은 제외합니다. 기존 점으로 STOP 가능."));
    return;
  }
  sumMassSquared = nextSquared;
  sumMassDelta = nextProduct;
  if (pointCount == 0 || massKg < minimumMassKg) {
    minimumMassKg = massKg;
  }
  if (pointCount == 0 || massKg > maximumMassKg) {
    maximumMassKg = massKg;
  }
  ++pointCount;
  // 전체 점 배열은 저장하지 않으므로 필요한 원시 기록은 이 시리얼 줄을 복사하세요.
  Serial.print(F("POINT,"));
  Serial.print(pointCount);
  Serial.print(F(","));
  Serial.print(massGrams, 3);
  Serial.print(F(","));
  Serial.print(loadedCounts, 3);
  Serial.print(F(","));
  Serial.println(deltaCounts, 3);
  Serial.println(F("기록 완료. 다음 총무게를 입력하거나 STOP을 입력하세요."));
}

void printResult() {
  Serial.print(F("측정점 수: "));
  Serial.println(pointCount);
  Serial.print(F("총무게 범위 [g]: "));
  Serial.print(minimumMassKg * 1000.0, 3);
  Serial.print(F(" ~ "));
  Serial.println(maximumMassKg * 1000.0, 3);
  Serial.print(F("counts_per_kg: "));
  Serial.println(countsPerKg, 6);
  Serial.println(F("위 숫자를 config.yaml에 부호 그대로 복사하세요. 추가 1000배 하지 않습니다."));
  Serial.println(F("영점 고정 최소제곱 계수입니다. EEPROM/PC 파일에는 자동 저장하지 않습니다."));
  if (minimumMassKg == maximumMassKg) {
    Serial.println(F("참고: 한 종류의 무게만 측정했습니다. 여러 무게 구간의 확인은 별도로 필요합니다."));
  }
}

void finishCalibration() {
  if (pointCount == 0 || sumMassSquared <= 0.0) {
    Serial.println(F("아직 계산할 측정점이 없습니다. 총무게를 하나 이상 입력한 뒤 STOP하세요."));
    return;
  }
  double candidate = sumMassDelta / sumMassSquared;
  if (!isfinite(candidate) || fabs(candidate) <= 0.000001 || fabs(candidate) > FLT_MAX) {
    Serial.println(F("계수 계산 실패: 무게 변화/부호/배선을 확인하세요. 결과는 확정하지 않습니다."));
    return;
  }
  countsPerKg = candidate;
  scale.set_offset((long)lround(offsetCounts));
  scale.set_scale((float)countsPerKg);
  step = READY_TO_CHECK;
  printResult();
  printStep();
}

void processCommand(char *command) {
  // STOP/stop/ Stop 모두 받습니다. 단위 글자나 잘못 붙인 숫자는 거부합니다.
  while (isspace((unsigned char)*command)) {
    ++command;
  }
  char *end = command;
  while (*end) {
    *end = (char)toupper((unsigned char)*end);
    ++end;
  }
  while (end > command && isspace((unsigned char)*(end - 1))) {
    *--end = '\0';
  }
  if (*command == '\0') {
    return;
  }
  if (strcmp(command, "HELP") == 0) {
    printStep();
    return;
  }
  if (strcmp(command, "RESET") == 0) {
    resetSession();
    Serial.println(F("이번 실행의 영점/측정점/계수를 비웠습니다. 추를 제거하세요."));
    printStep();
    return;
  }
  if (step == WAIT_ZERO) {
    if (strcmp(command, "ZERO") != 0) {
      printStep();
      return;
    }
    if (meanRaw(offsetCounts)) {
      step = COLLECT_POINTS;
      Serial.println(F("영점 완료. POINT,번호,총무게_g,평균_raw,영점차이_raw 형식으로 기록합니다."));
      printStep();
    }
    return;
  }
  if (strcmp(command, "STOP") == 0) {
    if (step == READY_TO_CHECK) {
      printResult();
    } else {
      finishCalibration();
    }
    return;
  }
  if (step == COLLECT_POINTS) {
    char *endPointer = nullptr;
    double massGrams = strtod(command, &endPointer);
    if (endPointer == command || *endPointer != '\0' || !isfinite(massGrams) || massGrams <= 0.0) {
      Serial.println(F("총무게를 양수 그램 숫자로 입력하세요. 예: 500. 끝내려면 STOP, 새로 시작은 RESET."));
      return;
    }
    recordPoint(massGrams);
    return;
  }
  if (strcmp(command, "CHECK") != 0) {
    printStep();
    return;
  }
  double rawCounts = 0.0;
  if (meanRaw(rawCounts)) {
    double measuredKg = (rawCounts - offsetCounts) / countsPerKg;
    Serial.print(F("측정 무게 [g]: "));
    Serial.print(measuredKg * 1000.0, 3);
    Serial.print(F(" / 힘 [N]: "));
    Serial.println(measuredKg * 9.80665, 6);
    Serial.println(F("이 CHECK는 교정점에 추가되지 않습니다. 새 교정 실행은 RESET."));
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("=== HX711 다점 교정: 115200 baud / 새 줄(Newline) ==="));
  if (DOUT_PIN < 2 || DOUT_PIN > 19 || SCK_PIN < 2 || SCK_PIN > 19 || DOUT_PIN == SCK_PIN) {
    Serial.println(F("실행 중지: DOUT_PIN/SCK_PIN을 서로 다른 실제 Uno 2~19번 핀으로 맞추세요."));
    return;
  }
  scale.begin(DOUT_PIN, SCK_PIN, 128);
  delay(500);
  double discarded = 0.0;
  if (!meanRaw(discarded)) {
    Serial.println(F("배선 수정 후 Uno RESET 버튼을 누르세요."));
    return;
  }
  resetSession();
  sensorReady = true;
  printStep();
}

void loop() {
  if (!sensorReady) {
    return;
  }
  while (Serial.available()) {
    char incoming = (char)Serial.read();
    if (incoming == '\r') {
      continue;
    }
    if (incoming == '\n') {
      if (discardLongLine) {
        Serial.println(F("입력이 너무 깁니다. 한 줄에 숫자 하나 또는 STOP만 입력하세요. 이 줄은 제외했습니다."));
      } else {
        commandBuffer[commandLength] = '\0';
        processCommand(commandBuffer);
      }
      commandLength = 0;
      discardLongLine = false;
    } else if (!discardLongLine) {
      if (commandLength < COMMAND_CAPACITY - 1) {
        commandBuffer[commandLength++] = incoming;
      } else {
        discardLongLine = true;
      }
    }
  }
}
