"""로드셀 숫자를 질량 kg와 힘 N으로 바꾸는 계산입니다.

센서의 raw는 무게 단위가 없는 숫자입니다. 영점을 빼고 '1 kg당 숫자 변화량'으로
나누면 kg이 됩니다. 여기에 중력가속도 9.80665를 곱해 추력 N으로 표시합니다.
예: 영점보다 50000 높고 계수가 100000 counts/kg이면 0.5 kg, 약 4.903 N입니다.
"""

import math
from statistics import fmean


class Calibration:
    def __init__(self, counts_per_kg, gravity=9.80665):
        if not math.isfinite(counts_per_kg) or counts_per_kg == 0:
            raise ValueError("counts_per_kg는 0이 아닌 유한한 값이어야 합니다.")
        self.counts_per_kg, self.gravity = counts_per_kg, gravity
        self.offset = None

    def tare(self, sensor, samples, progress=lambda: None):
        # tare는 현재 장치 무게를 0으로 삼는 작업입니다. 여러 표본의 평균으로
        # 기준 숫자를 구합니다. 모터가 돌 때 하면 추력까지 영점으로 빼므로 안 됩니다.
        values = []
        for unused in range(samples):
            progress()
            values.append(sensor.read_raw())
        self.offset = fmean(values)
        return self.offset

    def thrust_n(self, raw):
        if self.offset is None:
            raise RuntimeError("먼저 모터 정지 상태에서 tare를 수행하세요.")
        result = (raw - self.offset) / self.counts_per_kg * self.gravity
        if not math.isfinite(result):
            raise ValueError("추력 계산 결과가 유한하지 않습니다.")
        return result


def coefficient(empty_raw, loaded_raw, known_mass_kg):
    """알려진 기준 추의 kg와 raw 변화량으로 counts/kg 계수를 구합니다.

    이 Python 보조 함수는 기준 추 한 점의 kg 입력용입니다. Arduino의 다점 교정은
    각 총무게 g를 기록한 뒤 STOP에서 영점 고정 최소제곱 계수를 따로 계산합니다.
    두 결과의 단위는 counts/kg로 같으므로 Arduino 출력에 1000을 추가로 곱하면 안 됩니다.
    """
    if not all(math.isfinite(value) for value in (empty_raw, loaded_raw, known_mass_kg)):
        raise ValueError("유한한 교정값이 필요합니다.")
    if known_mass_kg <= 0 or empty_raw == loaded_raw:
        raise ValueError("기준 질량은 양수이고 raw 차이는 0이 아니어야 합니다.")
    return (loaded_raw - empty_raw) / known_mass_kg
