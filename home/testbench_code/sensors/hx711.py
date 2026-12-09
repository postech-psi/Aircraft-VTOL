"""HX711의 GPIO 설정과 raw 읽기를 담당합니다.

실제 Jetson에서는 핀 설정을 Jetson.GPIO로 한 뒤, 25개 펄스를 C 함수 한 번으로
처리합니다. 펄스마다 Python에서 핀 번호를 찾거나 GPIO 구조체를 만들지 않습니다.
가짜 GPIO를 주입한 자동 시험은 Python 경로로 실행해 기존 호출 방식을 유지합니다.

네이티브 수집기는 Jetson에서 한 번 빌드합니다:
    .venv/bin/python support/read_loadcell.py --build-native
50 us 검사와 오류 때 LOW 복구는 C 쪽에서도 유지합니다. 실제 신호 폭을 측정한
것은 아니며 Linux의 스케줄링 지연을 없애는 실시간 보장은 아닙니다.
"""

import ctypes
import importlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import warnings


class InvalidSample(RuntimeError):
    """새 변환이 준비되지 않거나 포화/고정 LOW로 사용할 수 없는 표본."""


class TimingError(RuntimeError):
    """HIGH 상한 추정이 허용 시간을 넘어 전체 실험을 중단해야 하는 오류."""


def build_native():
    """현재 Linux 장치용 C 라이브러리를 빌드합니다. GPIO에는 접근하지 않습니다."""
    if not sys.platform.startswith("linux"):
        raise RuntimeError("C 수집기는 Jetson에서 빌드하세요. Windows 빌드 파일은 사용할 수 없습니다.")
    compiler = shutil.which("cc")
    if compiler is None:
        raise RuntimeError("C 컴파일러가 없습니다. sudo apt install build-essential 후 다시 빌드하세요.")
    folder = Path(__file__).resolve().parent
    source, target = folder / "hx711_native.c", folder / "_hx711_native.so"
    if not source.is_file():
        raise RuntimeError(f"C 소스도 Jetson에 복사해야 합니다: {source}")
    descriptor, temporary_name = tempfile.mkstemp(prefix=".hx711-build-", suffix=".so", dir=folder)
    os.close(descriptor)
    temporary = Path(temporary_name)
    try:
        completed = subprocess.run([compiler, "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fPIC", "-shared", "-Wl,-z,now", str(source), "-o", str(temporary)],
            capture_output=True, text=True, check=False)
        if completed.returncode:
            raise RuntimeError("C 수집기 빌드 실패:\n" + completed.stderr.strip())
        temporary.chmod(0o644)
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    return target


class _NativeResult(ctypes.Structure):
    _fields_ = [("raw_counts", ctypes.c_int32), ("system_errno", ctypes.c_int32),
        ("high_upper_ns", ctypes.c_uint64), ("frame_ns", ctypes.c_uint64),
        ("pulses", ctypes.c_uint32), ("low_restored", ctypes.c_uint32)]


class _NativeGPIOReader:
    """Jetson.GPIO가 연 핀 handle을 빌려 C 함수를 호출합니다. handle 소유권은 유지합니다."""

    def __init__(self, config):
        folder = Path(__file__).resolve().parent
        source, library = folder / "hx711_native.c", folder / "_hx711_native.so"
        if not library.is_file() or (source.is_file() and source.stat().st_mtime > library.stat().st_mtime):
            raise RuntimeError("C 수집기 빌드가 필요합니다: .venv/bin/python support/read_loadcell.py --build-native")
        try:
            self.library = ctypes.CDLL(str(library), mode=os.RTLD_NOW | os.RTLD_LOCAL)
        except OSError as error:
            raise RuntimeError("C 수집기를 이 Jetson에서 다시 빌드하세요: " + str(error)) from error
        self.library.hx711_native_abi.restype = ctypes.c_uint32
        self.library.hx711_native_result_size.restype = ctypes.c_uint32
        if self.library.hx711_native_abi() != 1 or self.library.hx711_native_result_size() != ctypes.sizeof(_NativeResult):
            raise RuntimeError("C/Python 인터페이스가 다릅니다. C 수집기를 다시 빌드하세요.")
        self.library.hx711_native_read.argtypes = [ctypes.c_int, ctypes.c_int,
            ctypes.c_uint64, ctypes.c_uint64, ctypes.POINTER(_NativeResult)]
        self.library.hx711_native_read.restype = ctypes.c_int
        self.library.hx711_native_reset.argtypes = [ctypes.c_int, ctypes.POINTER(_NativeResult)]
        self.library.hx711_native_reset.restype = ctypes.c_int
        # Jetson.GPIO 2.1.13의 line handle을 사용합니다. 내부 API가 달라지면
        # 느린 경로로 몰래 돌아가지 않고 중단합니다. fd를 새로 열지 않습니다.
        core = importlib.import_module("Jetson.GPIO.gpio")
        try:
            self.dout_fd = int(core._channel_to_info(config["dout_pin"], need_gpio=True).line_handle)
            self.sck_fd = int(core._channel_to_info(config["sck_pin"], need_gpio=True).line_handle)
        except (AttributeError, TypeError, ValueError) as error:
            raise RuntimeError("현재 Jetson.GPIO의 line handle 구조를 지원하지 않습니다.") from error
        if self.dout_fd < 0 or self.sck_fd < 0 or self.dout_fd == self.sck_fd:
            raise RuntimeError("GPIO line handle이 올바르지 않습니다.")
        self.timeout_ns = int(config["read_timeout_s"] * 1_000_000_000)
        self.limit_ns = int(config["max_sck_high_us"] * 1000)
        if not 1 <= self.limit_ns <= 50000:
            raise ValueError("SCK HIGH 검사 상한은 50 us 이하여야 합니다.")
        self.result = _NativeResult()
        self.last_high_upper_us = 0.0
        self.max_high_upper_us = 0.0
        self.last_frame_us = 0.0

    def _check(self, status):
        if status == 7:
            raise ValueError("C 수집기 인자가 올바르지 않습니다.")
        if not self.result.low_restored:
            raise OSError(self.result.system_errno, "SCK LOW 복구 요청 실패")
        if status == 0:
            return
        if status == 1:
            raise InvalidSample("HX711 DOUT ready 시간 초과")
        if status == 2:
            raise TimingError(f"SCK high 상한 추정 {self.result.high_upper_ns / 1000:.1f} us 초과 (native-c)")
        if status == 3:
            raise InvalidSample("HX711 다음 변환 HIGH 전환 미확인: DOUT 고정 LOW/배선/지연 확인")
        if status == 4:
            raise InvalidSample("HX711 ADC 포화: 하중/배선/전압 확인")
        if status in (5, 6):
            name = "GPIO" if status == 5 else "시계"
            raise OSError(self.result.system_errno, f"C 수집기 {name} 처리 실패")
        raise RuntimeError(f"알 수 없는 C 수집기 상태: {status}")

    def reset(self):
        # 1 ms HIGH는 처음 프레임을 맞추기 위한 전원 차단/리셋 동작입니다.
        # 정상 읽기에 적용하는 50 us 제한을 완화하는 것이 아닙니다.
        self._check(self.library.hx711_native_reset(self.sck_fd, ctypes.byref(self.result)))

    def read_raw(self):
        # CDLL이 C 실행 중 GIL을 해제합니다. Python 호출은 프레임당 한 번입니다.
        status = self.library.hx711_native_read(self.dout_fd, self.sck_fd,
            self.timeout_ns, self.limit_ns, ctypes.byref(self.result))
        self.last_high_upper_us = self.result.high_upper_ns / 1000
        self.max_high_upper_us = max(self.max_high_upper_us, self.last_high_upper_us)
        self.last_frame_us = self.result.frame_ns / 1000
        self._check(status)
        return int(self.result.raw_counts)


class HX711:
    def __init__(self, config, gpio=None):
        hardware = gpio is None or getattr(gpio, "__name__", "").startswith("Jetson.GPIO")
        if gpio is None:
            import Jetson.GPIO as gpio
        self.gpio, self.config = gpio, config
        self.dout, self.sck = config["dout_pin"], config["sck_pin"]
        self.closed = False
        self._lock = threading.Lock()
        self._native = None
        self.backend = "python-test"
        self._last_high_upper_us = self._max_high_upper_us = 0.0
        gpio.setmode(gpio.BOARD)
        try:
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter("always")
                gpio.setup(self.sck, gpio.OUT, initial=gpio.LOW)
                gpio.setup(self.dout, gpio.IN)
            mismatch = False
            for item in caught:
                text = str(item.message)
                warnings.warn(text, item.category, stacklevel=2)
                mismatch |= "requested" in text and "pinmux" in text
            if mismatch:
                raise RuntimeError("GPIO 요청 방향과 pinmux가 다릅니다. 위 핀 설정 경고를 먼저 해결하세요.")
            if hardware:
                self._native = _NativeGPIOReader(config)
                self.backend = "native-c"
                self._native.reset()
        except BaseException:
            try:
                gpio.output(self.sck, gpio.LOW)
            except Exception:
                pass
            try:
                gpio.cleanup([self.sck, self.dout])
            except Exception:
                pass
            self.closed = True
            raise

    @property
    def last_high_upper_us(self):
        return self._native.last_high_upper_us if self._native else self._last_high_upper_us

    @property
    def max_high_upper_us(self):
        return self._native.max_high_upper_us if self._native else self._max_high_upper_us

    @staticmethod
    def _hold_minimum():
        clock_ns = time.perf_counter_ns
        deadline = clock_ns() + 1000
        while clock_ns() < deadline:
            pass

    def read_raw(self):
        # C 실행 중 GIL이 풀려도 다른 스레드가 fd를 닫지 못하게 보호합니다.
        with self._lock:
            if self.closed:
                raise RuntimeError("닫힌 HX711입니다.")
            if self._native is not None:
                return self._native.read_raw()
            return self._read_python()

    def _read_python(self):
        """주입된 가짜 GPIO용 경로. 실제 Jetson은 위의 C 수집기를 사용합니다."""
        gpio, config = self.gpio, self.config
        read, write = gpio.input, gpio.output
        dout, sck, high, low = self.dout, self.sck, gpio.HIGH, gpio.LOW
        clock_ns, hold = time.perf_counter_ns, self._hold_minimum
        limit_ns = int(config["max_sck_high_us"] * 1000)
        deadline = time.monotonic() + config["read_timeout_s"]
        while read(dout):
            if time.monotonic() >= deadline:
                raise InvalidSample("HX711 DOUT ready 시간 초과")
            time.sleep(0.001)
        raw, peak_ns = 0, 0
        for pulse in range(25):
            begin = clock_ns()
            try:
                write(sck, high)
                hold()
            finally:
                write(sck, low)
            width_ns = clock_ns() - begin
            peak_ns = max(peak_ns, width_ns)
            self._last_high_upper_us = peak_ns / 1000
            self._max_high_upper_us = max(self._max_high_upper_us, self._last_high_upper_us)
            if width_ns > limit_ns:
                raise TimingError(f"SCK high 상한 추정 {width_ns / 1000:.1f} us 초과")
            if pulse < 24:
                raw = (raw << 1) | int(bool(read(dout)))
            hold()
        if not read(dout):
            raise InvalidSample("HX711 다음 변환 HIGH 전환 미확인: DOUT 고정 LOW/지연 확인")
        if raw & 0x800000:
            raw -= 1 << 24
        if raw in (-8388608, 8388607):
            raise InvalidSample("HX711 ADC 포화: 하중/배선/전압 확인")
        return raw

    def close(self):
        with self._lock:
            if not self.closed:
                try:
                    self.gpio.output(self.sck, self.gpio.LOW)
                finally:
                    try:
                        self.gpio.cleanup([self.sck, self.dout])
                    finally:
                        self.closed = True
