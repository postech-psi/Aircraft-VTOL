"""코드를 수정한 뒤 확인하는 자동 시험. 일반 사용자는 먼저 읽지 않아도 됩니다.

프로젝트 폴더에서 python -m unittest discover -s support -v 로 실행합니다.
가짜 장치로 정상 측정과 통신/센서/저장 오류를 만들고, 정지 요청까지 확인합니다.
실제 GPIO 전압이나 ESC의 정지는 이 시험만으로 확인할 수 없습니다.
"""

import csv
import copy
import ctypes
import errno
import io
import itertools
import json
import math
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import warnings
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from control.pixhawk import ControlError, MavlinkTransport, PixhawkController
from data.csv_logger import CSVLogger
from experiment.runner import ExperimentRunner
from sensors.calibration import Calibration, coefficient
from sensors.hx711 import HX711, InvalidSample, TimingError, _NativeGPIOReader, _NativeResult
from settings import load_config, simulation_config, validate, validate_request
from support.simulation.fake_devices import FakeTransport, FakeHX711
from bench_mode import CONTAINER, LinuxDocker, ModeSwitcher, StateStore, SwitchError

ROOT = Path(__file__).resolve().parents[1]


class ModeSwitchTests(unittest.TestCase):
    """Docker/포트 점유를 가짜로 바꿉니다. 실제 컨테이너/프로세스에는 접근하지 않습니다."""

    PORT = "/dev/serial/by-id/bench-test"

    def setUp(self):
        self.events = []
        self.data = None
        test = self

        class MemoryStore:
            def read(self):
                return copy.deepcopy(test.data)

            def write(self, state):
                test.events.append(("write", state["phase"]))
                test.data = copy.deepcopy(state)

        class FakeDocker:
            def __init__(self):
                self.info = {"Id": "a" * 64, "Name": "/microxrce-agent", "Image": "sha256:" + "b" * 64,
                    "Path": "bash", "Args": ["-lc", "MicroXRCEAgent serial --dev ${PX4_UXRCE_DEV:-/dev/serial/by-id/bench-test} -b ${PX4_UXRCE_BAUD:-921600}"],
                    "HostConfig": {"AutoRemove": False, "RestartPolicy": {"Name": "unless-stopped"}},
                    "State": {"Running": True, "Pid": 2539, "Paused": False, "Restarting": False, "Dead": False}}
                self.users = {2539}
                self.agent = True
                self.start_users = True
                self.delay_start = 0
                self.pending_start = False
                self.inspections = []

            def require_port(self, port):
                if port != test.PORT:
                    raise SwitchError("wrong port")

            def inspect(self, reference):
                self.inspections.append(reference)
                if reference not in (CONTAINER, self.info["Id"]):
                    raise SwitchError("container missing")
                if self.pending_start:
                    if self.delay_start:
                        self.delay_start -= 1
                    else:
                        self.agent = True
                        self.users = {2539} if self.start_users else set()
                        self.pending_start = False
                return copy.deepcopy(self.info)

            def owners(self, port):
                self.require_port(port)
                return set(self.users)

            def is_agent(self, pid):
                return pid == 2539 and self.agent

            def stop(self, identifier):
                test.events.append(("stop", identifier))
                self.info["State"].update(Running=False, Pid=0)
                self.users.clear()

            def start(self, identifier):
                test.events.append(("start", identifier))
                self.info["State"].update(Running=True, Pid=2539)
                self.agent = False
                self.users.clear()
                self.pending_start = True

        self.store, self.host = MemoryStore(), FakeDocker()
        self.switcher = ModeSwitcher(self.host, self.store, wait_s=0)

    def test_bench_saves_before_stop_and_frees_port(self):
        original = copy.deepcopy(self.host.info)
        result = self.switcher.bench(self.PORT)
        self.assertEqual([event[0] for event in self.events], ["write", "stop", "write"])
        self.assertEqual(result["phase"], "bench")
        self.assertFalse(self.host.info["State"]["Running"])
        self.assertEqual(self.host.users, set())
        self.assertEqual(self.host.info["Args"], original["Args"])
        self.assertEqual(self.host.info["HostConfig"], original["HostConfig"])

    def test_ros_restores_recorded_id_and_original_settings(self):
        self.switcher.bench(self.PORT)
        self.events.clear()
        result = self.switcher.ros("/dev/other-port")
        self.assertEqual(result["phase"], "ros")
        self.assertEqual(result["port"], self.PORT)
        self.assertIn(("start", "a" * 64), self.events)
        self.assertEqual(self.host.inspections[-1], "a" * 64)
        self.assertIn("921600", self.host.info["Args"][-1])

    def test_repeated_switches_are_idempotent(self):
        self.switcher.bench(self.PORT)
        self.switcher.bench(self.PORT)
        self.switcher.ros(self.PORT)
        self.switcher.ros(self.PORT)
        self.assertEqual(sum(event[0] == "stop" for event in self.events), 1)
        self.assertEqual(sum(event[0] == "start" for event in self.events), 1)

    def test_other_port_owner_blocks_bench_before_any_change(self):
        for users in ({777}, {2539, 777}):
            with self.subTest(users=users):
                self.host.users = users
                with self.assertRaisesRegex(SwitchError, "777"):
                    self.switcher.bench(self.PORT)
                self.assertEqual(self.events, [])

    def test_auto_remove_container_is_not_stopped(self):
        self.host.info["HostConfig"]["AutoRemove"] = True
        with self.assertRaisesRegex(SwitchError, "자동 삭제"):
            self.switcher.bench(self.PORT)
        self.assertEqual(self.events, [])

    def test_wrong_container_or_command_is_not_stopped(self):
        for field, value in [("Name", "/other-ros"), ("Args", ["-lc", "unrelated-node"])]:
            with self.subTest(field=field):
                original = copy.deepcopy(self.host.info)
                self.host.info[field] = value
                with self.assertRaises(SwitchError):
                    self.switcher.bench(self.PORT)
                self.assertEqual(self.events, [])
                self.host.info = original

    def test_non_agent_main_process_is_not_stopped(self):
        self.host.agent = False
        self.host.users.clear()
        with self.assertRaisesRegex(SwitchError, "주 프로세스"):
            self.switcher.bench(self.PORT)
        self.assertEqual(self.events, [])

    def test_state_write_failure_does_not_stop_ros(self):
        with patch.object(self.store, "write", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                self.switcher.bench(self.PORT)
        self.assertTrue(self.host.info["State"]["Running"])
        self.assertEqual(self.events, [])

    def test_failed_stop_keeps_recovery_record(self):
        with patch.object(self.host, "stop", side_effect=SwitchError("stop failed")):
            with self.assertRaises(SwitchError):
                self.switcher.bench(self.PORT)
        self.assertEqual(self.data["phase"], "switching_to_bench")
        self.assertEqual(self.switcher.ros(self.PORT)["phase"], "ros")
        self.assertFalse(any(event[0] == "start" for event in self.events))

    def test_failed_port_release_never_reports_bench_ready(self):
        with patch.object(self.host, "stop"):
            with self.assertRaisesRegex(SwitchError, "해제되지"):
                self.switcher.bench(self.PORT)
        self.assertEqual(self.data["phase"], "switching_to_bench")

    def test_pending_record_does_not_get_replaced_by_new_container(self):
        self.switcher.bench(self.PORT)
        original = copy.deepcopy(self.data)
        self.host.info["Id"] = "c" * 64
        with self.assertRaisesRegex(SwitchError, "ID가 다릅니다"):
            self.switcher.bench(self.PORT)
        self.assertEqual(self.data, original)

    def test_bench_process_blocks_ros_before_start(self):
        self.switcher.bench(self.PORT)
        self.events.clear()
        self.host.users = {777}
        with self.assertRaisesRegex(SwitchError, "777"):
            self.switcher.ros(self.PORT)
        self.assertEqual(self.events, [])

    def test_missing_old_container_is_not_recreated(self):
        self.switcher.bench(self.PORT)
        self.events.clear()
        self.host.info["Id"] = "c" * 64
        with self.assertRaisesRegex(SwitchError, "missing"):
            self.switcher.ros(self.PORT)
        self.assertEqual(self.events, [])

    def test_changed_image_is_not_started(self):
        self.switcher.bench(self.PORT)
        self.events.clear()
        self.host.info["Image"] = "sha256:changed"
        with self.assertRaisesRegex(SwitchError, "이미지가 바뀌"):
            self.switcher.ros(self.PORT)
        self.assertEqual(self.events, [])

    def test_ros_can_verify_original_running_agent_without_record(self):
        result = self.switcher.ros(self.PORT)
        self.assertEqual(result["phase"], "ros")
        self.assertFalse(any(event[0] == "start" for event in self.events))

    def test_failed_start_keeps_recovery_record(self):
        self.switcher.bench(self.PORT)
        with patch.object(self.host, "start", side_effect=SwitchError("start failed")):
            with self.assertRaises(SwitchError):
                self.switcher.ros(self.PORT)
        self.assertEqual(self.data["phase"], "switching_to_ros")
        self.assertEqual(self.switcher.ros(self.PORT)["phase"], "ros")

    def test_running_container_without_open_port_is_not_ready(self):
        self.switcher.bench(self.PORT)
        self.host.start_users = False
        with self.assertRaisesRegex(SwitchError, "포트 사용"):
            self.switcher.ros(self.PORT)
        self.assertNotEqual(self.data["phase"], "ros")

    def test_ros_waits_for_shell_to_become_agent(self):
        self.switcher.bench(self.PORT)
        self.host.delay_start = 1
        self.switcher.wait_s = 1
        with patch("bench_mode.time.sleep"):
            self.assertEqual(self.switcher.ros(self.PORT)["phase"], "ros")

    def test_run_cli_validates_before_stopping_container(self):
        import bench_mode
        with patch.object(bench_mode, "require_jetson"), \
                patch.object(bench_mode, "load_config", return_value={"pixhawk": {"port": self.PORT}}), \
                patch.object(bench_mode, "validate", side_effect=ValueError("settings incomplete")), \
                patch.object(bench_mode, "LinuxDocker") as docker, patch("builtins.print"):
            self.assertEqual(bench_mode.main(["--run"]), 1)
        docker.assert_not_called()

    def test_default_cli_does_not_start_measurement(self):
        import bench_mode
        with patch.object(bench_mode, "require_jetson"), \
                patch.object(bench_mode, "load_config", return_value={"pixhawk": {"port": self.PORT}}), \
                patch.object(bench_mode, "StateStore"), patch.object(bench_mode, "LinuxDocker"), \
                patch.object(bench_mode, "ModeSwitcher") as switcher, \
                patch.object(bench_mode, "run_measurement") as run, patch("builtins.print"):
            switcher.return_value.bench.return_value = {"port": self.PORT}
            self.assertEqual(bench_mode.main([]), 0)
        run.assert_not_called()

    def test_empty_port_does_not_stop_container(self):
        import bench_mode
        with patch.object(bench_mode, "require_jetson"), \
                patch.object(bench_mode, "load_config", return_value={"pixhawk": {"port": None}}), \
                patch.object(bench_mode, "LinuxDocker") as docker, patch("builtins.print"):
            self.assertEqual(bench_mode.main([]), 1)
        docker.assert_not_called()

    def test_ros_cli_uses_saved_port_without_loading_edited_config(self):
        import ros_mode
        with patch.object(ros_mode, "require_jetson"), patch.object(ros_mode, "StateStore") as store, \
                patch.object(ros_mode, "load_config") as load, patch.object(ros_mode, "LinuxDocker"), \
                patch.object(ros_mode, "ModeSwitcher") as switcher, patch("builtins.print"):
            store.return_value.read.return_value = {"port": self.PORT}
            switcher.return_value.ros.return_value = {"port": self.PORT}
            self.assertEqual(ros_mode.main([]), 0)
            switcher.return_value.ros.assert_called_once_with(self.PORT)
        load.assert_not_called()

    def test_ros_cli_reports_restore_failure(self):
        import ros_mode
        with patch.object(ros_mode, "require_jetson"), patch.object(ros_mode, "StateStore") as store, \
                patch.object(ros_mode, "LinuxDocker"), patch.object(ros_mode, "ModeSwitcher") as switcher, \
                patch("builtins.print"):
            store.return_value.read.return_value = {"port": self.PORT}
            switcher.return_value.ros.side_effect = SwitchError("port busy")
            self.assertEqual(ros_mode.main([]), 1)

    def test_measurement_interrupt_waits_for_child_cleanup(self):
        import bench_mode
        child = SimpleNamespace(wait=unittest.mock.Mock(side_effect=[KeyboardInterrupt, 0]))
        with patch.object(bench_mode.subprocess, "Popen", return_value=child) as popen, patch("builtins.print"):
            self.assertEqual(bench_mode.run_measurement(ROOT / "config.yaml"), 0)
        self.assertEqual(child.wait.call_count, 2)
        self.assertNotIn("start_new_session", popen.call_args.kwargs)

    def test_run_cli_keeps_lock_during_measurement_and_returns_exit_code(self):
        import bench_mode
        active = []
        from contextlib import contextmanager

        @contextmanager
        def lock():
            active.append(True)
            try:
                yield
            finally:
                active.pop()

        def measure(path):
            self.assertEqual(active, [True])
            return 7

        with patch.object(bench_mode, "require_jetson"), \
                patch.object(bench_mode, "load_config", return_value={"pixhawk": {"port": self.PORT}}), \
                patch.object(bench_mode, "validate"), patch.object(bench_mode, "StateStore") as store, \
                patch.object(bench_mode, "LinuxDocker"), patch.object(bench_mode, "ModeSwitcher") as switcher, \
                patch.object(bench_mode, "run_measurement", side_effect=measure), patch("builtins.print"):
            store.return_value.locked.side_effect = lock
            switcher.return_value.bench.return_value = {"port": self.PORT}
            self.assertEqual(bench_mode.main(["--run"]), 7)
        self.assertEqual(active, [])

    def test_docker_uses_only_targeted_commands_without_shell(self):
        host = LinuxDocker()
        with patch("bench_mode.subprocess.run", return_value=SimpleNamespace(stdout="done")) as run:
            host.stop("a" * 64)
            self.assertEqual(run.call_args.args[0], ["docker", "container", "stop", "-t", "10", "a" * 64])
            self.assertNotIn("shell", run.call_args.kwargs)
            host.start("a" * 64)
            self.assertEqual(run.call_args.args[0], ["docker", "container", "start", "a" * 64])

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux 파일 잠금 시험")
    def test_real_lock_blocks_second_switch_and_preserves_private_state(self):
        with tempfile.TemporaryDirectory() as folder:
            store = StateStore(Path(folder) / "mode")
            with store.locked():
                self.switcher.bench(self.PORT)
                store.write(self.data)
                self.assertEqual(store.read(), self.data)
                self.assertEqual(store.path.stat().st_mode & 0o777, 0o600)
                with self.assertRaisesRegex(SwitchError, "진행 중"):
                    with StateStore(store.directory).locked():
                        self.fail("duplicate lock acquired")
            with store.locked():
                self.assertEqual(store.read()["phase"], "bench")

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux 심볼릭 링크 시험")
    def test_state_symlink_is_not_followed(self):
        with tempfile.TemporaryDirectory() as folder:
            store = StateStore(Path(folder) / "mode")
            with store.locked():
                target = Path(folder) / "outside.json"
                target.write_text("{}", encoding="utf-8")
                store.path.symlink_to(target)
                with self.assertRaises(OSError):
                    store.read()
                self.assertEqual(target.read_text(encoding="utf-8"), "{}")

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux 문자 장치/프로세스 fd 시험")
    def test_port_owners_match_device_number(self):
        import bench_mode
        real_path = Path
        with tempfile.TemporaryDirectory() as folder:
            proc = real_path(folder) / "proc"
            for pid, device in [(101, "/dev/null"), (102, "/dev/zero")]:
                descriptors = proc / str(pid) / "fd"
                descriptors.mkdir(parents=True)
                (descriptors / "4").symlink_to(device)
            def paths(value, *args):
                return proc if value == "/proc" else real_path(value, *args)
            with patch.object(bench_mode, "Path", side_effect=paths):
                self.assertEqual(LinuxDocker().owners("/dev/null"), {101})


def configuration():
    config = simulation_config(load_config(ROOT / "config.yaml"))
    config["pixhawk"].update(refresh_s=0.01, ack_timeout_s=0.02,
        command_timeout_s=0.2, main_lease_s=0.15, connect_timeout_s=0.08,
        heartbeat_timeout_s=0.2)
    return config


class SequenceSensor:
    def __init__(self, values):
        self.values = iter(values)

    def read_raw(self):
        value = next(self.values)
        if isinstance(value, BaseException):
            raise value
        return value


class GPIOStub:
    BOARD, OUT, IN, LOW, HIGH = 1, 2, 3, 0, 1

    def __init__(self, raw=0):
        self.bits = iter([0] + [(raw >> bit) & 1 for bit in range(23, -1, -1)] + [1])
        self.highs = 0
        self.last_output = None
        self.read_levels = []
        self.cleaned = False

    def setmode(self, mode):
        pass

    def setup(self, pin, mode, **kwargs):
        pass

    def input(self, pin):
        self.read_levels.append(self.last_output)
        return next(self.bits)

    def output(self, pin, value):
        self.last_output = value
        self.highs += int(value == self.HIGH)

    def cleanup(self, pins):
        self.cleaned = True


class MainTests(unittest.TestCase):
    def test_unmeasured_waveform_runs_with_fake_hardware_and_records_state(self):
        import main as entry
        config = simulation_config(load_config(ROOT / "config.yaml"))
        config["hx711"].update(timing_verified=False, allow_unverified_timing=True)
        config["experiment"]["max_abs_thrust_n"] = 10.0
        transport = FakeTransport(config["pixhawk"])
        transport.parameters.update(PWM_MAIN_FUNC2=102, PWM_MAIN_FUNC3=103, PWM_MAIN_FUNC4=104)
        motor = PixhawkController(config["pixhawk"], transport)
        self.addCleanup(motor.close)
        sensor = SequenceSensor([20000] * 30 + [70000] * 2)
        sensor.backend, sensor.max_high_upper_us = "native-c", 29.027
        sensor.close = lambda: setattr(sensor, "closed", True)
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(entry, "load_config", return_value=config), \
                    patch.object(entry, "PixhawkController", return_value=motor), \
                    patch("sensors.hx711.HX711", return_value=sensor), \
                    patch.object(ExperimentRunner, "_wait"), \
                    patch("builtins.input", return_value="MEASURE"), patch("builtins.print"):
                status = entry.main(["--pwm", "1100", "--samples", "2", "--results-dir", folder])
            self.assertEqual(status, 0)
            summary = json.loads(next(Path(folder).glob("*.summary.json")).read_text(encoding="utf-8"))
            self.assertEqual(summary["status"], "completed")
            self.assertEqual(summary["valid_samples"], 2)
            self.assertFalse(any("voltage" in key or key == "battery_id" for key in summary))
            self.assertTrue((Path(folder) / "run_summary.csv").is_file())
            self.assertTrue((Path(folder) / "mapping_summary.csv").is_file())
            self.assertTrue((Path(folder) / "parametr.csv").is_file())
            self.assertEqual(summary["pwm_us"], 1100)
            self.assertIs(summary["simulated"], False)
            self.assertIs(summary["hx711_timing_verified"], False)
            self.assertIs(summary["hx711_allow_unverified_timing"], True)
            self.assertEqual(summary["hx711_peak_high_upper_bound_us"], 29.027)
            self.assertTrue(summary["stop"]["nan_ack"] and summary["stop"]["release_ack"])
            self.assertEqual(summary["preflight_parameters"]["PWM_MAIN_FUNC2"], 102)
            self.assertTrue(sensor.closed)

    def test_unaccepted_waveform_state_fails_before_hardware_creation(self):
        import main as entry
        config = simulation_config(load_config(ROOT / "config.yaml"))
        config["hx711"].update(timing_verified=False, allow_unverified_timing=False)
        with patch.object(entry, "load_config", return_value=config), \
                patch.object(entry, "PixhawkController") as motor, \
                patch("sensors.hx711.HX711") as sensor, patch("builtins.print"):
            self.assertEqual(entry.main(["--pwm", "1100", "--samples", "2"]), 1)
        motor.assert_not_called()
        sensor.assert_not_called()


class ConfigTests(unittest.TestCase):
    def test_template_blocks_hardware(self):
        config = simulation_config(load_config(ROOT / "config.yaml"))
        config["pixhawk"]["port"] = None
        with self.assertRaises(ValueError):
            validate(config)

    def test_simulation_config_valid_and_preserves_template(self):
        original = load_config(ROOT / "config.yaml")
        before = copy.deepcopy(original)
        validate(simulation_config(original))
        self.assertEqual(original, before)

    def test_invalid_inputs(self):
        config = simulation_config(load_config(ROOT / "config.yaml"))
        for pwm, samples in [(999, 10), (2001, 10), (1500, 0), (1500, True), (float("nan"), 5)]:
            with self.subTest(pwm=pwm, samples=samples), self.assertRaises(ValueError):
                validate_request(config, pwm, samples)

    def test_bad_timing_or_calibration_or_logic_level(self):
        for section, key, value in [("pixhawk", "command_timeout_s", 0),
                ("pixhawk", "command_timeout_s", 4), ("calibration", "counts_per_kg", 0),
                ("hx711", "logic_3v3_verified", False), ("hx711", "sck_pin", 29),
                ("calibration", "counts_per_kg", float("inf"))]:
            config = simulation_config(load_config(ROOT / "config.yaml"))
            config[section][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(config)

    def test_unmeasured_waveform_needs_explicit_allowance(self):
        config = simulation_config(load_config(ROOT / "config.yaml"))
        config["hx711"]["timing_verified"] = False
        config["hx711"].pop("allow_unverified_timing", None)
        with self.assertRaisesRegex(ValueError, "allow_unverified_timing"):
            validate(config)
        config["hx711"]["allow_unverified_timing"] = True
        validate(config)
        self.assertIs(config["hx711"]["timing_verified"], False)

    def test_allowance_does_not_bypass_logic_level_or_high_limit(self):
        for key, value in [("logic_3v3_verified", False), ("max_sck_high_us", 55)]:
            config = simulation_config(load_config(ROOT / "config.yaml"))
            config["hx711"].update(timing_verified=False, allow_unverified_timing=True)
            config["hx711"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(config)

    def test_waveform_confirmation_fields_require_yaml_booleans(self):
        for key in ("timing_verified", "allow_unverified_timing"):
            config = simulation_config(load_config(ROOT / "config.yaml"))
            config["hx711"][key] = "false"
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(config)


class CalibrationTests(unittest.TestCase):
    def test_mass_and_negative_coefficient(self):
        self.assertEqual(coefficient(100, -900, 0.5), -2000)
        calibration = Calibration(-2000)
        calibration.tare(SequenceSensor([100, 100]), 2)
        self.assertAlmostEqual(calibration.thrust_n(-900), 4.903325)

    def test_requires_tare_and_nonzero_mass(self):
        with self.assertRaises(RuntimeError):
            Calibration(1).thrust_n(1)
        with self.assertRaises(ValueError):
            coefficient(10, 10, 1)
        with self.assertRaises(ValueError):
            coefficient(0, 1, 0)


class HX711Tests(unittest.TestCase):
    def test_signed_raw_and_25_pulses(self):
        for raw, expected in [(0x123456, 0x123456), (0xffffff, -1), (0, 0)]:
            gpio = GPIOStub(raw)
            sensor = HX711(configuration()["hx711"], gpio)
            # 고정 가상 시계로 알고리즘만 검증합니다. PC에서 실제 GPIO timing 검증 아님.
            with patch("sensors.hx711.time.perf_counter_ns", side_effect=range(0, 1000000, 1000)):
                self.assertEqual(sensor.read_raw(), expected)
            self.assertEqual(gpio.highs, 25)
            self.assertEqual(gpio.read_levels[1:25], [gpio.LOW] * 24)
            sensor.close()
            self.assertTrue(gpio.cleaned)

    def test_slow_data_read_does_not_extend_high_interval(self):
        # 각 GPIO 입력 호출에 200 us가 걸리는 상황을 만듭니다. 이 지연이
        # HIGH 구간에 들어가면 기존 드라이버는 50 us 검사에 실패합니다.
        clock = [0]

        class SlowReadGPIO(GPIOStub):
            def output(self, pin, value):
                super().output(pin, value)
                clock[0] += 1000

            def input(self, pin):
                clock[0] += 200000
                return super().input(pin)

        gpio = SlowReadGPIO(0x123456)
        sensor = HX711(configuration()["hx711"], gpio)
        try:
            with patch("sensors.hx711.time.perf_counter_ns", side_effect=lambda: clock[0]), \
                    patch.object(sensor, "_hold_minimum", return_value=None):
                self.assertEqual(sensor.read_raw(), 0x123456)
            self.assertEqual(gpio.highs, 25)
            self.assertEqual(gpio.read_levels[1:25], [gpio.LOW] * 24)
        finally:
            sensor.close()

    def test_high_limit_still_rejects_reported_delays(self):
        # 경계값 50 us는 허용하되 실제 보고된 상한 추정 51.4/90.8 us는
        # 계속 거부합니다. 이 가상 시계 시험은 물리 파형 측정이 아닙니다.
        for duration_ns in (49999, 50000, 51400, 90800):
            with self.subTest(duration_ns=duration_ns):
                clock = [0]

                class PulseDurationGPIO(GPIOStub):
                    def output(self, pin, value):
                        super().output(pin, value)
                        if value == self.LOW:
                            clock[0] += duration_ns

                gpio = PulseDurationGPIO(0x123456)
                sensor = HX711(configuration()["hx711"], gpio)
                try:
                    with patch("sensors.hx711.time.perf_counter_ns", side_effect=lambda: clock[0]), \
                            patch.object(sensor, "_hold_minimum", return_value=None):
                        if duration_ns <= 50000:
                            self.assertEqual(sensor.read_raw(), 0x123456)
                        else:
                            with self.assertRaises(TimingError):
                                sensor.read_raw()
                    self.assertEqual(gpio.last_output, gpio.LOW)
                finally:
                    sensor.close()

    def test_data_read_failure_leaves_clock_low(self):
        class BrokenReadGPIO(GPIOStub):
            def input(self, pin):
                if self.highs:
                    raise OSError("GPIO data read failed")
                return super().input(pin)

        gpio = BrokenReadGPIO()
        sensor = HX711(configuration()["hx711"], gpio)
        try:
            with patch("sensors.hx711.time.perf_counter_ns", side_effect=range(0, 1000000, 1000)):
                with self.assertRaisesRegex(OSError, "GPIO data read failed"):
                    sensor.read_raw()
            self.assertEqual(gpio.last_output, gpio.LOW)
        finally:
            sensor.close()

    def test_saturation_rejected(self):
        sensor = HX711(configuration()["hx711"], GPIOStub(0x7fffff))
        with patch("sensors.hx711.time.perf_counter_ns", side_effect=range(0, 1000000, 1000)):
            with self.assertRaises(InvalidSample):
                sensor.read_raw()

    def test_high_timing_violation_leaves_clock_low(self):
        gpio = GPIOStub(0)
        sensor = HX711(configuration()["hx711"], gpio)
        with patch("sensors.hx711.time.perf_counter_ns", side_effect=range(0, 10000000, 100000)):
            with self.assertRaises(TimingError):
                sensor.read_raw()
        self.assertEqual(gpio.last_output, gpio.LOW)

    def test_ready_timeout(self):
        gpio = GPIOStub()
        gpio.input = lambda pin: 1
        sensor = HX711({**configuration()["hx711"], "read_timeout_s": 0.005}, gpio)
        with self.assertRaises(InvalidSample):
            sensor.read_raw()

    def test_stuck_low_is_not_valid_zero(self):
        gpio = GPIOStub()
        gpio.input = lambda pin: 0
        sensor = HX711(configuration()["hx711"], gpio)
        with patch("sensors.hx711.time.perf_counter_ns", side_effect=range(0, 1000000, 1000)):
            with self.assertRaises(InvalidSample):
                sensor.read_raw()


class NativeWrapperTests(unittest.TestCase):
    """Python이 프레임당 C를 한 번 호출하고, 오류/통계를 그대로 전달하는지 확인합니다."""

    def reader(self, status=0, raw=123, peak_ns=4000, low=1, system_errno=0):
        reader = object.__new__(_NativeGPIOReader)
        reader.dout_fd, reader.sck_fd = 10, 11
        reader.timeout_ns, reader.limit_ns = 500000000, 50000
        reader.result = _NativeResult()
        reader.last_high_upper_us = reader.max_high_upper_us = reader.last_frame_us = 0.0
        calls = []

        def read(dout_fd, sck_fd, timeout_ns, limit_ns, result):
            calls.append((dout_fd, sck_fd, timeout_ns, limit_ns))
            output = result._obj
            output.raw_counts, output.high_upper_ns = raw, peak_ns
            output.frame_ns, output.pulses = 123000, 25
            output.low_restored, output.system_errno = low, system_errno
            return status

        reader.library = SimpleNamespace(hx711_native_read=read)
        return reader, calls

    def test_one_native_call_returns_raw_and_timing(self):
        reader, calls = self.reader(raw=-123)
        self.assertEqual(reader.read_raw(), -123)
        self.assertEqual(calls, [(10, 11, 500000000, 50000)])
        self.assertEqual(reader.max_high_upper_us, 4.0)
        self.assertEqual(reader.last_frame_us, 123.0)

    def test_native_timing_error_remains_fatal(self):
        reader, calls = self.reader(status=2, peak_ns=51700)
        with self.assertRaisesRegex(TimingError, "51.7"):
            reader.read_raw()
        self.assertEqual(len(calls), 1)
        self.assertEqual(reader.max_high_upper_us, 51.7)

    def test_native_invalid_samples_and_io_errors(self):
        for status in (1, 3, 4):
            with self.subTest(status=status):
                reader, unused = self.reader(status=status)
                with self.assertRaises(InvalidSample):
                    reader.read_raw()
        for status in (5, 6):
            with self.subTest(status=status):
                reader, unused = self.reader(status=status, system_errno=errno.EIO)
                with self.assertRaises(OSError):
                    reader.read_raw()

    def test_native_failed_low_restore_is_not_accepted(self):
        reader, unused = self.reader(low=0, system_errno=errno.EIO)
        with self.assertRaisesRegex(OSError, "LOW"):
            reader.read_raw()

    def test_pinmux_mismatch_blocks_native_collection(self):
        class WrongPinGPIO(GPIOStub):
            __name__ = "Jetson.GPIO.test"

            def setup(self, pin, mode, **kwargs):
                if mode == self.OUT:
                    warnings.warn('User requested output but it is set to input in pinmux')

        gpio = WrongPinGPIO()
        with patch("sensors.hx711._NativeGPIOReader") as native:
            with self.assertWarns(UserWarning), self.assertRaisesRegex(RuntimeError, "pinmux"):
                HX711(configuration()["hx711"], gpio)
            native.assert_not_called()
        self.assertTrue(gpio.cleaned)
        self.assertEqual(gpio.last_output, gpio.LOW)

    def test_native_prepare_failure_releases_gpio(self):
        gpio = GPIOStub()
        gpio.__name__ = "Jetson.GPIO.test"
        with patch("sensors.hx711._NativeGPIOReader", side_effect=RuntimeError("build required")):
            with self.assertRaisesRegex(RuntimeError, "build required"):
                HX711(configuration()["hx711"], gpio)
        self.assertTrue(gpio.cleaned)
        self.assertEqual(gpio.last_output, gpio.LOW)

    def test_hardware_path_resets_and_uses_native_reader(self):
        gpio = GPIOStub()
        gpio.__name__ = "Jetson.GPIO.test"
        with patch("sensors.hx711._NativeGPIOReader") as native:
            native.return_value.read_raw.return_value = 42
            sensor = HX711(configuration()["hx711"], gpio)
            self.assertEqual(sensor.backend, "native-c")
            native.return_value.reset.assert_called_once_with()
            self.assertEqual(sensor.read_raw(), 42)
            native.return_value.read_raw.assert_called_once_with()
            sensor.close()
        self.assertTrue(gpio.cleaned)

    def test_missing_library_requires_build_instead_of_python_fallback(self):
        with patch("sensors.hx711.Path.is_file", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "build-native"):
                _NativeGPIOReader(configuration()["hx711"])

    def test_build_cli_does_not_open_sensor_or_load_config(self):
        from support import read_loadcell
        with patch.object(read_loadcell, "build_native", return_value=Path("built.so")), \
                patch.object(read_loadcell, "load_config") as load, \
                patch.object(read_loadcell, "HX711") as sensor, \
                patch.object(sys, "argv", ["read_loadcell.py", "--build-native"]), \
                patch("builtins.print"):
            self.assertEqual(read_loadcell.main(), 0)
        load.assert_not_called()
        sensor.assert_not_called()


@unittest.skipUnless(sys.platform.startswith("linux") and shutil.which("cc"), "Linux C 컴파일러가 필요합니다")
class NativeCoreTests(unittest.TestCase):
    """실제 C 소스를 빌드하고 가짜 GPIO/시계를 연결합니다. 물리 GPIO에는 접근하지 않습니다."""

    @classmethod
    def setUpClass(cls):
        temporary = tempfile.TemporaryDirectory(prefix="hx711-native-test-")
        cls.addClassCleanup(temporary.cleanup)
        cls.executable = Path(temporary.name) / "native_test"
        subprocess.run([shutil.which("cc"), "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-DHX711_SELF_TEST", str(ROOT / "sensors" / "hx711_native.c"),
            "-Wl,--wrap=ioctl", "-Wl,--wrap=clock_gettime", "-Wl,--wrap=nanosleep",
            "-o", str(cls.executable)], check=True, capture_output=True, text=True, timeout=60)
        cls.library_path = Path(temporary.name) / "_hx711_native.so"
        subprocess.run([shutil.which("cc"), "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fPIC", "-shared", "-DHX711_SELF_TEST", str(ROOT / "sensors" / "hx711_native.c"),
            "-Wl,--wrap=ioctl", "-Wl,--wrap=clock_gettime", "-Wl,--wrap=nanosleep", "-Wl,-z,now",
            "-o", str(cls.library_path)], check=True, capture_output=True, text=True, timeout=60)

    def scenario(self, name):
        completed = subprocess.run([str(self.executable), name], check=True,
            capture_output=True, text=True, timeout=5)
        result = json.loads(completed.stdout)
        self.assertEqual(result["abi"], 1)
        self.assertEqual(result["result_size"], ctypes.sizeof(_NativeResult))
        return result

    def test_native_signed_words_and_low_phase(self):
        for mode, expected in [("normal", 0x123456), ("negative", -1), ("zero", 0), ("ready_later", 0x123456)]:
            with self.subTest(mode=mode):
                result = self.scenario(mode)
                self.assertEqual((result["status"], result["raw"]), (0, expected))
                self.assertEqual(result["pulses"], 25)
                self.assertEqual(result["phase_errors"], 0)
                self.assertEqual(result["low_restored"], 1)
                self.assertEqual(result["pin_level"], 0)
                self.assertLessEqual(result["peak_ns"], 50000)

    def test_native_slow_input_does_not_extend_high(self):
        normal, slow = self.scenario("normal"), self.scenario("slow_read")
        self.assertEqual((slow["status"], slow["raw"]), (0, 0x123456))
        self.assertEqual(slow["peak_ns"], normal["peak_ns"])
        self.assertEqual(slow["phase_errors"], 0)

    def test_native_high_limit_boundary(self):
        for duration, expected in [(49999, 0), (50000, 0), (51400, 2), (90800, 2)]:
            with self.subTest(duration=duration):
                result = self.scenario(f"width_{duration}")
                self.assertEqual(result["status"], expected)
                self.assertEqual(result["peak_ns"], duration)
                self.assertEqual(result["pin_level"], 0)
                self.assertEqual(result["low_restored"], 1)

    def test_native_faults_restore_low(self):
        for mode, status in [("ready_timeout", 1), ("stuck_low", 3),
                ("positive_saturation", 4), ("negative_saturation", 4),
                ("read_error", 5), ("high_error", 5), ("low_error_once", 5),
                ("clock_error", 6), ("reset_interrupted", 5)]:
            with self.subTest(mode=mode):
                result = self.scenario(mode)
                self.assertEqual(result["status"], status)
                self.assertEqual(result["low_restored"], 1)
                self.assertEqual(result["pin_level"], 0)
                if status in (5, 6):
                    self.assertNotEqual(result["errno"], 0)

    def test_native_invalid_arguments_do_not_pulse(self):
        for mode in ("bad_limit", "bad_fd"):
            with self.subTest(mode=mode):
                result = self.scenario(mode)
                self.assertEqual(result["status"], 7)
                self.assertEqual(result["pulses"], 0)

    def test_native_reset_waits_for_settling(self):
        result = self.scenario("reset")
        self.assertEqual(result["status"], 0)
        self.assertEqual(result["sleep_ns"], 501000000)
        self.assertEqual(result["pin_level"], 0)
        self.assertEqual(result["low_restored"], 1)

    def test_native_failed_low_restore_is_reported(self):
        result = self.scenario("low_error_always")
        self.assertEqual(result["status"], 5)
        self.assertEqual(result["low_restored"], 0)
        self.assertEqual(result["pin_level"], 1)

    def test_real_ctypes_wrapper_with_compiled_c(self):
        from sensors import hx711
        library = ctypes.CDLL(str(self.library_path))
        library.hx711_native_test_mode.argtypes = [ctypes.c_char_p]
        library.hx711_native_test_mode.restype = None
        core = SimpleNamespace(_channel_to_info=lambda pin, **kwargs:
            SimpleNamespace(line_handle=10 if pin == 7 else 11))
        config = {"dout_pin": 7, "sck_pin": 15, "read_timeout_s": 0.5, "max_sck_high_us": 50}
        # 라이브러리 경로와 핀 handle만 가짜로 공급하며, 실제 ctypes/C 함수로 읽습니다.
        with patch.object(hx711, "__file__", str(self.library_path.parent / "hx711.py")), \
                patch.object(hx711.importlib, "import_module", return_value=core):
            reader = _NativeGPIOReader(config)
            library.hx711_native_test_mode(b"reset")
            reader.reset()
            library.hx711_native_test_mode(b"normal")
            self.assertEqual(reader.read_raw(), 0x123456)
            self.assertLessEqual(reader.max_high_upper_us, 50)
            library.hx711_native_test_mode(b"negative")
            self.assertEqual(reader.read_raw(), -1)
            library.hx711_native_test_mode(b"width_51400")
            with self.assertRaisesRegex(TimingError, "51.4"):
                reader.read_raw()


class MotorTests(unittest.TestCase):
    def setUp(self):
        self.config = configuration()["pixhawk"]
        self.transport = FakeTransport(self.config)
        self.motor = PixhawkController(self.config, self.transport)
        self.addCleanup(self.motor.close)

    def test_preflight_no_motion(self):
        self.motor.connect()
        self.assertEqual(self.transport.commands, [])

    def test_preflight_rejects_wrong_mapping_curve_protocol_or_duplicate_function(self):
        for name, bad in [("PWM_MAIN_FUNC1", 102), ("THR_MDL_FAC", 0.3),
                ("PWM_MAIN_TIM0", -1), ("PWM_AUX_FUNC2", 101), ("CA_R_REV", 1),
                ("PWM_MAIN_REV", 1), ("PWM_MAIN_MIN1", 1100)]:
            with self.subTest(name=name):
                transport = FakeTransport(self.config)
                transport.parameters[name] = bad
                motor = PixhawkController(self.config, transport)
                with self.assertRaises(ControlError):
                    motor.connect()
                self.assertEqual(transport.commands, [])
                motor.close()

    def test_flight_motor_functions_are_preserved_without_output_commands(self):
        self.transport.parameters.update(PWM_MAIN_FUNC2=102, PWM_MAIN_FUNC3=103,
                                         PWM_MAIN_FUNC4=104, PWM_AUX_FUNC3=201)
        before = copy.deepcopy(self.transport.parameters)
        self.motor.connect()
        self.assertEqual(self.transport.parameters, before)
        self.assertEqual(self.transport.commands, [])

    def test_selected_function_duplicate_on_main_or_aux_is_rejected(self):
        for name, value in [("PWM_MAIN_FUNC2", 101), ("PWM_AUX_FUNC8", 101),
                            ("PWM_MAIN_FUNC2", float("nan")), ("PWM_AUX_FUNC3", 101.5)]:
            transport = FakeTransport(self.config)
            transport.parameters[name] = value
            motor = PixhawkController(self.config, transport)
            with self.subTest(name=name, value=value), self.assertRaises(ControlError):
                motor.connect()
            self.assertEqual(transport.commands, [])
            motor.close()

    def test_selected_function_and_physical_channel_are_independent(self):
        config = dict(self.config, output_channel=3, motor_function=104)
        transport = FakeTransport(config)
        transport.parameters.update(PWM_MAIN_FUNC1=101, PWM_MAIN_FUNC2=102)
        motor = PixhawkController(config, transport)
        self.addCleanup(motor.close)
        motor.connect()
        self.assertEqual(transport.commands, [])
        transport.parameters["PWM_AUX_FUNC1"] = 104
        with self.assertRaisesRegex(ControlError, "중복"):
            motor.connect()

    def test_armed_rejected(self):
        self.transport.armed = True
        with self.assertRaises(ControlError):
            self.motor.connect()
        self.assertEqual(self.transport.commands, [])

    def test_constant_pwm_refresh_then_nan_and_release(self):
        self.motor.connect()
        self.motor.start(1500)
        for unused in range(8):
            self.motor.assert_healthy()
            time.sleep(0.012)
        report = self.motor.stop()
        outputs = [command for command in self.transport.commands if math.isfinite(command[1])]
        self.assertGreaterEqual(len(outputs), 3)
        self.assertTrue(all(command[1] == 0.5 for command in outputs))
        self.assertTrue(report["nan_ack"] and report["release_ack"])
        self.assertTrue(math.isnan(self.transport.commands[-2][1]))
        self.assertEqual(self.transport.commands[-1][2], 0)

    def test_ack_rejected_stops(self):
        self.motor.connect()
        self.transport.ack_result = 2
        with self.assertRaises(ControlError):
            self.motor.start(1500)
        self.motor.stop()
        self.assertIn("worker_error", self.motor.stop_report)

    def test_ack_timeout_and_px4_model_expiry(self):
        self.motor.connect()
        self.transport.drop_ack = True
        with self.assertRaisesRegex(ControlError, "ACK 시간 초과 \\(첫 출력"):
            self.motor.start(1500)
        report = self.motor.stop()
        self.assertFalse(report["nan_ack"])
        self.assertIn("정지,", report["nan_ack_error"])
        self.assertIn("제어권 반환,", report["release_ack_error"])
        self.assertTrue(math.isnan(self.transport.active_value()))

    def test_ack_addressed_to_another_client_is_reported_but_not_accepted(self):
        ack = self.transport.message("COMMAND_ACK", command=310, result=0,
                                     target_system=252, target_component=191)
        with patch.object(self.transport, "send_test", side_effect=lambda *_: self.transport.queue.append(ack)):
            with self.assertRaisesRegex(ControlError, "ACK 시간 초과.*cmd=310.*dst=252/191"):
                self.motor._command(0.5, 1.5)

    def buffered_mavlink(self):
        from pymavlink import mavutil

        stream = io.BytesIO()
        encoder = mavutil.mavlink.MAVLink(stream, srcSystem=1, srcComponent=1)
        connection = mavutil.mavfile(None, "memory", input=False)
        connection.recv = stream.read
        adapter = object.__new__(MavlinkTransport)
        adapter.connection = connection
        # Advance between pymavlink's clock reads even on a coarse system clock.
        ticks = itertools.count(0, 0.00001)
        clock_patch = patch.object(mavutil, "time", wraps=time)
        clock = clock_patch.start()
        self.addCleanup(clock_patch.stop)
        clock.time.side_effect = lambda: time.monotonic() + next(ticks)
        return PixhawkController(self.config, adapter), encoder, stream

    def test_buffered_ack_before_send_cannot_acknowledge_new_command(self):
        motor, encoder, stream = self.buffered_mavlink()
        encoder.heartbeat_send(2, 12, 0, 0, 3)
        encoder.command_ack_send(310, 0)
        stream.seek(0)
        with patch.object(motor.transport, "send_test") as send:
            with self.assertRaisesRegex(ControlError, "ACK 시간 초과"):
                motor._command(0.5, 1.5)
        send.assert_called_once_with(0.5, 1.5)
        self.assertGreater(motor._heartbeat, 0)
        self.assertIsNone(motor.transport.receive(0))

    def test_fresh_ack_behind_preexisting_telemetry(self):
        motor, encoder, stream = self.buffered_mavlink()
        for _ in range(24):
            encoder.heartbeat_send(2, 12, 0, 0, 3)
        stream.seek(0)

        def reply(value, timeout):
            position = stream.tell()
            stream.seek(0, io.SEEK_END)
            encoder.command_ack_send(310, 0)
            stream.seek(position)

        # Model a queue taking two ACK windows to decode on a busy receiver.
        # Only data arriving after the send should consume the new command's budget.
        parse_cost = self.config["ack_timeout_s"] / 12
        received = []
        motor.transport.connection.message_hooks.append(lambda link, msg: received.append(msg.get_type()))
        with patch("control.pixhawk.time") as clock, patch.object(motor.transport, "send_test", side_effect=reply):
            clock.monotonic.side_effect = lambda: time.monotonic() + len(received) * parse_cost
            motor._command(0.5, 1.5)
        self.assertEqual(received, ["HEARTBEAT"] * 24 + ["COMMAND_ACK"])

    def test_main_lease_stops_unattended_refresh(self):
        self.motor.connect()
        self.motor.start(1500)
        time.sleep(self.config["main_lease_s"] + 0.08)
        with self.assertRaises(ControlError):
            self.motor.assert_healthy()
        self.assertIn("watchdog", self.motor.stop()["worker_error"])

    def test_heartbeat_loss_stops_while_main_progresses(self):
        self.motor.connect()
        self.motor.start(1500)
        self.transport.heartbeat_enabled = False
        deadline = time.monotonic() + 0.5
        with self.assertRaises(ControlError):
            while time.monotonic() < deadline:
                self.motor.assert_healthy()
                time.sleep(0.01)

    def test_integer_parameter_bytewise_decode(self):
        transport = object.__new__(MavlinkTransport)
        transport.mavutil = SimpleNamespace(mavlink=SimpleNamespace(MAV_PARAM_TYPE_REAL32=9))
        packed = struct.unpack("<f", struct.pack("<i", 101))[0]
        self.assertEqual(transport.decode_param(SimpleNamespace(param_type=6, param_value=packed)), 101)

    def test_real_pymavlink_wire_encoding(self):
        from pymavlink.dialects.v20 import common
        class Sink:
            def __init__(self):
                self.packets = []
            def write(self, packet):
                self.packets.append(packet)
        sink = Sink()
        encoder = common.MAVLink(sink, srcSystem=245, srcComponent=191)
        adapter = object.__new__(MavlinkTransport)
        adapter.config = self.config
        adapter.connection = SimpleNamespace(mav=encoder)
        adapter.send_test(0.5, 1.5)
        decoded = common.MAVLink(None).parse_char(sink.packets[0])
        self.assertEqual(decoded.command, 310)
        self.assertEqual(decoded.param5, 1101)
        self.assertAlmostEqual(decoded.param1, 0.5)
        self.assertAlmostEqual(decoded.param2, 1.5)


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.config = configuration()
        self.config["experiment"]["stabilization_s"] = 0.03
        self.config["calibration"]["tare_samples"] = 2
        self.transport = FakeTransport(self.config["pixhawk"])
        self.motor = PixhawkController(self.config["pixhawk"], self.transport)
        self.motor.connect()
        self.addCleanup(self.motor.close)
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.logger = CSVLogger(self.temporary.name, {"pwm_us": 1500})
        self.calibration = Calibration(100000)

    def runner(self, tail, callback=None):
        # 기동 폐기 5개, tare 2개, 안정화 후 폐기 5개. 이후 tail만 측정합니다.
        sensor = SequenceSensor([20000] * 12 + tail)
        return ExperimentRunner(self.motor, sensor, self.calibration, self.config, callback)

    def summary(self):
        return json.loads(self.logger.summary_path.read_text(encoding="utf-8"))

    def test_success_exact_valid_count_mean_and_csv(self):
        runner = self.runner([70000, InvalidSample("timeout"), 80000, 90000])
        runner.run(1500, 3, self.logger, True)
        summary = self.summary()
        self.assertEqual(summary["status"], "completed")
        self.assertEqual(summary["valid_samples"], 3)
        self.assertEqual(summary["invalid_samples"], 1)
        self.assertAlmostEqual(summary["mean_thrust_n"], 0.6 * 9.80665)
        with self.logger.csv_path.open(encoding="utf-8-sig", newline="") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual([row["sample_index"] for row in rows[:-1]], ["1", "2", "3"])
        self.assertEqual(rows[-1]["record_type"], "mean")
        self.assertTrue(all(row["pwm_us"] == "1500" for row in rows))
        self.assertTrue(all(float(row["elapsed_s"]) >= 0 for row in rows[:-1]))

    def test_stabilization_precedes_measurement(self):
        sample_times = []
        def event(event):
            if event["phase"] == "sample":
                sample_times.append(time.monotonic())
        runner = self.runner([70000], event)
        runner.run(1500, 1, self.logger, True)
        first_command = self.transport.commands[0][0]
        self.assertGreaterEqual(sample_times[0] - first_command, 0.03)

    def test_sensor_timing_failure_stops_and_records_partial(self):
        self.config["hx711"].update(timing_verified=False, allow_unverified_timing=True)
        runner = self.runner([70000, TimingError("timing")])
        with self.assertRaises(TimingError):
            runner.run(1500, 2, self.logger, True)
        summary = self.summary()
        self.assertEqual(summary["status"], "failed")
        self.assertEqual(summary["valid_samples"], 1)
        self.assertTrue(summary["mean_is_partial"])
        self.assertTrue(summary["stop"]["nan_ack"])
        self.assertIs(summary["hx711_timing_verified"], False)
        self.assertIs(summary["hx711_allow_unverified_timing"], True)
        self.assertEqual(summary["hx711_max_sck_high_us"], 50)

    def test_unmeasured_waveform_and_software_peak_are_recorded_separately(self):
        self.config["hx711"].update(timing_verified=False, allow_unverified_timing=True)
        runner = self.runner([70000])
        runner.sensor.backend = "native-c"
        runner.sensor.max_high_upper_us = 29.027
        runner.run(1500, 1, self.logger)
        summary = self.summary()
        self.assertEqual(summary["status"], "completed")
        self.assertIs(summary["hx711_timing_verified"], False)
        self.assertIs(summary["hx711_allow_unverified_timing"], True)
        self.assertEqual(summary["hx711_backend"], "native-c")
        self.assertEqual(summary["hx711_peak_high_upper_bound_us"], 29.027)
        self.assertEqual(summary["max_abs_thrust_n"], self.config["experiment"]["max_abs_thrust_n"])

    def test_invalid_sample_limit(self):
        self.config["experiment"]["max_invalid_samples"] = 1
        with self.assertRaises(RuntimeError):
            self.runner([InvalidSample("bad")] * 2).run(1500, 1, self.logger, True)
        self.assertEqual(self.summary()["valid_samples"], 0)

    def test_overload_stops(self):
        self.config["experiment"]["max_abs_thrust_n"] = 1
        with self.assertRaisesRegex(RuntimeError, "임계값"):
            self.runner([70000]).run(1500, 1, self.logger, True)
        self.assertEqual(self.summary()["status"], "failed")

    def test_callback_failure_stops(self):
        def event(event):
            if event["phase"] == "sample":
                raise RuntimeError("UI failed")
        with self.assertRaisesRegex(RuntimeError, "UI failed"):
            self.runner([70000, 80000], event).run(1500, 2, self.logger, True)
        self.assertTrue(self.summary()["stop"]["nan_ack"])

    def test_cancel_stops(self):
        runner = self.runner([70000])
        runner.cancel()
        with self.assertRaises(InterruptedError):
            runner.run(1500, 1, self.logger, True)
        self.assertEqual(self.summary()["status"], "cancelled")
        self.assertEqual(self.transport.commands, [])

    def test_disk_error_still_stops(self):
        with patch.object(self.logger, "sample", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                self.runner([70000]).run(1500, 1, self.logger, True)
        self.assertTrue(self.summary()["stop"]["release_ack"])

    def test_esc_sequence_is_high_then_low_then_stop(self):
        self.config["experiment"].update(esc_high_hold_s=0.05, esc_low_hold_s=0.05)
        runner = self.runner([])
        runner.calibrate_esc(2000, 1000)
        finite = [command[1] for command in self.transport.commands if math.isfinite(command[1])]
        self.assertIn(1.0, finite)
        self.assertIn(0.0, finite)
        self.assertTrue(self.motor.stop_report["release_ack"])
        self.logger.finish("esc_test", None, self.motor.stop_report)

    def test_cancel_after_first_sample_records_cancelled_partial(self):
        runner = self.runner([70000, 80000])
        def event(event):
            if event["phase"] == "sample":
                runner.cancel()
        runner.on_event = event
        with self.assertRaises(InterruptedError):
            runner.run(1500, 2, self.logger, True)
        summary = self.summary()
        self.assertEqual(summary["status"], "cancelled")
        self.assertEqual(summary["valid_samples"], 1)
        self.assertTrue(summary["stop"]["release_ack"])

    def test_stop_ack_loss_marks_completed_measurement_failed(self):
        def event(event):
            if event["phase"] == "sample":
                self.transport.drop_ack = True
        with self.assertRaisesRegex(RuntimeError, "ACK"):
            self.runner([70000], event).run(1500, 1, self.logger, True)
        self.assertEqual(self.summary()["status"], "failed")

    def test_deadline_stops_before_measurement(self):
        self.config["experiment"]["max_duration_s"] = 0.005
        self.config["experiment"]["stabilization_s"] = 0.1
        with self.assertRaises(TimeoutError):
            self.runner([70000]).run(1500, 1, self.logger, True)
        self.assertEqual(self.summary()["valid_samples"], 0)
        self.assertTrue(self.summary()["stop"]["nan_ack"])

    def test_final_sample_callback_error_keeps_original_exception(self):
        def event(event):
            if event["phase"] == "sample":
                raise OSError("callback at final sample")
        with self.assertRaises(OSError):
            self.runner([70000], event).run(1500, 1, self.logger, True)


if __name__ == "__main__":
    unittest.main()
