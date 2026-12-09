from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from pathlib import Path
from typing import Any, Dict


def _running_under_wsl() -> bool:
    if os.environ.get("WSL_DISTRO_NAME"):
        return True
    try:
        return "microsoft" in Path("/proc/sys/kernel/osrelease").read_text(encoding="utf-8").lower()
    except OSError:
        return False


def _chromium_flags(existing: str, *, is_wsl: bool, is_root: bool) -> str:
    flags = existing.split()
    required = ["--disable-gpu", "--disable-gpu-compositing", "--disable-zero-copy"]
    if is_wsl:
        required.append("--disable-software-rasterizer")
    if is_root:
        required.append("--no-sandbox")
    for flag in required:
        if flag not in flags:
            flags.append(flag)
    return " ".join(flags)



os.environ["QTWEBENGINE_CHROMIUM_FLAGS"] = _chromium_flags(
    os.environ.get("QTWEBENGINE_CHROMIUM_FLAGS", ""),
    is_wsl=_running_under_wsl(),
    is_root=hasattr(os, "geteuid") and os.geteuid() == 0,
)

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from drone_dashboard.adapters import MavlinkAdapter, Ros2Px4Adapter, SimulatedAdapter
from drone_dashboard.config import load_default_configs, package_root
from drone_dashboard.recorder import JsonlRecorder, ReplayAdapter
from drone_dashboard.telemetry.vehicle_state import compute_health

from drone_dashboard.ui import DashboardMainWindow


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="ROS2/PX4 drone monitoring dashboard")
    parser.add_argument("--mode", choices=["sim", "real", "mavlink", "replay", "demo"], default="sim")
    parser.add_argument("--real-adapter", choices=["ros2_px4", "mavlink"], default="ros2_px4")
    parser.add_argument("--vehicle-config", default=None)
    parser.add_argument("--dashboard-config", default=None)
    parser.add_argument("--warnings-config", default=None)
    parser.add_argument("--replay-file", default=None)
    return parser


def parse_application_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Remove ROS 2 launch arguments before parsing dashboard options."""
    cli_args = sys.argv if argv is None else [sys.argv[0], *argv]
    try:
        from rclpy.utilities import remove_ros_args
    except ImportError:
        pass
    else:
        cli_args = remove_ros_args(args=cli_args)
    return build_parser().parse_args(cli_args[1:])


def make_adapter(
    mode: str,
    real_adapter: str,
    vehicle_config: Dict[str, Any],
    dashboard_config: Dict[str, Any],
    warnings_config: Dict[str, Any],
    log_callback,
    replay_file: str | None,
):
    kwargs = {
        "vehicle_config": vehicle_config,
        "dashboard_config": dashboard_config,
        "warnings_config": warnings_config,
        "log_callback": log_callback,
        "operating_mode": mode,
    }
    if mode == "demo":
        return SimulatedAdapter(**kwargs)
    if mode == "sim":
        return Ros2Px4Adapter(**kwargs)
    if mode == "real":
        return MavlinkAdapter(**kwargs) if real_adapter == "mavlink" else Ros2Px4Adapter(**kwargs)
    if mode == "mavlink":
        return MavlinkAdapter(**kwargs)
    if mode == "replay":
        return ReplayAdapter(**kwargs, replay_path=replay_file)
    return Ros2Px4Adapter(**kwargs)


def main(argv: list[str] | None = None) -> int:
    args = parse_application_args(argv)
    vehicle_config, dashboard_config, warnings_config = load_default_configs(
        args.vehicle_config,
        args.dashboard_config,
        args.warnings_config,
    )

    app = QApplication(sys.argv[:1])
    app.setApplicationName("PSI Drone Dashboard")
    recording_cfg = dashboard_config.get("recording", {})
    record_dir = Path(recording_cfg.get("default_directory", "records"))
    if not record_dir.is_absolute():
        record_dir = package_root() / record_dir
    recorder = JsonlRecorder(record_dir)
    last_write = {"time": 0.0}

    def start_recording() -> None:
        path = recorder.start()
        window.append_console("INFO", f"Recording to {path}")

    def stop_recording() -> None:
        path = recorder.path
        recorder.stop()
        window.append_console("INFO", f"Recording stopped: {path}")

    def log_callback(level: str, message: str) -> None:
        window.append_console(level, message)
        recorder.write_log(level, message)

    window = DashboardMainWindow(
        vehicle_config=vehicle_config,
        dashboard_config=dashboard_config,
        mode=args.mode,
        start_recording=start_recording,
        stop_recording=stop_recording,
    )
    window.show()
    if bool(recording_cfg.get("auto_start", False)):
        start_recording()

    adapter = make_adapter(
        args.mode,
        args.real_adapter,
        vehicle_config,
        dashboard_config,
        warnings_config,
        log_callback,
        args.replay_file,
    )
    try:
        adapter.start()
    except Exception as exc:  # Keep the GUI usable for diagnosis.
        window.append_console("ERROR", str(exc))
        window.append_console(
            "WARN",
            "Telemetry remains disconnected. Use --mode demo only when intentionally testing with generated data.",
        )

    # Install these after rclpy initialization so Qt owns the final shutdown path.
    for signal_number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signal_number, lambda *_args: app.quit())

    shutting_down = {"active": False}

    def tick() -> None:
        if shutting_down["active"]:
            return
        adapter.spin_once()
        adapter.state.health_items = compute_health(adapter.state, warnings_config)
        adapter.state.health_status = adapter.state.health_items[0].level if adapter.state.health_items else "UNKNOWN"
        window.update_state(adapter.state)
        window.update_camera_frames(adapter.camera_frames)
        now = time.monotonic()
        interval_s = float(recording_cfg.get("write_interval_ms", 200)) / 1000.0
        if recorder.active and now - last_write["time"] >= interval_s:
            recorder.write_state(adapter.state)
            last_write["time"] = now

    timer = QTimer()
    timer.setInterval(int(dashboard_config.get("ui", {}).get("ros_spin_ms", 20)))
    timer.timeout.connect(tick)
    timer.start()

    def shutdown() -> None:
        if shutting_down["active"]:
            return
        shutting_down["active"] = True
        timer.stop()
        adapter.stop()
        recorder.stop()
        window.launchers.stop_all()

    app.aboutToQuit.connect(shutdown)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
