from __future__ import annotations

import os
import shlex
import shutil
import signal
import sys
from dataclasses import dataclass
from typing import Callable, Dict

try:
    from PySide6.QtCore import QObject, QProcess, Signal
except ImportError:  # pragma: no cover - GUI runtime dependency.
    QObject = object
    QProcess = None
    Signal = None


@dataclass
class LaunchCommand:
    key: str
    label: str
    command: str
    cwd: str | None = None


class ProcessLauncherPool(QObject):
    """Owns GUI-started processes and forwards stdout/stderr to the console."""

    if Signal is not None:
        output = Signal(str, str)

    def __init__(self, log_callback: Callable[[str, str], None] | None = None) -> None:
        super().__init__()
        self.log_callback = log_callback
        self._processes: Dict[str, QProcess] = {}

    def start(self, command: LaunchCommand) -> None:
        if QProcess is None:
            self._log("ERROR", "PySide6 QProcess is unavailable.")
            return
        if command.key in self._processes:
            self._log("WARN", f"{command.label} is already running.")
            return

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        if command.cwd:
            process.setWorkingDirectory(command.cwd)
        process.readyReadStandardOutput.connect(lambda key=command.key: self._read(key))
        process.finished.connect(lambda code, status, key=command.key: self._finished(key, code, status))

        shell, args = self._shell_command(command.command)
        self._processes[command.key] = process
        self._log("INFO", f"Starting {command.label}: {command.command}")
        process.start(shell, args)

    def stop_all(self) -> None:
        for key, process in list(self._processes.items()):
            self._log("INFO", f"Stopping {key}")
            process_id = int(process.processId())
            if os.name != "nt" and process_id > 0:
                try:
                    os.killpg(process_id, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                if not process.waitForFinished(3000):
                    try:
                        os.killpg(process_id, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            else:
                process.terminate()
                if not process.waitForFinished(3000):
                    process.kill()

    def _read(self, key: str) -> None:
        process = self._processes.get(key)
        if process is None:
            return
        text = bytes(process.readAllStandardOutput()).decode(errors="replace").rstrip()
        if text:
            self._log("PROCESS", f"[{key}] {text}")

    def _finished(self, key: str, code: int, status) -> None:
        self._log("INFO", f"{key} finished with code {code}")
        self._processes.pop(key, None)

    def _log(self, level: str, message: str) -> None:
        if self.log_callback:
            self.log_callback(level, message)
        if Signal is not None:
            self.output.emit(level, message)

    @staticmethod
    def _shell_command(command: str) -> tuple[str, list[str]]:
        if os.name == "nt":
            return "cmd.exe", ["/C", command]
        setsid = shutil.which("setsid")
        if setsid:
            return setsid, ["/bin/bash", "-lc", command]
        return "/bin/bash", ["-lc", command]


def describe_command_for_docs(command: str) -> str:
    """Return a shell-safe display form used by guides and tests."""

    return " ".join(shlex.split(command)) if command else ""
