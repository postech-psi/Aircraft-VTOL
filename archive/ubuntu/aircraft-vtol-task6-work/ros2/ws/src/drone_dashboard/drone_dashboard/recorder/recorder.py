from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path
from typing import Any, Dict

from drone_dashboard.telemetry.vehicle_state import VehicleState


class JsonlRecorder:
    """Simple line-delimited JSON recorder for telemetry and console logs."""

    def __init__(self, output_dir: str | Path = "records") -> None:
        self.output_dir = Path(output_dir).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.path: Path | None = None
        self._handle = None

    @property
    def active(self) -> bool:
        return self._handle is not None

    def start(self, prefix: str = "flight") -> Path:
        if self.active:
            return self.path
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = self.output_dir / f"{prefix}_{stamp}.jsonl"
        self._handle = self.path.open("a", encoding="utf-8")
        self.write_event("recorder", {"status": "started"})
        return self.path

    def stop(self) -> None:
        if not self.active:
            return
        self.write_event("recorder", {"status": "stopped"})
        self._handle.close()
        self._handle = None

    def write_state(self, state: VehicleState) -> None:
        if self.active:
            self.write_event("state", state.to_dict())

    def write_log(self, level: str, message: str) -> None:
        if self.active:
            self.write_event("log", {"level": level, "message": message})

    def write_event(self, event_type: str, payload: Dict[str, Any]) -> None:
        if not self.active:
            return
        record = {
            "time": datetime.now().isoformat(timespec="milliseconds"),
            "type": event_type,
            "payload": payload,
        }
        self._handle.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._handle.flush()
