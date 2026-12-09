from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any, Dict, List

from drone_dashboard.adapters.base import DashboardAdapter
from drone_dashboard.telemetry.vehicle_state import VehicleState


class ReplayAdapter(DashboardAdapter):
    """Replay states written by JsonlRecorder."""

    name = "replay"

    def __init__(self, *args, replay_path: str | Path | None = None, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.replay_path = Path(replay_path).expanduser() if replay_path else None
        self._events: List[Dict[str, Any]] = []
        self._index = 0
        self._last_tick = 0.0

    def start(self) -> None:
        if self.replay_path is None or not self.replay_path.exists():
            raise RuntimeError("Replay mode needs --replay-file pointing to a JSONL recording.")

        with self.replay_path.open("r", encoding="utf-8") as handle:
            self._events = [json.loads(line) for line in handle if line.strip()]
        self._index = 0
        self._last_tick = time.monotonic()
        self.log("INFO", f"Loaded replay file: {self.replay_path}")

    def spin_once(self) -> None:
        if not self._events:
            return
        if time.monotonic() - self._last_tick < 0.1:
            return
        self._last_tick = time.monotonic()

        for _ in range(10):
            event = self._events[self._index]
            self._index = (self._index + 1) % len(self._events)
            if event.get("type") == "state":
                self.state = VehicleState.from_dict(event.get("payload", {}))
                self.state.source = self.name
                self.state.connected = True
                return
            if event.get("type") == "log":
                payload = event.get("payload", {})
                self.log(payload.get("level", "INFO"), payload.get("message", ""))
