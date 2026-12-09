"""Read an ordered flight plan expressed in local north/east metres."""
from dataclasses import dataclass
import math
from pathlib import Path
import re

import numpy as np
import yaml


def number(value, key, *, positive=False):
    try:
        value = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{key} must be numeric") from exc
    if not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"{key} must be {'positive and ' if positive else ''}finite")
    return value


def point(value, key, dimensions=(2,)):
    vector = np.asarray(value, dtype=float)
    if vector.ndim != 1 or len(vector) not in dimensions or not np.isfinite(vector).all():
        raise ValueError(f"{key} must be a finite coordinate with {dimensions} components")
    return vector


def takeoff_threshold(height):
    """Keep the starting altitude outside the arrival band even for a short climb."""
    return height - min(0.5, height / 2)


def transition_settings(settings):
    if not isinstance(settings, dict):
        raise ValueError("transition_px4 must be a YAML mapping")
    if any(not isinstance(k, str) or not re.fullmatch("[A-Z][A-Z0-9_]{0,15}", k) for k in settings):
        raise ValueError("transition_px4 requires PX4 parameter names")
    fw = {key: number(value, key) for key, value in settings.items()}
    speed = fw.get("FW_AIRSPD_TRIM")
    low, high = fw.get("FW_AIRSPD_MIN", 0), fw.get("FW_AIRSPD_MAX", math.inf)
    if ("FW_AIRSPD_MIN" in fw and low <= 0) or high < low or (speed is not None and not 0 < speed):
        raise ValueError("fixed-wing airspeed limits must be positive and ordered")
    if speed is not None and not low <= speed <= high:
        raise ValueError("FW_AIRSPD_TRIM must lie within FW_AIRSPD_MIN and FW_AIRSPD_MAX")
    if "VT_ARSP_TRANS" in fw and not 0 <= fw.get("VT_ARSP_BLEND", 0) <= fw["VT_ARSP_TRANS"]:
        raise ValueError("VT_ARSP_TRANS must be at or above VT_ARSP_BLEND")
    if fw.get("VT_ARSP_TRANS", 1) <= 0 or not 0 <= fw.get("VT_F_TRANS_THR", 0) <= 1:
        raise ValueError("VT_ARSP_TRANS must be positive and VT_F_TRANS_THR must be in [0, 1]")
    if min(fw.get("VT_PSHER_SLEW", 0), fw.get("VT_TRANS_MIN_TM", 0)) < 0:
        raise ValueError("VT_PSHER_SLEW and VT_TRANS_MIN_TM must be nonnegative")
    return fw


@dataclass
class Track:
    via: np.ndarray
    to: np.ndarray
    speed: float
    accel: float
    lookahead: float
    radius: float

    @classmethod
    def parse(cls, data):
        if not isinstance(data, dict) or "to" not in data or "speed_mps" not in data:
            raise ValueError("track requires a destination 'to' and speed_mps")
        via = data.get("via", [])
        if not isinstance(via, list):
            raise ValueError("track.via must be a list of north/east points")
        return cls(np.array([point(p, "track.via") for p in via]).reshape(-1, 2),
                   point(data["to"], "track.to"), number(data["speed_mps"], "speed_mps", positive=True),
                   number(data.get("accel_mps2", 1), "accel_mps2", positive=True),
                   number(data.get("lookahead_m", 3), "lookahead_m", positive=True),
                   number(data.get("radius_m", 3), "radius_m", positive=True))


PHASE = {"takeoff": "CLIMB", "goto": "GOTO", "hold": "HOVER", "track": "TRACK", "land": "LAND",
         "transition_fw": "FRONT", "cruise": "CRUISE", "transition_mc": "BACK"}


@dataclass
class Step:
    action: str
    value: float | np.ndarray | Track | None
    label: str

    @classmethod
    def parse(cls, item):
        if isinstance(item, str):
            item = {item: None}
        if not isinstance(item, dict) or len(item.keys() - {"label"}) != 1:
            raise ValueError("each step needs one action and an optional label")
        action, = item.keys() - {"label"}
        if action not in PHASE:
            raise ValueError(f"unknown flight action: {action}")
        value = item[action]
        if action in ("takeoff", "hold", "cruise"):
            value = number(value, action, positive=True)
        elif action == "goto":
            value = point(value, action, (2, 3))
            if len(value) == 3:
                number(value[2], "goto height", positive=True)
        elif action == "track":
            value = Track.parse(value)
        elif action == "transition_fw":
            value = math.radians(number(value, "transition_fw heading in degrees"))
        elif value is not None:
            raise ValueError(f"{action} takes no argument")
        label = item.get("label", PHASE[action])
        if not isinstance(label, str) or not label:
            raise ValueError("step label must be a nonempty string")
        return cls(action, value, label)


@dataclass
class Plan:
    name: str
    steps: list[Step]
    arrival_radius: float
    heading: float
    px4: dict
    field_size: np.ndarray | None

    @classmethod
    def load(cls, path):
        path = Path(path)
        return cls.parse(yaml.safe_load(path.read_text(encoding="utf-8")), path.stem)

    @classmethod
    def parse(cls, data, name="flight", px4_defaults=None):
        if not isinstance(data, dict) or not isinstance(data.get("steps"), list):
            raise ValueError("a flight plan requires a list of steps")
        steps = [Step.parse(item) for item in data["steps"]]
        if len(steps) < 2 or steps[0].action != "takeoff" or steps[-1].action != "land":
            raise ValueError("a flight starts with takeoff and ends with land")
        wing = False
        for step in steps[1:-1]:
            if step.action in ("takeoff", "land"):
                raise ValueError("takeoff and land mark the ends of a single flight")
            requires_wing = step.action in ("cruise", "transition_mc")
            if wing != requires_wing:
                raise ValueError(f"{step.action} cannot run in the planned aircraft mode")
            if step.action == "transition_fw":
                wing = True
            elif step.action == "transition_mc":
                wing = False
        if wing:
            raise ValueError("use transition_mc before vertical landing")
        uses_fw = any(s.action == "transition_fw" for s in steps)
        fw = {}
        if uses_fw:
            overrides = data.get("transition_px4", {})
            if not isinstance(overrides, dict):
                raise ValueError("transition_px4 must be a YAML mapping")
            if isinstance(px4_defaults, Path):
                px4_defaults = yaml.safe_load(px4_defaults.read_text(encoding="utf-8")) if px4_defaults.is_file() else {}
            if px4_defaults is not None and not isinstance(px4_defaults, dict):
                raise ValueError("the fixed-wing airframe profile must be a YAML mapping")
            fw = transition_settings({**(px4_defaults or {}), **overrides})
        if uses_fw and "FW_AIRSPD_TRIM" not in fw:
            raise ValueError("a fixed-wing plan requires transition_px4.FW_AIRSPD_TRIM in m/s")
        heading = math.radians(number(data["heading_deg"], "heading_deg")) if "heading_deg" in data else math.nan
        field = None
        if "field_size_ne_m" in data:
            field = point(data["field_size_ne_m"], "field_size_ne_m")
            if np.any(field <= 0):
                raise ValueError("field_size_ne_m must give positive full dimensions")
        return cls(str(data.get("name", name)), steps, number(data.get("arrival_radius_m", 1),
                   "arrival_radius_m", positive=True), heading, fw, field)
