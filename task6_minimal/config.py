"""Load the named experiment presets and their older override files."""
from importlib.resources import files
from pathlib import Path

import yaml

from psi_vtol.flight.plan import Plan, number, transition_settings

CONFIG = Path(__file__).with_name("config.yaml")
COURSE = Path(__file__).with_name("flight.yaml")


def read_config(path, stage="task6"):
    values = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    if stage == "transition":
        profile = files("psi_vtol").joinpath("airframes", "psi_1119.yaml")
        defaults = yaml.safe_load(profile.read_text(encoding="utf-8"))
        values["transition_px4"] = {**defaults, **values.get("transition_px4", {})}
    if stage == "task6":
        course = Plan.load(COURSE)
        tracking = next(s.value for s in course.steps if s.action == "track")
        track_defaults = dict(waypoints_ne_m=tracking.via.tolist(), track_height_m=course.steps[0].value,
                              track_speed_mps=tracking.speed, track_accel_mps2=tracking.accel,
                              lookahead_m=tracking.lookahead, waypoint_radius_m=tracking.radius)
        values = {**track_defaults, **values}
        values["arrival_radius_m"] = course.arrival_radius
        if course.field_size is not None:
            values["field_size_ne_m"] = course.field_size.tolist()
    if Path(path).resolve() != CONFIG.resolve():
        overrides = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        if not isinstance(overrides, dict):
            raise ValueError("mission settings must be a YAML mapping")
        if "steps" in overrides:
            raise ValueError(f"this file declares its own flight plan: bash simulation/run_flight.sh {path}")
        if stage == "task6" and "route_ne_m" in overrides and "waypoints_ne_m" not in overrides:
            indices = overrides.get("gate_indices", (2, 3))
            overrides["waypoints_ne_m"] = [overrides["route_ne_m"][i] for i in indices]
        old_speed = overrides.pop("speed_mps", None)
        fw = overrides.pop("transition_px4", {})
        if stage == "transition":
            if not isinstance(fw, dict):
                raise ValueError("transition_px4 must be a YAML mapping")
            unknown = fw.keys() - values["transition_px4"].keys()
            if unknown:
                raise ValueError(f"unknown transition_px4 setting: {', '.join(sorted(map(str, unknown)))}")
            if old_speed is not None:
                values["transition_px4"]["FW_AIRSPD_TRIM"] = old_speed
            values["transition_px4"].update(fw)
        values.update(overrides)
    if stage == "transition":
        values["transition_px4"] = transition_settings(values["transition_px4"])
    return values


def positive(cfg, key):
    return number(cfg[key], key, positive=True)
