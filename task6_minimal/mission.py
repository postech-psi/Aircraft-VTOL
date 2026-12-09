"""Compatibility entry points for the four named Task 6 experiments."""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml

from psi_vtol.flight.mission import Flight, Output, Sample
from psi_vtol.flight.plan import Plan, point
from .config import CONFIG, COURSE, read_config

STAGES = ("hover", "move", "task6", "transition")
__all__ = ["CONFIG", "STAGES", "Mission", "Sample", "Output", "read_config", "preset"]


def preset(stage, cfg):
    plan = dict(name=stage, arrival_radius_m=cfg["arrival_radius_m"], field_size_ne_m=cfg["field_size_ne_m"])
    if stage == "task6":
        steps = yaml.safe_load(COURSE.read_text(encoding="utf-8"))["steps"]
        for step in steps:
            if isinstance(step, dict) and "takeoff" in step:
                step["takeoff"] = cfg["track_height_m"]
            if isinstance(step, dict) and "track" in step:
                step["track"].update(via=cfg["waypoints_ne_m"], speed_mps=cfg["track_speed_mps"],
                                     accel_mps2=cfg["track_accel_mps2"], lookahead_m=cfg["lookahead_m"],
                                     radius_m=cfg["waypoint_radius_m"])
    elif stage == "transition":
        line = np.asarray(cfg["transition_line_ne_m"], dtype=float)
        if line.shape != (2, 2) or not np.isfinite(line).all() or np.array_equal(line[0], line[1]):
            raise ValueError("transition_line_ne_m must contain two distinct finite N/E points")
        delta = line[1] - line[0]
        heading = math.degrees(math.atan2(delta[1], delta[0]))
        plan.update(heading_deg=heading, transition_px4=cfg["transition_px4"])
        steps = [{"takeoff": cfg["flight_height_m"]}, {"goto": line[0].tolist(), "label": "POSITION_START"},
                 {"transition_fw": heading}, {"cruise": cfg["straight_fw_seconds"]}, "transition_mc",
                 {"goto": [0, 0], "label": "RETURN"}, "land"]
    elif stage == "move":
        goal = point(cfg["move_ne_m"], "move_ne_m")
        if not np.any(goal):
            raise ValueError("move_ne_m must be a nonzero offset")
        steps = [{"takeoff": cfg["hover_height_m"]}, {"goto": goal.tolist(), "label": "MOVE"},
                 {"goto": [0, 0], "label": "RETURN"}, "land"]
    elif stage == "hover":
        steps = [{"takeoff": cfg["hover_height_m"]}, {"hold": cfg["hover_seconds"]}, "land"]
    else:
        raise ValueError(f"unknown stage {stage}")
    return dict(plan, steps=steps)


class Mission(Flight):
    def __init__(self, stage="task6", config=CONFIG):
        cfg = read_config(config, stage)
        super().__init__(Plan.parse(preset(stage, cfg)))
        self.arrival_radius = self.plan.arrival_radius
        if stage == "transition":
            self.start = np.asarray(cfg["transition_line_ne_m"][0], dtype=float)
            self.speed = self.plan.px4["FW_AIRSPD_TRIM"]
            self.straight_time = cfg["straight_fw_seconds"]
            self.direction = np.array([math.cos(self.heading), math.sin(self.heading)])
        elif stage == "move":
            self.move = np.asarray(cfg["move_ne_m"])
        elif stage == "hover":
            self.hold = cfg["hover_seconds"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=STAGES)
    parser.add_argument("config", type=Path)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    cfg = read_config(args.config, args.stage)
    plan = preset(args.stage, cfg)
    Plan.parse(plan)
    for filename, data in (("mission.yaml", cfg), ("plan.yaml", plan)):
        (args.run / filename).write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


if __name__ == "__main__":
    main()
