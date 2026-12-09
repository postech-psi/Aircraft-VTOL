"""Grade a staged flight from recorded PX4 telemetry. All limits here are test criteria."""
import argparse
import json
from pathlib import Path

import numpy as np
from pyulog import ULog
import yaml

from .mission import STAGES


def field_margins(ne, full_size_ne):
    size = np.asarray(full_size_ne, dtype=float)
    if size.shape != (2,) or not np.isfinite(size).all() or np.any(size <= 0):
        raise ValueError("field_size_ne_m must give positive full north and east dimensions")
    return size / 2 - np.abs(ne)


def motor_feedback(log, start_us, end_us):
    esc = log.get_dataset("esc_status").data
    take = (esc["timestamp"] >= start_us) & (esc["timestamp"] < end_us)
    counts = [int(np.count_nonzero(esc[f"esc[{i}].esc_rpm"][take] > 0)) for i in range(5)]
    return {"samples": int(take.sum()), "lift_nonzero_samples": counts[:4], "pusher_nonzero_samples": counts[4]}


def record_transition_commands(result, log, status, entry, exit_fw, throttle_target):
    start_us, end_us = status["timestamp"][[entry, exit_fw]]
    front = status["timestamp"][:entry][status["in_transition_mode"][:entry].astype(bool)]
    if len(front):
        front_us = front[0]
        result["confirmed_front_duration_s"] = float((start_us - front_us) * 1e-6)
        thrust = log.get_dataset("vehicle_thrust_setpoint").data
        in_front = (thrust["timestamp"] >= front_us) & (thrust["timestamp"] < start_us)
        commands = thrust["xyz[0]"][in_front]
        if len(commands):
            result["front_pusher_first_command"] = float(commands[0])
            reached = thrust["timestamp"][in_front][commands >= np.float32(throttle_target)]
            if len(reached):
                result["front_pusher_time_to_target_s"] = float((reached[0] - front_us) * 1e-6)
    air = log.get_dataset("airspeed_validated").data
    valid_air = air["airspeed_sensor_measurement_valid"].astype(bool) & np.isfinite(air["calibrated_airspeed_m_s"])
    in_fw = valid_air & (air["timestamp"] >= start_us) & (air["timestamp"] < end_us)
    if np.any(in_fw):
        cas = air["calibrated_airspeed_m_s"][in_fw]
        result["fw_measured_cas_range_mps"] = [float(cas.min()), float(cas.max())]
    tecs = log.get_dataset("tecs_status").data
    in_fw = (tecs["timestamp"] >= start_us) & (tecs["timestamp"] < end_us)
    targets = tecs["equivalent_airspeed_sp"][in_fw]
    if len(targets) and np.isfinite(targets[-1]):
        result["fw_tecs_last_eas_target_mps"] = float(targets[-1])


def assess_track(result, cfg, phases, pos, xyz, times, log):
    checks = result["checks"]
    # Earlier low-speed runs handed the last metres to a separate RETURN phase.
    finish = phases.get("RETURN", phases.get("LAND"))
    checks["recorded_track"] = "TRACK" in phases and finish is not None
    if not checks["recorded_track"]:
        return
    start, end = phases["TRACK"]["t"], finish["t"]
    take = (times >= start) & (times <= end) & pos["xy_valid"].astype(bool) & pos["z_valid"].astype(bool)
    checks["recorded_track"] = bool(np.any(take))
    if not checks["recorded_track"]:
        return
    samples, clock = xyz[take], times[take]
    speed = np.hypot(pos["vx"][take], pos["vy"][take])
    result["track_target_mps"] = cfg["track_speed_mps"]
    result["track_median_groundspeed_mps"] = float(np.median(speed))
    result["track_peak_groundspeed_mps"] = float(speed.max())
    result["track_max_altitude_error_m"] = float(np.abs(samples[:, 2] + cfg["track_height_m"]).max())
    result["motor_feedback_track"] = motor_feedback(log, start * 1e6, end * 1e6)
    setpoint = log.get_dataset("trajectory_setpoint").data
    stamps = setpoint["timestamp"] * 1e-6
    moving = (stamps > start) & (stamps < end)
    commanded = np.hypot(setpoint["velocity[0]"][moving], setpoint["velocity[1]"][moving])
    checks["track_velocity_commands"] = bool(moving.any() and np.isfinite(commanded).all()
                                             and commanded.max() <= cfg["track_speed_mps"] + 0.05
                                             and np.isfinite(setpoint["position[2]"][moving]).all())
    waypoints = cfg["waypoints_ne_m"]
    passes = []
    cursor = 0
    for waypoint in waypoints:
        distance = np.linalg.norm(samples[:, :2] - waypoint, axis=1)
        within = (distance <= cfg["waypoint_radius_m"]) & (np.abs(samples[:, 2] + cfg["track_height_m"]) <= 1.0)
        hits = np.flatnonzero(within[cursor:])
        if not len(hits):
            break
        cursor += int(hits[0])
        outside = np.flatnonzero(~within[cursor:])
        stop = cursor + outside[0] if len(outside) else len(within)
        passes.append({"ne_m": waypoint, "t": float(clock[cursor]), "closest_xy_m": float(distance[cursor:stop].min())})
    result["waypoint_passes"] = passes
    checks["waypoints_in_order"] = len(passes) == len(waypoints)


def assess(run, stage):
    cfg = yaml.safe_load((run / "mission.yaml").read_text())
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()
              if line.startswith("{")]
    phase_events = [e for e in events if "phase" in e]
    phases = {e["phase"]: e for e in phase_events}
    result = {"stage": stage, "phases": [e["phase"] for e in phase_events], "checks": {}}
    checks = result["checks"]
    checks["mission_completed"] = bool("CLIMB" in phases and phase_events[-1]["phase"] == "DONE")
    if "FAILED" in phases:
        result["error"] = phases["FAILED"]["reason"]
    logs = list(run.glob("log/*/*.ulg"))
    checks["one_ulog"] = len(logs) == 1
    if not checks["one_ulog"] or "CLIMB" not in phases:
        return result
    topics = ("vtol_vehicle_status", "vehicle_status", "vehicle_local_position",
              "vehicle_land_detected", "airspeed_validated", "vehicle_attitude",
              "vehicle_acceleration", "vehicle_air_data", "trajectory_setpoint", "vehicle_command", "esc_status",
              "tecs_status", "vehicle_thrust_setpoint")
    log = ULog(str(logs[0]), list(topics))
    result["ulog"] = str(logs[0].relative_to(run))
    result["mc_pusher_pitch_min_deg"] = log.initial_parameters.get("VT_PITCH_MIN")
    if stage == "transition" and "transition_px4" in cfg:
        requested = cfg["transition_px4"]
        applied = {name: log.initial_parameters.get(name) for name in requested}
        result["applied_transition_px4"] = applied
        checks["transition_settings_applied"] = all(
            value is not None and np.isclose(value, requested[name]) for name, value in applied.items()
        )
    pos, land, status, vtol = (log.get_dataset(t).data for t in
                                ("vehicle_local_position", "vehicle_land_detected",
                                 "vehicle_status", "vtol_vehicle_status"))
    origin = np.array(phases["CLIMB"]["origin"])
    xyz = np.column_stack([pos[k] for k in ("x", "y", "z")]) - origin
    times = pos["timestamp"] * 1e-6
    valid = pos["xy_valid"].astype(bool)
    margins = field_margins(xyz[valid, :2], cfg["field_size_ne_m"])
    result["field_size_ne_m"] = cfg["field_size_ne_m"]
    result["outside_field_samples"] = int(np.count_nonzero(np.any(margins < 0, axis=1)))
    result["min_field_clearance_m"] = float(margins.min())
    checks["inside_field"] = result["outside_field_samples"] == 0
    # The benchmark world's near-sea-level pressure and 15 °C atmosphere are known.
    # This catches feeding a Kelvin default into PX4's Celsius barometer channel.
    air_data = log.get_dataset("vehicle_air_data").data
    result["median_density_kg_m3"] = float(np.median(air_data["rho"]))
    expected_density = float(np.median(air_data["baro_pressure_pa"])) / (287.05 * 288.15)
    checks["sim_air_density"] = abs(result["median_density_kg_m3"] / expected_density - 1) < 0.05
    modes = vtol["vehicle_vtol_state"]
    changes = np.flatnonzero(np.r_[True, modes[1:] != modes[:-1]])
    result["vtol_modes"] = modes[changes].tolist()
    # Old frozen task6 configurations describe the former rounded fixed-wing course.
    legacy_wing_course = stage == "task6" and "waypoints_ne_m" not in cfg
    wing = stage == "transition" or legacy_wing_course
    checks["expected_modes"] = result["vtol_modes"] == ([3, 1, 4, 2, 3] if wing else [3])
    checks["no_px4_failsafe"] = not (np.any(status["failsafe"]) or np.any(vtol["fixed_wing_system_failure"]))
    if not wing:
        commands = log.get_dataset("vehicle_command").data
        checks["no_transition_commands"] = not np.any(commands["command"] == 3000)
    touchdown = np.flatnonzero(np.diff(land["landed"].astype(int)) > 0)
    checks["landed_disarmed"] = bool(touchdown.size and land["landed"][-1] and status["arming_state"][-1] == 1)
    if touchdown.size:
        index = np.searchsorted(pos["timestamp"], land["timestamp"][touchdown[-1] + 1])
        result["landing_xy_m"] = float(np.linalg.norm(xyz[min(index, len(xyz)-1), :2]))
        checks["home_landing"] = result["landing_xy_m"] <= 2.0
    exit_hover = {"hover": "LAND", "move": "MOVE"}.get(stage, "POSITION_START")
    height_key = "flight_height_m" if wing else ("track_height_m" if stage == "task6" else "hover_height_m")
    height = cfg[height_key]
    if stage == "hover" or "HOVER" in phases:
        checks["measured_hover"] = False
    if exit_hover in phases and "HOVER" in phases:
        end = phases[exit_hover]["t"]
        take = (times >= max(end - cfg["hover_seconds"], phases["HOVER"]["t"])) & (times <= end)
        if np.count_nonzero(take) > 1:
            result["hover_max_xy_m"] = float(np.linalg.norm(xyz[take, :2], axis=1).max())
            result["hover_max_z_error_m"] = float(np.abs(xyz[take, 2] + height).max())
            result["hover_sample_span_s"] = float(np.ptp(times[take]))
            checks["measured_hover"] = (result["hover_sample_span_s"] >= cfg["hover_seconds"] - 0.15
                                        and np.diff(times[take]).max() < 0.25
                                        and np.all(pos["xy_valid"][take]) and np.all(pos["z_valid"][take])
                                        and max(result["hover_max_xy_m"], result["hover_max_z_error_m"]) <= 0.65)
    if stage == "move":
        checks["reached_move_goal"] = False
        if "MOVE" in phases and "RETURN" in phases:
            take = (times >= phases["MOVE"]["t"]) & (times <= phases.get("LAND", phases["RETURN"])["t"])
            if np.any(take):
                result["move_closest_m"] = float(np.linalg.norm(xyz[take, :2] - cfg["move_ne_m"], axis=1).min())
                checks["reached_move_goal"] = result["move_closest_m"] <= cfg.get("arrival_radius_m", 0.7)
    if stage == "task6" and not legacy_wing_course:
        assess_track(result, cfg, phases, pos, xyz, times, log)
    if not wing or not checks["expected_modes"]:
        return result
    front, fw, back, mc = vtol["timestamp"][changes[1:]]
    during_fw = (pos["timestamp"] >= fw) & (pos["timestamp"] < back)
    result["front_duration_s"] = float((fw - front) * 1e-6)
    result["fw_duration_s"] = float((back - fw) * 1e-6)
    result["back_duration_s"] = float((mc - back) * 1e-6)
    result["motor_feedback_fw"] = motor_feedback(log, fw, back)
    setpoint = log.get_dataset("trajectory_setpoint").data
    positions = np.column_stack([setpoint[f"position[{i}]"] for i in range(3)])
    for name, start, end in (("front", front, fw), ("back", back, mc)):
        take = (setpoint["timestamp"] >= start) & (setpoint["timestamp"] < end)
        checks[f"{name}_position_stream"] = bool(np.any(take) and np.isfinite(positions[take]).all())
    result["fw_max_altitude_error_m"] = float(np.abs(xyz[during_fw, 2] + height).max())
    attitude = log.get_dataset("vehicle_attitude").data
    acc = log.get_dataset("vehicle_acceleration").data
    idx = np.searchsorted(attitude["timestamp"], acc["timestamp"], side="right") - 1
    idx = np.clip(idx, 0, len(attitude["timestamp"]) - 1)
    w, x, y, z = (attitude[f"q[{i}]"][idx] for i in range(4))
    gravity_body = np.column_stack([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])
    specific_force = np.column_stack([acc[f"xyz[{i}]"] for i in range(3)])
    net_g = np.linalg.norm(specific_force / 9.80665 + gravity_body, axis=1)
    result["peak_net_acceleration_g"] = {
        name: float(net_g[(acc["timestamp"] >= start) & (acc["timestamp"] < end)].max())
        for name, start, end in (("front", front, fw), ("fw", fw, back), ("back", back, mc))
    }
    if stage == "transition":
        # vehicle_status logs mode changes immediately. The 5 Hz VTOL trace can
        # round a two-second hold down by an entire sample.
        fixed = (status["vehicle_type"] == 2) & ~status["in_transition_mode"].astype(bool)
        entry = np.flatnonzero(fixed)[0]
        exit_fw = entry + np.flatnonzero(~fixed[entry:])[0]
        result["confirmed_fw_duration_s"] = float((status["timestamp"][exit_fw] - status["timestamp"][entry]) * 1e-6)
        checks["straight_fw_duration"] = result["confirmed_fw_duration_s"] >= cfg["straight_fw_seconds"]
        if "transition_px4" in cfg:
            record_transition_commands(result, log, status, entry, exit_fw, cfg["transition_px4"]["VT_F_TRANS_THR"])
        line = np.asarray(cfg["transition_line_ne_m"], dtype=float)
        direction = line[1] - line[0]
        direction /= np.linalg.norm(direction)
        track = xyz[during_fw & valid, :2] - line[0]
        result["straight_forward_m"] = float((track[-1] - track[0]) @ direction)
        result["straight_max_cross_track_m"] = float(np.abs(track @ [-direction[1], direction[0]]).max())
        checks["advanced_along_line"] = result["straight_forward_m"] > 0
        return result
    route = np.asarray(cfg["route_ne_m"], dtype=float)
    gates = route[cfg["gate_indices"]]
    samples = xyz[during_fw & valid]
    distances = np.linalg.norm(samples[:, None, :2] - gates, axis=2)
    hits = distances.argmin(axis=0)
    result["gate_distances_m"] = distances.min(axis=0).tolist()
    checks["gates_in_order"] = bool(hits[0] < hits[1] and max(result["gate_distances_m"]) <= 12
                                     and np.all(np.abs(samples[hits, 2] + height) <= 3))
    leg = samples[hits[0]:hits[1]+1]
    if len(leg):
        delta = gates[1] - gates[0]
        direction = delta / np.linalg.norm(delta)
        offset = leg[:, :2] - gates[0]
        along = offset @ direction
        between = (along >= 0) & (along <= np.linalg.norm(delta))
        if np.any(between):
            cross_track = offset[between] @ [-direction[1], direction[0]]
            result["leg_rms_cross_track_m"] = float(np.sqrt(np.mean(cross_track**2)))
    bank_window = (attitude["timestamp"] >= fw) & (attitude["timestamp"] < back)
    w, x, y, z = (attitude[f"q[{i}]"][bank_window] for i in range(4))
    roll = np.degrees(np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)))
    result["fw_max_abs_roll_deg"] = float(np.abs(roll).max())
    handover = int(np.searchsorted(pos["timestamp"], mc))
    end = route[-1]
    unit = end - route[-2]
    unit /= np.linalg.norm(unit)
    result["mc_before_course_end_m"] = float((end - xyz[handover, :2]) @ unit)
    result["mc_distance_from_home_m"] = float(np.linalg.norm(xyz[handover, :2]))
    checks["back_before_course_end"] = result["mc_before_course_end_m"] >= 0
    air = log.get_dataset("airspeed_validated").data
    take = (air["timestamp"] >= fw) & (air["timestamp"] < back) & air["airspeed_sensor_measurement_valid"].astype(bool)
    cas, clock = air["calibrated_airspeed_m_s"][take], air["timestamp"][take] * 1e-6
    checks["fw_speed_band"] = False
    if len(cas):
        excursion = (cas < 11.5) | (cas > 13.0)
        edges = np.flatnonzero(np.diff(np.r_[False, excursion, False])).reshape(-1, 2)
        longest = max((clock[min(j, len(clock)-1)] - clock[i] for i, j in edges), default=0.0)
        result["fw_cas_range_mps"] = [float(cas.min()), float(cas.max())]
        result["longest_speed_excursion_s"] = float(longest)
        checks["fw_speed_band"] = longest <= 1.0
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("stage", choices=STAGES)
    args = parser.parse_args()
    try:
        result = assess(args.run, args.stage)
    except (OSError, ValueError, KeyError, IndexError) as exc:
        result = {"stage": args.stage, "checks": {"usable_evidence": False}, "error": str(exc)}
    result["result"] = "PASS" if all(result["checks"].values()) else "FAIL"
    report = json.dumps(result, indent=2, allow_nan=False, default=lambda x: x.item())
    (args.run / "result.json").write_text(report + "\n")
    print(report)
    return 0 if result["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
