"""Check a recorded flight against its own plan and the PX4 ULog."""
import argparse
import json
from pathlib import Path

import numpy as np
from pyulog import ULog

from .plan import Plan, takeoff_threshold


def assess(run):
    plan = Plan.load(run / "plan.yaml")
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()
              if line.startswith("{")]
    phases = [e for e in events if "action" in e]
    steps = [e for e in phases if e["action"] not in ("connect", "done", "failed")]
    expected = [(i, s.action) for i, s in enumerate(plan.steps)]
    checks = {"completed_plan": bool(phases and phases[-1]["action"] == "done" and
                                     [(e["step"], e["action"]) for e in steps] == expected)}
    result = {"name": plan.name, "checks": checks, "steps": []}
    if phases and phases[-1]["action"] == "failed":
        result["error"] = phases[-1]["reason"]
    logs = list(run.glob("log/*/*.ulg"))
    checks["one_ulog"] = len(logs) == 1
    if not checks["one_ulog"] or not steps:
        return result
    topics = ("vehicle_local_position", "vehicle_status", "vehicle_land_detected")
    log = ULog(str(logs[0]), list(topics))
    pos, status, land = (log.get_dataset(name).data for name in topics)
    valid = pos["xy_valid"].astype(bool) & pos["z_valid"].astype(bool)
    xyz = np.column_stack([pos[k][valid] for k in ("x", "y", "z")]) - steps[0]["origin"]
    times = pos["timestamp"][valid] * 1e-6
    checks["position_samples"] = len(times) > 0
    if not checks["position_samples"]:
        return result
    result["ulog"] = logs[0].relative_to(run).as_posix()
    touchdown = np.flatnonzero(np.diff(land["landed"].astype(int)) > 0) + 1
    checks["landed_disarmed"] = bool(len(touchdown) and land["landed"][-1] and status["arming_state"][-1] == 1)
    checks["no_px4_failsafe"] = not np.any(status["failsafe"])
    mode = np.where(status["in_transition_mode"], "transition", np.where(status["vehicle_type"] == 2, "fw", "mc"))
    mode = mode[status["arming_state"] == 2]
    result["modes"] = mode[np.r_[True, mode[1:] != mode[:-1]]].tolist() if len(mode) else []
    expected_modes = ["mc"]
    for step in plan.steps:
        if step.action in ("transition_fw", "transition_mc"):
            expected_modes.extend(("transition", "fw" if step.action == "transition_fw" else "mc"))
    checks["expected_modes"] = result["modes"] == expected_modes
    if plan.px4:
        result["applied_transition_px4"] = {k: log.initial_parameters.get(k) for k in plan.px4}
        checks["px4_settings"] = all(v is not None and np.isclose(v, plan.px4[k])
                                     for k, v in result["applied_transition_px4"].items())
    if plan.field_size is not None:
        result["min_field_clearance_m"] = float((plan.field_size / 2 - np.abs(xyz[:, :2])).min())
        checks["inside_field"] = result["min_field_clearance_m"] >= 0
    target = np.zeros(2)
    for event, end in zip(steps, steps[1:] + phases[-1:]):
        index = event["step"]
        step = plan.steps[index]
        first, last = np.searchsorted(times, [event["t"], end["t"]])
        samples = xyz[max(0, first - 1):min(last + 1, len(xyz))]
        duration = end["t"] - event["t"]
        item = dict(step=index + 1, action=step.action, duration_s=round(duration, 3))
        ok = len(samples) > 0
        if ok and step.action == "takeoff":
            item["max_height_m"] = float(-samples[:, 2].min())
            ok = item["max_height_m"] >= takeoff_threshold(step.value)
        elif ok and step.action == "goto":
            target = step.value[:2]
            distances = np.linalg.norm(samples[:, :2] - target, axis=1)
            item["closest_xy_m"] = float(distances.min())
            heights_ok = np.abs(samples[:, 2] + step.value[2]) <= 0.5 if len(step.value) == 3 else True
            ok = np.any((distances <= plan.arrival_radius) & heights_ok)
        elif ok and step.action == "track":
            target = step.value.to
            cursor = 0
            for wp in step.value.via:
                hits = np.flatnonzero(np.linalg.norm(samples[cursor:, :2] - wp, axis=1) <= step.value.radius)
                if not len(hits):
                    ok = False
                    break
                cursor += int(hits[0])
            item["closest_endpoint_m"] = float(np.linalg.norm(samples[cursor:, :2] - target, axis=1).min())
            ok = ok and item["closest_endpoint_m"] <= plan.arrival_radius
        elif ok and step.action in ("hold", "cruise"):
            ok = duration + 1e-6 >= step.value
            if step.action == "hold":
                item["max_xy_error_m"] = float(np.linalg.norm(samples[:, :2] - target, axis=1).max())
        elif ok and step.action == "transition_mc":
            target = samples[-1, :2]
        checks[f"step_{index + 1}_{step.action}"] = bool(ok)
        result["steps"].append(item)
    if len(touchdown):
        at = min(np.searchsorted(times, land["timestamp"][touchdown[-1]] * 1e-6), len(times) - 1)
        result["landing_ne_m"] = xyz[at, :2].tolist()
        result["landing_target_ne_m"] = target.tolist()
        result["landing_error_m"] = float(np.linalg.norm(xyz[at, :2] - target))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    run = parser.parse_args().run
    try:
        result = assess(run)
    except (OSError, ValueError, KeyError, IndexError) as exc:
        result = {"checks": {"usable_evidence": False}, "error": str(exc)}
    passed = all(result["checks"].values())
    result["result"] = "PASS" if passed else "FAIL"
    report = json.dumps(result, indent=2, allow_nan=False, default=lambda x: x.item())
    (run / "flight_result.json").write_text(report + "\n", encoding="utf-8")
    print(report)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
