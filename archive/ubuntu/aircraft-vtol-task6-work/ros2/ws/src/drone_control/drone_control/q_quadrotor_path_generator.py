"""Quadrotor-friendly 3-D path generation and motion-profile following.

The fixed-wing implementation used Dubins-Airplane paths because a fixed-wing
vehicle cannot stop, rotate in place, or violate a minimum turn radius.  A
quadrotor does not need those constraints.  This module therefore builds a
rounded 3-D polyline and moves a virtual position target along it with explicit
speed and acceleration limits.

Coordinates follow PX4 local NED: [north, east, down] in metres.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

_EPS = 1.0e-9


def _as_waypoint_array(waypoints: Sequence[Sequence[float]]) -> np.ndarray:
    points = np.asarray(waypoints, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("waypoints must have shape (N, 3)")
    if len(points) < 2:
        raise ValueError("at least two waypoints are required")
    if not np.all(np.isfinite(points)):
        raise ValueError("waypoints contain NaN or infinity")
    return points


def _remove_consecutive_duplicates(points: np.ndarray, tolerance_m: float = 1.0e-6) -> np.ndarray:
    clean = [points[0]]
    for point in points[1:]:
        if float(np.linalg.norm(point - clean[-1])) > tolerance_m:
            clean.append(point)
    if len(clean) < 2:
        raise ValueError("all waypoints are identical")
    return np.asarray(clean, dtype=float)


def _append_without_duplicate(output: list[np.ndarray], samples: np.ndarray) -> None:
    for point in samples:
        if not output or float(np.linalg.norm(point - output[-1])) > 1.0e-8:
            output.append(np.asarray(point, dtype=float))


def _sample_line(start: np.ndarray, end: np.ndarray, step_m: float) -> np.ndarray:
    distance = float(np.linalg.norm(end - start))
    if distance < _EPS:
        return start.reshape(1, 3)
    count = max(1, int(math.ceil(distance / step_m)))
    alpha = np.linspace(0.0, 1.0, count + 1)[:, None]
    return start[None, :] + alpha * (end - start)[None, :]


def _sample_quadratic_bezier(
    start: np.ndarray,
    control: np.ndarray,
    end: np.ndarray,
    step_m: float,
) -> np.ndarray:
    # Control-polygon length is a safe upper estimate for choosing sample count.
    length_estimate = float(np.linalg.norm(control - start) + np.linalg.norm(end - control))
    count = max(2, int(math.ceil(length_estimate / step_m)))
    t = np.linspace(0.0, 1.0, count + 1)[:, None]
    one_minus_t = 1.0 - t
    return (
        one_minus_t * one_minus_t * start[None, :]
        + 2.0 * one_minus_t * t * control[None, :]
        + t * t * end[None, :]
    )


def resample_path_by_distance(points: np.ndarray, spacing_m: float) -> np.ndarray:
    """Resample a polyline at approximately uniform 3-D arc-length spacing."""
    points = _remove_consecutive_duplicates(np.asarray(points, dtype=float))
    if spacing_m <= 0.0:
        raise ValueError("spacing_m must be positive")

    segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.concatenate(([0.0], np.cumsum(segment_lengths)))
    total_length = float(cumulative[-1])

    if total_length < _EPS:
        return points[:1].copy()

    sample_s = np.arange(0.0, total_length, spacing_m, dtype=float)
    if len(sample_s) == 0 or total_length - sample_s[-1] > 1.0e-8:
        sample_s = np.append(sample_s, total_length)
    else:
        sample_s[-1] = total_length

    output = np.empty((len(sample_s), 3), dtype=float)
    segment_index = 0

    for sample_index, s_value in enumerate(sample_s):
        while (
            segment_index < len(segment_lengths) - 1
            and s_value > cumulative[segment_index + 1]
        ):
            segment_index += 1

        length = float(segment_lengths[segment_index])
        if length < _EPS:
            output[sample_index] = points[segment_index]
            continue

        ratio = (s_value - cumulative[segment_index]) / length
        output[sample_index] = (
            points[segment_index]
            + ratio * (points[segment_index + 1] - points[segment_index])
        )

    output[0] = points[0]
    output[-1] = points[-1]
    return output


def concatenate_paths(*paths: np.ndarray, tolerance_m: float = 1.0e-6) -> np.ndarray:
    """Join path arrays while removing duplicate boundary samples.

    This is useful when a mission needs a *hard* waypoint, for example an exact
    vertical descent after reaching the point directly above a landing area.
    Generate the smooth horizontal and straight vertical pieces separately and
    combine them with this function.
    """
    if tolerance_m < 0.0:
        raise ValueError("tolerance_m must be non-negative")

    output: list[np.ndarray] = []
    for path in paths:
        array = np.asarray(path, dtype=float)
        if array.ndim != 2 or array.shape[1] != 3:
            raise ValueError("each path must have shape (N, 3)")
        if len(array) == 0:
            continue
        if not np.all(np.isfinite(array)):
            raise ValueError("path contains NaN or infinity")
        for point in array:
            if not output or float(np.linalg.norm(point - output[-1])) > tolerance_m:
                output.append(point.copy())

    if len(output) < 2:
        raise ValueError("combined path must contain at least two distinct points")
    return np.asarray(output, dtype=float)


def generate_quadrotor_path(
    waypoints: Sequence[Sequence[float]],
    spacing_m: float = 1.0,
    corner_radius_m: float = 4.0,
    corner_step_m: Optional[float] = None,
) -> np.ndarray:
    """Generate a smooth 3-D path suitable for a quadrotor.

    Interior corners are replaced by quadratic Bezier fillets.  The result is
    then resampled at uniform 3-D spacing.  Start and final waypoints are always
    preserved exactly.  Interior waypoints are treated as pass-through guidance
    points; the path rounds them rather than forcing a stop at each point.

    Set ``corner_radius_m=0`` to obtain a simple piecewise-linear path.
    """
    points = _remove_consecutive_duplicates(_as_waypoint_array(waypoints))
    if spacing_m <= 0.0:
        raise ValueError("spacing_m must be positive")
    if corner_radius_m < 0.0:
        raise ValueError("corner_radius_m must be non-negative")

    if corner_step_m is None:
        corner_step_m = max(0.10, min(spacing_m / 3.0, max(corner_radius_m / 8.0, 0.10)))
    if corner_step_m <= 0.0:
        raise ValueError("corner_step_m must be positive")

    dense: list[np.ndarray] = [points[0].copy()]
    cursor = points[0].copy()

    for index in range(1, len(points) - 1):
        previous = points[index - 1]
        corner = points[index]
        following = points[index + 1]

        incoming = corner - previous
        outgoing = following - corner
        incoming_length = float(np.linalg.norm(incoming))
        outgoing_length = float(np.linalg.norm(outgoing))

        if incoming_length < _EPS or outgoing_length < _EPS or corner_radius_m <= 0.0:
            _append_without_duplicate(dense, _sample_line(cursor, corner, corner_step_m))
            cursor = corner.copy()
            continue

        incoming_unit = incoming / incoming_length
        outgoing_unit = outgoing / outgoing_length
        direction_dot = float(np.clip(np.dot(incoming_unit, outgoing_unit), -1.0, 1.0))
        turn_angle = math.acos(direction_dot)

        # Nearly straight segments do not need a fillet.
        if turn_angle < math.radians(3.0):
            _append_without_duplicate(dense, _sample_line(cursor, corner, corner_step_m))
            cursor = corner.copy()
            continue

        cut_distance = min(
            float(corner_radius_m),
            0.45 * incoming_length,
            0.45 * outgoing_length,
        )
        entry = corner - incoming_unit * cut_distance
        exit_point = corner + outgoing_unit * cut_distance

        _append_without_duplicate(dense, _sample_line(cursor, entry, corner_step_m))
        _append_without_duplicate(
            dense,
            _sample_quadratic_bezier(entry, corner, exit_point, corner_step_m),
        )
        cursor = exit_point

    _append_without_duplicate(dense, _sample_line(cursor, points[-1], corner_step_m))
    return resample_path_by_distance(np.asarray(dense, dtype=float), spacing_m)


def compute_path_yaws(points: np.ndarray, initial_yaw: float = 0.0) -> np.ndarray:
    """Compute NED yaw along a 3-D path while handling vertical segments."""
    points = _remove_consecutive_duplicates(np.asarray(points, dtype=float))
    yaws = np.empty(len(points), dtype=float)
    last_valid_yaw = float(initial_yaw)

    for index in range(len(points)):
        if index < len(points) - 1:
            delta = points[index + 1, :2] - points[index, :2]
        else:
            delta = points[index, :2] - points[index - 1, :2]

        if float(np.linalg.norm(delta)) > 1.0e-6:
            last_valid_yaw = math.atan2(float(delta[1]), float(delta[0]))
        yaws[index] = last_valid_yaw

    # Fill leading vertical samples from the first later horizontal direction.
    first_horizontal_yaw: Optional[float] = None
    for index in range(len(points) - 1):
        delta = points[index + 1, :2] - points[index, :2]
        if float(np.linalg.norm(delta)) > 1.0e-6:
            first_horizontal_yaw = math.atan2(float(delta[1]), float(delta[0]))
            break
    if first_horizontal_yaw is not None:
        for index in range(len(points) - 1):
            delta = points[index + 1, :2] - points[index, :2]
            if float(np.linalg.norm(delta)) > 1.0e-6:
                break
            yaws[index] = first_horizontal_yaw

    return yaws


class ArcLengthPath:
    """Arc-length interpolation and closest-point queries for a 3-D path."""

    def __init__(self, points: np.ndarray, initial_yaw: float = 0.0):
        self.points = _remove_consecutive_duplicates(np.asarray(points, dtype=float))
        self.segment_vectors = np.diff(self.points, axis=0)
        self.segment_lengths = np.linalg.norm(self.segment_vectors, axis=1)
        self.cumulative_s = np.concatenate(([0.0], np.cumsum(self.segment_lengths)))
        self.total_length = float(self.cumulative_s[-1])
        self.yaws = compute_path_yaws(self.points, initial_yaw=initial_yaw)

        if self.total_length < _EPS:
            raise ValueError("path length must be positive")

    def _segment_index(self, s_value: float) -> int:
        index = int(np.searchsorted(self.cumulative_s, s_value, side="right") - 1)
        return int(np.clip(index, 0, len(self.segment_lengths) - 1))

    def at_s(self, s_value: float) -> np.ndarray:
        s_value = float(np.clip(s_value, 0.0, self.total_length))
        index = self._segment_index(s_value)
        length = float(self.segment_lengths[index])
        if length < _EPS:
            return self.points[index].copy()
        ratio = (s_value - self.cumulative_s[index]) / length
        return self.points[index] + ratio * self.segment_vectors[index]

    def tangent_at_s(self, s_value: float) -> np.ndarray:
        index = self._segment_index(float(np.clip(s_value, 0.0, self.total_length)))
        length = float(self.segment_lengths[index])
        if length < _EPS:
            return np.array([1.0, 0.0, 0.0], dtype=float)
        return self.segment_vectors[index] / length

    def yaw_at_s(self, s_value: float) -> float:
        index = self._segment_index(float(np.clip(s_value, 0.0, self.total_length)))
        return float(self.yaws[index])

    def closest_s(
        self,
        position: np.ndarray,
        min_s: float = 0.0,
        max_s: Optional[float] = None,
    ) -> tuple[float, float]:
        """Return the closest path coordinate inside an optional arc window.

        Limiting the search window prevents a self-intersecting or closely spaced
        path from jumping to a much later segment.
        """
        position = np.asarray(position, dtype=float).reshape(3)
        if not np.all(np.isfinite(position)):
            raise ValueError("position contains NaN or infinity")

        min_s = float(np.clip(min_s, 0.0, self.total_length))
        if max_s is None:
            max_s = self.total_length
        max_s = float(np.clip(max_s, min_s, self.total_length))

        best_distance = float("inf")
        best_s = min_s

        for index, vector in enumerate(self.segment_vectors):
            segment_start_s = float(self.cumulative_s[index])
            segment_end_s = float(self.cumulative_s[index + 1])
            if segment_end_s < min_s or segment_start_s > max_s:
                continue

            length = float(self.segment_lengths[index])
            length_squared = float(np.dot(vector, vector))
            if length_squared < _EPS or length < _EPS:
                continue

            ratio = float(np.dot(position - self.points[index], vector) / length_squared)
            lower_ratio = max(0.0, (min_s - segment_start_s) / length)
            upper_ratio = min(1.0, (max_s - segment_start_s) / length)
            ratio = float(np.clip(ratio, lower_ratio, upper_ratio))

            closest = self.points[index] + ratio * vector
            distance = float(np.linalg.norm(position - closest))
            if distance < best_distance:
                best_distance = distance
                best_s = segment_start_s + ratio * length

        if not math.isfinite(best_distance):
            closest = self.at_s(min_s)
            best_distance = float(np.linalg.norm(position - closest))
            best_s = min_s

        return float(best_s), float(best_distance)



@dataclass(frozen=True)
class FollowerOutput:
    target: np.ndarray
    target_velocity: np.ndarray
    yaw: float
    finished: bool
    command_s: float
    closest_s: float
    target_speed_mps: float
    cross_track_error_m: float
    remaining_distance_m: float


class MotionProfilePathFollower:
    """Move a virtual position target along a path with speed/acceleration limits."""

    def __init__(
        self,
        path: np.ndarray,
        max_speed_xy_mps: float = 5.0,
        max_corner_speed_mps: Optional[float] = None,
        max_speed_z_mps: float = 2.0,
        max_accel_mps2: float = 1.5,
        max_decel_mps2: float = 1.5,
        max_lateral_accel_mps2: Optional[float] = None,
        max_target_lead_m: float = 6.0,
        max_cross_track_error_m: float = 8.0,
        turn_preview_m: float = 4.0,
        turn_slowdown_gain: float = 0.65,
        finish_radius_m: float = 0.8,
        finish_speed_mps: float = 0.5,
        projection_search_back_m: float = 2.0,
        projection_search_forward_m: float = 30.0,
        initial_yaw: float = 0.0,
    ):
        if max_lateral_accel_mps2 is None:
            max_lateral_accel_mps2 = max_accel_mps2

        positive_values = {
            "max_speed_xy_mps": max_speed_xy_mps,
            "max_speed_z_mps": max_speed_z_mps,
            "max_accel_mps2": max_accel_mps2,
            "max_decel_mps2": max_decel_mps2,
            "max_lateral_accel_mps2": max_lateral_accel_mps2,
            "max_target_lead_m": max_target_lead_m,
            "max_cross_track_error_m": max_cross_track_error_m,
            "turn_preview_m": turn_preview_m,
            "finish_radius_m": finish_radius_m,
            "finish_speed_mps": finish_speed_mps,
            "projection_search_back_m": projection_search_back_m,
            "projection_search_forward_m": projection_search_forward_m,
        }
        for name, value in positive_values.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")

        self.path = ArcLengthPath(path, initial_yaw=initial_yaw)
        self.max_speed_xy_mps = float(max_speed_xy_mps)
        self.max_speed_z_mps = float(max_speed_z_mps)
        self.max_accel_mps2 = float(max_accel_mps2)
        self.max_decel_mps2 = float(max_decel_mps2)
        self.max_lateral_accel_mps2 = float(max_lateral_accel_mps2)
        self.max_target_lead_m = float(max_target_lead_m)
        self.max_cross_track_error_m = float(max_cross_track_error_m)
        self.turn_preview_m = float(turn_preview_m)
        self.turn_slowdown_gain = float(np.clip(turn_slowdown_gain, 0.0, 1.0))
        self.finish_radius_m = float(finish_radius_m)
        self.finish_speed_mps = float(finish_speed_mps)
        self.projection_search_back_m = float(projection_search_back_m)
        self.projection_search_forward_m = float(projection_search_forward_m)

        self.command_s: Optional[float] = None
        self.closest_progress_s: Optional[float] = None
        self.command_speed_mps = 0.0
        self.command_velocity = np.zeros(3, dtype=float)

        if (
            max_corner_speed_mps is not None
            and max_corner_speed_mps <= 0.0
        ):
            raise ValueError(
                "max_corner_speed_mps must be positive"
            )

        self.max_corner_speed_mps = (
            float(max_corner_speed_mps)
            if max_corner_speed_mps is not None
            else None
        )

    def reset(self, current_position: Optional[np.ndarray] = None) -> None:
        self.command_speed_mps = 0.0
        self.command_velocity = np.zeros(3, dtype=float)
        if current_position is None:
            self.command_s = None
            self.closest_progress_s = None
        else:
            closest_s = self.path.closest_s(np.asarray(current_position, dtype=float))[0]
            self.command_s = closest_s
            self.closest_progress_s = closest_s

    def _direction_limited_speed(self, tangent: np.ndarray) -> float:
        horizontal_ratio = float(np.linalg.norm(tangent[:2]))
        vertical_ratio = abs(float(tangent[2]))
        limits = []
        if horizontal_ratio > 1.0e-6:
            limits.append(self.max_speed_xy_mps / horizontal_ratio)
        if vertical_ratio > 1.0e-6:
            limits.append(self.max_speed_z_mps / vertical_ratio)
        return min(limits) if limits else self.max_speed_xy_mps

    def _turn_factor(self, s_value: float) -> float:
        tangent_now = self.path.tangent_at_s(s_value)
        tangent_ahead = self.path.tangent_at_s(
            min(self.path.total_length, s_value + self.turn_preview_m)
        )
        angle = math.acos(float(np.clip(np.dot(tangent_now, tangent_ahead), -1.0, 1.0)))
        strength = angle / math.pi
        return float(np.clip(1.0 - self.turn_slowdown_gain * strength, 0.30, 1.0))

    def _curvature_speed_limit(self, s_value: float) -> float:
        half_window = max(0.25, 0.5 * self.turn_preview_m)
        before_s = max(0.0, s_value - half_window)
        after_s = min(self.path.total_length, s_value + half_window)
        arc_span = after_s - before_s
        if arc_span <= 1.0e-6:
            return float("inf")

        tangent_before = self.path.tangent_at_s(before_s)
        tangent_after = self.path.tangent_at_s(after_s)
        angle = math.acos(
            float(np.clip(np.dot(tangent_before, tangent_after), -1.0, 1.0))
        )
        curvature = angle / arc_span
        if curvature <= 1.0e-6:
            return float("inf")
        return math.sqrt(self.max_lateral_accel_mps2 / curvature)

    def update(
        self,
        current_position: np.ndarray,
        dt: float,
        current_velocity: Optional[np.ndarray] = None,
    ) -> FollowerOutput:
        current_position = np.asarray(current_position, dtype=float).reshape(3)
        if not np.all(np.isfinite(current_position)):
            raise ValueError("current_position contains NaN or infinity")
        dt = float(np.clip(dt, 1.0e-3, 0.25))

        if self.command_s is None or self.closest_progress_s is None:
            closest_s, cross_track_error = self.path.closest_s(current_position)
            self.command_s = closest_s
            self.closest_progress_s = closest_s
        else:
            min_search_s = max(0.0, self.closest_progress_s - self.projection_search_back_m)
            max_search_s = min(
                self.path.total_length,
                max(
                    self.command_s + self.projection_search_forward_m,
                    self.closest_progress_s + self.projection_search_forward_m,
                ),
            )
            candidate_s, cross_track_error = self.path.closest_s(
                current_position,
                min_s=min_search_s,
                max_s=max_search_s,
            )
            closest_s = max(self.closest_progress_s, candidate_s)
            self.closest_progress_s = closest_s
            self.command_s = max(float(self.command_s), closest_s)

        remaining = max(0.0, self.path.total_length - self.command_s)
        tangent = self.path.tangent_at_s(self.command_s)
        direction_speed_limit = self._direction_limited_speed(tangent)
        turn_factor = self._turn_factor(
            self.command_s
        )

        turn_speed_limit = (
            direction_speed_limit
            * turn_factor
        )

        # 직선이 아닌 코너 구간에서는
        # 지정한 코너 최대속도를 넘지 못하게 한다.
        if (
            self.max_corner_speed_mps is not None
            and turn_factor < 0.98
        ):
            turn_speed_limit = min(
                turn_speed_limit,
                self.max_corner_speed_mps,
            )

        curvature_speed_limit = (
            self._curvature_speed_limit(
                self.command_s
            )
        )
        braking_speed_limit = math.sqrt(max(0.0, 2.0 * self.max_decel_mps2 * remaining))
        desired_speed = min(
            direction_speed_limit,
            turn_speed_limit,
            curvature_speed_limit,
            braking_speed_limit,
        )

        target_lead = self.command_s - closest_s
        if target_lead >= self.max_target_lead_m:
            desired_speed = 0.0
        elif cross_track_error > self.max_cross_track_error_m:
            desired_speed = min(desired_speed, 0.25 * direction_speed_limit)

        if desired_speed >= self.command_speed_mps:
            scalar_speed = min(
                desired_speed,
                self.command_speed_mps + self.max_accel_mps2 * dt,
            )
        else:
            scalar_speed = max(
                desired_speed,
                self.command_speed_mps - self.max_decel_mps2 * dt,
            )

        desired_velocity = tangent * scalar_speed
        velocity_delta = desired_velocity - self.command_velocity
        delta_norm = float(np.linalg.norm(velocity_delta))
        speed_is_decreasing = (
            float(np.linalg.norm(desired_velocity))
            < float(np.linalg.norm(self.command_velocity))
        )
        vector_limit = (
            self.max_decel_mps2 if speed_is_decreasing else self.max_accel_mps2
        )
        max_velocity_delta = vector_limit * dt
        if delta_norm > max_velocity_delta and delta_norm > _EPS:
            velocity_delta *= max_velocity_delta / delta_norm
        self.command_velocity = self.command_velocity + velocity_delta

        # Move the virtual target only by the component of the rate-limited
        # velocity that points along the path.  This makes directional changes
        # respect the vector acceleration limit as well as the scalar speed ramp.
        along_path_speed = max(0.0, float(np.dot(self.command_velocity, tangent)))
        self.command_speed_mps = float(np.linalg.norm(self.command_velocity))
        self.command_s = min(
            self.path.total_length,
            self.command_s + along_path_speed * dt,
        )
        target = self.path.at_s(self.command_s)
        target_velocity = self.command_velocity.copy()
        yaw = self.path.yaw_at_s(self.command_s)

        final_error = float(np.linalg.norm(current_position - self.path.points[-1]))
        if current_velocity is None:
            vehicle_speed = 0.0
        else:
            velocity = np.asarray(current_velocity, dtype=float).reshape(3)
            vehicle_speed = float(np.linalg.norm(velocity)) if np.all(np.isfinite(velocity)) else float("inf")

        finished = (
            self.command_s >= self.path.total_length - 1.0e-3
            and final_error <= self.finish_radius_m
            and vehicle_speed <= self.finish_speed_mps
        )

        return FollowerOutput(
            target=target,
            target_velocity=target_velocity,
            yaw=yaw,
            finished=finished,
            command_s=float(self.command_s),
            closest_s=float(closest_s),
            target_speed_mps=float(self.command_speed_mps),
            cross_track_error_m=float(cross_track_error),
            remaining_distance_m=float(max(0.0, self.path.total_length - self.command_s)),
        )

