"""Original generator_tracking interface with checked surfaceless VTOL mission control.
PX4 owns attitude/motor control; setpoint_mux owns the Offboard heartbeat.
"""
import json
import math
import time
from dataclasses import dataclass, field, fields
from enum import Enum, auto
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from px4_msgs.msg import (AirspeedValidated, TrajectorySetpoint, VehicleAttitude,
                         VehicleCommand, VehicleCommandAck, VehicleLocalPosition, VehicleStatus)


def distance_xy(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.linalg.norm(a[:2] - b[:2]))

def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))

def make_straight_path(start: np.ndarray, end: np.ndarray, spacing_m: float=2.0) -> np.ndarray:
    start = np.asarray(start, dtype=float)
    end = np.asarray(end, dtype=float)
    if start.shape != (3,) or end.shape != (3,) or not np.all(np.isfinite([start, end])):
        raise ValueError('finite three-dimensional endpoints required')
    if not math.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError('spacing_m must be positive')
    segment = end - start
    length = float(np.linalg.norm(segment))
    if length < 1e-06:
        return np.array([start.copy()], dtype=float)
    num_steps = max(1, int(np.ceil(length / spacing_m)))
    path = []
    for i in range(num_steps + 1):
        ratio = i / num_steps
        point = start + ratio * segment
        path.append(point)
    return np.array(path, dtype=float)

@dataclass
class LookaheadResult:
    target: np.ndarray
    finished: bool
    yaw: float
    progress_s: float
    cross_track_error: float
    lookahead_distance: float

class AdaptiveLookaheadFollower:

    def __init__(self, path: np.ndarray, base_lookahead: float=20.0, min_lookahead: float=8.0, max_lookahead: float=45.0, speed_gain: float=1.2, turn_slowdown_gain: float=0.5, finish_radius: float=15.0, finish_altitude_radius: float=3.0):
        self.path = np.asarray(path, dtype=float)
        if self.path.ndim != 2 or self.path.shape[1] != 3:
            raise ValueError('path must have shape (N, 3)')
        if len(self.path) < 2:
            raise ValueError('path must contain at least 2 points')
        if not np.all(np.isfinite(self.path)):
            raise ValueError('path must be finite')
        self.path = self._remove_duplicate_points(self.path)
        if len(self.path) < 2:
            raise ValueError('path must contain two distinct points')
        self.base_lookahead = base_lookahead
        self.min_lookahead = min_lookahead
        self.max_lookahead = max_lookahead
        self.speed_gain = speed_gain
        self.turn_slowdown_gain = turn_slowdown_gain
        self.finish_radius = finish_radius
        self.finish_altitude_radius = finish_altitude_radius
        self.segment_vectors = self.path[1:] - self.path[:-1]
        self.segment_lengths = np.linalg.norm(self.segment_vectors, axis=1)
        self.cumulative_s = np.zeros(len(self.path))
        self.cumulative_s[1:] = np.cumsum(self.segment_lengths)
        self.total_length = float(self.cumulative_s[-1])
        self.progress_s = 0.0
        self.last_segment_index = 0

    def _remove_duplicate_points(self, path: np.ndarray) -> np.ndarray:
        clean = [path[0]]
        for p in path[1:]:
            if np.linalg.norm(p - clean[-1]) > 1e-06:
                clean.append(p)
        return np.array(clean, dtype=float)

    def reset(self):
        self.progress_s = 0.0
        self.last_segment_index = 0

    def _segment_index_from_s(self, s: float) -> int:
        idx = int(np.searchsorted(self.cumulative_s, s, side='right') - 1)
        return int(np.clip(idx, 0, len(self.segment_lengths) - 1))

    def _turn_factor_at_s(self, s: float) -> float:
        idx = self._segment_index_from_s(s)
        if idx >= len(self.segment_vectors) - 1:
            return 1.0
        v1 = self.segment_vectors[idx][:2]
        v2 = self.segment_vectors[idx + 1][:2]
        n1 = np.linalg.norm(v1)
        n2 = np.linalg.norm(v2)
        if n1 < 1e-06 or n2 < 1e-06:
            return 1.0
        yaw1 = math.atan2(v1[1], v1[0])
        yaw2 = math.atan2(v2[1], v2[0])
        turn_angle = abs(wrap_pi(yaw2 - yaw1))
        turn_strength = turn_angle / math.pi
        factor = 1.0 - self.turn_slowdown_gain * turn_strength
        return float(np.clip(factor, 0.45, 1.0))

    def _adaptive_lookahead(self, speed_xy: float, closest_s: float) -> float:
        lookahead = self.base_lookahead + self.speed_gain * speed_xy
        turn_factor = self._turn_factor_at_s(closest_s)
        lookahead *= turn_factor
        lookahead = float(np.clip(lookahead, self.min_lookahead, self.max_lookahead))
        return lookahead

    def find_closest_s(self, current_pos: np.ndarray, max_advance: float = 2.0) -> tuple[float, float]:
        current_pos = np.asarray(current_pos, dtype=float)
        best_distance = float('inf')
        best_s = self.progress_s
        lower = max(0.0, self.progress_s - 5.0)
        upper = min(self.total_length, self.progress_s + max_advance)
        for i in range(len(self.segment_vectors)):
            s0, s1 = self.cumulative_s[i:i + 2]
            if s1 < lower or s0 > upper:
                continue
            seg = self.segment_vectors[i]
            t = np.dot(current_pos - self.path[i], seg) / self.segment_lengths[i] ** 2
            t = np.clip(t, max(0.0, (lower - s0) / (s1 - s0)), min(1.0, (upper - s0) / (s1 - s0)))
            closest = self.path[i] + t * seg
            distance = float(np.linalg.norm(current_pos - closest))
            if distance < best_distance:
                best_distance = distance
                best_s = float(self.cumulative_s[i] + t * self.segment_lengths[i])
                self.last_segment_index = i
        best_s = max(best_s, self.progress_s)
        cross_track = float(np.linalg.norm(current_pos[:2] - self.interpolate_at_s(best_s)[:2]))
        return (best_s, cross_track)

    def interpolate_at_s(self, s: float) -> np.ndarray:
        s = float(np.clip(s, 0.0, self.total_length))
        for i in range(len(self.segment_lengths)):
            s_start = self.cumulative_s[i]
            s_end = self.cumulative_s[i + 1]
            if s_start <= s <= s_end:
                seg_len = self.segment_lengths[i]
                if seg_len < 1e-06:
                    return self.path[i].copy()
                ratio = (s - s_start) / seg_len
                return self.path[i] + ratio * self.segment_vectors[i]
        return self.path[-1].copy()

    def get_yaw_at_s(self, s: float) -> float:
        s = float(np.clip(s, 0.0, self.total_length))
        idx = self._segment_index_from_s(s)
        direction = self.segment_vectors[idx]
        return math.atan2(direction[1], direction[0])

    def update(self, current_pos: np.ndarray, current_vel: Optional[np.ndarray]=None, dt: float=0.05) -> LookaheadResult:
        current_pos = np.asarray(current_pos, dtype=float)
        if current_pos.shape != (3,) or not np.all(np.isfinite(current_pos)):
            raise ValueError('current position must be finite')
        if current_vel is None:
            speed_xy = 0.0
        else:
            current_vel = np.asarray(current_vel, dtype=float)
            if current_vel.shape != (3,) or not np.all(np.isfinite(current_vel)):
                raise ValueError('current velocity must be finite')
            speed_xy = float(np.linalg.norm(current_vel[:2]))
        max_advance = max(1.0, float(np.linalg.norm(current_vel)) * min(max(dt, 0.0), 0.2) * 2.0) if current_vel is not None else 1.0
        (closest_s, cross_track_error) = self.find_closest_s(current_pos, max_advance)
        self.progress_s = closest_s
        lookahead_distance = self._adaptive_lookahead(speed_xy=speed_xy, closest_s=closest_s)
        target_s = closest_s + lookahead_distance
        target_s = min(target_s, self.total_length)
        target = self.interpolate_at_s(target_s)
        yaw = self.get_yaw_at_s(target_s)
        final_point = self.path[-1]
        final_xy_error = float(np.linalg.norm(current_pos[:2] - final_point[:2]))
        final_z_error = abs(float(current_pos[2] - final_point[2]))
        finished = (final_xy_error < self.finish_radius and final_z_error < self.finish_altitude_radius
                    and self.total_length - self.progress_s <= self.finish_radius)
        return LookaheadResult(target=target, finished=finished, yaw=yaw, progress_s=self.progress_s, cross_track_error=cross_track_error, lookahead_distance=lookahead_distance)






@dataclass
class MissionConfig:
    manual_arm: bool = False
    surfaceless_firmware_confirmed: bool = False
    require_airspeed: bool = True
    allow_takeoff_heading_alignment: bool = False
    min_airspeed_mps: float = 0.0
    max_airspeed_mps: float = 0.0
    cruise_airspeed_mps: float = 12.0  # Geometry/monitoring only, not an airspeed command.
    transition_corridor_length_m: float = 0.0
    cruise_altitude_m: float = 30.0
    approach_altitude_m: float = 5.0
    max_bank_deg: float = 20.0
    max_flight_path_angle_deg: float = 8.0
    max_roll_deg: float = 45.0
    max_pitch_deg: float = 35.0
    max_altitude_m: float = 60.0
    geofence_radius_m: float = 400.0
    sensor_timeout_s: float = 0.5
    status_timeout_s: float = 1.5  # PX4 commander normally publishes status at 2 Hz.
    mission_timeout_s: float = 1.0
    command_retry_s: float = 1.0
    command_max_attempts: int = 3
    startup_timeout_s: float = 20.0
    front_transition_timeout_s: float = 20.0
    back_transition_timeout_s: float = 20.0
    preparation_timeout_s: float = 120.0
    path_timeout_s: float = 240.0
    stable_time_s: float = 1.0
    airspeed_fault_delay_s: float = 1.0
    max_mc_entry_speed_mps: float = 2.0
    arrival_speed_mps: float = 0.6
    arrival_xy_m: float = 1.5
    arrival_z_m: float = 0.8
    preparation_yaw_tolerance_deg: float = 10.0
    mc_command_speed_xy_mps: float = 1.5
    mc_command_speed_z_mps: float = 0.6
    fw_lookahead_m: float = 20.0
    fw_finish_radius_m: float = 12.0
    max_cross_track_m: float = 25.0
    transition_cross_track_m: float = 10.0
    transition_max_altitude_error_m: float = 1.6
    telemetry_gap_s: float = 0.3
    waypoint_offsets_ne: tuple = ((50.0, 0.0), (100.0, 40.0), (150.0, 40.0), (100.0, 0.0))
    takeoff_offset_ne: tuple = (0.0, 8.0)
    rescue_offset_ne: tuple = (10.0, 30.0)

    def named_waypoints_ned(self, origin=None) -> dict:
        """WP1..WP5 and REP in NED; zero origin returns configured offsets."""
        reference = np.zeros(3) if origin is None else np.asarray(origin, dtype=float).reshape(3)
        points = np.asarray(self.waypoint_offsets_ne, dtype=float).reshape(4, 2)
        wp2, wp3, wp4, wp5 = np.column_stack((points, np.full(4, -self.cruise_altitude_m)))
        return {
            'WP1': reference + np.array([*self.takeoff_offset_ne, -self.cruise_altitude_m]),
            'WP2': reference + wp2,
            'WP3': reference + wp3,
            'WP4': reference + wp4,
            'WP5': reference + wp5,
            'REP': reference + np.array([*self.rescue_offset_ne, -self.approach_altitude_m]),
        }

    def errors(self) -> list[str]:
        errors = []
        if not self.surfaceless_firmware_confirmed:
            errors.append('SURFACELESS_FIRMWARE_NOT_CONFIRMED')
        numeric = {k: v for k, v in vars(self).items() if isinstance(v, (int, float)) and not isinstance(v, bool)}
        if any(not math.isfinite(v) or v <= 0 for v in numeric.values()):
            errors.append('NONPOSITIVE_OR_NONFINITE_CONFIG')
        if not 0 < self.min_airspeed_mps < self.cruise_airspeed_mps < self.max_airspeed_mps:
            errors.append('AIRSPEED_LIMITS_NOT_CONFIGURED')
        if not 0 < self.approach_altitude_m < self.cruise_altitude_m < self.max_altitude_m:
            errors.append('ALTITUDE_LIMITS_INVALID')
        if not 0 < self.max_bank_deg < self.max_roll_deg < 80 or not 0 < self.max_pitch_deg < 80:
            errors.append('ATTITUDE_LIMITS_INVALID')
        if not 0 < self.max_flight_path_angle_deg < 45:
            errors.append('FLIGHT_PATH_ANGLE_INVALID')
        if self.transition_corridor_length_m <= 2 * self.fw_lookahead_m:
            errors.append('TRANSITION_CORRIDOR_TOO_SHORT')
        if (self.sensor_timeout_s >= self.mission_timeout_s or self.command_max_attempts < 1
                or self.status_timeout_s <= self.sensor_timeout_s):
            errors.append('WATCHDOG_CONFIG_INVALID')
        points = np.asarray(self.waypoint_offsets_ne, dtype=float)
        if points.shape != (4, 2) or not np.all(np.isfinite(points)):
            errors.append('WAYPOINTS_INVALID')
        elif any(np.linalg.norm(a - b) < 0.1 for a, b in zip(points, points[1:])):
            errors.append('WAYPOINTS_DUPLICATED')
        for p in (self.takeoff_offset_ne, self.rescue_offset_ne):
            if np.asarray(p).shape != (2,) or not np.all(np.isfinite(p)):
                errors.append('SITE_OFFSET_INVALID')
        return errors


@dataclass
class Telemetry:
    preflight_dtc_ready: bool = False
    position: Optional[np.ndarray] = None
    velocity: Optional[np.ndarray] = None
    yaw: float = math.nan
    roll: float = math.nan
    pitch: float = math.nan
    local_valid: bool = False
    local_at: float = -math.inf
    attitude_at: float = -math.inf
    status_at: float = -math.inf
    airspeed_at: float = -math.inf
    airspeed: float = math.nan
    airspeed_valid: bool = False
    armed: bool = False
    offboard: bool = False
    failsafe: bool = False
    vehicle_type: str = 'UNKNOWN'
    in_transition: bool = False
    transition_to_fw: bool = False
    reset_counters: Optional[tuple] = None
    heading_good_for_control: Optional[bool] = None
    heading_reset_delta: float = math.nan

    def fresh(self, now: float, timeout: float, status_timeout: Optional[float] = None) -> bool:
        status_timeout = timeout if status_timeout is None else status_timeout
        return (self.local_valid and self.position is not None and self.velocity is not None
                and np.all(np.isfinite(self.position)) and np.all(np.isfinite(self.velocity))
                and all(math.isfinite(a) for a in (self.yaw, self.roll, self.pitch))
                and all(0 <= now - stamp <= timeout
                        for stamp in (self.local_at, self.attitude_at))
                and 0 <= now - self.status_at <= status_timeout)

    def mc(self) -> bool:
        return self.vehicle_type == 'MC' and not self.in_transition

    def fw(self) -> bool:
        return self.vehicle_type == 'FW' and not self.in_transition

    def valid_airspeed(self, now: float, timeout: float) -> bool:
        return (self.airspeed_valid and math.isfinite(self.airspeed) and self.airspeed >= 0
                and 0 <= now - self.airspeed_at <= timeout)


class _ControlState(Enum):
    INACTIVE = auto()
    WAIT_READY = auto()
    TAKEOFF_MC = auto()
    PREPARE_FW = auto()
    TRANSITION_FW = auto()
    FOLLOW_FW = auto()
    TRANSITION_MC = auto()
    MC_APPROACH = auto()
    DONE = auto()
    ABORT_TO_MC = auto()
    FAILED = auto()


@dataclass
class Command:
    name: str
    param1: float
    param2: float = 0.0


@dataclass
class PendingCommand:
    command: Command
    attempts: int = 0
    sent_at: float = -math.inf
    accepted: bool = False
    rejected: bool = False


@dataclass
class Decision:
    position: Optional[np.ndarray] = None
    yaw: float = math.nan
    commands: list = field(default_factory=list)
    status: str = ''
    abort: bool = False
    reason: str = ''


def default_route(points: np.ndarray, cfg: MissionConfig) -> np.ndarray:
    from .fw_path_generator import generate_fw_generated_path
    return generate_fw_generated_path(*points, cruise_speed_mps=cfg.cruise_airspeed_mps,
                                     max_bank_deg=cfg.max_bank_deg,
                                     max_flight_path_angle_deg=cfg.max_flight_path_angle_deg,
                                     output_spacing_m=2.0, allow_straight_fallback=False)


class MissionController:
    """Mission supervision, with PX4 retaining all attitude/motor control."""

    def __init__(self, config: MissionConfig, route_builder=default_route):
        self.cfg = config
        self.route_builder = route_builder
        self.state = _ControlState.INACTIVE
        self.mission = 'INACTIVE'
        self.mission_at = -math.inf
        self.started_at = 0.0
        self.last_tick = None
        self.origin = None
        self.reset_counters = None
        self.takeoff_heading_alignment_seen = False
        self.pending = None
        self.stable_since = None
        self.airspeed_bad_since = None
        self.failure = ''
        self.returning = False
        self.mc_target = None
        self.follower = None
        self.route = None
        self.stage = None
        self.entry = None
        self.direction = np.array([1.0, 0.0])
        self.transition_z = None
        self.hold = None
        self.mc_brake_target = None
        self.offboard_stream_since = None
        self.route_cache = {}
        self.route_error = ''
        # Potentially expensive Dubins sampling finishes before ROS timers/ARM.
        if not config.errors():
            try:
                waypoints = config.named_waypoints_ned()
                points = np.array([waypoints[name] for name in ('WP2', 'WP3', 'WP4', 'WP5')])
                for returning in (False, True):
                    ordered = points[::-1].copy() if returning else points.copy()
                    route = np.asarray(self.route_builder(ordered, config), dtype=float)
                    if (route.ndim != 2 or route.shape[1] != 3 or len(route) < 2
                            or not np.all(np.isfinite(route))
                            or np.linalg.norm(route[0] - ordered[0]) > 3
                            or np.linalg.norm(route[-1] - ordered[-1]) > 3):
                        raise ValueError('nonfinite route or incorrect endpoints')
                    tangent = route[1, :2] - route[0, :2]
                    if np.linalg.norm(tangent) < 1e-3:
                        raise ValueError('missing initial route tangent')
                    staging = route[0, :2] - tangent / np.linalg.norm(tangent) * config.transition_corridor_length_m
                    if (np.linalg.norm(staging) > config.geofence_radius_m
                            or np.any(np.linalg.norm(route[:, :2], axis=1) > config.geofence_radius_m)):
                        raise ValueError('route/transition corridor exceeds geofence')
                    self.route_cache[returning] = route
            except (ValueError, ArithmeticError, IndexError) as exc:
                self.route_error = str(exc)

    def waypoint(self, name: str):
        """Resolved waypoint; unavailable until the mission origin is captured."""
        if self.origin is None:
            return None
        return self.cfg.named_waypoints_ned(self.origin)[name]

    def set_mission(self, mission: str, now: float, t: Telemetry):
        self.mission_at = now
        if mission == self.mission:
            return
        self.mission = mission
        if mission == 'GENERATOR_OUTBOUND':
            if self.failure:
                return  # A failed mission needs a new node/explicit operator reset.
            self.origin = None
            self.takeoff_heading_alignment_seen = False
            self.returning = False
            self.enter(_ControlState.WAIT_READY, now, t)
        elif mission == 'GENERATOR_RETURN':
            if self.origin is None or self.failure:
                self.fail('RETURN_WITHOUT_VALID_OUTBOUND', now, t)
                return
            self.returning = True
            self.enter(_ControlState.PREPARE_FW, now, t)
            self.prepare_route(t, now)
        else:
            self.enter(_ControlState.INACTIVE, now, t)

    def enter(self, state: _ControlState, now: float, t: Telemetry):
        self.state = state
        self.started_at = now
        self.pending = None
        self.stable_since = None
        self.airspeed_bad_since = None
        self.mc_target = t.position.copy() if t.position is not None else None
        self.mc_brake_target = None
        self.offboard_stream_since = None

    def ack(self, name: str, result: int, now: float):
        pending = self.pending
        if pending is None or pending.command.name != name or pending.attempts == 0 or now < pending.sent_at:
            return
        if result in (0, 5):
            pending.accepted = True
        elif result in (2, 3, 4, 6):
            pending.rejected = True
        # TEMPORARILY_REJECTED is eligible for a bounded retry.

    def request(self, command: Command, now: float, out: Decision):
        if self.pending is None or self.pending.command != command:
            self.pending = PendingCommand(command)
        p = self.pending
        if p.rejected:
            return 'COMMAND_REJECTED_' + command.name.upper()
        if p.accepted:
            return None
        if now - p.sent_at >= self.cfg.command_retry_s:
            if p.attempts >= self.cfg.command_max_attempts:
                return 'COMMAND_ACK_TIMEOUT_' + command.name.upper()
            p.attempts += 1
            p.sent_at = now
            out.commands.append(command)
        return None

    def stable(self, condition: bool, now: float) -> bool:
        if not condition:
            self.stable_since = None
            return False
        if self.stable_since is None:
            self.stable_since = now
        return now - self.stable_since >= self.cfg.stable_time_s

    def fail(self, reason: str, now: float, t: Telemetry):
        if self.state in (_ControlState.ABORT_TO_MC, _ControlState.FAILED):
            return
        self.failure = reason
        self.hold = t.position.copy() if t.position is not None else None
        self.transition_z = float(t.position[2]) if t.position is not None else None
        if t.velocity is not None and np.linalg.norm(t.velocity[:2]) > 1:
            self.direction = t.velocity[:2] / np.linalg.norm(t.velocity[:2])
        elif math.isfinite(t.yaw):
            self.direction = np.array([math.cos(t.yaw), math.sin(t.yaw)])
        self.enter(_ControlState.ABORT_TO_MC, now, t)

    def prepare_route(self, t: Telemetry, now: float):
        try:
            waypoints = self.cfg.named_waypoints_ned(self.origin)
            points = np.array([waypoints[name] for name in ('WP2', 'WP3', 'WP4', 'WP5')])
            if self.returning:
                points = points[::-1].copy()
            route = self.route_cache[self.returning].copy() + self.origin
            if route.ndim != 2 or route.shape[1] != 3 or len(route) < 2 or not np.all(np.isfinite(route)):
                raise ValueError('invalid route')
            direction = route[1, :2] - route[0, :2]
            norm = np.linalg.norm(direction)
            if norm < 1e-3 or np.linalg.norm(route[0] - points[0]) > 3 or np.linalg.norm(route[-1] - points[-1]) > 3:
                raise ValueError('invalid route endpoints/tangent')
            self.direction = direction / norm
            self.entry = route[0].copy()
            self.stage = self.entry.copy()
            self.stage[:2] -= self.direction * self.cfg.transition_corridor_length_m
            self.route = np.vstack((make_straight_path(self.stage, self.entry, 2.0)[:-1], route))
            if any(np.linalg.norm(p[:2] - self.origin[:2]) > self.cfg.geofence_radius_m for p in self.route):
                raise ValueError('route exceeds geofence')
            self.follower = AdaptiveLookaheadFollower(self.route, base_lookahead=self.cfg.fw_lookahead_m,
                                                     min_lookahead=self.cfg.fw_lookahead_m,
                                                     max_lookahead=2 * self.cfg.fw_lookahead_m,
                                                     finish_radius=self.cfg.fw_finish_radius_m,
                                                     finish_altitude_radius=self.cfg.arrival_z_m)
        except (ValueError, ArithmeticError, IndexError, KeyError) as exc:
            self.fail('PATH_INVALID: ' + str(exc), now, t)

    def mc_position(self, goal: np.ndarray, dt: float, t: Telemetry) -> np.ndarray:
        if self.mc_target is None:
            self.mc_target = t.position.copy()
        delta = goal - self.mc_target
        norm = float(np.linalg.norm(delta[:2]))
        max_xy = self.cfg.mc_command_speed_xy_mps * dt
        if norm > max_xy:
            delta[:2] *= max_xy / norm
        delta[2] = np.clip(delta[2], -self.cfg.mc_command_speed_z_mps * dt,
                           self.cfg.mc_command_speed_z_mps * dt)
        self.mc_target += delta
        return self.mc_target.copy()

    def arrived(self, goal: np.ndarray, t: Telemetry) -> bool:
        return (np.linalg.norm(t.position[:2] - goal[:2]) < self.cfg.arrival_xy_m
                and abs(t.position[2] - goal[2]) < self.cfg.arrival_z_m
                and np.linalg.norm(t.velocity) < self.cfg.arrival_speed_mps)

    def forward_target(self, t: Telemetry) -> np.ndarray:
        target = t.position.copy()
        target[:2] += self.direction * max(self.cfg.fw_lookahead_m, np.linalg.norm(t.velocity[:2]) * 3.0)
        target[2] = self.transition_z
        return target

    def airspeed_ok(self, t: Telemetry, now: float) -> bool:
        return (not self.cfg.require_airspeed or
                (t.valid_airspeed(now, self.cfg.sensor_timeout_s)
                 and self.cfg.min_airspeed_mps <= t.airspeed <= self.cfg.max_airspeed_mps))

    def accept_takeoff_heading_alignment(self, t: Telemetry) -> bool:
        """Accept one bounded heading correction during the SITL initial climb."""
        previous = self.reset_counters
        current = t.reset_counters
        if (not self.cfg.allow_takeoff_heading_alignment
                or self.takeoff_heading_alignment_seen
                or self.state != _ControlState.TAKEOFF_MC or not t.mc()
                or previous is None or current is None or self.origin is None
                or t.position is None or t.heading_good_for_control is not False):
            return False
        if (current[:2] != previous[:2]
                or current[2] != (previous[2] + 1) % 256
                or not 0.0 < self.origin[2] - t.position[2] <= 3.0
                or not 0.0 < abs(t.heading_reset_delta) <= math.radians(30.0)):
            return False
        self.reset_counters = current
        self.takeoff_heading_alignment_seen = True
        self.stable_since = None
        return True

    def preparation_target(self, now, dt, telemetry):
        return self.mc_position(self.stage, dt, telemetry)

    def preparation_ready(self, aligned, now, telemetry):
        valid_airspeed = (not self.cfg.require_airspeed or
                          telemetry.valid_airspeed(now, self.cfg.sensor_timeout_s))
        return self.stable(aligned and valid_airspeed, now)

    def front_transition_target(self, now, telemetry):
        # DTC approval is still pending while PX4 reports stable MC. A jump
        # to the FW entry point here drives the MC position controller hard.
        return self.stage.copy() if telemetry.mc() else self.entry.copy()

    def fw_route_finished(self, finished, now, telemetry):
        return finished

    def tick(self, now: float, t: Telemetry) -> Decision:
        out = Decision()
        dt = 0.05 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        if self.state == _ControlState.INACTIVE:
            return out
        if dt <= 0 or dt > self.cfg.telemetry_gap_s:
            if self.state not in (_ControlState.WAIT_READY, _ControlState.FAILED):
                self.fail('CONTROL_TIMING_GAP', now, t)
            dt = 0.05
        dt = min(dt, 0.1)
        if self.state == _ControlState.FAILED:
            return Decision(status='GENERATOR_FAILED', abort=True, reason=self.failure)
        if now - self.mission_at > self.cfg.mission_timeout_s:
            self.fail('MISSION_HEARTBEAT_TIMEOUT', now, t)
        if self.state == _ControlState.WAIT_READY:
            return self.wait_ready(now, t, dt, out)
        if not t.fresh(now, self.cfg.sensor_timeout_s, self.cfg.status_timeout_s):
            self.stable_since = None
            self.offboard_stream_since = None
            self.fail('TELEMETRY_INVALID_OR_STALE', now, t)
        elif t.failsafe or not t.offboard or not t.armed:
            self.fail('PX4_FAILSAFE_OR_CONTROL_LOST', now, t)
        elif (self.reset_counters is not None and t.reset_counters != self.reset_counters
              and not self.accept_takeoff_heading_alignment(t)):
            self.fail('ESTIMATOR_LOCAL_FRAME_RESET', now, t)
        elif self.origin is not None:
            height = self.origin[2] - t.position[2]
            if (height > self.cfg.max_altitude_m or height < -1
                    or np.linalg.norm(t.position[:2] - self.origin[:2]) > self.cfg.geofence_radius_m):
                self.fail('FLIGHT_ENVELOPE_EXCEEDED', now, t)
            elif abs(math.degrees(t.roll)) > self.cfg.max_roll_deg or abs(math.degrees(t.pitch)) > self.cfg.max_pitch_deg:
                self.fail('ATTITUDE_LIMIT_EXCEEDED', now, t)
        if self.state == _ControlState.ABORT_TO_MC:
            return self.recover(now, t, out)
        out.status = 'GENERATOR_RETURN_ACTIVE' if self.returning else 'GENERATOR_OUTBOUND_ACTIVE'
        timeout = self.cfg.path_timeout_s if self.state in (_ControlState.FOLLOW_FW, _ControlState.MC_APPROACH) else self.cfg.preparation_timeout_s
        if self.state not in (_ControlState.DONE, _ControlState.TRANSITION_FW, _ControlState.TRANSITION_MC) and now - self.started_at > timeout:
            self.fail('STATE_TIMEOUT_' + self.state.name, now, t)
            return self.recover(now, t, out)
        if self.state == _ControlState.TAKEOFF_MC:
            if not t.mc():
                self.fail('TAKEOFF_REQUIRES_MC', now, t)
            else:
                goal = self.waypoint('WP1')
                out.position = self.mc_position(goal, dt, t)
                heading_ready = (not self.cfg.allow_takeoff_heading_alignment
                                 or t.heading_good_for_control is True)
                out.yaw = t.yaw if heading_ready else math.nan
                if self.stable(heading_ready and self.arrived(goal, t), now):
                    self.enter(_ControlState.PREPARE_FW, now, t)
                    self.prepare_route(t, now)
        elif self.state == _ControlState.PREPARE_FW:
            if not t.mc():
                self.fail('PREPARATION_REQUIRES_MC', now, t)
            else:
                out.position = self.preparation_target(now, dt, t)
                out.yaw = math.atan2(self.direction[1], self.direction[0])
                ready = self.arrived(self.stage, t) and abs(wrap_pi(t.yaw - out.yaw)) < math.radians(self.cfg.preparation_yaw_tolerance_deg)
                if self.preparation_ready(ready, now, t):
                    self.transition_z = float(self.stage[2])
                    self.enter(_ControlState.TRANSITION_FW, now, t)
        elif self.state == _ControlState.TRANSITION_FW:
            out.position = self.front_transition_target(now, t)
            out.yaw = math.atan2(self.direction[1], self.direction[0])
            along = float(np.dot(t.position[:2] - self.stage[:2], self.direction))
            cross = float(np.linalg.norm(t.position[:2] - self.stage[:2] - along * self.direction))
            speed_good = self.airspeed_ok(t, now)
            if t.fw() and not speed_good:
                if self.airspeed_bad_since is None:
                    self.airspeed_bad_since = now
            else:
                self.airspeed_bad_since = None
            # The deadline applies to reaching valid FW. A confirmation that
            # started before it can finish its existing continuous dwell.
            confirmed = self.stable(t.fw() and speed_good, now)
            deadline = self.started_at + self.cfg.front_transition_timeout_s
            if now > deadline and (self.stable_since is None or self.stable_since > deadline):
                self.fail('FRONT_TRANSITION_TIMEOUT', now, t)
            elif self.airspeed_bad_since is not None and now - self.airspeed_bad_since >= self.cfg.airspeed_fault_delay_s:
                self.fail('FW_COMPLETED_WITH_UNSAFE_AIRSPEED', now, t)
            elif along > self.cfg.transition_corridor_length_m - self.cfg.fw_lookahead_m:
                self.fail('TRANSITION_CORRIDOR_EXHAUSTED', now, t)
            elif cross > self.cfg.transition_cross_track_m or abs(t.position[2] - self.transition_z) > self.cfg.transition_max_altitude_error_m:
                self.fail('TRANSITION_CORRIDOR_DEVIATION', now, t)
            elif confirmed:
                self.follower.progress_s = max(0.0, along)
                self.enter(_ControlState.FOLLOW_FW, now, t)
            elif not t.fw() and not t.in_transition:
                error = self.request(Command('transition', 4.0), now, out)
                if error:
                    self.fail(error, now, t)
        elif self.state == _ControlState.FOLLOW_FW:
            if not t.fw():
                self.fail('UNEXPECTED_FLIGHT_MODE', now, t)
            else:
                speed_good = self.airspeed_ok(t, now)
                self.airspeed_bad_since = None if speed_good else (now if self.airspeed_bad_since is None else self.airspeed_bad_since)
                if self.airspeed_bad_since is not None and now - self.airspeed_bad_since >= self.cfg.airspeed_fault_delay_s:
                    self.fail('AIRSPEED_OUTSIDE_VALID_ENVELOPE', now, t)
                else:
                    result = self.follower.update(t.position, t.velocity, dt)
                    if result.cross_track_error > self.cfg.max_cross_track_m:
                        self.fail('PATH_CROSS_TRACK_EXCEEDED', now, t)
                    else:
                        out.position = result.target
                        out.yaw = math.nan  # PX4 owns fixed-wing yaw/coordinated turns.
                        if self.fw_route_finished(result.finished, now, t):
                            self.direction = t.velocity[:2] / np.linalg.norm(t.velocity[:2]) if np.linalg.norm(t.velocity[:2]) > 1 else self.direction
                            self.transition_z = float(t.position[2])
                            self.enter(_ControlState.TRANSITION_MC, now, t)
        elif self.state == _ControlState.TRANSITION_MC:
            out.position = self.forward_target(t)
            if t.mc():
                if self.mc_brake_target is None:
                    self.mc_brake_target = t.position.copy()
                    self.mc_brake_target[2] = self.transition_z
                out.position = self.mc_brake_target.copy()
            if now - self.started_at > self.cfg.back_transition_timeout_s:
                self.fail('BACK_TRANSITION_TIMEOUT', now, t)
            elif self.stable(t.mc() and np.linalg.norm(t.velocity[:2]) <= self.cfg.max_mc_entry_speed_mps
                             and abs(t.velocity[2]) <= self.cfg.arrival_speed_mps, now):
                self.enter(_ControlState.MC_APPROACH, now, t)
            elif not t.mc() and not (t.in_transition and not t.transition_to_fw):
                error = self.request(Command('transition', 3.0), now, out)
                if error:
                    self.fail(error, now, t)
        elif self.state == _ControlState.MC_APPROACH:
            if not t.mc():
                self.fail('APPROACH_REQUIRES_MC', now, t)
            else:
                goal = self.waypoint('WP1' if self.returning else 'REP')
                goal[2] = self.origin[2] - self.cfg.approach_altitude_m
                out.position = self.mc_position(goal, dt, t)
                out.yaw = t.yaw
                if self.stable(self.arrived(goal, t), now):
                    self.hold = goal.copy()
                    self.enter(_ControlState.DONE, now, t)
        elif self.state == _ControlState.DONE:
            if not t.mc():
                self.fail('HANDOFF_REQUIRES_MC', now, t)
            else:
                out.position = self.hold.copy()
                out.yaw = t.yaw
                out.status = 'ARRIVED_WP1' if self.returning else 'GENERATOR_OUTBOUND_DONE'
        if self.state == _ControlState.ABORT_TO_MC:
            out.commands.clear()
            return self.recover(now, t, out)
        return out

    def wait_ready(self, now: float, t: Telemetry, dt: float, out: Decision) -> Decision:
        errors = self.cfg.errors()
        if self.route_error:
            errors.append('PATH_INVALID: ' + self.route_error)
        if errors:
            return Decision(status='GENERATOR_BLOCKED', reason=', '.join(errors))
        if not t.fresh(now, self.cfg.sensor_timeout_s, self.cfg.status_timeout_s):
            self.stable_since = None
            self.offboard_stream_since = None
            if now - self.started_at > self.cfg.startup_timeout_s:
                self.fail('STARTUP_TELEMETRY_TIMEOUT', now, t)
                return self.recover(now, t, out)
            return Decision(status='GENERATOR_WAIT_TELEMETRY')
        if not t.mc() or t.failsafe:
            self.fail('START_REQUIRES_HEALTHY_MC', now, t)
            return self.recover(now, t, out)
        if self.origin is None:
            self.origin = t.position.copy()
            self.reset_counters = t.reset_counters
            self.hold = t.position.copy()
        elif t.reset_counters != self.reset_counters:
            self.fail('ESTIMATOR_LOCAL_FRAME_RESET', now, t)
            return self.recover(now, t, out)
        out.position = self.hold.copy()
        out.yaw = t.yaw
        out.status = 'GENERATOR_WAIT_OFFBOARD_AND_ARM'
        if now - self.started_at > self.cfg.startup_timeout_s:
            self.fail('OFFBOARD_ARM_TIMEOUT', now, t)
            return self.recover(now, t, out)
        if self.offboard_stream_since is None:
            self.offboard_stream_since = now
        if now - self.offboard_stream_since < 1.5:
            return out  # Mux must stream setpoints before requesting OFFBOARD.
        if self.cfg.manual_arm and not t.preflight_dtc_ready:
            self.stable(False, now)
            out.status = 'GENERATOR_WAIT_DTC_FIRMWARE_MODEL_HEALTH'
            return out
        if not t.offboard:
            self.stable(False, now)
            error = self.request(Command('offboard', 1.0, 6.0), now, out)
        elif not t.armed:
            self.stable(False, now)
            if self.cfg.manual_arm:
                out.status = 'GENERATOR_WAIT_MANUAL_ARM'
                return out
            error = self.request(Command('arm', 1.0), now, out)
        else:
            error = None
            if self.stable(True, now):
                self.enter(_ControlState.TAKEOFF_MC, now, t)
        if error:
            self.fail(error, now, t)
            return self.recover(now, t, out)
        return out

    def recover(self, now: float, t: Telemetry, out: Decision) -> Decision:
        out.position = None
        out.yaw = math.nan
        out.status = 'GENERATOR_RECOVERING_TO_MC'
        out.reason = self.failure
        if not t.fresh(now, self.cfg.sensor_timeout_s, self.cfg.status_timeout_s) or t.failsafe or not t.offboard or not t.armed:
            self.enter(_ControlState.FAILED, now, t)
            out.abort = True
            out.status = 'GENERATOR_FAILED'
            return out  # No fabricated setpoint; yield to the PX4 failsafe.
        if t.mc():
            if now - self.started_at > self.cfg.back_transition_timeout_s:
                self.failure += '; MC_BRAKE_TIMEOUT'
                self.enter(_ControlState.FAILED, now, t)
                out.abort = True
                out.status = 'GENERATOR_FAILED'
                out.reason = self.failure
                return out
            if self.mc_brake_target is None:
                self.mc_brake_target = t.position.copy()
            self.hold = self.mc_brake_target.copy()
            out.position = self.hold.copy()
            out.yaw = t.yaw
            if self.stable(np.linalg.norm(t.velocity) <= self.cfg.max_mc_entry_speed_mps, now):
                self.enter(_ControlState.FAILED, now, t)
                out.abort = True
                out.status = 'GENERATOR_FAILED'
            return out
        if now - self.started_at > self.cfg.back_transition_timeout_s:
            self.enter(_ControlState.FAILED, now, t)
            out.abort = True
            out.status = 'GENERATOR_FAILED'
            return out
        out.position = self.forward_target(t)
        if not (t.in_transition and not t.transition_to_fw):
            error = self.request(Command('transition', 3.0), now, out)
            if error:
                out.position = None
                out.abort = True
                out.status = 'GENERATOR_FAILED'
                self.failure += '; ' + error
                self.enter(_ControlState.FAILED, now, t)
        return out



class MissionState(Enum):
    # Original mission state names are retained for logs and external inspection.
    WAIT_OFFBOARD = auto()
    TAKEOFF_MC_AT_WP1 = auto()
    TRANSITION_TO_FW_TO_WP2 = auto()
    FOLLOW_FW_GENERATED_PATH = auto()
    TRANSITION_TO_MC_WP5_TO_REP = auto()
    FOLLOW_MC_PATH_TO_REP = auto()
    TRANSITION_TO_FW_REP_TO_WP5_RETURN = auto()
    FOLLOW_FW_GENERATED_PATH_RETURN = auto()
    TRANSITION_TO_MC_WP2_TO_WP1_RETURN = auto()
    FOLLOW_MC_PATH_TO_WP1 = auto()
    MISSION_DONE = auto()
    INACTIVE = auto()
    PREPARE_FW = auto()
    PREPARE_FW_RETURN = auto()
    ABORT_TO_MC = auto()
    FAILED = auto()






class VTOLMissionManager(Node):
    def __init__(self, controller_factory=MissionController,
                 config_factory=MissionConfig, node_name='generator_tracking'):
        super().__init__(node_name)
        defaults = config_factory()
        values = {}
        for definition in fields(defaults):
            name = definition.name
            default = getattr(defaults, name)
            if isinstance(default, tuple):
                array = np.asarray(default, dtype=float)
                self.declare_parameter(name, array.reshape(-1).tolist())
                values[name] = tuple(np.asarray(self.get_parameter(name).value, dtype=float).reshape(array.shape).tolist())
            else:
                self.declare_parameter(name, default)
                values[name] = self.get_parameter(name).value
        self.config = config_factory(**values)
        self.telemetry = Telemetry()
        self.controller = controller_factory(self.config)
        self.declare_parameter('require_dtc_safety', True)
        self.require_dtc_safety = bool(self.get_parameter('require_dtc_safety').value)
        self.safety_ready = False
        self.safety_ready_at = 0.0
        self.safety_active = False
        self.safety_transition_ready_id = ''
        self.last_safety_transition_at = 0.0
        self.transition_plan_id = ''
        self.transition_plan_state = None
        self.transition_plan_start = None
        self.declare_parameter('back_transition_corridor_length_m', 0.0)
        self.back_transition_corridor_length_m = float(self.get_parameter('back_transition_corridor_length_m').value)
        if not math.isfinite(self.back_transition_corridor_length_m) or self.back_transition_corridor_length_m < 0:
            raise ValueError('back_transition_corridor_length_m must be finite and nonnegative')
        self._last_status = ''
        self._last_debug_at = -math.inf
        self._last_abort_at = -math.inf
        self._last_control_wall = None
        self._last_px4_sample = {}
        self._last_ack_key = None
        self._origin_reference_stamp = None
        self._frame_reset_detected = False
        qos_in = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE,
                            history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_out = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/generator_tracking/trajectory_setpoint', qos_out)
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_out)
        self.status_pub = self.create_publisher(String, '/generator_tracking/status', 10)
        self.transition_plan_pub = self.create_publisher(String, '/generator_tracking/transition_plan', 10)
        self.safety_ready_sub = self.create_subscription(
            String, '/safety/ready', self.safety_ready_callback, 10)
        self.safety_status_sub = self.create_subscription(
            String, '/safety_monitor/status', self.safety_status_callback, 10)
        self.safety_transition_sub = self.create_subscription(
            String, '/safety/transition_status', self.safety_transition_callback, 10)
        self.debug_pub = self.create_publisher(String, '/generator_tracking/debug', 10)
        self.abort_pub = self.create_publisher(String, '/mission/abort', 10)
        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.local_position_callback, qos_in)
        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self.vehicle_status_callback, qos_in)
        self.attitude_sub = self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude', self.attitude_callback, qos_in)
        self.airspeed_sub = self.create_subscription(
            AirspeedValidated, '/fmu/out/airspeed_validated', self.airspeed_callback, qos_in)
        self.ack_sub = self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.command_ack_callback, qos_in)
        self.mission_state_sub = self.create_subscription(
            String, '/mission/state', self.mission_state_callback, 10)
        self.qos_pub = qos_out
        self.qos_sub = qos_in
        self._waypoint_reference = None
        self._waypoints_loaded = False
        self.load_waypoints_and_paths()
        # Scheduling/watchdog use steady time; mission dynamics use control_time_s().
        self._control_timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.timer_callback, clock=self._control_timer_clock)
        errors = self.config.errors()
        if errors:
            self.get_logger().warn('Flight is blocked before ARM: ' + ', '.join(errors))
        self.get_logger().info('Generator supervision ready. PX4 owns motor/transition control; mux owns Offboard heartbeat.')

    @property
    def state(self):
        returning = self.controller.returning
        mapping = {
            _ControlState.INACTIVE: MissionState.INACTIVE,
            _ControlState.WAIT_READY: MissionState.WAIT_OFFBOARD,
            _ControlState.TAKEOFF_MC: MissionState.TAKEOFF_MC_AT_WP1,
            _ControlState.PREPARE_FW: MissionState.PREPARE_FW_RETURN if returning else MissionState.PREPARE_FW,
            _ControlState.TRANSITION_FW: MissionState.TRANSITION_TO_FW_REP_TO_WP5_RETURN if returning else MissionState.TRANSITION_TO_FW_TO_WP2,
            _ControlState.FOLLOW_FW: MissionState.FOLLOW_FW_GENERATED_PATH_RETURN if returning else MissionState.FOLLOW_FW_GENERATED_PATH,
            _ControlState.TRANSITION_MC: MissionState.TRANSITION_TO_MC_WP2_TO_WP1_RETURN if returning else MissionState.TRANSITION_TO_MC_WP5_TO_REP,
            _ControlState.MC_APPROACH: MissionState.FOLLOW_MC_PATH_TO_WP1 if returning else MissionState.FOLLOW_MC_PATH_TO_REP,
            _ControlState.DONE: MissionState.MISSION_DONE,
            _ControlState.ABORT_TO_MC: MissionState.ABORT_TO_MC,
            _ControlState.FAILED: MissionState.FAILED,
        }
        return mapping[self.controller.state]

    # Original waypoint names remain available for inspecting the active mission.
    # Coordinates are resolved from YAML using the captured START pose.
    @property
    def wp1(self):
        return self.controller.waypoint('WP1')

    @property
    def wp2(self):
        return self.controller.waypoint('WP2')

    @property
    def wp3(self):
        return self.controller.waypoint('WP3')

    @property
    def wp4(self):
        return self.controller.waypoint('WP4')

    @property
    def wp5(self):
        return self.controller.waypoint('WP5')

    @property
    def rep(self):
        return self.controller.waypoint('REP')

    def new_sample(self, key, msg) -> bool:
        stamp = int(getattr(msg, 'timestamp', 0))
        if stamp <= 0:
            return False
        previous = self._last_px4_sample.get(key, 0)
        if stamp <= previous:
            # A reboot/out-of-order stream must not refresh a stale watchdog.
            if previous - stamp > 1_000_000:
                self._frame_reset_detected = True
            return False
        self._last_px4_sample[key] = stamp
        return True

    def local_position_callback(self, msg):
        if not self.new_sample('local', msg):
            return
        t = self.telemetry
        t.local_at = self.control_time_s()
        t.position = np.array([msg.x, msg.y, msg.z], dtype=float)
        t.velocity = np.array([msg.vx, msg.vy, msg.vz], dtype=float)
        t.local_valid = (bool(msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid)
                         and np.all(np.isfinite(t.position)) and np.all(np.isfinite(t.velocity)))
        counters = (int(msg.xy_reset_counter), int(msg.z_reset_counter), int(msg.heading_reset_counter))
        reference = int(getattr(msg, 'ref_timestamp', 0))
        if self.controller.origin is not None and self._origin_reference_stamp is not None and reference != self._origin_reference_stamp:
            self._frame_reset_detected = True
        self._origin_reference_stamp = reference
        t.reset_counters = counters
        t.heading_good_for_control = getattr(msg, 'heading_good_for_control', None)
        t.heading_reset_delta = float(getattr(msg, 'delta_heading', math.nan))

    def vehicle_status_callback(self, msg):
        if not self.new_sample('status', msg):
            return
        t = self.telemetry
        t.status_at = self.control_time_s()
        self._nav_state = msg.nav_state
        self._arming_state = msg.arming_state
        t.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        t.offboard = msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        t.failsafe = bool(msg.failsafe)
        t.vehicle_type = ('FW' if msg.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING else
                          'MC' if msg.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING else 'UNKNOWN')
        t.in_transition = bool(msg.in_transition_mode)
        t.transition_to_fw = bool(msg.in_transition_to_fw)

    def attitude_callback(self, msg):
        if not self.new_sample('attitude', msg):
            return
        q = np.asarray(msg.q, dtype=float)
        t = self.telemetry
        if q.shape != (4,) or not np.all(np.isfinite(q)) or not 0.9 <= np.linalg.norm(q) <= 1.1:
            t.roll = t.pitch = t.yaw = math.nan
            return
        w, x, y, z = q / np.linalg.norm(q)
        t.roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        t.pitch = math.asin(float(np.clip(2 * (w * y - z * x), -1, 1)))
        t.yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        t.attitude_at = self.control_time_s()

    def airspeed_callback(self, msg):
        if not self.new_sample('airspeed', msg):
            return
        t = self.telemetry
        t.airspeed_at = self.control_time_s()
        speed = float(msg.calibrated_airspeed_m_s)
        # The Gazebo pitot can report signed zero-speed noise in MC hover.
        # Match the safety monitor's SITL-only handling before transition.
        if (bool(self.get_parameter('use_sim_time').value) and t.mc()
                and t.velocity is not None and math.isfinite(speed) and speed < 0.0
                and math.hypot(*t.velocity[:2]) <= 5.0):
            speed = 0.0
        t.airspeed = speed
        t.airspeed_valid = bool(msg.airspeed_sensor_measurement_valid and msg.selected_airspeed_index > 0)

    def command_ack_callback(self, msg):
        key = (int(msg.timestamp), int(msg.command), int(msg.result))
        if key == self._last_ack_key:
            return
        self._last_ack_key = key
        commands = {VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION: 'transition',
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE: 'offboard',
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM: 'arm'}
        name = commands.get(msg.command)
        if name is not None:
            self.controller.ack(name, int(msg.result), self.control_time_s())

    def mission_state_callback(self, msg):
        now = self.control_time_s()
        self.controller.set_mission(msg.data.strip(), now, self.telemetry)

    def control_time_s(self):
        """One domain for controller dt, telemetry ages, ACKs and mission deadlines."""
        if self.get_parameter('use_sim_time').value:
            return self.get_clock().now().nanoseconds / 1e9
        return time.monotonic()

    def now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def publish_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = msg.source_system = 1
        msg.target_component = msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def publish_position_setpoint(self, target, yaw=math.nan):
        if not np.all(np.isfinite(target)):
            return
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = np.asarray(target, dtype=float).tolist()
        msg.velocity = [math.nan] * 3
        msg.acceleration = [math.nan] * 3
        msg.yaw = float(yaw)
        msg.yawspeed = math.nan
        self.trajectory_setpoint_pub.publish(msg)

    def safety_status_callback(self, msg):
        code = msg.data.split('|', 1)[0].strip()
        if code.startswith('EMERGENCY_'):
            # Preserve latch on COMPLETE: old mission may not resume after disarm.
            self.safety_active = True

    def safety_transition_callback(self, msg):
        fields = msg.data.split('|', 1)
        self.safety_transition_ready_id = fields[1] if len(fields) == 2 and fields[0] == 'READY' else ''
        self.last_safety_transition_at = self.control_time_s()

    def publish_transition_plan(self, *, back_complete=False):
        c = self.controller
        state = c.state
        active = (state == _ControlState.TRANSITION_FW or
                  (state == _ControlState.TRANSITION_MC and not back_complete))
        msg = String()
        if not active or self.telemetry.position is None:
            msg.data = json.dumps({'active': False})
            self.transition_plan_state = None
            self.transition_plan_id = ''
        else:
            if state != self.transition_plan_state:
                self.transition_plan_state = state
                self.transition_plan_id = f'{state.name}:{c.started_at:.9f}'
                self.transition_plan_start = self.telemetry.position.copy()
                self.safety_transition_ready_id = ''
            if state == _ControlState.TRANSITION_FW:
                start = c.stage.copy()
                end = c.entry.copy()
                end[:2] -= c.direction*self.config.fw_lookahead_m
                target_speed = self.config.min_airspeed_mps
                kind = 'FRONT'
            else:
                start = self.transition_plan_start.copy()
                end = start.copy()
                end[:2] += c.direction*self.back_transition_corridor_length_m
                target_speed = self.config.max_mc_entry_speed_mps
                kind = 'BACK'
            msg.data = json.dumps(dict(active=True, id=self.transition_plan_id, kind=kind,
                        start=start.tolist(), end=end.tolist(), target_speed_mps=target_speed,
                        cross_track_m=self.config.transition_cross_track_m))
        self.transition_plan_pub.publish(msg)

    def safety_ready_callback(self, msg):
        self.safety_ready = msg.data == 'READY'
        self.safety_ready_at = self.control_time_s()

    def _control_step(self):
        now = self.control_time_s()
        if self.safety_active:
            self.publish_status('GENERATOR_SAFETY_HANDOFF')
            return
        wall_now = time.monotonic()
        wall_gap = None if self._last_control_wall is None else wall_now - self._last_control_wall
        self._last_control_wall = wall_now
        use_sim_time = self.get_parameter('use_sim_time').value
        # In SITL the wall clock can lapse while Gazebo advances only one
        # control step. The controller below still checks simulated dt and
        # each telemetry deadline. Hardware retains the wall watchdog.
        if (not use_sim_time and wall_gap is not None and wall_gap > self.config.telemetry_gap_s
                and self.controller.state not in (_ControlState.INACTIVE, _ControlState.WAIT_READY,
                                                  _ControlState.FAILED)):
            self.controller.fail('CONTROL_TIMING_GAP', now, self.telemetry)
        if use_sim_time and self.controller.state != _ControlState.FAILED:
            # A paused or slow simulator can repeat timestamps across callbacks.
            if ((now <= 0 and self.controller.last_tick is None)
                    or now == self.controller.last_tick):
                return
        if self._frame_reset_detected and self.state != MissionState.INACTIVE and self.controller.origin is not None:
            self.controller.fail('PX4_REBOOT_OR_REFERENCE_RESET', now, self.telemetry)
        self.telemetry.preflight_dtc_ready = (
            self.safety_ready and not self.safety_active
            and 0. <= now - self.safety_ready_at <= self.config.sensor_timeout_s
        )
        decision = self.controller.tick(now, self.telemetry)
        self.load_waypoints_and_paths()
        self.publish_transition_plan()
        for command in decision.commands:
            if command.name == 'transition' and self.controller.state in (_ControlState.TRANSITION_FW, _ControlState.TRANSITION_MC):
                if (self.safety_transition_ready_id != self.transition_plan_id or
                        not 0. <= now-self.last_safety_transition_at <= self.config.sensor_timeout_s):
                    # Do not consume the command's bounded retry budget while waiting
                    # for the safety assessment; no VehicleCommand was actually sent.
                    if self.controller.pending is not None:
                        self.controller.pending.attempts = max(0, self.controller.pending.attempts-1)
                        self.controller.pending.sent_at = -math.inf
                    continue
            if command.name in ('arm', 'offboard') and self.require_dtc_safety and (
                    not self.safety_ready or not 0. <= now-self.safety_ready_at <= self.config.sensor_timeout_s):
                self.publish_status('GENERATOR_WAIT_DTC_FIRMWARE_MODEL_HEALTH')
                if self.controller.pending is not None:
                    self.controller.pending.attempts = max(0, self.controller.pending.attempts-1)
                    self.controller.pending.sent_at = -math.inf
                continue
            if command.name == 'arm':
                self.arm()
            elif command.name == 'offboard':
                self.set_offboard_mode()
            elif command.param1 == 4.0:
                self.transition_to_fw()
            else:
                self.transition_to_mc()
        if decision.position is not None:
            self.publish_position_setpoint(decision.position, decision.yaw)
        if decision.status:
            self.publish_status(decision.status)
            if decision.status != self._last_status:
                self.get_logger().info(decision.status + (': ' + decision.reason if decision.reason else ''))
                if decision.reason == 'TELEMETRY_INVALID_OR_STALE':
                    t = self.telemetry
                    self.get_logger().warn(
                        f'Telemetry at failure: local_valid={t.local_valid}, '
                        f'attitude_valid={all(math.isfinite(a) for a in (t.yaw, t.roll, t.pitch))}, '
                        f'local_age={now - t.local_at:.3f}s, attitude_age={now - t.attitude_at:.3f}s, '
                        f'status_age={now - t.status_at:.3f}s, '
                        f'sensor_limit={self.config.sensor_timeout_s:.3f}s, '
                        f'status_limit={self.config.status_timeout_s:.3f}s')
                self._last_status = decision.status
        if now - self._last_debug_at >= 0.5 and self.state != MissionState.INACTIVE:
            debug = String()
            debug.data = (f'state={self.state.name}, mission={self.controller.mission}, '
                          f'type={self.telemetry.vehicle_type}, transition={self.telemetry.in_transition}, '
                          f'cas={self.telemetry.airspeed:.2f}, reason={decision.reason}')
            self.debug_pub.publish(debug)
            self._last_debug_at = now
        if decision.abort and now - self._last_abort_at >= 0.5:
            msg = String()
            msg.data = 'FAILSAFE'
            self.abort_pub.publish(msg)
            self._last_abort_at = now


    def load_waypoints_and_paths(self):
        """Expose original path names; active FW followers remain safety-supervised."""
        origin = self.controller.origin
        reference = None if origin is None else tuple(origin)
        if not self._waypoints_loaded or reference != self._waypoint_reference:
            self._waypoint_reference = reference
            self._waypoints_loaded = True
            offset = np.zeros(3) if origin is None else origin
            outbound = self.controller.route_cache.get(False)
            returning = self.controller.route_cache.get(True)
            self.fw_generated_path = None if outbound is None else outbound.copy() + offset
            self.fw_return_path = None if returning is None else returning.copy() + offset
            self.fw_follower = self.fw_return_follower = None
            self.mc_path_to_rep = self.mc_path_to_wp1 = None
            self.mc_follower_to_rep = self.mc_follower_to_wp1 = None
            if not self.config.errors():
                points = self.config.named_waypoints_ned(offset)
                wp5_start = points['WP5'].copy()
                wp2_start = points['WP2'].copy()
                wp1_target = points['WP1'].copy()
                for p in (wp5_start, wp2_start, wp1_target):
                    p[2] = offset[2] - self.config.approach_altitude_m
                # Reference paths retain the old names. MC flight commands use
                # slew-limited positions after actual MC confirmation/braking.
                self.mc_path_to_rep = make_straight_path(wp5_start, points['REP'])
                self.mc_path_to_wp1 = make_straight_path(wp2_start, wp1_target)
                for path_name, follower_name in (('mc_path_to_rep', 'mc_follower_to_rep'),
                                                  ('mc_path_to_wp1', 'mc_follower_to_wp1')):
                    route = getattr(self, path_name)
                    if len(route) >= 2:
                        setattr(self, follower_name, AdaptiveLookaheadFollower(
                            route, base_lookahead=4.0, min_lookahead=2.0, max_lookahead=8.0,
                            speed_gain=0.4, turn_slowdown_gain=0.3, finish_radius=1.5,
                            finish_altitude_radius=self.config.arrival_z_m))
        if self.controller.follower is not None:
            if self.controller.returning:
                self.fw_return_follower = self.controller.follower
            else:
                self.fw_follower = self.controller.follower

    @property
    def current_pos(self):
        return self.telemetry.position

    @property
    def current_vel(self):
        return self.telemetry.velocity

    @property
    def current_yaw(self):
        return self.telemetry.yaw

    @property
    def nav_state(self):
        return getattr(self, '_nav_state', None)

    @property
    def arming_state(self):
        return getattr(self, '_arming_state', None)

    @property
    def mission_state(self):
        return self.controller.mission

    @property
    def state_start_time(self):
        return self.controller.started_at

    @property
    def transition_command_sent(self):
        p = self.controller.pending
        return p is not None and p.command.name == 'transition' and p.attempts > 0

    @property
    def offboard_counter(self):
        start = self.controller.offboard_stream_since
        return 0 if start is None else max(0, int((self.control_time_s() - start) * 20))

    @property
    def cruise_altitude(self):
        return self.config.cruise_altitude_m

    @property
    def rep_altitude(self):
        return self.config.approach_altitude_m

    @property
    def takeoff_accept_xy(self):
        return self.config.arrival_xy_m

    @property
    def takeoff_accept_z(self):
        return self.config.arrival_z_m

    @property
    def fw_transition_wait_time(self):
        return self.config.front_transition_timeout_s

    @property
    def mc_transition_wait_time(self):
        return self.config.back_transition_timeout_s

    def publish_offboard_mode_position(self):
        """Legacy name retained; setpoint_mux owns the PX4 heartbeat publisher."""
        return None

    def publish_status(self, text: str):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def arm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)

    def set_offboard_mode(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def transition_to_fw(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION, 4.0, 0.0)

    def transition_to_mc(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION, 3.0, 0.0)

    def change_state(self, new_state: MissionState):
        if new_state == self.state:
            return
        if self.config.errors():
            self.get_logger().warn('State change blocked by invalid/unconfirmed flight configuration.')
            return
        mapping = {
            MissionState.INACTIVE: _ControlState.INACTIVE,
            MissionState.WAIT_OFFBOARD: _ControlState.WAIT_READY,
            MissionState.TAKEOFF_MC_AT_WP1: _ControlState.TAKEOFF_MC,
            MissionState.PREPARE_FW: _ControlState.PREPARE_FW,
            MissionState.PREPARE_FW_RETURN: _ControlState.PREPARE_FW,
            MissionState.TRANSITION_TO_FW_TO_WP2: _ControlState.TRANSITION_FW,
            MissionState.TRANSITION_TO_FW_REP_TO_WP5_RETURN: _ControlState.TRANSITION_FW,
            MissionState.FOLLOW_FW_GENERATED_PATH: _ControlState.FOLLOW_FW,
            MissionState.FOLLOW_FW_GENERATED_PATH_RETURN: _ControlState.FOLLOW_FW,
            MissionState.TRANSITION_TO_MC_WP5_TO_REP: _ControlState.TRANSITION_MC,
            MissionState.TRANSITION_TO_MC_WP2_TO_WP1_RETURN: _ControlState.TRANSITION_MC,
            MissionState.FOLLOW_MC_PATH_TO_REP: _ControlState.MC_APPROACH,
            MissionState.FOLLOW_MC_PATH_TO_WP1: _ControlState.MC_APPROACH,
            MissionState.MISSION_DONE: _ControlState.DONE,
            MissionState.ABORT_TO_MC: _ControlState.ABORT_TO_MC,
            MissionState.FAILED: _ControlState.FAILED,
        }
        outbound_states = {MissionState.PREPARE_FW, MissionState.TRANSITION_TO_FW_TO_WP2,
                           MissionState.FOLLOW_FW_GENERATED_PATH, MissionState.TRANSITION_TO_MC_WP5_TO_REP,
                           MissionState.FOLLOW_MC_PATH_TO_REP}
        return_states = {MissionState.PREPARE_FW_RETURN, MissionState.TRANSITION_TO_FW_REP_TO_WP5_RETURN,
                         MissionState.FOLLOW_FW_GENERATED_PATH_RETURN, MissionState.TRANSITION_TO_MC_WP2_TO_WP1_RETURN,
                         MissionState.FOLLOW_MC_PATH_TO_WP1}
        if new_state in outbound_states | return_states:
            self.controller.returning = new_state in return_states
        now = self.control_time_s()
        self.controller.enter(mapping[new_state], now, self.telemetry)
        if mapping[new_state] == _ControlState.PREPARE_FW:
            self.controller.prepare_route(self.telemetry, now)
        self.load_waypoints_and_paths()

    def timer_callback(self):
        handlers = {
            MissionState.WAIT_OFFBOARD: self.handle_wait_offboard,
            MissionState.TAKEOFF_MC_AT_WP1: self.handle_takeoff_mc_at_wp1,
            MissionState.TRANSITION_TO_FW_TO_WP2: self.handle_transition_to_fw_to_wp2,
            MissionState.FOLLOW_FW_GENERATED_PATH: self.handle_follow_fw_generated_path,
            MissionState.TRANSITION_TO_MC_WP5_TO_REP: self.handle_transition_to_mc_wp5_to_rep,
            MissionState.FOLLOW_MC_PATH_TO_REP: self.handle_follow_mc_path_to_rep,
            MissionState.TRANSITION_TO_FW_REP_TO_WP5_RETURN: self.handle_transition_to_fw_rep_to_wp5_return,
            MissionState.FOLLOW_FW_GENERATED_PATH_RETURN: self.handle_follow_fw_generated_path_return,
            MissionState.TRANSITION_TO_MC_WP2_TO_WP1_RETURN: self.handle_transition_to_mc_wp2_to_wp1_return,
            MissionState.FOLLOW_MC_PATH_TO_WP1: self.handle_follow_mc_path_to_wp1,
            MissionState.MISSION_DONE: self.handle_mission_done,
        }
        handlers.get(self.state, self._control_step)()

    # Original handlers all execute the common checked state machine above.
    def handle_wait_offboard(self):
        self._control_step()

    def handle_takeoff_mc_at_wp1(self):
        self._control_step()

    def handle_transition_to_fw_to_wp2(self):
        self._control_step()

    def handle_follow_fw_generated_path(self):
        self._control_step()

    def handle_transition_to_mc_wp5_to_rep(self):
        self._control_step()

    def handle_follow_mc_path_to_rep(self):
        self._control_step()

    def handle_transition_to_fw_rep_to_wp5_return(self):
        self._control_step()

    def handle_follow_fw_generated_path_return(self):
        self._control_step()

    def handle_transition_to_mc_wp2_to_wp1_return(self):
        self._control_step()

    def handle_follow_mc_path_to_wp1(self):
        self._control_step()

    def handle_mission_done(self):
        self._control_step()


def main(args=None):
    rclpy.init(args=args)
    node = VTOLMissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
