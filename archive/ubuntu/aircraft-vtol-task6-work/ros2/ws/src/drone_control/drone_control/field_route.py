"""Build a field course and bound each straight transition corridor."""

import math

import numpy as np


# East is the long axis. The takeoff and landing origin sits at field center.
FIELD_MIN_NE = (-80.0, -100.0)
FIELD_MAX_NE = (80.0, 100.0)
CORRIDOR_EDGE_MARGIN_M = 0.5


def inside_field(points):
    """Check the planned or measured north/east coordinates."""
    points = np.asarray(points)
    return bool(np.all(points >= FIELD_MIN_NE) and np.all(points <= FIELD_MAX_NE))


def straight_distance_available(start, direction, cross_track_m):
    """Distance along a unit direction with the full corridor width inside the field."""
    half_width = cross_track_m * np.abs(direction[::-1]) + CORRIDOR_EDGE_MARGIN_M
    low = np.asarray(FIELD_MIN_NE) + half_width
    high = np.asarray(FIELD_MAX_NE) - half_width
    if np.any(start < low) or np.any(start > high):
        return 0.0
    limits = [
        ((high[i] if value > 0 else low[i]) - start[i]) / value
        for i, value in enumerate(direction) if abs(value) > 1e-6
    ]
    return min(limits, default=0.0)


def build_field_route(points, cfg):
    """Join the center diagonals and the segment through both waypoint gates."""
    if np.ptp(points[:, 2]) > 0.01:
        raise ValueError('task 6 requires level route anchors')
    reverse = points[1, 1] < points[2, 1]
    entry, wp1, wp2, exit_point = (points[::-1] if reverse else points)[:, :2]
    distance = np.linalg.norm(entry)
    if distance <= 0.01 or not np.all(entry > 0.0) or not wp1[1] > wp2[1]:
        raise ValueError('task 6 requires a northeast departure and westbound waypoint leg')

    inbound = entry / distance
    exit_distance = np.linalg.norm(exit_point)
    if exit_distance <= 0.01 or not (exit_point[0] > 0.0 > exit_point[1]):
        raise ValueError('task 6 requires a southeast return toward the origin')
    northwest = exit_point / exit_distance
    normal = np.array([inbound[1], -inbound[0]])
    if not np.allclose(wp1, wp2 * [1.0, -1.0], rtol=0.0, atol=0.01):
        raise ValueError('task 6 requires symmetric waypoint gates')

    # The first circle is tangent to the departure ray and to the westbound
    # line at WP1. Reflect it to connect WP2 to the return ray.
    radius = float(wp1 @ normal) / (1.0 + inbound[1])
    minimum = cfg.max_airspeed_mps**2 / (9.80665 * math.tan(math.radians(cfg.max_bank_deg)))
    if radius < minimum:
        raise ValueError(f'task 6 radius {radius:.1f} m is below {minimum:.1f} m')
    heading = math.atan2(inbound[1], inbound[0])

    def arc(gate, first, last):
        count = math.ceil(radius * abs(last - first))
        theta = np.linspace(first, last, count + 1)
        center = gate - np.array([radius, 0.0])
        return center + radius * np.column_stack((np.cos(theta), np.sin(theta)))

    # Extend the westbound leg beyond WP2 so that the final arc reaches the
    # return diagonal farther from the landing point. Both waypoint gates and
    # the two arc radii remain fixed.
    return_bearing = math.atan2(-northwest[1], northwest[0])
    center_n = wp2[0] - radius
    center_e = (radius + northwest[1] * center_n) / northwest[0]
    if center_e > wp2[1] + 0.01:
        raise ValueError('task 6 return arc must start at or after WP2')
    turn_start = np.array([wp2[0], min(center_e, wp2[1])])
    first_arc = arc(wp1, math.pi / 2 + heading, 0.0)
    last_arc = arc(turn_start, 0.0, -math.pi / 2 - return_bearing)
    if (first_arc[0] @ inbound <= distance + 0.01
            or not 0.0 < exit_point @ northwest < last_arc[-1] @ northwest - 0.01):
        raise ValueError('task 6 requires straight entry and return legs before each transition')

    straight_end = wp2.reshape(1, 2) if wp2[1] - turn_start[1] > 0.01 else np.empty((0, 2))
    path = np.vstack((entry, first_arc, straight_end, last_arc, exit_point))
    stage = entry - cfg.transition_corridor_length_m * inbound
    if np.linalg.norm(stage - cfg.takeoff_offset_ne) > 0.01:
        raise ValueError('task 6 forward transition must start at the takeoff site')
    if not inside_field(np.vstack((path, stage, cfg.takeoff_offset_ne, cfg.rescue_offset_ne))):
        raise ValueError('task 6 course or takeoff staging lies outside the field')
    if straight_distance_available(stage, inbound, cfg.transition_cross_track_m) <= 0.0:
        raise ValueError('task 6 staging leaves no room for a transition corridor')
    if reverse:
        path = path[::-1].copy()
    return np.column_stack((path, np.full(len(path), points[0, 2])))
