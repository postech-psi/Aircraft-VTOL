"""Generate a rounded, north-facing triangle through two N/E waypoint gates."""

import math

import numpy as np


class Triangle:
    """Fixed-radius turns that pass through both corner waypoints."""

    def __init__(self, waypoints_ne, radius_m):
        waypoints = np.asarray(waypoints_ne, dtype=float)
        if waypoints.shape != (2, 2) or not np.isfinite(waypoints).all():
            raise ValueError('the triangle needs two finite N/E waypoints')
        if not math.isfinite(radius_m) or radius_m <= 0:
            raise ValueError('turn radius must be positive')
        (north, east), (other_north, west) = waypoints
        if north <= 0 or abs(north - other_north) > 1e-3 or east <= radius_m or west >= -radius_m:
            raise ValueError(
                'WP1 and WP2 need the same north coordinate and room for turns on both sides'
            )

        self.radius = radius_m
        self.east_center = np.array([north, east - radius_m])
        self.west_center = np.array([north, west + radius_m])
        self.inbound, self.inbound_length = self._tangent(self.east_center, 1)
        self.return_ray, self.return_length = self._tangent(self.west_center, -1)

    def _tangent(self, center, side):
        distance = float(np.linalg.norm(center))
        if distance <= self.radius:
            raise ValueError('origin must be outside the corner circles')
        heading = math.atan2(center[1], center[0]) + side * math.asin(self.radius / distance)
        if abs(heading) >= math.pi / 2:
            raise ValueError('the straight legs must go northeast and southeast')
        direction = np.array([math.cos(heading), math.sin(heading)])
        return direction, math.sqrt(distance**2 - self.radius**2)

    def path(self, start_m=0.0, finish_m=0.0, spacing_m=6.0):
        """Sample the course, leaving optional straight segments for transition and approach."""
        if not (0 <= start_m < self.inbound_length and 0 <= finish_m < self.return_length):
            raise ValueError('transition gates must be on the straight legs')

        def line(start, finish):
            count = math.ceil(np.linalg.norm(finish - start) / spacing_m)
            return np.linspace(start, finish, count + 1)

        def arc(center, first, last):
            count = math.ceil(self.radius * abs(first - last) / spacing_m)
            theta = np.linspace(first, last, count + 1)
            return center + self.radius * np.column_stack((np.cos(theta), np.sin(theta)))

        entry = self.inbound * self.inbound_length
        leave = self.return_ray * self.return_length
        radial_entry = entry - self.east_center
        radial_leave = leave - self.west_center
        angle_entry = math.atan2(radial_entry[1], radial_entry[0])
        angle_leave = math.atan2(radial_leave[1], radial_leave[0])
        top = np.array([self.radius, 0.0])
        sections = (
            line(start_m * self.inbound, entry),
            arc(self.east_center, angle_entry, math.pi / 2),
            arc(self.east_center, math.pi / 2, 0.0),
            line(self.east_center + top, self.west_center + top),
            arc(self.west_center, 0.0, -math.pi / 2),
            arc(self.west_center, -math.pi / 2, angle_leave),
            line(leave, finish_m * self.return_ray),
        )
        return np.vstack([sections[0], *(points[1:] for points in sections[1:])])
