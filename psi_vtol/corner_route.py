"""Follow the task 6 triangle with MC velocity setpoints."""

import math

import numpy as np

from psi_vtol.triangle_route import Triangle
from psi_vtol.path_tracking import PolylineTracker


class CornerRoute(PolylineTracker):
    def __init__(self, home, config):
        self.gate_radius = float(config["waypoint_radius_m"])
        if not math.isfinite(self.gate_radius) or self.gate_radius <= 0:
            raise ValueError("waypoint radius must be positive")
        waypoint_offsets = np.asarray(config["waypoints_ne_m"], dtype=float)
        triangle = Triangle(waypoint_offsets, config["turn_radius_m"])
        self.lookahead = min(20.0, max(5.0, triangle.radius / 5.0))
        self.waypoints = waypoint_offsets + home[:2]
        super().__init__(triangle.path() + home[:2])
        self.inbound_heading = math.atan2(triangle.inbound[1], triangle.inbound[0])
        self.return_heading = math.atan2(-triangle.return_ray[1], -triangle.return_ray[0])

    def course(self, pos, lookahead):
        point = self.point_ahead(pos, lookahead)
        if self.progress + lookahead >= self.stations[-1]:
            return self.return_heading
        return math.atan2(point[1] - pos[1], point[0] - pos[0])
