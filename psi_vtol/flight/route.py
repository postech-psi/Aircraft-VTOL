"""Track an ordered set of fly-through points and approach the final point."""
import math

import numpy as np

from psi_vtol.path_tracking import PolylineTracker


class WaypointTrack:
    def __init__(self, start, spec):
        self.waypoints = spec.via
        self.end = spec.to
        self.speed, self.accel = spec.speed, spec.accel
        self.lookahead, self.radius = spec.lookahead, spec.radius
        points = np.vstack((start, self.waypoints, self.end))
        self.path = PolylineTracker(points) if np.any(np.diff(points, axis=0)) else None
        self.passed = 0

    @property
    def on_final_leg(self):
        return self.passed == len(self.waypoints)

    returning = on_final_leg  # Historical Task 6 API.

    def velocity(self, position, elapsed):
        while self.passed < len(self.waypoints):
            if np.linalg.norm(position - self.waypoints[self.passed]) > self.radius:
                break
            self.passed += 1
        target = self.path.point_ahead(position, self.lookahead, leg_index=self.passed) if self.path else self.end
        speed = min(self.speed, max(0., elapsed) * self.accel)
        if self.on_final_leg:
            speed = min(speed, math.sqrt(2 * self.accel * np.linalg.norm(self.end - position)))
        direction = target - position
        distance = np.linalg.norm(direction)
        return direction * (speed / distance) if distance > 0 else np.zeros(2)
