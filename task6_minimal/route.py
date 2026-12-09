"""Construct the Task 6 course with the shared waypoint tracker."""
import numpy as np

from psi_vtol.flight.plan import Track
from psi_vtol.flight.route import WaypointTrack as FlightTrack


class WaypointTrack(FlightTrack):
    def __init__(self, cfg):
        spec = Track.parse(dict(via=cfg["waypoints_ne_m"], to=[0, 0], speed_mps=cfg["track_speed_mps"],
                                accel_mps2=cfg["track_accel_mps2"], lookahead_m=cfg["lookahead_m"],
                                radius_m=cfg["waypoint_radius_m"]))
        super().__init__(np.zeros(2), spec)
