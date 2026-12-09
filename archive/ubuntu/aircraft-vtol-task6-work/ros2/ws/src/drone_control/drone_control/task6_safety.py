"""Keep the team's DTC witness anchored to the planned task 6 altitude."""
from dataclasses import replace
import math

from px4_msgs.msg import VehicleStatus

from .safety import SafetyMonitor
from .task6 import _spin


class CorneringSafety(SafetyMonitor):
    """Hold the planned altitude through the wing-supported part of the sortie."""

    def __init__(self):
        super().__init__()
        self.cruise_z = None
        self.declare_parameter('fw_turn_max_roll_deg', 0.0)
        turn_roll_deg = float(self.get_parameter('fw_turn_max_roll_deg').value)
        if not 0.0 <= turn_roll_deg <= 60.0:
            raise ValueError('fw_turn_max_roll_deg must be between 0 and 60')
        self.fw_turn_max_roll_rad = math.radians(turn_roll_deg)

    def steady_fw(self):
        return (self.simulation_mode and self.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING
                and not self.in_transition_mode and self.transition_plan is None
                and not self.emergency_active)

    def current_roll_limit_rad(self):
        if self.steady_fw() and self.fw_turn_max_roll_rad > 0.0:
            return self.fw_turn_max_roll_rad
        return super().current_roll_limit_rad()

    def dtc_reference_z(self):
        """Reuse the forward transition altitude until the end of the reverse transition."""
        if not self.emergency_active:
            if self.transition_plan and self.transition_plan['kind'] == 'FRONT':
                self.cruise_z = self.transition_plan['start'][2]
            if self.cruise_z is not None and (
                self.transition_plan or self.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING
            ):
                return self.cruise_z
        return super().dtc_reference_z()

    def dtc_lift_vertical_fraction(self):
        if self.steady_fw() and math.isfinite(self.roll):
            # Bank tilts both the simulated wing lift and rotor lift away from vertical.
            return math.cos(self.roll)
        return super().dtc_lift_vertical_fraction()

    def dtc_current_state(self, now, remaining):
        """Give the transition witness the mission altitude relative to home."""
        state = super().dtc_current_state(now, remaining)
        if state is not None and self.transition_plan and not self.emergency_active:
            height_reference = self.emergency_home[2] - self.dtc_reference_z()
            # A routine return in this field can choose shorter braking among
            # the same admissible policies under the configured DTC bounds.
            prefer_short_mc = self.simulation_mode and self.transition_plan['kind'] == 'BACK'
            return replace(state, height_reference_m=height_reference, prefer_short_mc=prefer_short_mc)
        return state


def main(args=None):
    """Start task 6 transition and landing safety checks."""
    _spin(CorneringSafety, args)
