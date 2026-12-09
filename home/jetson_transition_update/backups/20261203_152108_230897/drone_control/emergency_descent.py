"""Shared MC Offboard descent used by the two emergency monitors."""
import math

from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleStatus


class EmergencyDescent:
    def init_descent(self):
        self.declare_parameter('emergency_fast_descent_mps', 0.7)
        self.descent_fast = self.get_parameter('emergency_fast_descent_mps').value
        self.declare_parameter('emergency_final_descent_mps', 0.35)
        self.descent_slow = self.get_parameter('emergency_final_descent_mps').value
        self.declare_parameter('emergency_final_height_m', 2.0)
        self.descent_height = self.get_parameter('emergency_final_height_m').value
        values = (self.descent_fast, self.descent_slow, self.descent_height)
        if not all(math.isfinite(v) and v > 0 for v in values) or self.descent_slow > self.descent_fast:
            raise ValueError('Invalid emergency descent profile')
        self.descent_local = self.descent_status = None
        self.reset_descent()

    def reset_descent(self):
        self.descent_target = None
        self.descent_final = False
        self.descent_progress_z = None
        self.descent_progress_at = None
        self.descent_contact = None
        self.descent_last_disarm = -math.inf
        self.descent_airborne = False

    def update_descent_contact(self, landed, now):
        if self.descent_target is None:
            return
        if not landed:
            self.descent_airborne = True
            self.descent_contact = None
        elif self.descent_airborne and self.descent_contact is None:
            self.descent_contact = now

    def run_descent(self, now):
        p, s = self.descent_local, self.descent_status
        if (p is None or s is None or not self.vehicle_status_is_fresh(now)
                or not self.sensors_are_fresh(now)
                or not 0 <= now - self.last_local_position_stamp <= self.sensor_timeout_s
                or not 0 <= now - self.last_land_detected_stamp <= self.land_status_timeout_s
                or s.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD or s.failsafe
                or s.arming_state != VehicleStatus.ARMING_STATE_ARMED or s.in_transition_mode
                or s.vehicle_type != VehicleStatus.VEHICLE_TYPE_ROTARY_WING
                or not (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid)
                or not all(math.isfinite(v) for v in (p.x, p.y, p.z, p.vz))):
            return False
        frame = (p.xy_reset_counter, p.z_reset_counter, p.ref_timestamp)
        if self.descent_target is None:
            if self.vehicle_landed:
                return False
            self.descent_target = (p.x, p.y, frame)
            self.descent_airborne = True
        x, y, original_frame = self.descent_target
        if original_frame != frame:
            return False
        if self.descent_progress_z is None or p.z - self.descent_progress_z >= 0.15:
            self.descent_progress_z = p.z
            self.descent_progress_at = now
        elif not self.vehicle_landed and now - self.descent_progress_at > 8.0:
            return False
        height = p.dist_bottom if getattr(p, 'dist_bottom_valid', False) and math.isfinite(p.dist_bottom) and p.dist_bottom >= 0 else (
            self.emergency_ground_z_ned - p.z if self.emergency_ground_z_valid else math.nan)
        self.descent_final |= not math.isfinite(height) or height <= self.descent_height
        speed = self.descent_slow if self.descent_final else self.descent_fast
        dx, dy = x - p.x, y - p.y
        scale = min(0.5, 0.5 / max(0.001, math.hypot(dx, dy)))
        sp = TrajectorySetpoint()
        sp.timestamp = self.now_us()
        sp.position = sp.acceleration = [math.nan] * 3
        sp.yaw = sp.yawspeed = math.nan
        sp.velocity = [dx * scale, dy * scale, speed]
        self.safety_trajectory_pub.publish(sp)
        self.publish_status('EMERGENCY_DESCENT')
        if (self.vehicle_landed and self.descent_contact is not None
                and self.last_land_detected_stamp - self.descent_contact >= self.emergency_disarm_confirm_s
                and abs(p.vz) <= self.emergency_disarm_max_vz_mps
                and now - self.descent_last_disarm >= self.land_retry_s):
            cmd = VehicleCommand()
            cmd.timestamp = self.now_us()
            cmd.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            cmd.param1 = cmd.param2 = 0.0
            cmd.target_system = cmd.source_system = 1
            cmd.target_component = cmd.source_component = 1
            cmd.from_external = True
            self.command_pub.publish(cmd)
            self.descent_last_disarm = now
        return True
