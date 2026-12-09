"""WP1 U-turn SITL mission, in the forward/right frame of the start pose."""
import math

import numpy as np
import rclpy
from px4_msgs.msg import VehicleStatus

from .sj1_field_control import MissionTestTR as FieldController


class WP1TransitionLand(FieldController):
    field_start = (12., 49.45)
    course_preview_segments = 5
    match_back_transition_pitch = True
    turn_speed_mps = 4.0

    @staticmethod
    def build_paths(config):
        radius = 16.
        tangent_x = 70.
        return_y = -2. * radius
        brake_x = 26.
        z = -config.cruise_altitude_m

        def straight(x1, x2, y):
            xs = np.linspace(x1, x2, int(np.ceil(abs(x2-x1)))+1)
            return np.column_stack((xs, np.full_like(xs, y), np.full_like(xs, z)))

        outbound = straight(0., tangent_x, 0.)
        angle = np.linspace(0., np.pi, 52)
        arc = np.column_stack((tangent_x + radius*np.sin(angle),
                               radius*(np.cos(angle)-1.), np.full_like(angle, z)))
        inbound = straight(tangent_x, brake_x, return_y)
        landing = [0., return_y, z]
        corridor_end = [-10., return_y, z]
        waypoints = np.array([outbound[0], arc[-1], inbound[-1], landing,
                              outbound[-1], corridor_end])
        return waypoints, [np.vstack((outbound[:-1], arc)), inbound]

    def terminal_cross_track(self, leg):
        # The exit plane must use the corridor tolerance, not the sub-metre
        # waypoint capture radius. NPFG may cross slightly beside the tangent.
        return min(4.0, self.cfg.transition_cross_track_m)

    def follow(self, leg, pos):
        if leg == 0:
            original_speed = self.cfg.cruise_airspeed_mps
            course_distance = (pos[:2] - self.waypoints[0, :2]) @ self.forward
            corner_distance = np.linalg.norm(self.waypoints[4, :2] - self.waypoints[0, :2])
            self.turn_active = getattr(self, 'turn_active', False) or course_distance >= corner_distance - 18.
            if self.turn_active:
                self.cfg.cruise_airspeed_mps = min(original_speed, self.turn_speed_mps)
            try:
                super().follow(leg, pos)
            finally:
                self.cfg.cruise_airspeed_mps = original_speed
            return
        reference = pos.copy()
        reference[2] = self.waypoints[0, 2]
        direction = self.waypoints[3, :2] - self.waypoints[1, :2]
        direction /= np.linalg.norm(direction)
        self.setpoint(reference, yaw=math.atan2(direction[1], direction[0]),
                      velocity=np.r_[min(self.cfg.cruise_airspeed_mps, self.turn_speed_mps) * direction, 0.])
        if self.now() - self.phase_at >= 1.0:
            self.brake_start = reference.copy()
            self.get_logger().info('유턴 종료 후 1초 직진 완료, 역천이 준비')
            self.transition('BACK', reference, self.back_approach_target())

    def tick(self):
        if self.phase == 'TRANSITION_BACK' and not self.safety_owns_recovery:
            status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
            local = self.fresh('vehicle_local_position', self.cfg.sensor_timeout_s)
            mc = (status is not None and not status.failsafe and not status.in_transition_mode
                  and status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING)
            if mc and local is not None and local.xy_valid and local.z_valid:
                # PX4 has completed BACK. Subsequent braking belongs to MC,
                # not the longitudinal transition witness/oscillation monitor.
                self.plan = None
            if (mc and local is not None and local.xy_valid and local.z_valid
                    and math.hypot(local.vx, local.vy) <= 1.0):
                # Keep the smooth backtransition brake active until the measured
                # speed is low enough for the MC position controller to take over.
                self.plan = None
                self.mc_target = self.position(local)
                self.set_phase('RETURN')
        original_speed = self.cfg.cruise_airspeed_mps
        if self.phase == 'TRANSITION_BACK':
            status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
            if (status is not None and not status.in_transition_mode
                    and status.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING):
                self.cfg.cruise_airspeed_mps = min(original_speed, self.turn_speed_mps)
        try:
            super().tick()
        finally:
            self.cfg.cruise_airspeed_mps = original_speed

    def set_phase(self, phase):
        if phase == 'PRESTREAM':
            self.turn_active = False
            self.return_velocity = None
        super().set_phase(phase)

    def minimum_fw_speed(self):
        if getattr(self, 'turn_active', False):
            return min(self.cfg.min_airspeed_mps, self.turn_speed_mps - .5)
        return super().minimum_fw_speed()

    def back_approach_target(self):
        return self.waypoints[5]


def main(args=None):
    rclpy.init(args=args)
    node = WP1TransitionLand()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        # Humble may raise from a subscription take while SIGINT destroys the context.
        # Do not suppress runtime errors while the flight context is alive.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
