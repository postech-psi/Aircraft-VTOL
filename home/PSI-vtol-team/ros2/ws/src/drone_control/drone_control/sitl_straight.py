"""Mission 4 DTC: straight front transition, two seconds FW, brake and land."""
import numpy as np
import rclpy

from .sj1_field_control import MissionTestTR as FieldController


class Mission4(FieldController):
    field_start = (6., 33.45)
    match_back_transition_pitch = True
    hold_seconds = 2.

    @staticmethod
    def build_paths(config):
        # The shared controller uses slots 0 and 4 for takeoff and front guidance,
        # and slot 3 for the MC landing target. Capture the latter after braking.
        start = np.array([0., 0., -config.cruise_altitude_m])
        end = start + np.array([96., 0., 0.])
        return np.array([start, end, start, start, end]), [np.array([start, end])]

    def follow(self, leg, pos):
        start = self.waypoints[0]
        along = (pos[:2] - start[:2]) @ self.forward
        reference = start.copy()
        reference[:2] += along * self.forward
        if np.linalg.norm(reference[:2] - pos[:2]) > self.cfg.transition_cross_track_m:
            self.fail('STRAIGHT_CROSS_TRACK_EXCEEDED')
            return
        self.setpoint(reference, self.heading, np.r_[self.cfg.cruise_airspeed_mps * self.forward, 0.])
        if self.now() - self.phase_at >= self.hold_seconds:
            self.get_logger().info(f'고정익 직진 {self.hold_seconds:g}초 완료')
            self.brake_start = reference
            self.transition('BACK', reference, self.back_approach_target())

    def back_approach_target(self):
        return self.waypoints[4]

    def set_phase(self, phase):
        if phase == 'RETURN':
            # mc_target holds the measured stop point after MC and speed checks.
            self.waypoints[3] = self.mc_target.copy()
            self.get_logger().info('역천이 완료, 회전익 정지 확인. 현재 지점에서 착륙')
            phase = 'LAND'
        super().set_phase(phase)


def main(args=None):
    rclpy.init(args=args)
    node = Mission4()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
