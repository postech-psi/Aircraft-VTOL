"""WP1 U-turn SITL mission, in the forward/right frame of the start pose."""
import numpy as np
import rclpy

from .sj1_field_control import MissionTestTR as FieldController


class WP1TransitionLand(FieldController):
    field_start = (12., 49.45)
    course_preview_segments = 5
    match_back_transition_pitch = True

    @staticmethod
    def build_paths(config):
        radius = 16.
        tangent_x = 56.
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

    def back_approach_target(self):
        return self.waypoints[5]


def main(args=None):
    rclpy.init(args=args)
    node = WP1TransitionLand()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
