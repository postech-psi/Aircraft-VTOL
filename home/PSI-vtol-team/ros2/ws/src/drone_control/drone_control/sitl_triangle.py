"""SJ1 four-point route with heading and velocity guidance.

Flight validation and PX4 fixed-wing yaw handling are still required.
Coordinates are stadium long/short axes in metres, relative to WP1 in code.
"""
import math

import numpy as np
import rclpy

from .sitl_uturn import WP1TransitionLand as FieldController


WP1 = (9., 9.)
WP2 = (96., 58.)
WP3 = (9., 58.)
WP4 = (96., 9.)
TURN_RADIUS_M = 8.


def build_mission_paths(config):
    home, second, third, landing = np.array([WP1, WP2, WP3, WP4])

    def unit(vector):
        return vector / np.linalg.norm(vector)

    def line(start, end):
        count = max(2, math.ceil(np.linalg.norm(end - start)) + 1)
        return np.linspace(start, end, count)

    def corner(before, vertex, after):
        incoming = unit(vertex - before)
        outgoing = unit(after - vertex)
        cross = incoming[0] * outgoing[1] - incoming[1] * outgoing[0]
        angle = math.atan2(cross, incoming @ outgoing)
        entry = vertex - TURN_RADIUS_M * math.tan(abs(angle) / 2) * incoming
        normal = np.array([-incoming[1], incoming[0]]) * np.sign(angle)
        center = entry + TURN_RADIUS_M * normal
        theta = math.atan2(-normal[1], -normal[0])
        count = max(2, math.ceil(TURN_RADIUS_M * abs(angle) / .5) + 1)
        angles = np.linspace(theta, theta + angle, count)
        return center + TURN_RADIUS_M * np.column_stack((np.cos(angles), np.sin(angles)))

    def local(points):
        return np.column_stack((points - home, np.full(len(points), -config.cruise_altitude_m)))

    turn2 = corner(home, second, third)
    turn3 = corner(second, third, landing)
    if (turn3[0] - turn2[-1]) @ unit(third - second) <= 0:
        raise ValueError('SJ1 corner arcs overlap')
    # FRONT ends before the WP2 corner. BACK starts after the WP3 corner,
    # on the straight approach to the distinct WP4 landing position.
    first = line(home, turn2[0])
    middle = np.vstack((turn2, line(turn2[-1], turn3[0])[1:], turn3[1:]))
    points = np.array([home, turn2[0], turn3[-1], landing, turn2[0], landing])
    all_points = np.vstack((first, middle, points))
    if np.any(all_points < 2.) or np.any(all_points > np.array([104.6, 64.9])):
        raise ValueError('SJ1 route exceeds stadium planning bounds')
    return local(points), [local(first), local(middle)]


class MissionTestTR(FieldController):
    field_start = WP1
    start_command = 'SJ1'
    match_back_transition_pitch = True
    turn_speed_mps = 3.0
    build_paths = staticmethod(build_mission_paths)

    def follow(self, leg, pos):
        path = self.paths[leg]
        # Search around the previous segment so the crossing diagonals cannot
        # move route progress onto a later portion of the mission.
        first = max(0, self.progress - 2)
        end = min(len(path) - 1, self.progress + 12)
        starts = path[first:end, :2]
        edges = path[first + 1:end + 1, :2] - starts
        fractions = np.clip(np.sum((pos[:2] - starts) * edges, axis=1)
                            / np.sum(edges * edges, axis=1), 0., 1.)
        projections = starts + fractions[:, None] * edges
        distances = np.linalg.norm(projections - pos[:2], axis=1)
        nearest = int(np.argmin(distances))
        segment = first + nearest
        self.progress = max(self.progress, segment)
        if distances[nearest] > self.cfg.max_cross_track_m:
            self.fail('SJ1_CROSS_TRACK_EXCEEDED')
            return
        tangent = edges[nearest] / np.linalg.norm(edges[nearest])
        final_tangent = path[-1, :2] - path[-2, :2]
        final_tangent /= np.linalg.norm(final_tangent)
        delta = pos[:2] - path[-1, :2]
        reached = (self.progress >= len(path) - 4 and delta @ final_tangent >= 0
                   and abs(delta[0] * final_tangent[1] - delta[1] * final_tangent[0])
                   <= min(4., self.cfg.transition_cross_track_m))
        if reached:
            if leg == 0:
                self.get_logger().info('WP2 선회 진입')
                self.set_phase('FW_WP3')
                self.follow(1, pos)
            else:
                self.get_logger().info('WP3 선회 완료, WP4 방향 역천이 준비')
                self.brake_start = pos.copy()
                self.transition('BACK', pos, self.back_approach_target())
            return
        remaining = np.linalg.norm(path[-1, :2] - projections[nearest])
        if leg == 0:
            # Brake before the first corner; straight FRONT still completes at 7 m/s.
            speed = min(self.cfg.cruise_airspeed_mps, math.sqrt(self.turn_speed_mps**2 + 1.2 * remaining))
            self.turn_active = speed < self.cfg.min_airspeed_mps
        else:
            speed = self.turn_speed_mps
        reference_xy = projections[nearest]
        desired_velocity = speed * tangent + .4 * (reference_xy - pos[:2])
        desired_velocity *= min(1., speed / max(np.linalg.norm(desired_velocity), 1e-6))
        yaw = math.atan2(desired_velocity[1], desired_velocity[0])
        reference = np.r_[projections[nearest], path[-1, 2]]
        # Publish heading together with horizontal velocity. Do not encode a
        # bank-turn curvature command in trajectory_setpoint.acceleration.
        self.setpoint(reference, yaw=yaw,
                      velocity=np.r_[desired_velocity, 0.])

    def minimum_fw_speed(self):
        if self.phase == 'FW_WP3' or getattr(self, 'turn_active', False):
            return 2.5
        return self.cfg.min_airspeed_mps

    def back_approach_target(self):
        return self.waypoints[3]


def main(args=None):
    rclpy.init(args=args)
    node = MissionTestTR()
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
