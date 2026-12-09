"""SJ1 triangular SITL route in the stadium frame, in metres."""
import math

import numpy as np
import rclpy

from .sj1_field_control import MissionTestTR as FieldController

# Long axis, short axis; WP1 is the takeoff and landing position.
WP1 = (52., 58.)


WP2 = (96., 9.)
WP3 = (9., 9.)


def build_mission_paths(config):
    home, second, third = np.array([WP1, WP2, WP3])

    def unit(vector):
        return vector / np.linalg.norm(vector)

    def line(a, b):
        return np.linspace(a, b, math.ceil(np.linalg.norm(b-a)/1.5)+1)

    def corner(before, vertex, after, radius):
        incoming, outgoing = unit(vertex-before), unit(after-vertex)
        cross = incoming[0]*outgoing[1] - incoming[1]*outgoing[0]
        angle = math.atan2(cross, incoming @ outgoing)
        entry = vertex - radius * math.tan(abs(angle)/2) * incoming
        normal = np.array([-incoming[1], incoming[0]]) * np.sign(angle)
        center = entry + radius * normal
        theta = math.atan2(-normal[1], -normal[0])
        angles = np.linspace(theta, theta+angle, math.ceil(radius*abs(angle)/1.5)+1)
        return center + radius * np.column_stack((np.cos(angles), np.sin(angles)))

    def local(points):
        return np.column_stack((points-home, np.full(len(points), -config.cruise_altitude_m)))

    turn2 = corner(home, second, third, 21.)
    turn3 = corner(second, third, home, 15.5)
    if (turn3[0]-turn2[-1]) @ unit(third-second) <= 0.:
        raise ValueError('WP2 and WP3 turns overlap on the middle leg')
    inbound = unit(home-third)
    # End the braking corridor two metres inside the field on the WP3-WP1 line.
    room = min((np.array([106.6, 66.9])-2.-home) / inbound)
    corridor_end = home + room*inbound
    first = np.vstack((line(home, turn2[0])[:-1], turn2))
    exit3 = turn3[-1] + 3.*inbound
    route = np.vstack((line(turn2[-1], turn3[0]), turn3[1:], line(turn3[-1], exit3)[1:]))
    return local(np.array([home, turn2[-1], exit3, home, second, corridor_end])), [
        local(first), local(route)]


class MissionTestTR(FieldController):
    course_preview_segments = 8
    match_back_transition_pitch = True
    field_start = WP1
    start_command = 'SJ1'
    build_paths = staticmethod(build_mission_paths)

    def terminal_cross_track(self, leg):
        # Enter the inbound corridor on crossing its entry plane; the DTC
        # monitor still checks lateral stopping distance and remaining length.
        return 10.

    rollout_lead_deg = 16.

    def follow(self, leg, pos):
        if leg == 1:
            local = self.fresh('vehicle_local_position', self.cfg.sensor_timeout_s)
            tangent = self.waypoints[3][:2] - self.waypoints[2][:2]
            tangent = tangent / np.linalg.norm(tangent)
            if local is not None:
                course = math.atan2(local.vy, local.vx)
                error = math.atan2(tangent[1], tangent[0])-course
                if abs(math.atan2(math.sin(error), math.cos(error))) < math.radians(self.rollout_lead_deg):
                    self.transition('BACK', pos, self.back_approach_target())
                    return
        super().follow(leg, pos)

    def transition(self, kind, start, end):
        if kind == 'BACK':
            # Capture the inbound course through the actual arc exit. Keep the
            # braking target within the same longitudinal field plane.
            tangent = self.waypoints[3][:2] - self.waypoints[2][:2]
            tangent = tangent / np.linalg.norm(tangent)
            attitude = self.fresh('vehicle_attitude', self.cfg.sensor_timeout_s)
            if attitude is None:
                return
            w, x, y, z = attitude.q
            roll = math.atan2(2*(w*x + y*z), 1-2*(x*x + y*y))
            self.setpoint(start, yaw=math.atan2(tangent[1], tangent[0]),
                          velocity=np.r_[self.cfg.cruise_airspeed_mps*tangent, 0.])
            if abs(roll) > math.radians(6.):
                return
            self.brake_end = end.copy()
            c, s = math.cos(self.start_yaw), math.sin(self.start_yaw)
            to_field = np.array([[c, s], [-s, c]])
            point = np.array(WP1) + to_field @ (start[:2]-self.origin[:2])
            direction = to_field @ tangent
            limits = np.where(direction > 0., np.array([106.6, 66.9])-2., 2.)
            lengths = (limits - point) / np.where(abs(direction) > 1e-6, direction, np.inf)
            available = min(lengths[abs(direction)>1e-6])
            self.brake_end[:2] = start[:2] + max(0., available)*tangent
            self.brake_start = start.copy()
            end = self.brake_end
        super().transition(kind, start, end)

    def back_approach_target(self):
        if self.phase == 'TRANSITION_BACK' and hasattr(self, 'brake_end'):
            return self.brake_end
        # Continue on the inbound tangent while braking, then return to WP1 in MC.
        return self.waypoints[5]


def main(args=None):
    rclpy.init(args=args)
    node = MissionTestTR()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
