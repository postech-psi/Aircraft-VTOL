"""VTOL transition mission in a frame fixed to the START pose."""
import json
import math
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from px4_msgs.msg import (AirspeedValidated, TrajectorySetpoint, VehicleAttitude,
                          VehicleCommand, VehicleCommandAck, VehicleLandDetected,
                          VehicleLocalPosition, VehicleStatus)
from std_msgs.msg import String

from .datatypes import Waypoint, wrap_pi
from .fw_path_generator import generate_fixedwing_segment


def build_mission_paths(config):
    """Generate in the fixed body frame before flight, including end headings."""
    if not 0 < config.cruise_altitude_m <= config.max_altitude_m:
        raise ValueError('Cruise altitude must be positive and within the altitude limit')
    z = -config.cruise_altitude_m
    points = [np.array(p, dtype=float) for p in
              ((0, 0, z), (150, 40, z), (150, -40, z))]
    outward = math.atan2(40, 150)
    inward = math.atan2(40, -150)
    headings = (outward, outward, inward)
    paths = []
    for index in range(2):
        start = Waypoint(f'WP{index + 1}', *points[index], yaw=headings[index])
        goal_position = points[index + 1].copy()
        if index == 1:
            return_direction = np.array([math.cos(inward), math.sin(inward), 0.0])
            goal_position -= 60.0 * return_direction
        goal = Waypoint(f'WP{index + 2}', *goal_position, yaw=headings[index + 1])
        samples = generate_fixedwing_segment(
            start, goal, index,
            config.max_airspeed_mps if index == 1 else config.cruise_airspeed_mps,
            config.max_bank_deg, config.max_flight_path_angle_deg, 2.0,
            allow_straight_fallback=False)
        path = np.array([sample.position for sample in samples])
        if (path.ndim != 2 or path.shape[1] != 3 or len(path) < 2
                or not np.all(np.isfinite(path))
                or np.linalg.norm(path[0] - points[index]) > 2.5
                or np.linalg.norm(path[-1] - goal_position) > 2.5):
            raise ValueError('Dubins path has invalid samples or endpoints')
        # Legacy extraction samples through the terminal plane. Resolve its
        # sub-spacing endpoint error to the exact requested waypoint.
        path[0] = points[index]
        path[-1] = goal_position
        if index == 1:
            path = np.vstack((path, np.linspace(goal_position, points[2], 31)[1:]))
        if np.max(np.linalg.norm(path[:, :2], axis=1)) > config.geofence_radius_m:
            raise ValueError('Dubins path exceeds configured geofence')
        paths.append(path)
    return points, paths


class MissionTestTR(Node):
    def __init__(self):
        super().__init__('mission_test_tr')
        defaults = dict(cruise_altitude_m=5., cruise_airspeed_mps=10., max_bank_deg=15.,
                        max_flight_path_angle_deg=8., geofence_radius_m=1000.,
                        min_airspeed_mps=9., transition_airspeed_mps=10., max_airspeed_mps=25., sensor_timeout_s=.5,
                        status_timeout_s=1.5, fw_lookahead_m=40., fw_finish_radius_m=15.,
                        transition_cross_track_m=20., max_cross_track_m=50.,
                        transition_max_altitude_error_m=3., max_mc_entry_speed_mps=2.,
                        front_transition_timeout_s=45., back_transition_timeout_s=60.,
                        path_timeout_s=300., preparation_timeout_s=180.,
                        preparation_yaw_tolerance_deg=2., mc_command_speed_xy_mps=1.5,
                        mc_command_speed_z_mps=.6, mc_brake_deceleration_mps2=.8,
                        mc_brake_jerk_mps3=.5, max_altitude_m=60., max_roll_deg=45.,
                        max_pitch_deg=35., simulation_mode=False)
        self.cfg = SimpleNamespace(**{k: self.declare_parameter(k, v).value for k, v in defaults.items()})
        self.body_points, self.body_paths = build_mission_paths(self.cfg)
        self.brake_velocity = None
        self.brake_acceleration = np.zeros(2)
        self.brake_yaw = math.nan
        self.phase = 'WAIT_START'
        self.samples = {}
        self.timestamps = {}
        self.safety_ready = ('', -math.inf)
        self.transition_ready = ('', -math.inf)
        self.plan = None
        self.safety_owns_recovery = False
        self.waypoints = None
        self.phase_at = self.now()
        self.stable_at = self.last_command_at = -math.inf
        self.last_tick = self.now()
        self.attempts = 0
        self.command_id = None
        incoming = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        outgoing = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, cls in [('vehicle_status', VehicleStatus), ('vehicle_local_position', VehicleLocalPosition),
                         ('vehicle_attitude', VehicleAttitude), ('vehicle_land_detected', VehicleLandDetected),
                         ('airspeed_validated', AirspeedValidated), ('vehicle_command_ack', VehicleCommandAck)]:
            self.create_subscription(cls, '/fmu/out/' + key,
                                     lambda msg, name=key: self.sample(name, msg), incoming)
        self.create_subscription(String, '/mission/start', self.start, 10)
        self.create_subscription(String, '/mission/abort', lambda msg: self.fail(msg.data), 10)
        self.create_subscription(String, '/safety/ready', self.ready, 10)
        self.create_subscription(String, '/safety/transition_status', self.transition_status, 10)
        self.create_subscription(String, '/safety_monitor/status', self.safety_status, 10)
        self.status_pub = self.create_publisher(String, '/mission_test_tr/status', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.source_pub = self.create_publisher(String, '/setpoint_mux/source', 10)
        self.plan_pub = self.create_publisher(String, '/generator_tracking/transition_plan', 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/generator_tracking/trajectory_setpoint', outgoing)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', outgoing)
        self.create_timer(.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def sample(self, key, msg):
        if msg.timestamp > self.timestamps.get(key, 0):
            self.timestamps[key] = msg.timestamp
            self.samples[key] = (msg, self.now())
            if (key == 'vehicle_command_ack' and self.phase not in ('WAIT_START', 'FAILED', 'MISSION_DONE')
                    and msg.command == self.command_id and msg.result not in (0, 1, 5)):
                self.fail(f'COMMAND_REJECTED:{msg.command}:{msg.result}')

    def fresh(self, key, timeout):
        value, received = self.samples.get(key, (None, -math.inf))
        return value if 0 <= self.now() - received <= timeout else None

    def ready(self, msg):
        self.safety_ready = (msg.data, self.now())

    def transition_status(self, msg):
        self.transition_ready = (msg.data, self.now())

    def safety_status(self, msg):
        if msg.data.startswith('EMERGENCY_') or msg.data == 'PREARM_FAILSAFE_IGNORED':
            self.safety_owns_recovery = True
            if self.phase not in ('WAIT_START', 'MISSION_DONE', 'FAILED'):
                self.set_phase('FAILED')
                self.status_pub.publish(String(data=msg.data))

    @staticmethod
    def position(msg):
        return np.array([msg.x, msg.y, msg.z], dtype=float)

    def start(self, msg):
        if self.phase != 'WAIT_START' or msg.data.strip().upper() != 'START':
            return
        local = self.fresh('vehicle_local_position', self.cfg.sensor_timeout_s)
        status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
        land = self.fresh('vehicle_land_detected', self.cfg.status_timeout_s)
        if (local is None or status is None or land is None or not land.landed
                or status.arming_state == VehicleStatus.ARMING_STATE_ARMED or status.failsafe
                or not status.is_vtol or status.in_transition_mode
                or status.vehicle_type != VehicleStatus.VEHICLE_TYPE_ROTARY_WING
                or not local.heading_good_for_control
                or not local.xy_valid or not local.z_valid or not math.isfinite(local.heading)
                or not np.isfinite(self.position(local)).all()):
            self.status_pub.publish(String(data='START_REJECTED_REQUIRE_VTOL_MC_DISARMED_GROUND_POSE'))
            return
        self.safety_owns_recovery = False
        self.origin = self.position(local)
        self.reference = self.frame(local)
        self.start_yaw = float(local.heading)
        c, s = math.cos(self.start_yaw), math.sin(self.start_yaw)
        rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        self.waypoints = np.asarray(self.body_points) @ rotation.T + self.origin
        self.paths = [path @ rotation.T + self.origin for path in self.body_paths]
        self.forward = (self.waypoints[1, :2] - self.origin[:2]) / math.hypot(150., 40.)
        self.heading = math.atan2(self.forward[1], self.forward[0])
        self.mc_target = self.origin.copy()
        self.set_phase('PRESTREAM')

    @staticmethod
    def frame(msg):
        return msg.ref_timestamp, msg.xy_reset_counter, msg.z_reset_counter

    def set_phase(self, phase):
        if phase == 'TRANSITION_BACK':
            self.brake_velocity = None
        self.phase = phase
        self.phase_at = self.now()
        self.stable_at = self.last_command_at = -math.inf
        self.attempts = self.progress = 0
        self.command_id = None
        self.get_logger().info(phase)

    def fail(self, reason):
        if self.phase not in ('WAIT_START', 'MISSION_DONE', 'FAILED'):
            self.get_logger().error(f'{self.phase} failed: {reason}')
            self.set_phase('FAILED')
            self.status_pub.publish(String(data='FAILED|' + reason))
            self.state_pub.publish(String(data='FAILSAFE|' + reason))

    def stable(self, condition, seconds=1.):
        if not condition:
            self.stable_at = -math.inf
            return False
        now = self.now()
        if self.stable_at == -math.inf:
            self.stable_at = now
        return now - self.stable_at >= seconds

    def command(self, command, param1=0., param2=0.):
        now = self.now()
        if command != self.command_id:
            self.attempts, self.last_command_at = 0, -math.inf
            self.command_id = command
        if now - self.last_command_at < 1.:
            return
        if self.attempts >= 3:
            self.fail(f'COMMAND_TIMEOUT:{command}')
            return
        self.command_pub.publish(VehicleCommand(timestamp=self.get_clock().now().nanoseconds // 1000,
                                  command=command, param1=param1, param2=param2, target_system=1,
                                  target_component=1, source_system=1, source_component=1, from_external=True))
        self.attempts += 1
        self.last_command_at = now

    def setpoint(self, point, yaw=math.nan, velocity=None, acceleration=None):
        self.setpoint_pub.publish(TrajectorySetpoint(timestamp=self.get_clock().now().nanoseconds // 1000,
                                  position=[float(v) for v in point],
                                  velocity=[math.nan]*3 if velocity is None else [float(v) for v in velocity],
                                  acceleration=[math.nan]*3 if acceleration is None else [float(v) for v in acceleration],
                                  yaw=float(yaw), yawspeed=math.nan))

    def transition(self, kind, start, end):
        self.set_phase('TRANSITION_' + kind)
        self.plan = dict(active=True, kind=kind, id=f'{kind}:{self.phase_at:.6f}',
                         start=start.tolist(), end=end.tolist(), cross_track_m=self.cfg.transition_cross_track_m,
                         target_speed_mps=self.cfg.transition_airspeed_mps if kind == 'FRONT' else self.cfg.max_mc_entry_speed_mps)

    def approved(self):
        code, when = self.transition_ready
        return code == 'READY|' + self.plan['id'] and 0. <= self.now() - when <= self.cfg.sensor_timeout_s

    def follow(self, leg, pos):
        path = self.paths[leg]
        # Keep progress local so intersecting Dubins arcs cannot change the leg.
        first = max(0, self.progress - 2)
        end = min(self.progress + max(3, int(self.cfg.fw_lookahead_m / 2.)), len(path) - 1)
        starts = path[first:end, :2]
        edges = path[first+1:end+1, :2] - starts
        fractions = np.clip(np.sum((pos[:2] - starts) * edges, axis=1)
                            / np.sum(edges * edges, axis=1), 0., 1.)
        projections = starts + fractions[:, None] * edges
        distances = np.linalg.norm(projections - pos[:2], axis=1)
        nearest = int(np.argmin(distances))
        segment = first + nearest
        self.progress = max(self.progress, segment)
        if distances[nearest] > self.cfg.max_cross_track_m:
            self.fail('FW_CROSS_TRACK_EXCEEDED')
            return
        goal = self.waypoints[leg + 1]
        terminal = path[-1, :2] - path[-2, :2]
        terminal /= np.linalg.norm(terminal)
        delta = pos[:2] - goal[:2]
        passed = delta @ terminal >= 0 and abs(delta[0]*terminal[1] - delta[1]*terminal[0]) <= self.cfg.fw_finish_radius_m
        near_end = self.progress >= len(path)-12
        reached = np.linalg.norm(delta) <= self.cfg.fw_finish_radius_m or passed
        if (near_end or leg == 0) and reached:
            self.get_logger().info(f'WP{leg + 2} 통과 (경로 도달 조건 충족)')
            if leg == 0:
                self.set_phase('FW_WP3')
                self.follow(1, pos)
            else:
                self.transition('BACK', pos, self.waypoints[0])
            return
        edge = edges[nearest]
        tangent = edge / np.linalg.norm(edge)
        previous = path[max(0, segment - 1) + 1, :2] - path[max(0, segment - 1), :2]
        following = path[min(len(path) - 2, segment + 1) + 1, :2] - path[min(len(path) - 2, segment + 1), :2]
        cross = previous[0]*following[1] - previous[1]*following[0]
        angle = math.atan2(cross, previous @ following)
        span = np.linalg.norm(edge) + .5*(np.linalg.norm(previous) + np.linalg.norm(following))
        limit = 9.80665 * math.tan(math.radians(self.cfg.max_bank_deg)) / self.cfg.max_airspeed_mps**2
        curvature = float(np.clip(angle/span, -limit, limit))
        speed = self.cfg.cruise_airspeed_mps
        # PX4 inverts the normal acceleration cross product when decoding path curvature.
        normal = np.array([-tangent[1], tangent[0]])
        acceleration = None if abs(curvature) < 1e-6 else np.r_[-curvature * speed**2 * normal, 0.]
        yaw = math.nan
        if leg == 1 and segment >= len(path)-31:
            local = self.fresh('vehicle_local_position', self.cfg.sensor_timeout_s)
            if local is not None and math.hypot(local.vx,local.vy) > 3.:
                yaw = math.atan2(local.vy,local.vx)
        self.setpoint(np.r_[projections[nearest], goal[2]], yaw=yaw,
                      velocity=np.r_[speed*tangent, 0.], acceleration=acceleration)

    def mc_move(self, goal, dt):
        error = goal - self.mc_target
        distance = np.linalg.norm(error[:2])
        if distance > 0.:
            self.mc_target[:2] += error[:2] * min(1., self.cfg.mc_command_speed_xy_mps*dt/distance)
        self.mc_target[2] += np.clip(error[2], -self.cfg.mc_command_speed_z_mps*dt, self.cfg.mc_command_speed_z_mps*dt)

    def mc_brake(self, reference_z, current_z, velocity, heading, dt):
        # Capture the measured velocity at the FW/MC control handover. An
        # immediate zero-velocity request caused a saturated ~44 degree tilt.
        if self.brake_velocity is None:
            self.brake_velocity = velocity[:2].copy()
            self.brake_acceleration = np.zeros(2)
            self.brake_yaw = float(heading)
        else:
            speed = np.linalg.norm(self.brake_velocity)
            desired = -self.brake_velocity * min(1., self.cfg.mc_brake_deceleration_mps2 / max(speed, 1e-9))
            change = desired - self.brake_acceleration
            step = self.cfg.mc_brake_jerk_mps3 * dt
            self.brake_acceleration += change * min(1., step / max(np.linalg.norm(change), 1e-9))
            following = self.brake_velocity + self.brake_acceleration * dt
            if following @ self.brake_velocity < 0.:
                following[:] = 0.
                self.brake_acceleration[:] = 0.
            self.brake_velocity = following
        vz = float(np.clip(reference_z - current_z, -self.cfg.mc_command_speed_z_mps,
                           self.cfg.mc_command_speed_z_mps))
        # The mux requires a complete position, velocity or acceleration vector.
        self.setpoint([math.nan]*3, yaw=self.brake_yaw,
                      velocity=np.r_[self.brake_velocity, vz],
                      acceleration=np.r_[self.brake_acceleration, math.nan])

    def tick(self):
        now = self.now()
        dt, self.last_tick = min(max(now - self.last_tick, 0.), .1), now
        if self.phase == 'FAILED':
            # Keep the current corridor available until safety takes ownership.
            if not self.safety_owns_recovery and now - self.phase_at <= self.cfg.status_timeout_s:
                if self.plan is not None:
                    report = dict(self.plan, reference_z=float(self.waypoints[0, 2]))
                    self.plan_pub.publish(String(data=json.dumps(report)))
                self.state_pub.publish(String(data='FAILSAFE'))
            return
        active = self.phase not in ('WAIT_START', 'MISSION_DONE')
        self.status_pub.publish(String(data=self.phase))
        self.state_pub.publish(String(data='GENERATOR_OUTBOUND' if active else self.phase))
        self.source_pub.publish(String(data='GENERATOR' if active else 'HOLD'))
        if not active:
            return
        report = dict(self.plan or {'active': False}, reference_z=float(self.waypoints[0, 2]))
        self.plan_pub.publish(String(data=json.dumps(report)))
        local = self.fresh('vehicle_local_position', self.cfg.sensor_timeout_s)
        status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
        attitude = self.fresh('vehicle_attitude', self.cfg.sensor_timeout_s)
        if local is None or status is None or attitude is None or status.failsafe or self.frame(local) != self.reference:
            self.fail('TELEMETRY_INVALID_OR_PX4_FAILSAFE')
            return
        pos = self.position(local)
        velocity = np.array([local.vx, local.vy, local.vz], dtype=float)
        w, x, y, z = attitude.q
        roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        pitch = math.asin(float(np.clip(2*(w*y-z*x), -1., 1.)))
        height = self.origin[2] - pos[2]
        invalid_estimates = [name for name in ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid')
                             if not getattr(local, name)]
        if invalid_estimates:
            self.fail('ESTIMATOR_OR_FLIGHT_ENVELOPE|ESTIMATOR_INVALID:' + ','.join(invalid_estimates))
            return
        if not np.isfinite(np.r_[pos, velocity, local.heading, attitude.q]).all():
            self.fail('ESTIMATOR_OR_FLIGHT_ENVELOPE|NONFINITE_ESTIMATE')
            return
        if not -1. <= height <= self.cfg.max_altitude_m:
            self.fail(f'ESTIMATOR_OR_FLIGHT_ENVELOPE|HEIGHT_M:{height:.3f}')
            return
        distance = np.linalg.norm(pos[:2] - self.origin[:2])
        if distance > self.cfg.geofence_radius_m:
            self.fail(f'ESTIMATOR_OR_FLIGHT_ENVELOPE|GEOFENCE_M:{distance:.3f}')
            return
        if abs(roll) > math.radians(self.cfg.max_roll_deg) or abs(pitch) > math.radians(self.cfg.max_pitch_deg):
            self.fail(f'ESTIMATOR_OR_FLIGHT_ENVELOPE|ATTITUDE_DEG:{math.degrees(roll):.2f},{math.degrees(pitch):.2f}')
            return
        wp1 = self.waypoints[0]
        mc = status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING and not status.in_transition_mode
        fw = status.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING and not status.in_transition_mode
        armed = status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        age = now - self.phase_at
        limits = {'PRESTREAM': 30., 'TAKEOFF': self.cfg.preparation_timeout_s, 'ALIGN': 30.,
                  'TRANSITION_FRONT': self.cfg.front_transition_timeout_s, 'TRANSITION_BACK': self.cfg.back_transition_timeout_s,
                  'FW_WP2': self.cfg.path_timeout_s, 'FW_WP3': self.cfg.path_timeout_s,
                  'RETURN': self.cfg.path_timeout_s, 'LAND': 120.}
        if age > limits[self.phase] or (self.phase not in ('PRESTREAM', 'LAND') and (not armed or not offboard)):
            self.fail('PHASE_TIMEOUT_OR_OFFBOARD_LOST|' + self.phase)
            return
        air = self.fresh('airspeed_validated', self.cfg.sensor_timeout_s)
        valid_air = air is not None and air.airspeed_sensor_measurement_valid and air.selected_airspeed_index > 0
        arrived = np.linalg.norm(pos[:2]-wp1[:2]) < 1.5 and abs(pos[2]-wp1[2]) < .8 and np.linalg.norm(velocity) < .6
        if self.phase == 'PRESTREAM':
            self.setpoint(self.origin, self.start_yaw)
            code, when = self.safety_ready
            if mc and age >= 1.5 and code == 'READY' and 0. <= now-when <= self.cfg.sensor_timeout_s:
                if not offboard:
                    self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1., 6.)
                elif not armed:
                    self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.)
                else:
                    self.set_phase('TAKEOFF')
        elif self.phase == 'TAKEOFF':
            self.mc_move(wp1, dt)
            self.setpoint(self.mc_target, self.start_yaw if local.heading_good_for_control else math.nan)
            if self.stable(mc and arrived and local.heading_good_for_control):
                self.set_phase('ALIGN')
        elif self.phase == 'ALIGN':
            self.setpoint(wp1, self.heading)
            if self.stable(mc and arrived and valid_air and abs(wrap_pi(local.heading-self.heading)) < math.radians(self.cfg.preparation_yaw_tolerance_deg)):
                self.transition('FRONT', wp1, self.waypoints[1])
        elif self.phase == 'TRANSITION_FRONT':
            if abs(pos[2]-wp1[2]) > self.cfg.transition_max_altitude_error_m:
                self.fail('FRONT_ALTITUDE_ENVELOPE')
                return
            self.setpoint(wp1 if mc else self.waypoints[1], self.heading)
            if fw and valid_air and self.cfg.transition_airspeed_mps <= air.calibrated_airspeed_m_s <= self.cfg.max_airspeed_mps:
                self.plan = None
                self.set_phase('FW_WP2')
                self.progress = min(len(self.paths[0])-2, int(np.argmin(np.linalg.norm(self.paths[0][:, :2]-pos[:2], axis=1))))
                self.follow(0, pos)
            elif mc and self.approved():
                self.command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION, 4.)
        elif self.phase in ('FW_WP2', 'FW_WP3'):
            if not fw or abs(pos[2]-wp1[2]) > self.cfg.transition_max_altitude_error_m:
                self.fail('FW_MODE_OR_ALTITUDE_ENVELOPE')
            elif self.stable(not valid_air or not self.cfg.min_airspeed_mps <= air.calibrated_airspeed_m_s <= self.cfg.max_airspeed_mps):
                self.fail('FW_AIRSPEED_ENVELOPE')
            else:
                self.follow(int(self.phase == 'FW_WP3'), pos)
        elif self.phase == 'TRANSITION_BACK':
            if mc:
                self.mc_brake(wp1[2], pos[2], velocity, local.heading, dt)
                stopped = (np.linalg.norm(velocity[:2]) <= min(.5, self.cfg.max_mc_entry_speed_mps)
                           and np.linalg.norm(self.brake_velocity) <= .25)
                if self.stable(stopped):
                    self.plan = None
                    self.mc_target = pos.copy()
                    self.set_phase('RETURN')
            elif fw:
                # Preserve the WP3 approach line while DTC checks the corridor.
                wp3 = self.waypoints[2]
                line = wp1 - wp3
                direction = line / np.linalg.norm(line)
                projection = wp3 + ((pos - wp3) @ direction) * direction
                yaw = math.atan2(velocity[1],velocity[0])
                self.setpoint(projection, yaw=yaw, velocity=self.cfg.cruise_airspeed_mps * direction)
                lateral = -velocity[0]*math.sin(local.heading)+velocity[1]*math.cos(local.heading)
                aligned = (abs(lateral) <= 1. and abs(wrap_pi(yaw-local.heading)) < math.radians(3.)
                           and abs(roll) < math.radians(5.))
                alignment_stable = self.stable(aligned, .3)
                if self.approved() and alignment_stable:
                    self.command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION, 3.)
            else:
                # Supply a velocity reference before the MC controller takes
                # ownership. Match the current state while PX4 is blending;
                # start braking only after MC mode is confirmed.
                self.brake_velocity = None
                self.mc_brake(wp1[2], pos[2], velocity, local.heading, dt)
                self.brake_velocity = None
        elif self.phase == 'RETURN':
            self.mc_move(wp1, dt)
            self.setpoint(self.mc_target)
            if self.stable(mc and arrived):
                self.set_phase('LAND')
        elif self.phase == 'LAND':
            land = self.fresh('vehicle_land_detected', self.cfg.status_timeout_s)
            if not armed and land is not None and land.landed:
                self.set_phase('MISSION_DONE')
            elif status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.setpoint(wp1)
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)


def main(args=None):
    rclpy.init(args=args)
    node = MissionTestTR()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
