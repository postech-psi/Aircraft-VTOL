#!/usr/bin/env python3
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
                          VehicleLocalPosition, VehicleStatus, EstimatorStatusFlags, DebugArray)
from std_msgs.msg import String

from drone_control.datatypes import wrap_pi
from drone_control.px4_compat import airspeed_sensor_valid


def build_mission_paths(config):
    """Generate in the fixed body frame before flight, including end headings."""
    radius = config.field_radius_m
    if not 18 <= radius <= 25:
        raise ValueError('Field radius outside test range')
    start, land = np.array([4.,4.]), np.array([102.6,4.])
    right, left = np.array([73.6,33.9]), np.array([33.,33.9])
    d = right - start
    angle = math.atan2(d[1],d[0])-math.asin(radius/np.linalg.norm(d))
    def arc(center, first, last):
        t = np.linspace(first,last,math.ceil(radius*(last-first)/1.5)+1)
        return center + radius*np.column_stack((np.cos(t),np.sin(t)))
    def line(a,b):
        return np.linspace(a,b,math.ceil(np.linalg.norm(b-a)/1.5)+1)
    def local(points):
        return np.column_stack((points-start,np.full(len(points),-config.cruise_altitude_m)))
    first = arc(right,angle-math.pi/2,math.pi/2)
    second = arc(left,math.pi/2,3*math.pi/2-angle)
    approach = land-second[-1]
    entry = second[-1]+12.*approach/np.linalg.norm(approach)
    points = local(np.array([start,first[-1],entry,land,first[0]]))
    paths = [local(np.vstack((line(start,first[0])[:-1],first))),
             local(np.vstack((line(first[-1],second[0])[:-1],second,line(second[-1],entry)[1:])))]
    return points, paths


class MissionTestTR(Node):
    course_preview_segments = 0
    match_back_transition_pitch = False
    build_paths = staticmethod(build_mission_paths)
    field_start = (4., 4.)
    start_command = "START"

    def __init__(self):
        super().__init__('mission_test_tr')
        defaults = dict(field_radius_m=20., cruise_altitude_m=5., cruise_airspeed_mps=10., max_bank_deg=15.,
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
                        max_pitch_deg=35., simulation_mode=False, pwm_propulsion_mode=False, relaxed_aborts=False,
                        pwm_front_response_s=3., pwm_min_forward_gain_mps=.5)
        self.cfg = SimpleNamespace(**{k: self.declare_parameter(k, v).value for k, v in defaults.items()})
        self.body_points, self.body_paths = self.build_paths(self.cfg)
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
                         ('estimator_status_flags', EstimatorStatusFlags),
                         ('airspeed_validated', AirspeedValidated), ('vehicle_command_ack', VehicleCommandAck)]:
            self.create_subscription(cls, '/fmu/out/' + key,
                                     lambda msg, name=key: self.sample(name, msg), incoming)
        if self.cfg.pwm_propulsion_mode:
            self.create_subscription(DebugArray, '/fmu/out/debug_array', self.pwm_feedback, incoming)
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

    def ground_heading_ready(self, local, status):
        """Accept stable initial ground yaw without requiring in-flight mag alignment.

        This authorizes preparation only. PX4 still decides whether ARM is allowed;
        no forced arm or estimator-check override is sent.
        """
        self.start_pose_reason = 'HEADING_NOT_READY'
        if local is None or status is None:
            self.ground_yaw_since = None
            self.start_pose_reason = 'POSITION_OR_STATUS_MISSING'
            return False
        if (not math.isfinite(local.heading) or not math.isfinite(local.heading_var)
                or not 0. <= local.heading_var < math.radians(5.) ** 2):
            self.ground_yaw_since = None
            self.start_pose_reason = 'HEADING_VARIANCE_OR_VALUE_INVALID'
            return False
        if local.heading_good_for_control:
            self.start_pose_reason = ''
            return True
        land = self.fresh('vehicle_land_detected', self.cfg.status_timeout_s)
        flags = self.fresh('estimator_status_flags', self.cfg.status_timeout_s)
        ground = (land is not None and land.landed
                  and status.arming_state == VehicleStatus.ARMING_STATE_DISARMED
                  and status.is_vtol and not status.in_transition_mode and not status.failsafe
                  and status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING)
        initial_yaw = (flags is not None and flags.cs_yaw_align and flags.cs_tilt_align
                       and not flags.fs_bad_hdg and not flags.reject_yaw
                       and not flags.cs_mag_fault and not flags.cs_mag_field_disturbed
                       and (not flags.cs_mag_hdg or flags.cs_mag_heading_consistent))
        if not ground or not initial_yaw:
            self.ground_yaw_since = None
            self.start_pose_reason = ('GROUND_VTOL_MC_REQUIRED' if not ground
                                      else 'INITIAL_YAW_ESTIMATOR_NOT_READY')
            return False
        now = self.now()
        since = getattr(self, 'ground_yaw_since', None)
        previous = getattr(self, 'ground_yaw_reference', local.heading)
        change = math.atan2(math.sin(local.heading-previous), math.cos(local.heading-previous))
        if since is None or now < since or abs(change) > math.radians(3.):
            self.ground_yaw_since = now
            self.ground_yaw_reference = float(local.heading)
            self.start_pose_reason = 'GROUND_YAW_STABILIZING'
            return False
        if now-since < 1.:
            self.start_pose_reason = 'GROUND_YAW_STABILIZING'
            return False
        self.start_pose_reason = ''
        return True

    def start_pose_ready(self):
        local = self.fresh('vehicle_local_position', self.cfg.sensor_timeout_s)
        status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
        land = self.fresh('vehicle_land_detected', self.cfg.status_timeout_s)
        checks = (
            ('TELEMETRY_MISSING_OR_STALE', local is not None and status is not None and land is not None),
            ('NOT_LANDED', land is not None and land.landed),
            ('ARMED', status is not None and status.arming_state != VehicleStatus.ARMING_STATE_ARMED),
            ('PX4_FAILSAFE', status is not None and not status.failsafe),
            ('REQUIRE_VTOL_MC', status is not None and status.is_vtol and not status.in_transition_mode
             and status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING),
            ('POSITION_ESTIMATE_INVALID', local is not None and local.xy_valid and local.z_valid
             and np.isfinite(self.position(local)).all()))
        for reason, ok in checks:
            if not ok:
                self.ground_yaw_since = None
                self.start_pose_reason = reason
                return False
        return self.ground_heading_ready(local, status)

    def start(self, msg):
        if self.phase != 'WAIT_START' or msg.data.strip().upper() != self.start_command:
            return
        if not self.start_pose_ready():
            self.status_pub.publish(String(data='START_REJECTED_REQUIRE_VTOL_MC_DISARMED_GROUND_POSE'))
            return
        local = self.samples['vehicle_local_position'][0]
        self.safety_owns_recovery = False
        self.origin = self.position(local)
        self.reference = self.frame(local)
        self.start_yaw = float(local.heading)
        c, s = math.cos(self.start_yaw), math.sin(self.start_yaw)
        rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        self.waypoints = np.asarray(self.body_points) @ rotation.T + self.origin
        self.paths = [path @ rotation.T + self.origin for path in self.body_paths]
        self.forward = self.waypoints[4,:2] - self.origin[:2]
        self.forward /= np.linalg.norm(self.forward)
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

    def terminal_cross_track(self, leg):
        return self.cfg.fw_finish_radius_m

    def front_guidance(self, mc, wp1, pos, velocity):
        self.setpoint(wp1 if mc else self.waypoints[4], self.heading)
        return True

    def back_approach_target(self):
        return self.waypoints[3]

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
        # relaxed_aborts: performance-type stops are skipped (cross-track, airspeed
        # envelope, PWM response, phase timeouts). Field boundary, geofence, PX4
        # failsafe, attitude/height/altitude envelopes and telemetry checks stay.
        if distances[nearest] > self.cfg.max_cross_track_m and not self.cfg.relaxed_aborts:
            self.fail('FW_CROSS_TRACK_EXCEEDED')
            return
        goal = self.waypoints[leg + 1]
        terminal = path[-1, :2] - path[-2, :2]
        terminal /= np.linalg.norm(terminal)
        delta = pos[:2] - goal[:2]
        passed = delta @ terminal >= 0 and abs(delta[0]*terminal[1] - delta[1]*terminal[0]) <= self.terminal_cross_track(leg)
        near_end = self.progress >= len(path)-12
        reached = np.linalg.norm(delta) <= self.cfg.fw_finish_radius_m or passed
        if (near_end or leg == 0) and reached:
            self.get_logger().info(f'WP{leg + 2} 통과 (경로 도달 조건 충족)')
            if leg == 0:
                self.set_phase('FW_WP3')
                self.follow(1, pos)
            else:
                self.transition('BACK', pos, self.back_approach_target())
            return
        # Project roll-response lookahead onto the same path geometry as the tangent.
        preview = min(self.course_preview_segments,len(path)-2-segment)
        reference = projections[nearest] if not preview else (
            path[segment+preview,:2] + fractions[nearest] *
            (path[segment+preview+1,:2] - path[segment+preview,:2]))
        segment += preview
        edge = path[segment+1, :2] - path[segment, :2]
        tangent = edge / np.linalg.norm(edge)
        previous = path[max(0, segment - 1) + 1, :2] - path[max(0, segment - 1), :2]
        following = path[min(len(path) - 2, segment + 1) + 1, :2] - path[min(len(path) - 2, segment + 1), :2]
        cross = previous[0]*following[1] - previous[1]*following[0]
        angle = math.atan2(cross, previous @ following)
        span = np.linalg.norm(edge) + .5*(np.linalg.norm(previous) + np.linalg.norm(following))
        limit = 9.80665 * math.tan(math.radians(self.cfg.max_bank_deg)) / self.cfg.cruise_airspeed_mps**2
        curvature = float(np.clip(angle/span, -limit, limit))
        speed = self.cfg.cruise_airspeed_mps
        # PX4 inverts the normal acceleration cross product when decoding path curvature.
        normal = np.array([-tangent[1], tangent[0]])
        acceleration = None if abs(curvature) < 1e-6 else np.r_[-curvature * speed**2 * normal, 0.]
        yaw = math.atan2(tangent[1], tangent[0])
        self.setpoint(np.r_[reference, goal[2]], yaw=yaw,
                      velocity=np.r_[speed*tangent, 0.], acceleration=acceleration)

    def minimum_fw_speed(self):
        return self.cfg.min_airspeed_mps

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
        if self.match_back_transition_pitch and self.fresh(
                'vehicle_status', self.cfg.status_timeout_s).in_transition_mode:
            attitude = self.fresh('vehicle_attitude', self.cfg.sensor_timeout_s)
            if attitude is not None:
                w, x, y, z = attitude.q
                pitch = math.asin(float(np.clip(2*(w*y-z*x), -1., 1.)))
                decel = float(np.clip(9.80665*math.tan(pitch), 0., self.cfg.mc_brake_deceleration_mps2))
                self.brake_acceleration = -decel * np.array([math.cos(heading), math.sin(heading)])
        # The mux requires a complete position, velocity or acceleration vector.
        self.setpoint([math.nan]*3, yaw=self.brake_yaw,
                      velocity=np.r_[self.brake_velocity, vz],
                      acceleration=np.r_[self.brake_acceleration, math.nan])

    def pwm_feedback(self, msg):
        if msg.id == 38101:
            self.sample('pwm_feedback', msg)

    def pwm_front_response_ok(self, velocity):
        if not self.cfg.pwm_propulsion_mode or self.cfg.relaxed_aborts:
            return True
        feedback = self.fresh('pwm_feedback', self.cfg.sensor_timeout_s)
        now = self.now()
        if feedback is None or not math.isfinite(float(feedback.data[4])):
            return True  # Safety separately rejects stale DTC feedback.
        forward_speed = float(velocity[:2] @ self.forward)
        if feedback.data[4] < .15 or forward_speed >= self.cfg.transition_airspeed_mps-.5:
            self.pwm_response_since = None
            return True
        since = getattr(self, 'pwm_response_since', None)
        if since is None or now < since:
            self.pwm_response_since = now
            self.pwm_response_speed = forward_speed
        elif now-since >= self.cfg.pwm_front_response_s:
            if forward_speed-self.pwm_response_speed < self.cfg.pwm_min_forward_gain_mps:
                self.fail('PWM_FORWARD_RESPONSE_INSUFFICIENT')
                return False
            self.pwm_response_since = now
            self.pwm_response_speed = forward_speed
        return True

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
        reported = ('WAIT_TELEMETRY|' + getattr(self, 'start_pose_reason', 'POSE_NOT_READY')
                    if self.phase == 'WAIT_START' and not self.start_pose_ready() else self.phase)
        self.status_pub.publish(String(data=reported))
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
        c,s = math.cos(self.start_yaw), math.sin(self.start_yaw)
        n,e = pos[:2]-self.origin[:2]
        if not (0 <= self.field_start[0]+c*n+s*e <= 106.6 and 0 <= self.field_start[1]-s*n+c*e <= 66.9):
            self.fail('FIELD_BOUNDARY_EXCEEDED')
            return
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
        wp1 = self.waypoints[3] if self.phase in ('RETURN','LAND') else self.waypoints[0]
        mc = status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING and not status.in_transition_mode
        fw = status.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING and not status.in_transition_mode
        armed = status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        age = now - self.phase_at
        limits = {'PRESTREAM': 30., 'TAKEOFF': self.cfg.preparation_timeout_s, 'ALIGN': 30.,
                  'TRANSITION_FRONT': self.cfg.front_transition_timeout_s, 'TRANSITION_BACK': self.cfg.back_transition_timeout_s,
                  'FW_WP2': self.cfg.path_timeout_s, 'FW_WP3': self.cfg.path_timeout_s,
                  'RETURN': self.cfg.path_timeout_s, 'LAND': 120.}
        timed_out = age > limits[self.phase] and not (
            self.cfg.relaxed_aborts and self.phase not in ('PRESTREAM', 'LAND'))
        if timed_out or (self.phase not in ('PRESTREAM', 'LAND') and (not armed or not offboard)):
            self.fail('PHASE_TIMEOUT_OR_OFFBOARD_LOST|' + self.phase)
            return
        air = self.fresh('airspeed_validated', self.cfg.sensor_timeout_s)
        valid_air = air is not None and airspeed_sensor_valid(air)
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
            if self.stable(mc and arrived and (valid_air or self.cfg.relaxed_aborts) and abs(wrap_pi(local.heading-self.heading)) < math.radians(self.cfg.preparation_yaw_tolerance_deg)):
                self.transition('FRONT', wp1, self.waypoints[4])
        elif self.phase == 'TRANSITION_FRONT':
            if not self.pwm_front_response_ok(velocity):
                return
            if abs(pos[2]-wp1[2]) > self.cfg.transition_max_altitude_error_m:
                self.fail('FRONT_ALTITUDE_ENVELOPE')
                return
            front_ready = self.front_guidance(mc, wp1, pos, velocity)
            if fw and (self.cfg.relaxed_aborts or valid_air and self.cfg.transition_airspeed_mps <= air.calibrated_airspeed_m_s <= self.cfg.max_airspeed_mps):
                self.plan = None
                self.set_phase('FW_WP2')
                self.progress = min(len(self.paths[0])-2, int(np.argmin(np.linalg.norm(self.paths[0][:, :2]-pos[:2], axis=1))))
                self.follow(0, pos)
            elif mc and front_ready and self.approved():
                self.command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION, 4.)
        elif self.phase in ('FW_WP2', 'FW_WP3'):
            if not fw or abs(pos[2]-wp1[2]) > self.cfg.transition_max_altitude_error_m:
                self.fail('FW_MODE_OR_ALTITUDE_ENVELOPE')
            elif not self.cfg.relaxed_aborts and self.stable(not valid_air or not self.minimum_fw_speed() <= air.calibrated_airspeed_m_s <= self.cfg.max_airspeed_mps):
                self.fail(f'FW_AIRSPEED_ENVELOPE|valid={valid_air}|CAS={air.calibrated_airspeed_m_s if air else math.nan:.2f}|min={self.minimum_fw_speed():.2f}')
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
                wp3 = getattr(self, 'brake_start', self.waypoints[2])
                line = self.back_approach_target() - wp3
                direction = line / np.linalg.norm(line)
                projection = wp3 + ((pos - wp3) @ direction) * direction
                yaw = math.atan2(velocity[1],velocity[0])
                self.setpoint(projection, yaw=math.atan2(direction[1], direction[0]), velocity=self.cfg.cruise_airspeed_mps * direction)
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
                if not self.match_back_transition_pitch:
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

if __name__ == '__main__':
    main()
