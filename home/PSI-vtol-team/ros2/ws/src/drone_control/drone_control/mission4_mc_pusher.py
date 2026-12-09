#!/usr/bin/env python3
"""Mission 4: multicopter straight-line test with pusher assist.

PX4 stays in multicopter mode for the whole flight. No VTOL transition
command is ever sent. The Jetson only asks the multicopter to move forward;
whether the pusher helps is decided by the PX4 firmware (VT_PSI_MC_ONLY=1 and
VT_FWD_THRUST_EN). With the pusher off this is a plain multicopter test.

Flight:
  PRESTREAM  stream a hold setpoint, wait for safety READY, Offboard, arm
  TAKEOFF    climb slowly to the test altitude
  HOVER      hold still for hover_check_s
  FORWARD    step the forward speed up through speed_steps_mps, slowly
  BRAKE      ramp the speed back to zero
  SETTLE     hold the stop point
  RETURN     (optional) fly back to the start point at return_speed_mps
  LAND       PX4 NAV_LAND

Any abort (pilot /mission/abort, too much tilt, altitude or cross-track
error, no forward progress) goes to BRAKE and then LAND where it stopped.
PX4 Offboard loss and the safety node's emergency take priority over this
node: it then stops publishing and leaves the vehicle to them.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import (TrajectorySetpoint, VehicleAttitude, VehicleCommand,
                          VehicleCommandAck, VehicleLandDetected, VehicleLocalPosition,
                          VehicleStatus)
from std_msgs.msg import String


ACTIVE = ('PRESTREAM', 'TAKEOFF', 'HOVER', 'FORWARD', 'BRAKE', 'SETTLE', 'RETURN', 'LAND')


class Mission4McPusher(Node):

    def __init__(self):
        super().__init__('mission4_mc_pusher')
        defaults = dict(
            altitude_m=5.0,                 # test height above the start point
            climb_speed_mps=0.6,
            hover_check_s=3.0,              # still hover before moving forward
            speed_steps_mps=[1.0, 2.0, 3.0, 4.0],
            step_hold_s=4.0,                # time at each speed step
            reach_fraction=0.85,            # hold starts once the vehicle flies this fraction of the step
            step_reach_timeout_s=8.0,       # ...or after this long, if it never gets there
            acceleration_mps2=0.5,          # speed-up rate (and slow-down if brake_deceleration_mps2 is 0)
            brake_deceleration_mps2=0.0,    # BRAKE rate; 0 = acceleration_mps2
            hold_last_until_limit=False,    # keep the last step speed until the distance limit brakes
            step_holds_s=[-1.0],            # per-step hold times; [-1] = step_hold_s for every step
            max_forward_distance_m=60.0,    # brake early enough to stop before this
            stop_margin_m=5.0,
            settle_s=2.0,
            return_to_start=False,
            return_speed_mps=1.5,
            max_lead_m=3.0,                 # reference never runs further ahead than this
            no_progress_s=6.0,              # abort if the vehicle cannot follow for this long
            max_tilt_deg=30.0,
            max_altitude_error_m=1.5,
            max_cross_track_m=5.0,
            violation_confirm_s=0.5,
            telemetry_timeout_s=0.5,
            status_timeout_s=1.5,
            prestream_timeout_s=30.0,
            takeoff_timeout_s=40.0,
            land_timeout_s=60.0,
            use_sim_time=False,
        )
        for name, value in defaults.items():
            if name != 'use_sim_time':
                self.declare_parameter(name, value)
        p = {name: self.get_parameter(name).value for name in defaults if name != 'use_sim_time'}
        self.cfg = type('Config', (), p)
        steps = [float(v) for v in self.cfg.speed_steps_mps]
        if not steps or any(not 0.0 < v <= 8.0 for v in steps):
            raise ValueError('speed_steps_mps must be in (0, 8] m/s')
        self.steps = steps
        holds = [float(v) for v in self.cfg.step_holds_s]
        if holds == [-1.0]:
            holds = [float(self.cfg.step_hold_s)] * len(steps)
        if len(holds) != len(steps) or any(h < 0.0 for h in holds):
            raise ValueError('step_holds_s needs one hold time >= 0 per speed step')
        self.holds = holds
        self.brake_rate = float(self.cfg.brake_deceleration_mps2) or float(self.cfg.acceleration_mps2)
        if not 0.0 < self.brake_rate <= 3.0:
            raise ValueError('brake_deceleration_mps2 must be in (0, 3]')
        if self.cfg.acceleration_mps2 <= 0 or self.cfg.altitude_m < 1.0:
            raise ValueError('acceleration_mps2 must be > 0 and altitude_m >= 1')

        self.phase = 'WAIT_START'
        self.phase_at = self.now()
        self.last_tick = self.now()
        self.samples = {}
        self.stamps = {}
        self.safety_ready_at = -math.inf
        self.safety_emergency = False
        self.last_command_at = {}
        self.abort_reason = ''
        self.violation_since = {}
        self.origin = None
        self.heading = 0.0
        self.forward = np.array([1.0, 0.0])
        self.target = None          # position reference [x, y, z]
        self.along = 0.0            # reference distance along the line
        self.speed = 0.0            # commanded forward speed
        self.step_index = 0
        self.step_at = 0.0
        self.step_ramped_at = 0.0
        self.holding_last = False
        self.progress_bad_since = None

        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        out = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, cls in (('vehicle_status', VehicleStatus),
                         ('vehicle_local_position', VehicleLocalPosition),
                         ('vehicle_attitude', VehicleAttitude),
                         ('vehicle_land_detected', VehicleLandDetected),
                         ('vehicle_command_ack', VehicleCommandAck)):
            self.create_subscription(cls, '/fmu/out/' + key,
                                     lambda msg, k=key: self.on_sample(k, msg), sensor)
        self.create_subscription(String, '/mission/start', self.on_start, 10)
        self.create_subscription(String, '/mission/abort', self.on_abort, 10)
        self.create_subscription(String, '/safety/ready', self.on_safety_ready, 10)
        self.create_subscription(String, '/safety_monitor/status', self.on_safety_status, 10)
        self.status_pub = self.create_publisher(String, '/mission4/status', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.source_pub = self.create_publisher(String, '/setpoint_mux/source', 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/generator_tracking/trajectory_setpoint', out)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', out)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            'Mission 4 (MC + pusher assist) ready: steps %s m/s, holds %s s, brake %.1f m/s², %.1f m, max %.0f m'
            % (self.steps, self.holds, self.brake_rate, self.cfg.altitude_m, self.cfg.max_forward_distance_m))
        self.get_logger().info('Pusher assist needs VT_PSI_MC_ONLY=1 and VT_FWD_THRUST_EN on the '
                               'Pixhawk; otherwise this flies as a plain multicopter.')

    # ------------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_sample(self, key, msg):
        if msg.timestamp <= self.stamps.get(key, 0):
            return
        self.stamps[key] = msg.timestamp
        self.samples[key] = (msg, self.now())
        if (key == 'vehicle_command_ack' and self.phase in ACTIVE
                and msg.command in (VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM)
                and msg.result not in (0, 1, 5)):
            self.get_logger().error(f'PX4 rejected command {msg.command}: result {msg.result}')

    def fresh(self, key, timeout):
        value, at = self.samples.get(key, (None, -math.inf))
        return value if 0.0 <= self.now() - at <= timeout else None

    def on_safety_ready(self, msg):
        if msg.data.strip().upper() == 'READY':
            self.safety_ready_at = self.now()

    def on_safety_status(self, msg):
        code = msg.data.split('|', 1)[0]
        if code.startswith('EMERGENCY_') and self.phase in ACTIVE:
            self.safety_emergency = True
            self.get_logger().error('Safety emergency active, handing over: ' + msg.data)
            self.set_phase('HANDED_OVER')

    def on_abort(self, msg):
        reason = msg.data.strip() or 'ABORT'
        if self.phase == 'PRESTREAM':
            self.set_phase('WAIT_START')
        elif self.phase in ('TAKEOFF', 'HOVER', 'FORWARD', 'SETTLE', 'RETURN'):
            self.abort(reason)

    def ground_ready(self):
        local = self.fresh('vehicle_local_position', self.cfg.telemetry_timeout_s)
        status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
        land = self.fresh('vehicle_land_detected', self.cfg.status_timeout_s)
        return (local is not None and status is not None and land is not None and land.landed
                and status.arming_state != VehicleStatus.ARMING_STATE_ARMED and not status.failsafe
                and status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING
                and not status.in_transition_mode and local.xy_valid and local.z_valid
                and math.isfinite(local.heading))

    def on_start(self, msg):
        if self.phase != 'WAIT_START' or msg.data.strip().upper() not in ('START', '4'):
            return
        if not self.ground_ready():
            self.status_pub.publish(String(data='START_REJECTED_NEED_DISARMED_MC_ON_GROUND'))
            return
        local = self.samples['vehicle_local_position'][0]
        self.origin = np.array([local.x, local.y, local.z], dtype=float)
        self.heading = float(local.heading)
        self.forward = np.array([math.cos(self.heading), math.sin(self.heading)])
        self.target = self.origin.copy()
        self.along = self.speed = 0.0
        self.step_index = 0
        self.abort_reason = ''
        self.safety_emergency = False
        self.violation_since = {}
        self.progress_bad_since = None
        self.get_logger().info('START: heading %.1f deg' % math.degrees(self.heading))
        self.set_phase('PRESTREAM')

    # ----------------------------------------------------------------- helpers
    def set_phase(self, phase):
        self.phase = phase
        self.phase_at = self.now()
        self.get_logger().info('phase ' + phase + (' (' + self.abort_reason + ')' if self.abort_reason
                                                   and phase in ('BRAKE', 'LAND') else ''))

    def abort(self, reason):
        if self.abort_reason:
            return
        self.abort_reason = reason
        self.get_logger().error('ABORT: ' + reason)
        self.status_pub.publish(String(data='ABORT|' + reason))
        self.set_phase('BRAKE' if self.phase == 'FORWARD' or self.speed > 0.05 else 'SETTLE')

    def command(self, command, param1=0.0, param2=0.0, retry_s=1.0):
        now = self.now()
        if now - self.last_command_at.get(command, -math.inf) < retry_s:
            return
        self.last_command_at[command] = now
        self.command_pub.publish(VehicleCommand(
            timestamp=self.get_clock().now().nanoseconds // 1000, command=command,
            param1=float(param1), param2=float(param2), target_system=1, target_component=1,
            source_system=1, source_component=1, from_external=True))

    def publish_setpoint(self, position, velocity=None):
        self.setpoint_pub.publish(TrajectorySetpoint(
            timestamp=self.get_clock().now().nanoseconds // 1000,
            position=[float(v) for v in position],
            velocity=[math.nan] * 3 if velocity is None else [float(v) for v in velocity],
            acceleration=[math.nan] * 3, yaw=float(self.heading), yawspeed=math.nan))

    def confirmed(self, name, bad):
        """True once `bad` has held for violation_confirm_s."""
        if not bad:
            self.violation_since.pop(name, None)
            return False
        start = self.violation_since.setdefault(name, self.now())
        return self.now() - start >= self.cfg.violation_confirm_s

    def ramp_speed(self, goal, dt, rate=None):
        step = (rate or self.cfg.acceleration_mps2) * dt
        self.speed += float(np.clip(goal - self.speed, -step, step))

    def advance_reference(self, pos, dt):
        """Move the reference along the line, never too far ahead of the vehicle."""
        vehicle_along = float((pos[:2] - self.origin[:2]) @ self.forward)
        self.along = min(self.along + self.speed * dt, vehicle_along + self.cfg.max_lead_m)
        self.along = max(self.along, 0.0)
        self.target[:2] = self.origin[:2] + self.along * self.forward
        self.target[2] = self.origin[2] - self.cfg.altitude_m
        return vehicle_along

    # -------------------------------------------------------------------- loop
    def tick(self):
        now = self.now()
        dt, self.last_tick = min(max(now - self.last_tick, 0.0), 0.1), now
        status_text = self.phase if self.phase != 'WAIT_START' or self.ground_ready() else 'WAIT_TELEMETRY'
        # The mission router waits for WAIT_START from this node before sending START.
        self.status_pub.publish(String(data=status_text))
        active = self.phase in ACTIVE
        self.state_pub.publish(String(data='GENERATOR_OUTBOUND' if active else self.phase))
        if not active:
            self.source_pub.publish(String(data='HOLD'))
            return
        self.source_pub.publish(String(data='GENERATOR'))

        local = self.fresh('vehicle_local_position', self.cfg.telemetry_timeout_s)
        status = self.fresh('vehicle_status', self.cfg.status_timeout_s)
        attitude = self.fresh('vehicle_attitude', self.cfg.telemetry_timeout_s)
        if local is None or status is None or attitude is None:
            # Stop streaming: the mux sends nothing and PX4's Offboard-loss failsafe acts.
            self.get_logger().error('Telemetry lost; leaving the vehicle to PX4 failsafe')
            self.set_phase('HANDED_OVER')
            return
        pos = np.array([local.x, local.y, local.z], dtype=float)
        vel = np.array([local.vx, local.vy, local.vz], dtype=float)
        armed = status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        mc = (status.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING
              and not status.in_transition_mode)
        age = now - self.phase_at

        if self.phase not in ('PRESTREAM', 'LAND') and (not armed or not offboard):
            self.get_logger().error('Offboard or arming lost in %s; PX4 owns the vehicle' % self.phase)
            self.set_phase('HANDED_OVER')
            return
        if not mc:
            self.get_logger().error('PX4 left multicopter mode; this mission never transitions')
            self.set_phase('HANDED_OVER')
            return

        # Few, deliberately loose flight checks (only while airborne).
        if self.phase in ('HOVER', 'FORWARD', 'SETTLE', 'RETURN') and not self.abort_reason:
            w, x, y, z = attitude.q
            roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
            pitch = math.asin(float(np.clip(2 * (w * y - z * x), -1.0, 1.0)))
            tilt = math.degrees(max(abs(roll), abs(pitch)))
            if self.confirmed('tilt', tilt > self.cfg.max_tilt_deg):
                self.abort(f'TILT_{tilt:.0f}DEG')
            alt_error = abs(pos[2] - (self.origin[2] - self.cfg.altitude_m))
            if self.confirmed('altitude', alt_error > self.cfg.max_altitude_error_m):
                self.abort(f'ALTITUDE_ERROR_{alt_error:.1f}M')
            offset = pos[:2] - self.origin[:2]
            cross = abs(offset[0] * self.forward[1] - offset[1] * self.forward[0])
            if self.phase != 'RETURN' and self.confirmed('cross', cross > self.cfg.max_cross_track_m):
                self.abort(f'CROSS_TRACK_{cross:.1f}M')

        if self.phase == 'PRESTREAM':
            self.publish_setpoint(self.origin)
            ready = 0.0 <= now - self.safety_ready_at <= 1.5
            if age > self.cfg.prestream_timeout_s:
                self.get_logger().error('PRESTREAM timeout (safety READY / Offboard / arm)')
                self.set_phase('WAIT_START')
            elif age >= 1.5 and ready:
                if not offboard:
                    self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                elif not armed:
                    self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                else:
                    self.set_phase('TAKEOFF')

        elif self.phase == 'TAKEOFF':
            goal_z = self.origin[2] - self.cfg.altitude_m
            step = self.cfg.climb_speed_mps * dt
            self.target[2] += float(np.clip(goal_z - self.target[2], -step, step))
            self.publish_setpoint(self.target)
            if abs(pos[2] - goal_z) < 0.3 and abs(vel[2]) < 0.3 and abs(self.target[2] - goal_z) < 1e-3:
                self.set_phase('HOVER')
            elif age > self.cfg.takeoff_timeout_s:
                self.abort('TAKEOFF_TIMEOUT')

        elif self.phase == 'HOVER':
            self.publish_setpoint(self.target)
            if age >= self.cfg.hover_check_s and not self.abort_reason:
                self.step_index, self.step_at, self.step_ramped_at = 0, now, now
                self.holding_last = False
                self.get_logger().info('forward step 1: %.1f m/s' % self.steps[0])
                self.set_phase('FORWARD')

        elif self.phase == 'FORWARD':
            goal = self.steps[self.step_index]
            self.ramp_speed(goal, dt)
            vehicle_along = self.advance_reference(pos, dt)
            ground_speed = float(vel[:2] @ self.forward)
            # Hold time counts from the vehicle (not only the reference) reaching the step speed,
            # so a slow vehicle gets time to catch up instead of skipping through the steps.
            reached = (abs(self.speed - goal) < 1e-3
                       and (ground_speed >= self.cfg.reach_fraction * goal
                            or now - self.step_ramped_at >= self.cfg.step_reach_timeout_s))
            if abs(self.speed - goal) >= 1e-3:
                self.step_ramped_at = now
            brake_distance = max(self.speed, ground_speed) ** 2 / (2 * self.brake_rate)
            if vehicle_along + brake_distance + self.cfg.stop_margin_m >= self.cfg.max_forward_distance_m:
                self.get_logger().info('distance limit: braking at %.1f m, step %.1f m/s, actual %.2f m/s'
                                       % (vehicle_along, goal, ground_speed))
                self.set_phase('BRAKE')
            elif not reached:
                self.step_at = now
            elif now - self.step_at >= self.holds[self.step_index]:
                if not self.holding_last:
                    self.get_logger().info('step %.1f m/s held: actual %.2f m/s at %.1f m'
                                           % (goal, ground_speed, vehicle_along))
                if self.step_index + 1 < len(self.steps):
                    self.step_index += 1
                    self.step_at = self.step_ramped_at = now
                    self.get_logger().info('forward step %d: %.1f m/s'
                                           % (self.step_index + 1, self.steps[self.step_index]))
                elif self.cfg.hold_last_until_limit:
                    if not self.holding_last:
                        self.holding_last = True
                        self.get_logger().info('last step held: keeping %.1f m/s until the distance limit' % goal)
                else:
                    self.get_logger().info('all speed steps done at %.1f m' % vehicle_along)
                    self.set_phase('BRAKE')
            if self.phase == 'BRAKE':
                # Brake from what the vehicle actually flies, not from a reference it never reached.
                self.speed = min(self.speed, max(ground_speed, 0.0))
            slow = self.speed > 0.5 and ground_speed < 0.3 * self.speed
            if slow:
                self.progress_bad_since = self.progress_bad_since or now
                if now - self.progress_bad_since >= self.cfg.no_progress_s:
                    self.abort('NO_FORWARD_PROGRESS_CHECK_PUSHER_PARAMS')
            else:
                self.progress_bad_since = None
            self.publish_setpoint(self.target, np.r_[self.speed * self.forward, 0.0])

        elif self.phase == 'BRAKE':
            self.ramp_speed(0.0, dt, self.brake_rate)
            self.advance_reference(pos, dt)
            self.publish_setpoint(self.target, np.r_[self.speed * self.forward, 0.0])
            if self.speed <= 1e-3:
                self.target[:2] = pos[:2] if self.abort_reason else self.target[:2]
                self.set_phase('SETTLE')

        elif self.phase == 'SETTLE':
            self.publish_setpoint(self.target)
            if age >= self.cfg.settle_s and np.linalg.norm(vel[:2]) < 0.5:
                if self.cfg.return_to_start and not self.abort_reason:
                    self.set_phase('RETURN')
                else:
                    self.set_phase('LAND')

        elif self.phase == 'RETURN':
            home = np.r_[self.origin[:2], self.origin[2] - self.cfg.altitude_m]
            error = home[:2] - self.target[:2]
            distance = float(np.linalg.norm(error))
            step = self.cfg.return_speed_mps * dt
            if distance > step:
                self.target[:2] += error / distance * step
            else:
                self.target[:2] = home[:2]
            self.publish_setpoint(self.target)
            if np.linalg.norm(pos[:2] - home[:2]) < 1.0 and np.linalg.norm(vel[:2]) < 0.5:
                self.set_phase('LAND')

        elif self.phase == 'LAND':
            land = self.fresh('vehicle_land_detected', self.cfg.status_timeout_s)
            if not armed and land is not None and land.landed:
                self.get_logger().info('landed and disarmed')
                self.set_phase('MISSION_DONE')
            elif status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.publish_setpoint(self.target)
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            elif age > self.cfg.land_timeout_s:
                self.get_logger().error('LAND taking long; PX4 LAND still active')


def main(args=None):
    rclpy.init(args=args)
    node = Mission4McPusher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
