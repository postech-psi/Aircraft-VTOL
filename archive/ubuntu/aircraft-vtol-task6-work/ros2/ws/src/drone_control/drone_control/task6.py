"""One VTOL cornering sortie using the team's generator and safety interfaces."""
import json
import math

import numpy as np
import rclpy
from px4_msgs.msg import VehicleCommand, VehicleLandDetected, VehicleStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from .clock_utils import node_time_s
from .field_route import build_field_route as corner_route, straight_distance_available
from .generator_tracking import MissionController, VTOLMissionManager, _ControlState
from .supervision import MissionManager, MissionState

WAYPOINT_RADIUS_M = 12.0
WAYPOINT_ALTITUDE_ERROR_M = 3.0
ROLL_IN_MIN_SPEED_MPS = 2.8
ROLL_IN_MAX_DISTANCE_M = 25.0
ROLL_IN_SPEED_MPS = 3.6
ROLL_IN_READY_TIME_S = 0.45
ROLL_IN_ACCELERATION_MPS2 = 1.3
BACK_MAX_STAGING_OVERRUN_M = 15.0
BACK_MAX_YAW_ERROR_DEG = 4.0
BACK_MAX_ROLL_DEG = 4.0
BACK_MAX_LATERAL_SPEED_MPS = 0.8
RETURN_ROLL_OUT_LEAD_M = 4.0


class CorneringController(MissionController):
    def __init__(self, config):
        self.hits = 0
        self.events = []
        self.roll_in_started = None
        super().__init__(config, route_builder=corner_route)

    def prepare_route(self, telemetry, now):
        if self.returning:
            self.fail('TASK6_FIELD_REVERSE_ROUTE_NOT_CONFIGURED', now, telemetry)
            return
        super().prepare_route(telemetry, now)

    def enter(self, state, now, telemetry):
        super().enter(state, now, telemetry)
        event = {_ControlState.FOLLOW_FW: 'FW_ESTABLISHED',
                 _ControlState.MC_APPROACH: 'MC_ESTABLISHED'}.get(state)
        if event and telemetry.position is not None:
            self.events.append(dict(event=event, sim_time_s=now, position_ned_m=telemetry.position.tolist()))

    def preparation_ready(self, aligned, now, telemetry):
        # At hover the simulated differential pressure repeatedly crosses zero. Establish
        # a low, positive airspeed in MC mode before asking the safety monitor for FW clearance.
        if self.roll_in_started is None:
            if self.stable(aligned, now):
                self.roll_in_started = now
                self.stable_since = None
            return False
        offset = telemetry.position - self.stage
        along = float(offset[:2] @ self.direction)
        if along > ROLL_IN_MAX_DISTANCE_M:
            self.fail('TASK6_ROLL_IN_DISTANCE_EXCEEDED', now, telemetry)
            return False
        forward_speed = float(telemetry.velocity[:2] @ self.direction)
        lateral_speed = np.linalg.norm(telemetry.velocity[:2] - forward_speed * self.direction)
        desired_yaw = math.atan2(self.direction[1], self.direction[0])
        ready = (abs(offset[2]) <= self.cfg.arrival_z_m and lateral_speed < 1.0
                 and abs(math.remainder(telemetry.yaw - desired_yaw, 2 * math.pi))
                 < math.radians(self.cfg.preparation_yaw_tolerance_deg)
                 and forward_speed >= ROLL_IN_MIN_SPEED_MPS
                 and telemetry.valid_airspeed(now, self.cfg.sensor_timeout_s))
        if not ready:
            self.stable_since = None
            return False
        if self.stable_since is None:
            self.stable_since = now
        return now - self.stable_since >= ROLL_IN_READY_TIME_S

    def _rolling_target(self, now, telemetry):
        if telemetry.in_transition:
            along = float((telemetry.position[:2] - self.stage[:2]) @ self.direction) + 5.0
        else:
            # A timed ramp keeps assessment inputs steady before PX4 starts the transition.
            elapsed = max(0.0, now - self.roll_in_started)
            ramp_time = min(elapsed, ROLL_IN_SPEED_MPS / ROLL_IN_ACCELERATION_MPS2)
            along = (0.5 * ROLL_IN_ACCELERATION_MPS2 * ramp_time**2
                     + ROLL_IN_SPEED_MPS * (elapsed - ramp_time))
        target = self.stage.copy()
        corridor = (self.front_transition_end()[:2] - self.stage[:2]) @ self.direction
        target[:2] += self.direction * min(along, corridor)
        return target

    def preparation_target(self, now, dt, telemetry):
        if self.roll_in_started is None:
            return super().preparation_target(now, dt, telemetry)
        return self._rolling_target(now, telemetry)

    def front_transition_target(self, now, telemetry):
        if not telemetry.fw():
            return self._rolling_target(now, telemetry)
        along = float((telemetry.position[:2] - self.stage[:2]) @ self.direction)
        # Keep the front-transition witness on its straight corridor
        # until the team controller has observed established fixed-wing flight.
        target = self.stage.copy()
        target[:2] += self.direction * (along + self.cfg.fw_lookahead_m)
        return target

    def front_transition_ready(self, telemetry, now):
        # Airspeed can already be stable before the PX4 mode report changes.
        # Still require confirmed FW mode before accepting a corner setpoint.
        entering_fw = telemetry.in_transition and telemetry.transition_to_fw
        stable_speed = self.stable(
            (entering_fw or telemetry.fw()) and self.airspeed_ok(telemetry, now), now
        )
        return stable_speed and telemetry.fw()

    def front_transition_end(self):
        if self.origin is None:
            return super().front_transition_end()
        return self._field_transition_end(self.stage, math.inf)

    def front_altitude_ok(self, z):
        return -2.5 <= z - self.transition_z <= self.front_altitude_limit()

    def back_transition_end(self, start, corridor_length_m):
        return self._field_transition_end(start, corridor_length_m)

    def return_tangent(self):
        tangent = self.route[-1, :2] - self.route[-2, :2]
        return tangent / np.linalg.norm(tangent)

    def _field_transition_end(self, start, corridor_length_m):
        available = straight_distance_available(
            start[:2] - self.origin[:2], self.direction, self.cfg.transition_cross_track_m
        )
        return super().back_transition_end(start, min(available, corridor_length_m))

    def forward_target(self, telemetry):
        target = super().forward_target(telemetry)
        if self.origin is None:
            return target
        available = straight_distance_available(
            telemetry.position[:2] - self.origin[:2], self.direction, 0.0
        )
        if np.linalg.norm(target[:2] - telemetry.position[:2]) > available:
            target[:2] = telemetry.position[:2] + self.direction * available
        return target

    def fw_route_finished(self, finished, now, telemetry):
        if self.hits < 2:
            # The parent calls its four anchors WP2..WP5. The middle two are task 6's WP1 and WP2.
            target = self.waypoint(('WP3', 'WP4')[self.hits])
            offset = telemetry.position - target
            distance = float(np.linalg.norm(offset[:2]))
            if distance <= WAYPOINT_RADIUS_M and abs(offset[2]) <= WAYPOINT_ALTITUDE_ERROR_M:
                self.hits += 1
                self.events.append(dict(event=f'WP{self.hits}_PASSED', sim_time_s=now,
                                        waypoint_ned_m=target.tolist(), position_ned_m=telemetry.position.tolist(),
                                        distance_xy_m=distance))
        if not finished and self.follower.total_length - self.follower.progress_s > self.cfg.fw_finish_radius_m:
            return False
        if self.hits != 2:
            self.fail(f'TASK6_WP{self.hits + 1}_MISSED', now, telemetry)
            return False
        direction = self.return_tangent()
        offset = telemetry.position[:2] - self.route[-1, :2]
        along = float(offset @ direction)
        if along > BACK_MAX_STAGING_OVERRUN_M:
            self.fail('TASK6_BACK_TRANSITION_ALIGNMENT_TIMEOUT', now, telemetry)
            return False
        if along < -self.cfg.fw_finish_radius_m:
            return False

        toward_origin = self.origin[:2] - telemetry.position[:2]
        if np.linalg.norm(toward_origin) <= 0.01:
            return False
        toward_origin /= np.linalg.norm(toward_origin)
        forward = float(telemetry.velocity[:2] @ toward_origin)
        lateral = np.linalg.norm(telemetry.velocity[:2] - forward * toward_origin)
        # Start braking on the measured track once it aims at the origin.
        # Do not ask the FW controller to turn onto a different line at handoff.
        course = self.back_transition_direction(telemetry)
        desired_yaw = math.atan2(course[1], course[0])
        yaw_error = abs(math.remainder(telemetry.yaw - desired_yaw, 2.0 * math.pi))
        return (forward > 0.0 and lateral <= BACK_MAX_LATERAL_SPEED_MPS
                and yaw_error <= math.radians(BACK_MAX_YAW_ERROR_DEG)
                and abs(telemetry.roll) <= math.radians(BACK_MAX_ROLL_DEG))

    def fw_path_setpoint(self):
        follower = self.follower
        station = follower.progress_s
        position = follower.interpolate_at_s(station)
        before = follower.interpolate_at_s(station - 1.0)[:2]
        after = follower.interpolate_at_s(station + 1.0)[:2]
        tangent = after - before
        tangent /= np.linalg.norm(tangent)
        speed = self.cfg.cruise_airspeed_mps
        velocity = [*(speed * tangent), 0.0]

        # Average the curvature just ahead of the aircraft to allow for roll response.
        # The PX4 Offboard path decoder uses minus the velocity/acceleration cross product.
        # Give the last bank extra time to unwind before entering the
        # longitudinal DTC corridor. The tangent still follows the actual route.
        return_tangent = follower.cumulative_s[-2]
        lead = float(np.clip(station - return_tangent + 16.0, 0.0, RETURN_ROLL_OUT_LEAD_M))
        first = follower.get_yaw_at_s(station + 1.0 + lead)
        last = follower.get_yaw_at_s(station + 7.0 + lead)
        curvature = math.remainder(last - first, 2 * math.pi) / 6.0
        if abs(curvature) < 1e-5:
            return position, velocity, None
        right = np.array([-tangent[1], tangent[0]])
        return position, velocity, [*(-speed**2 * curvature * right), 0.0]


class CorneringGenerator(VTOLMissionManager):
    def __init__(self):
        super().__init__(controller_factory=CorneringController)
        self.events_pub = self.create_publisher(String, '/task6/event', 10)
        self.published_events = 0
        self.last_stage_status = -math.inf

    def publish_position_setpoint(self, target, yaw=math.nan):
        controller = self.controller
        if controller.state == _ControlState.FOLLOW_FW:
            point, velocity, acceleration = controller.fw_path_setpoint()
            return super().publish_position_setpoint(point, yaw, velocity=velocity, acceleration=acceleration)
        if controller.state == _ControlState.TRANSITION_MC and not self.telemetry.mc():
            yaw = math.atan2(controller.direction[1], controller.direction[0])
            if self.telemetry.fw():
                target = controller.forward_target(self.telemetry)
                velocity = [*(controller.cfg.cruise_airspeed_mps * controller.direction), 0.0]
                return super().publish_position_setpoint(target, yaw, velocity=velocity)
        return super().publish_position_setpoint(target, yaw)

    def _control_step(self):
        super()._control_step()
        controller = self.controller
        telemetry = self.telemetry
        now = self.control_time_s()
        if controller.state == _ControlState.PREPARE_FW and now - self.last_stage_status >= 10.0:
            self.last_stage_status = now
            offset = telemetry.position - controller.stage
            self.get_logger().info(
                'Task 6 staging: '
                f'xy={np.linalg.norm(offset[:2]):.2f}, z={offset[2]:.2f}, '
                f'speed={np.linalg.norm(telemetry.velocity):.2f}, '
                f'heading={math.degrees(telemetry.yaw):.1f}, '
                f'airspeed_valid={telemetry.valid_airspeed(now, self.config.sensor_timeout_s)}, '
                f'airspeed_age={now - telemetry.airspeed_at:.3f}, '
                f'aligned_since={controller.stable_since}')
        events = self.controller.events
        for event in events[self.published_events:]:
            payload = json.dumps(event, separators=(',', ':'))
            self.events_pub.publish(String(data=payload))
            self.get_logger().info(payload)
        self.published_events = len(events)


class CorneringSupervisor(MissionManager):
    def __init__(self):
        super().__init__()
        self.vehicle = None
        self.t_vehicle = self.t_landed = -math.inf
        self.landed = False
        self.land_started = None
        self.land_requested = -math.inf
        self.land_mode_seen = False
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status',
                                 self.vehicle_callback, qos_profile_sensor_data)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected',
                                 self.landed_callback, qos_profile_sensor_data)
        self.land_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.events_pub = self.create_publisher(String, '/task6/event', 10)

    def vehicle_callback(self, msg):
        self.vehicle = msg
        self.t_vehicle = node_time_s(self)

    def landed_callback(self, msg):
        self.landed = msg.landed
        self.t_landed = node_time_s(self)

    def control_loop(self):
        if self.state != MissionState.GENERATOR_OUTBOUND:
            return super().control_loop()
        if self.land_started is None and not self.outbound_done():
            return super().control_loop()
        now = node_time_s(self)
        vehicle = self.vehicle
        if (vehicle is None or now - self.t_vehicle > self.status_timeout_s or vehicle.failsafe
                or vehicle.vehicle_type != VehicleStatus.VEHICLE_TYPE_ROTARY_WING or vehicle.in_transition_mode):
            if self.land_started is None and not self.generator_timeout():
                return
            self.change_state(MissionState.FAILSAFE)
            return
        armed = vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if self.land_started is None and armed and vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.land_started = now
        if self.land_started is None or now - self.land_started > 60.0:
            self.change_state(MissionState.FAILSAFE)
            return
        self.publish_mission_state('INACTIVE')
        self.publish_mux_source('HOLD')
        self.publish_status('TASK6_AUTO_LANDING')
        self.land_mode_seen |= vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        if self.land_mode_seen and not armed and self.landed and now - self.t_landed <= self.status_timeout_s:
            payload = json.dumps(dict(event='LANDED', sim_time_s=now), separators=(',', ':'))
            self.events_pub.publish(String(data=payload))
            self.get_logger().info(payload)
            self.change_state(MissionState.MISSION_DONE)
        elif (not self.land_mode_seen and armed and vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
              and now - self.land_started >= 0.3 and now - self.land_requested >= 1.0):
            msg = VehicleCommand(timestamp=int(now * 1e6), command=VehicleCommand.VEHICLE_CMD_NAV_LAND,
                                 target_system=1, target_component=1, source_system=1, source_component=1,
                                 from_external=True, param4=math.nan, param5=math.nan, param6=math.nan, param7=math.nan)
            self.land_pub.publish(msg)
            self.land_requested = now


def _spin(node_type, args):
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def generator_main(args=None):
    _spin(CorneringGenerator, args)


def supervisor_main(args=None):
    _spin(CorneringSupervisor, args)


