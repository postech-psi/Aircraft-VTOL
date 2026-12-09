"""ROS safety hooks for the PX4 Standard-VTOL DTC supervisor.

No direct motor writes: PX4 owns the output filters and final failsafe decision.
The longitudinal witness search is an inner approximation, not a certified HJ set.
"""
import json
import math
import time
from .clock_utils import node_time_s
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from px4_msgs.msg import DebugArray, VehicleCommand, VehicleStatus
from std_msgs.msg import String
from .dtc_reachability import DtcModel, DtcState, DtcReachability, G, clamp


def finite_json_float(value):
    """Convert ROS/NumPy numeric scalars to JSON numbers; unavailable -> null."""
    value = float(value)
    return value if math.isfinite(value) else None


class DtcSafetyMethods:
    def init_dtc_safety(self, qos_sub, qos_pub):
        self.declare_parameter('require_dtc_safety', True)
        self.declare_parameter('dtc_model_file', '')
        self.declare_parameter('simulation_mode', False)
        self.declare_parameter('dtc_freeze_s', 0.5)
        self.declare_parameter('dtc_warning_tilt_deg', 20.0)
        self.declare_parameter('dtc_warning_rate_deg_s', 60.0)
        self.require_dtc_safety = bool(self.get_parameter('require_dtc_safety').value)
        self.simulation_mode = bool(self.get_parameter('simulation_mode').value)
        self.dtc_freeze_s = float(self.get_parameter('dtc_freeze_s').value)
        self.dtc_warning_tilt = math.radians(float(self.get_parameter('dtc_warning_tilt_deg').value))
        self.dtc_warning_rate = math.radians(float(self.get_parameter('dtc_warning_rate_deg_s').value))
        if not .2 <= self.dtc_freeze_s <= .5:
            raise ValueError('dtc_freeze_s must be within 0.2..0.5')
        self.dtc_model = DtcModel()
        self.dtc_model_error = 'DTC_MODEL_MISSING'
        try:
            path = str(self.get_parameter('dtc_model_file').value)
            if not path:
                path = str(Path(get_package_share_directory('drone_control'))/'config'/'dtc_airframe.json')
            self.dtc_model = DtcModel.from_mapping(json.loads(Path(path).read_text(encoding='utf-8')))
            self.dtc_model_error = self.dtc_model_validation_error(self.dtc_model)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self.dtc_model_error = 'DTC_MODEL_INVALID:'+str(exc)
        self.dtc_engine = None if self.dtc_model.errors() else DtcReachability(self.dtc_model)
        if self.simulation_mode:
            self.get_logger().warn('SIMULATION profile: assumed aerodynamics/propulsion; '
                                   'model remains unvalidated for hardware flight. PX4 health checks stay enabled.')
        self.dtc_feedback = None
        self.dtc_feedback_at = 0.0
        self.dtc_feedback_sample = 0
        self.dtc_sequence = 0
        self.dtc_action = 0
        self.dtc_freeze_at = None
        self.dtc_stable_at = None
        self.dtc_rate_history = []
        self.dtc_region = 'OUTSIDE_OR_UNKNOWN'
        self.dtc_mc_safe = self.dtc_fw_safe = False
        self.dtc_results = None
        self.dtc_recovery_plan = None
        self.dtc_last_compute = -math.inf
        self.dtc_remaining = 0.0
        self.dtc_required = math.inf
        self.dtc_compute_at = 0.0
        self.dtc_reason = 'DTC_WAITING'
        self.dtc_ready_pub = self.create_publisher(String, '/safety/ready', 10)
        self.dtc_decision_pub = self.create_publisher(DebugArray, '/fmu/in/vtol_transition_safety', qos_pub)
        self.dtc_feedback_sub = self.create_subscription(
            DebugArray, '/fmu/out/debug_array', self.dtc_feedback_callback, qos_sub)

    def dtc_model_validation_error(self, model):
        """Permit explicit simulation assumptions without marking flight validation."""
        if model.validated or getattr(self, 'simulation_mode', False):
            return ''
        return 'DTC_MODEL_UNVALIDATED'

    def dtc_feedback_callback(self, msg):
        if msg.id != 38101 or bytes(msg.name).rstrip(b'\x00') != b'VT_DTC_OU':
            return
        # ROS float32 arrays may expose numpy.float32 elements. list() preserves
        # those scalars, which json.dumps cannot encode in the debug payload.
        data = [float(value) for value in msg.data]
        if len(data) < 29 or data[0] != 1 or not all(math.isfinite(v) for v in data[:29]):
            return
        if int(msg.timestamp) <= self.dtc_feedback_sample:
            # A reboot invalidates every old reachability/health result.
            if int(msg.timestamp) < self.dtc_feedback_sample:
                self.dtc_feedback = None
                self.dtc_sequence = 0
                self.dtc_feedback_sample = 0
                self.dtc_results = None
            return
        self.dtc_feedback_sample = int(msg.timestamp)
        self.dtc_feedback = data
        self.dtc_feedback_at = node_time_s(self)
        self.dtc_sequence = max(self.dtc_sequence, int(data[10]))

    def dtc_health(self, now):
        f = self.dtc_feedback
        known = bool(f is not None and now-self.dtc_feedback_at < .35 and f[8] == 1 and f[9] == 1)
        if known and not self.dtc_model_error:
            m = self.dtc_model
            known = bool(abs(f[22]-m.output_rate_per_s) < 1e-5 and abs(f[23]-m.output_jerk_per_s2) < 1e-5
                     and abs(f[24]-m.rotor_attitude_floor) < 1e-5
                     and abs(f[25]-self.dtc_freeze_s) < 1e-5 and abs(f[26]-m.max_extra_g) < 1e-5
                     and abs(f[27]-self.abort_extra_acceleration_g) < 1e-5
                     and abs(f[28]-m.pitch_rate_rad_s) < 1e-5)
        mc = bool(known and all(f[i] == 1 for i in (12,13,14,16)) and f[15] == 0)
        return known, mc, bool(mc and f[21] == 1)

    def dtc_current_state(self, now, remaining):
        if (not self.local_position_is_fresh(now) or not self.sensors_are_fresh(now)
                or not self.emergency_home_valid or self.last_airspeed_stamp <= 0
                or now-self.last_airspeed_stamp > self.sensor_timeout_s
                or not math.isfinite(self.airspeed) or self.dtc_feedback is None):
            return None
        vx,vy,vz = self.current_vel
        forward = vx*math.cos(self.current_yaw)+vy*math.sin(self.current_yaw)
        lateral = -vx*math.sin(self.current_yaw)+vy*math.cos(self.current_yaw)
        # The model is longitudinal. Never label a sideways/turning state safe.
        if (forward < -.5 or abs(lateral) > 1.0 or abs(self.roll) > math.radians(5)
                or max(abs(self.roll_rate),abs(self.pitch_rate)) > math.radians(15)):
            return None
        f = self.dtc_feedback
        return DtcState(self.airspeed,max(0.,forward),self.emergency_home[2]-self.current_pos[2],
                        -vz,self.pitch,f[5],f[4],max(0.,remaining),f[19],f[20])

    def dtc_update(self, now):
        if not getattr(self, 'require_dtc_safety', False):
            return
        if self.arming_state != VehicleStatus.ARMING_STATE_ARMED and not self.emergency_active:
            self.dtc_action = 0
            self.dtc_freeze_at = self.dtc_stable_at = None
            self.dtc_recovery_plan = None
        if self.emergency_active and self.dtc_recovery_plan is not None:
            # Emergency owns this fixed corridor geometry after generator stops.
            # State freshness still comes from PX4; boundaries are never enlarged.
            self.transition_plan = self.dtc_recovery_plan
            self.last_transition_plan_stamp = now
        known, mc_health, fw_health = self.dtc_health(now)
        self.dtc_mc_safe = self.dtc_mc_safe and mc_health
        self.dtc_fw_safe = self.dtc_fw_safe and fw_health
        ready = not self.dtc_model_error and known and mc_health and fw_health
        msg = String()
        msg.data = 'READY' if ready else 'BLOCKED|'+(self.dtc_model_error or 'DTC_FIRMWARE_OR_PROPULSION_NOT_READY')
        self.dtc_ready_pub.publish(msg)
        airborne_fw = (self.arming_state == VehicleStatus.ARMING_STATE_ARMED and
                       (self.in_transition_mode or self.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING))
        if airborne_fw and not self.emergency_active and (not known or not mc_health or
                                                        self.dtc_feedback and self.dtc_feedback[1] == 5):
            self.dtc_action = 5
            self.dtc_before_emergency('DTC_PROPULSION_OR_CONTROL_HEALTH_LOST')
        # Limited to 5 Hz. Numerical results expire before PX4's 500-ms watchdog.
        if now-self.dtc_last_compute >= .2:
            self.dtc_last_compute = now
            ok, reason, remaining, required = self.transition_distance_check(now)
            self.dtc_remaining = remaining if math.isfinite(remaining) else 0.
            self.dtc_required = required
            state = self.dtc_current_state(now, self.dtc_remaining-self.transition_distance_margin_m)
            self.dtc_results = None
            self.dtc_mc_safe = self.dtc_fw_safe = False
            self.dtc_region = 'OUTSIDE_OR_UNKNOWN'
            if state and not self.dtc_model_error and self.dtc_engine:
                started = time.monotonic()
                region, mc, fw = self.dtc_engine.classify(
                    state, require_validated=not getattr(self, 'simulation_mode', False))
                ended = time.monotonic()
                if ended-started <= .15:
                    self.dtc_results = (mc,fw)
                    self.dtc_mc_safe = mc.reachable and mc_health
                    self.dtc_fw_safe = fw.reachable and fw_health
                    self.dtc_region = region
                    self.dtc_compute_at = ended
                else:
                    reason = 'DTC_COMPUTE_DEADLINE'
            self.dtc_reason = reason
        if now-self.dtc_compute_at > .35:
            self.dtc_mc_safe = self.dtc_fw_safe = False
        self.dtc_publish_decision(now)

    def dtc_collective_target(self):
        """Vertical support L + T cos(pitch) ~= mg, with altitude feedback."""
        m = self.dtc_model
        if self.dtc_model_error or self.current_vel is None or not math.isfinite(self.airspeed):
            return self.dtc_feedback[5] if self.dtc_feedback else .5
        gamma = math.atan2(-self.current_vel[2],max(.1,self.airspeed))
        cl = clamp(.5*(m.cl0_min+m.cl0_max)+m.cl_alpha_per_rad*(self.pitch-gamma),-m.cl_max,m.cl_max)
        lift = .25*(m.rho_min+m.rho_max)*self.airspeed**2*m.wing_area_m2*cl
        z_target = self.dtc_reference_z()
        az = clamp(.5*(self.current_pos[2]-z_target)+self.current_vel[2],-.6,.6)
        pusher = (self.dtc_feedback[4] if self.dtc_feedback else 0.)*m.pusher_max_thrust_n
        bank = self.dtc_lift_vertical_fraction()
        return clamp((m.mass_kg*(G+az)-lift*math.cos(gamma)*bank-pusher*math.sin(self.pitch)) /
                     (m.rotor_max_thrust_n*max(.2,math.cos(self.pitch)*bank)),m.rotor_attitude_floor,1.)

    def dtc_lift_vertical_fraction(self):
        return 1.0

    def dtc_reference_z(self):
        if self.emergency_active:
            return self.emergency_z
        return self.transition_plan['start'][2] if self.transition_plan else self.current_pos[2]

    def dtc_publish_decision(self, now):
        msg = DebugArray()
        msg.timestamp = self.now_us()
        msg.id = 38100
        msg.name = list(b'VT_DTC_IN\x00')
        data = [0.0]*58
        self.dtc_sequence += 1
        # float32 is exact for these sequence integers; exhausted sessions block.
        if self.dtc_sequence >= 8_000_000:
            self.dtc_action = 5
        data[0:3] = [1.,float(self.dtc_action),float(self.dtc_sequence)]
        p = self.transition_plan
        data[3] = float(1 if p and p['kind'] == 'FRONT' else 2 if p else 0)
        data[4] = float(p['target_speed_mps']) if p else 0.
        data[5] = self.dtc_remaining
        data[6] = self.dtc_required if math.isfinite(self.dtc_required) else 1e6
        data[7:9] = [float(self.dtc_mc_safe),float(self.dtc_fw_safe)]
        data[9] = self.dtc_collective_target()
        data[11] = self.dtc_feedback[4] if self.dtc_feedback else 0.
        data[12] = clamp(self.pitch,-.25,.25)
        if self.dtc_results:
            result = self.dtc_results[0 if self.dtc_action in (2,3) or p and p['kind'] == 'BACK' else 1]
            if result.reachable:
                data[9],data[11],data[12] = result.rotor_target,result.pusher_target,result.pitch_target_rad
                data[10] = 1.0  # valid common-policy pusher/pitch target
        data[13] = float(not self.dtc_model_error and self.local_position_is_fresh(now)
                         and self.sensors_are_fresh(now) and self.last_airspeed_stamp > 0
                         and now-self.last_airspeed_stamp < self.sensor_timeout_s)
        msg.data = [float(value) for value in data]
        self.dtc_decision_pub.publish(msg)
        debug = String()
        debug.data = json.dumps(dict(action=int(self.dtc_action),region=self.dtc_region,reason=self.dtc_reason,
                        mc_safe=bool(self.dtc_mc_safe),fw_safe=bool(self.dtc_fw_safe),
                        remaining_m=finite_json_float(self.dtc_remaining),required_m=finite_json_float(data[6]),
                        extra_g=finite_json_float(self.extra_acceleration_g),
                        rotor_collective=finite_json_float(data[9]),pusher=finite_json_float(data[11]),
                        pitch=finite_json_float(data[12]),sequence=int(self.dtc_sequence),
                        model_error=self.dtc_model_error,health=tuple(bool(v) for v in self.dtc_health(now))),
                        allow_nan=False)
        self.transition_debug_pub.publish(debug)

    def dtc_monitor_transition(self, now):
        """Called instead of the old corridor monitor when DTC is required."""
        guarding = self.in_transition_mode or self.transition_plan is not None
        if not guarding:
            self.dtc_freeze_at = self.dtc_stable_at = None
            if not self.emergency_active:
                self.dtc_action = 0
            return False
        ok, reason, remaining, required = self.transition_distance_check(now)
        fresh = self.last_acceleration_stamp > 0 and now-self.last_acceleration_stamp <= self.sensor_timeout_s
        hard = (not fresh or not self.vehicle_status_is_fresh(now) or not ok
                or self.extra_acceleration_g > self.abort_extra_acceleration_g)
        if hard:
            self.dtc_action = 3 if self.dtc_mc_safe else 5
            self.dtc_publish_decision(now)
            self.trigger_emergency('DTC_HARD_ABORT|'+reason)
            return True
        self.dtc_rate_history.append((now,self.roll_rate,self.pitch_rate))
        self.dtc_rate_history = [v for v in self.dtc_rate_history if now-v[0] <= 1.0][-24:]
        oscillation = False
        for axis in (1,2):
            signs = [1 if x[axis] > math.radians(5) else -1 for x in self.dtc_rate_history
                     if abs(x[axis]) > math.radians(5)]
            oscillation |= sum(a != b for a,b in zip(signs,signs[1:])) >= 3
        warning = (oscillation or self.extra_acceleration_g > self.max_extra_acceleration_g
                   or max(abs(self.roll),abs(self.pitch)) > self.dtc_warning_tilt
                   or max(abs(self.roll_rate),abs(self.pitch_rate)) > self.dtc_warning_rate)
        if warning:
            if self.dtc_freeze_at is None:
                self.dtc_freeze_at = now
            self.dtc_stable_at = None
            self.dtc_action = 1
        elif self.dtc_freeze_at is not None:
            if self.extra_acceleration_g < self.max_extra_acceleration_g-self.g_hysteresis:
                if self.dtc_stable_at is None:
                    self.dtc_stable_at = now
                if now-self.dtc_stable_at >= .2:
                    self.dtc_action = 0
                    self.dtc_freeze_at = self.dtc_stable_at = None
            else:
                self.dtc_stable_at = None
        if self.dtc_freeze_at is not None and now-self.dtc_freeze_at >= self.dtc_freeze_s:
            prefer_fw = self.dtc_prefer_fw()
            self.dtc_action = 4 if prefer_fw else 2 if self.dtc_mc_safe else 5
            self.dtc_publish_decision(now)
            self.trigger_emergency('DTC_FREEZE_TIMEOUT|'+self.dtc_region)
            return True
        destination_safe = self.dtc_fw_safe if self.transition_plan and self.transition_plan['kind'] == 'FRONT' else self.dtc_mc_safe
        # Forward admission keeps a backward MC witness. Never enter FW-only intentionally.
        approved = bool(ok and destination_safe and self.dtc_mc_safe and self.dtc_action == 0)
        msg = String()
        msg.data = ('READY' if approved else 'LIMITED')+'|'+(self.transition_plan['id'] if self.transition_plan else '')
        self.transition_status_pub.publish(msg)
        self.dtc_publish_decision(now)
        if self.in_transition_mode and self.dtc_feedback is not None:
            action = int(self.dtc_feedback[1])
            if action in (2,3,4,5):
                self.dtc_action = action
                self.trigger_emergency('DTC_FIRMWARE_RECOVERY|'+str(action))
                return True
        return self.dtc_action == 1

    def dtc_prefer_fw(self):
        if not self.dtc_fw_safe or self.extra_acceleration_g > self.max_extra_acceleration_g:
            return False
        if not self.dtc_mc_safe:
            return True
        # Only late front transition, with better constraint reserve AND smaller
        # initial lift/pusher/pitch changes. Avoid switching on a tiny score delta.
        if (not self.transition_plan or self.transition_plan['kind'] != 'FRONT'
                or not self.dtc_results or self.airspeed < self.dtc_model.fw_min_true_airspeed_mps):
            return False
        mc,fw=self.dtc_results
        f=self.dtc_feedback
        def effort(r):
            return abs(r.rotor_target-f[5])+abs(r.pusher_target-f[4])+abs(r.pitch_target_rad-self.pitch)
        return fw.minimum_margin > mc.minimum_margin+.1 and effort(fw)+.05 < effort(mc)

    def dtc_before_emergency(self, reason):
        if not getattr(self, 'require_dtc_safety', False) or self.emergency_active:
            return False
        now = node_time_s(self)
        self.dtc_recovery_plan = json.loads(json.dumps(self.transition_plan)) if self.transition_plan else None
        # Outside a transition, existing MC return/landing can use current local
        # propulsion health; reachability is required for switching from FW.
        _, healthy_mc, healthy_fw = self.dtc_health(now)
        if self.dtc_action == 4 and not healthy_fw:
            self.dtc_action = 2 if self.dtc_mc_safe and healthy_mc else 5
        actual_mc = self.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING and not self.in_transition_mode
        if self.dtc_action != 4 and healthy_mc and (self.dtc_mc_safe or actual_mc):
            self.dtc_action = 3 if self.dtc_action != 2 else 2
            self.dtc_publish_decision(now)
            return False
        self.emergency_active = True
        self.emergency_reason = reason
        self.emergency_started_at = self.emergency_phase_at = now
        self.emergency_last_command = {}
        self.emergency_last_tick = now
        self.emergency_z = self.current_z
        self.request_mission_failsafe(reason)
        if self.dtc_action == 4 and self.dtc_fw_safe:
            self.emergency_phase = 'FW_RECOVERY'
        else:
            self.dtc_action = 5
            self.emergency_phase = 'PX4_FAILSAFE'
        self.dtc_publish_decision(now)
        self.publish_status('EMERGENCY_'+self.emergency_phase+'|'+reason)
        return True

    def dtc_emergency_loop(self, now):
        if not getattr(self, 'require_dtc_safety', False):
            return False
        if self.emergency_phase in ('FW_RECOVERY','FW_LOITER','PX4_FAILSAFE'):
            if self.emergency_phase == 'PX4_FAILSAFE':
                # Stop Offboard through mux; PX4 configured native failsafe owns
                # the vehicle. Do not force a failed rotor into MC or DISARM it.
                return True
            known, _, fw_health = self.dtc_health(now)
            if (not known or not fw_health or not self.vehicle_status_is_fresh(now)
                    or not self.local_position_is_fresh(now) or self.emergency_command_rejected
                    or self.extra_acceleration_g > self.abort_extra_acceleration_g):
                self.dtc_action = 5
                self.change_emergency_phase('PX4_FAILSAFE',now)
                return True
            actual_fw = self.vehicle_type == VehicleStatus.VEHICLE_TYPE_FIXED_WING and not self.in_transition_mode
            if actual_fw:
                # A failed MC recovery cannot be followed by the normal MC home
                # landing. Bounded native FW loiter is the exceptional fallback.
                self.request_emergency_command(17)  # MAV_CMD_NAV_LOITER_UNLIM
                if self.nav_state == getattr(VehicleStatus,'NAVIGATION_STATE_AUTO_LOITER',4):
                    if self.emergency_phase != 'FW_LOITER':
                        self.change_emergency_phase('FW_LOITER',now)
                elif now-self.emergency_phase_at > self.emergency_mc_timeout_s:
                    self.dtc_action = 5
                    self.change_emergency_phase('PX4_FAILSAFE',now)
                else:
                    self.publish_emergency_setpoint(now)
            elif now-self.emergency_phase_at > self.emergency_mc_timeout_s:
                self.dtc_action = 5
                self.change_emergency_phase('PX4_FAILSAFE',now)
            else:
                self.publish_emergency_setpoint(now)
                self.request_emergency_command(VehicleCommand.VEHICLE_CMD_DO_VTOL_TRANSITION,4.0)
            return True
        known, mc_health, _ = self.dtc_health(now)
        if not known or not mc_health:
            self.dtc_action = 5
            self.change_emergency_phase('PX4_FAILSAFE',now)
            self.dtc_publish_decision(now)
            return True
        # Wait for the real PX4 blend, not merely the MC mode enum.
        actual_mc = (self.vehicle_type == VehicleStatus.VEHICLE_TYPE_ROTARY_WING
                     and not self.in_transition_mode)
        if (self.emergency_phase == 'MC_RECOVERY' and self.dtc_feedback[1] in (2,3)
                and actual_mc):
            # Let the existing emergency loop handle invalid state/commands and
            # native fallback before publishing another brake reference.
            if (not self.vehicle_status_is_fresh(now) or not self.local_position_is_fresh(now)
                    or self.px4_failsafe or self.emergency_command_rejected
                    or not self.sensors_are_fresh(now) or self.last_acceleration_stamp <= 0
                    or now-self.last_acceleration_stamp > self.sensor_timeout_s
                    or not self.emergency_home_valid or self.emergency_home is None or self.emergency_z is None):
                return False
            if (math.hypot(self.current_pos[0]-self.emergency_home[0],self.current_pos[1]-self.emergency_home[1])
                    > self.emergency_return_radius_m
                    or self.emergency_home[2]-self.emergency_z > self.emergency_max_height_m):
                return False
            # Mode may become MC before the output profile has settled. Brake
            # from measured velocity while waiting; a forward position target
            # would otherwise accelerate the MC and prevent recovery completion.
            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.publish_emergency_setpoint(now,list(self.current_vel))
                if now-self.emergency_stream_since >= self.emergency_offboard_prestream_s:
                    self.request_emergency_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,1.0,6.0)
            else:
                self.publish_emergency_setpoint(now,[0.,0.,0.])
            if now-self.emergency_phase_at > self.emergency_mc_timeout_s:
                self.emergency_fallback_land('DTC_BLEND_TIMEOUT',now)
            return True
        return False
