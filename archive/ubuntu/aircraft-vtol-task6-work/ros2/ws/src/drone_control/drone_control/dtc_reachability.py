"""Finite-horizon, constrained lift+cruise recoverability search.

Inspired by May et al. 2024 (10.2514/6.2024-4417), not a reproduction of
tilt-wing DFOG/Hamilton-Jacobi sets. Tests use synthetic models, never flight
certification. A state is admitted only when every configured uncertainty
vertex reaches the terminal set under one common feedback policy.
"""
from dataclasses import dataclass, fields
import itertools
import math

G = 9.80665


def clamp(x, lo, hi):
    return min(hi, max(lo, x))


@dataclass(frozen=True)
class DtcModel:
    validated: bool = False
    airframe_id: str = ''
    mass_kg: float = 7.0
    wing_area_m2: float = 0.425
    rotor_max_thrust_n: float = 130.428445
    pusher_max_thrust_n: float = 0.0
    rho_min: float = 0.0
    rho_max: float = 0.0
    cl0_min: float = 0.0
    cl0_max: float = 0.0
    cl_alpha_per_rad: float = 0.0
    cl_max: float = 0.0
    cd0_min: float = 0.0
    cd0_max: float = 0.0
    induced_drag_k: float = 0.0
    stall_alpha_rad: float = 0.0
    rotor_time_constant_s: float = 0.0
    pusher_time_constant_s: float = 0.0
    thrust_uncertainty_fraction: float = 0.0
    wind_acceleration_bound_mps2: float = 0.0
    fw_min_true_airspeed_mps: float = 0.0
    fw_max_true_airspeed_mps: float = 0.0
    fw_target_cl_fraction: float = 0.8
    fw_lift_ramp_start_airspeed_mps: float = 0.0
    fw_transition_speed_target_mps: float = 0.0
    fw_transition_max_acceleration_mps2: float = 2.0
    fw_transition_speed_gain: float = 1.25
    rotor_attitude_floor: float = 0.15
    output_rate_per_s: float = 0.3
    output_jerk_per_s2: float = 0.6
    pitch_rate_rad_s: float = 0.1
    max_pitch_rad: float = 0.25
    max_extra_g: float = 0.3
    max_vertical_speed_mps: float = 2.0
    max_altitude_loss_m: float = 5.0
    max_altitude_gain_m: float = 5.0
    horizon_s: float = 25.0
    step_s: float = 0.2
    mc_entry_speed_mps: float = 2.0
    terminal_vertical_speed_mps: float = 0.5

    @classmethod
    def from_mapping(cls, data):
        allowed = {f.name for f in fields(cls)}
        unknown = set(data) - allowed
        if unknown:
            raise ValueError('Unknown DTC model keys: '+','.join(sorted(unknown)))
        model = cls(**data)
        errors = model.errors()
        if errors:
            raise ValueError(', '.join(errors))
        return model

    def errors(self):
        errors = []
        positive = ('mass_kg','wing_area_m2','rotor_max_thrust_n','pusher_max_thrust_n',
                    'rho_min','rho_max','cl_alpha_per_rad','cl_max','cd0_min','cd0_max',
                    'stall_alpha_rad','rotor_time_constant_s','pusher_time_constant_s',
                    'fw_min_true_airspeed_mps','fw_max_true_airspeed_mps','output_rate_per_s',
                    'output_jerk_per_s2','pitch_rate_rad_s','max_pitch_rad','max_extra_g',
                    'max_vertical_speed_mps','max_altitude_loss_m','max_altitude_gain_m',
                    'horizon_s','step_s','mc_entry_speed_mps','terminal_vertical_speed_mps',
                    'fw_transition_speed_gain')
        for f in fields(self):
            if f.name in ('validated','airframe_id'):
                continue
            value = getattr(self, f.name)
            if isinstance(value,bool) or not isinstance(value, (float,int)) or not math.isfinite(value):
                errors.append(f.name+' invalid')
        for name in positive:
            if isinstance(getattr(self,name),(int,float)) and getattr(self,name) <= 0:
                errors.append(name+' must be positive/measured')
        if errors:
            return errors
        if self.rho_min > self.rho_max or self.cl0_min > self.cl0_max or self.cd0_min > self.cd0_max:
            errors.append('invalid aerodynamic uncertainty interval')
        if not 0 <= self.thrust_uncertainty_fraction < .5 or self.wind_acceleration_bound_mps2 < 0:
            errors.append('invalid uncertainty bounds')
        if not 0 < self.rotor_attitude_floor < 1 or not 0 < self.max_extra_g <= .3:
            errors.append('invalid authority/G bound')
        if not 0 < self.fw_target_cl_fraction <= 1.0:
            errors.append('invalid fixed-wing lift target fraction')
        if not 0.0 <= self.fw_lift_ramp_start_airspeed_mps < self.fw_min_true_airspeed_mps:
            errors.append('invalid lift ramp entry airspeed')
        if (self.fw_transition_speed_target_mps != 0.0 and not
                self.fw_min_true_airspeed_mps < self.fw_transition_speed_target_mps
                < self.fw_max_true_airspeed_mps):
            errors.append('invalid forward transition speed target')
        if not 0.0 < self.fw_transition_max_acceleration_mps2 <= 0.3 * G:
            errors.append('invalid forward transition acceleration target')
        if self.fw_min_true_airspeed_mps >= self.fw_max_true_airspeed_mps or not .02 <= self.step_s <= .25:
            errors.append('invalid speed/step range')
        if not 1 <= self.horizon_s <= 60 or self.induced_drag_k < 0 or not isinstance(self.validated,bool):
            errors.append('invalid model metadata')
        if not isinstance(self.airframe_id,str) or not self.airframe_id:
            errors.append('airframe_id required')
        return errors


@dataclass(frozen=True)
class DtcState:
    true_airspeed_mps: float
    ground_speed_mps: float
    height_m: float
    vertical_speed_up_mps: float
    pitch_rad: float
    rotor_collective: float
    pusher_collective: float
    remaining_m: float
    rotor_collective_rate: float = 0.0
    pusher_collective_rate: float = 0.0
    height_reference_m: float | None = None
    prefer_short_mc: bool = False


@dataclass(frozen=True)
class ReachabilityResult:
    reachable: bool
    reason: str
    seconds: float = math.inf
    distance_m: float = math.inf
    rotor_target: float = math.nan
    pusher_target: float = math.nan
    pitch_target_rad: float = math.nan
    minimum_margin: float = -math.inf


class DtcReachability:
    def __init__(self, model):
        if model.errors():
            raise ValueError(', '.join(model.errors()))
        self.model = model
        self.vertices = tuple(itertools.product((model.rho_min,model.rho_max),
            (model.cl0_min,model.cl0_max),(model.cd0_min,model.cd0_max),
            (1-model.thrust_uncertainty_fraction,1+model.thrust_uncertainty_fraction),
            (-model.wind_acceleration_bound_mps2,model.wind_acceleration_bound_mps2)))
        self.vertices = tuple(dict.fromkeys(self.vertices))

    def evaluate(self, state, destination, require_validated=True):
        m = self.model
        if require_validated and not m.validated:
            return ReachabilityResult(False,'DTC_MODEL_NOT_VALIDATED')
        if destination not in ('MC','FW'):
            raise ValueError('destination must be MC/FW')
        if not all(math.isfinite(getattr(state,f.name)) for f in fields(state)
                   if f.name != 'height_reference_m' or state.height_reference_m is not None):
            return ReachabilityResult(False,'DTC_STATE_INVALID')
        if (state.true_airspeed_mps < 0 or state.ground_speed_mps < -m.mc_entry_speed_mps
                or state.remaining_m <= 0 or not 0 <= state.rotor_collective <= 1
                or not 0 <= state.pusher_collective <= 1):
            return ReachabilityResult(False,'DTC_STATE_OUT_OF_DOMAIN')
        # Common feedback policy must succeed at ALL model vertices. These
        # witnesses form an inner approximation, not a complete reachable set.
        if destination == 'FW':
            target = m.fw_transition_max_acceleration_mps2
            accelerations = tuple(value for value in (0.6, 1.2, 2.0) if value < target) + (target,)
        else:
            accelerations = (-0.6, -1.2, -2.0)
            if state.prefer_short_mc:
                accelerations = (-0.6, -1.2, -1.35, -1.5, -2.0)
        best = None
        best_score = (math.inf, math.inf)
        prioritize_time = destination == 'FW' and m.fw_transition_speed_target_mps > 0.0
        for acceleration in accelerations:
            results = [self._rollout(state,destination,acceleration,v) for v in self.vertices]
            if not all(r.reachable for r in results):
                continue
            result = ReachabilityResult(True,'DTC_POLICY_WITNESS',max(r.seconds for r in results),
                        max(r.distance_m for r in results),results[0].rotor_target,
                        results[0].pusher_target,results[0].pitch_target_rad,
                        min(r.minimum_margin for r in results))
            if destination == 'MC' and state.prefer_short_mc:
                score = (result.distance_m, -result.minimum_margin)
            elif prioritize_time:
                score = (result.seconds, -result.minimum_margin)
            else:
                score = (-result.minimum_margin, result.seconds)
            if score < best_score:
                best, best_score = result, score
        return best or ReachabilityResult(False,'DTC_NO_ROBUST_POLICY_WITNESS')

    def _rollout(self, initial, destination, target_ax, vertex):
        m = self.model
        rho, cl0, cd0, thrust_factor, wind_acceleration = vertex
        va, vg, h, vz, pitch = (initial.true_airspeed_mps,initial.ground_speed_mps,initial.height_m,
                               initial.vertical_speed_up_mps,initial.pitch_rad)
        height_target = initial.height_m if initial.height_reference_m is None else initial.height_reference_m
        altitude_acceleration = .6 if initial.height_reference_m is None else 1.2
        track_field_height = destination == 'FW' and m.fw_transition_speed_target_mps > 0.0
        rotor, pusher = initial.rotor_collective, initial.pusher_collective
        rotor_command, pusher_command = rotor, pusher
        rr, pr = initial.rotor_collective_rate, initial.pusher_collective_rate
        distance = 0.0
        first_control = None
        margin = math.inf
        stable = 0.0
        for index in range(int(m.horizon_s/m.step_s)):
            gamma = math.atan2(vz,max(.1,va))
            vz_target = clamp(.5*(height_target-h),-.6,.6)
            az_target = clamp(vz_target-vz,-altitude_acceleration,altitude_acceleration)
            if track_field_height:
                vz_target = clamp(.8 * (height_target - h), -.9, .9)
                az_target = clamp(1.5 * (vz_target - vz), -1.8, 1.8)
            # Forward keeps wing AoA below stall; back uses a bounded pitch-up
            # braking policy, with vertical thrust recomputed independently.
            q_nominal = .25*(m.rho_min+m.rho_max)*va*va*m.wing_area_m2
            desired_cl = clamp((m.mass_kg*(G+az_target)-m.rotor_attitude_floor*m.rotor_max_thrust_n)
                               / max(1.,q_nominal),-.8*m.cl_max,m.fw_target_cl_fraction*m.cl_max)
            if destination == 'FW' and m.fw_lift_ramp_start_airspeed_mps > 0.0:
                start = m.fw_lift_ramp_start_airspeed_mps
                blend = clamp((va - start) / (m.fw_min_true_airspeed_mps - start), 0.0, 1.0)
                neutral_cl = 0.5 * (m.cl0_min + m.cl0_max)
                desired_cl = neutral_cl + blend * (desired_cl - neutral_cl)
            fw_pitch = gamma+(desired_cl-.5*(m.cl0_min+m.cl0_max))/m.cl_alpha_per_rad
            desired_pitch = (fw_pitch if destination == 'FW' else
                             math.atan2(-target_ax,G)*clamp(vg/m.mc_entry_speed_mps,0.,1.))
            desired_pitch = clamp(desired_pitch,-m.max_pitch_rad,m.max_pitch_rad)
            pitch += clamp(desired_pitch-pitch,-m.pitch_rate_rad_s*m.step_s,m.pitch_rate_rad_s*m.step_s)
            alpha = pitch-gamma
            cl = clamp(cl0+m.cl_alpha_per_rad*alpha,-m.cl_max,m.cl_max)
            q_s = .5*rho*va*va*m.wing_area_m2
            lift = q_s*cl
            drag = q_s*(cd0+m.induced_drag_k*cl*cl)
            # Both MC and FW witnesses use the SAME health/model/control law at
            # every uncertainty vertex (nominal coefficients below for control).
            q_nominal = .25*(m.rho_min+m.rho_max)*va*va*m.wing_area_m2
            cl_nominal = clamp(.5*(m.cl0_min+m.cl0_max)+m.cl_alpha_per_rad*alpha,-m.cl_max,m.cl_max)
            l_nominal = q_nominal*cl_nominal
            d_nominal = q_nominal*(.5*(m.cd0_min+m.cd0_max)+m.induced_drag_k*cl_nominal*cl_nominal)
            rotor_target = clamp((m.mass_kg*(G+az_target)-l_nominal*math.cos(gamma)
                -pusher*m.pusher_max_thrust_n*math.sin(pitch)) /
                (m.rotor_max_thrust_n*max(.2,math.cos(pitch))),m.rotor_attitude_floor,1.)
            desired_ax = target_ax
            if destination == 'FW':
                if m.fw_transition_speed_target_mps > 0.0:
                    speed_error = m.fw_transition_speed_target_mps - va
                    desired_ax = clamp(m.fw_transition_speed_gain * speed_error, -1.0, target_ax)
                elif va >= m.fw_min_true_airspeed_mps:
                    desired_ax = clamp(.5*(m.fw_min_true_airspeed_mps+.5-va),-1.,1.)
            pusher_target = (0.0 if destination == 'MC' else clamp(
                (m.mass_kg*desired_ax+d_nominal+rotor*m.rotor_max_thrust_n*math.sin(pitch)
                 +l_nominal*math.sin(gamma))/(m.pusher_max_thrust_n*max(.2,math.cos(pitch))),0.,1.))
            if first_control is None:
                first_control = (rotor_target,pusher_target,desired_pitch)
            rr += clamp(clamp((rotor_target-rotor_command)/.5,-m.output_rate_per_s,m.output_rate_per_s)-rr,
                        -m.output_jerk_per_s2*m.step_s,m.output_jerk_per_s2*m.step_s)
            pr += clamp(clamp((pusher_target-pusher_command)/.5,-m.output_rate_per_s,m.output_rate_per_s)-pr,
                        -m.output_jerk_per_s2*m.step_s,m.output_jerk_per_s2*m.step_s)
            rotor_command = clamp(rotor_command+rr*m.step_s,m.rotor_attitude_floor,1.)
            pusher_command = clamp(pusher_command+pr*m.step_s,0.,1.)
            # Separate motor lag states are integrated as exact first-order steps.
            # The normalized state represents effective thrust rather than RPM.
            rotor += (rotor_command-rotor)*(1-math.exp(-m.step_s/m.rotor_time_constant_s))
            pusher += (pusher_command-pusher)*(1-math.exp(-m.step_s/m.pusher_time_constant_s))
            tr = rotor*m.rotor_max_thrust_n*thrust_factor
            tp = pusher*m.pusher_max_thrust_n*thrust_factor
            ax = (tp*math.cos(pitch)-tr*math.sin(pitch)-drag-lift*math.sin(gamma))/m.mass_kg
            az = (tr*math.cos(pitch)+tp*math.sin(pitch)+lift*math.cos(gamma))/m.mass_kg-G
            g_margin = m.max_extra_g*G-math.hypot(ax,az)
            if g_margin < -1e-6:
                return ReachabilityResult(False,'DTC_G_CONSTRAINT')
            if va > m.mc_entry_speed_mps and abs(alpha) > m.stall_alpha_rad:
                return ReachabilityResult(False,'DTC_STALL_CONSTRAINT')
            va = max(0.,va+(ax-wind_acceleration)*m.step_s)
            vg += ax*m.step_s
            vz += az*m.step_s
            h += vz*m.step_s
            distance += max(0.,vg)*m.step_s
            height_margin = min(h-(height_target-m.max_altitude_loss_m),height_target+m.max_altitude_gain_m-h)
            distance_margin = initial.remaining_m-distance
            margin = min(margin,g_margin/(m.max_extra_g*G),
                         height_margin/min(m.max_altitude_loss_m,m.max_altitude_gain_m),
                         distance_margin/max(1.,initial.remaining_m))
            if height_margin < 0 or h <= 0 or abs(vz) > m.max_vertical_speed_mps or distance_margin < 0:
                return ReachabilityResult(False,'DTC_HEIGHT_SPEED_DISTANCE_CONSTRAINT')
            if va > m.fw_max_true_airspeed_mps:
                return ReachabilityResult(False,'DTC_OVERSPEED')
            terminal = (abs(vg) <= m.mc_entry_speed_mps and pusher < .02 if destination == 'MC' else
                        va >= m.fw_min_true_airspeed_mps and lift >= .7*m.mass_kg*G)
            terminal = terminal and abs(vz) <= m.terminal_vertical_speed_mps
            stable = stable+m.step_s if terminal else 0.
            if stable >= 1.0:
                return ReachabilityResult(True,'DTC_TERMINAL_REACHED',(index+1)*m.step_s,distance,
                                          *first_control,margin)
        return ReachabilityResult(False,'DTC_HORIZON_EXHAUSTED')

    def classify(self, state, require_validated=True):
        mc = self.evaluate(state,'MC',require_validated)
        fw = self.evaluate(state,'FW',require_validated)
        region = ('OVERLAP' if mc.reachable and fw.reachable else 'MC_ONLY' if mc.reachable
                  else 'FW_ONLY_COMMITTED' if fw.reachable else 'OUTSIDE_OR_UNKNOWN')
        return region, mc, fw
