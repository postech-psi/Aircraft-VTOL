"""Finite-horizon, constrained lift+cruise recoverability search.

Inspired by May et al. 2024 (10.2514/6.2024-4417), not a reproduction of
tilt-wing DFOG/Hamilton-Jacobi sets. Tests use synthetic models, never flight
certification. A state is admitted only when every configured uncertainty
vertex reaches the terminal set under one common feedback policy.
"""
from dataclasses import dataclass, fields
from functools import cached_property
from bisect import bisect_left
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
    front_pitch_limit_rad: float = .12
    cruise_pitch_limit_rad: float = .12
    cruise_target_mps: float = 0.
    fw_min_true_airspeed_mps: float = 0.0
    fw_max_true_airspeed_mps: float = 0.0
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
    back_deceleration_limit_mps2: float = 0.0
    rotor_supported_terminal: bool = False
    fw_min_lift_fraction: float = 0.7
    fw_min_acceleration_mps2: float = 0.6
    vertical_force_slope_n_per_mps: float = 0.0
    vertical_force_slope_uncertainty_n_per_mps: float = 0.0
    vertical_force_calibration_speed_mps: float = 0.0
    rotor_drag_min_n_per_mps: float = 0.0
    rotor_drag_max_n_per_mps: float = 0.0
    force_geometry: dict | None = None
    aerodynamic_model: str = 'polar'
    post_stall_lift_slope_per_rad: float = 0.0
    drag_slope_per_rad: float = 0.0
    post_stall_drag_slope_per_rad: float = 0.0
    tail_area_m2: float = 0.0
    tail_stall_alpha_rad: float = 0.25
    vertical_force_bias_limit_n: float = 0.0
    vertical_force_bias_uncertainty_n: float = 0.0
    vertical_force_bias_time_constant_s: float = 0.75
    height_feedback_gain: float = 0.5
    vertical_speed_feedback_gain: float = 1.0

    @cached_property
    def advanced_surfaces(self):
        from .dtc_advanced_aero import prepare_longitudinal_surfaces
        return prepare_longitudinal_surfaces(self.force_geometry['surfaces'])

    @cached_property
    def advanced_pitch_table(self):
        # Unit dynamic-pressure forces scale exactly with rho * speed squared.
        from .dtc_advanced_aero import prepared_longitudinal_forces
        angles = tuple(-.12 + (self.cruise_pitch_limit_rad + .12)*i/1024 for i in range(1025))
        lifts = tuple(2.*prepared_longitudinal_forces(self.advanced_surfaces,1.,a,1.)[0] for a in angles)
        if any(b <= a for a,b in zip(lifts,lifts[1:])):
            raise ValueError('Advanced aerodynamic lift inverse is not monotonic')
        return angles, lifts

    def advanced_pitch_for_lift(self, target_area):
        angles, lifts = self.advanced_pitch_table
        index = bisect_left(lifts, target_area)
        if index == 0:
            return angles[0]
        if index == len(lifts):
            return angles[-1]
        fraction = (target_area-lifts[index-1])/(lifts[index]-lifts[index-1])
        return angles[index-1]+fraction*(angles[index]-angles[index-1])

    def aerodynamic_coefficients(self, alpha, cl0, cd0, stall_angle=None):
        """Use the configured surface law at the current angle of attack."""
        if self.aerodynamic_model == 'polar':
            cl = clamp(cl0+self.cl_alpha_per_rad*alpha, -self.cl_max, self.cl_max)
            return cl, cd0+self.induced_drag_k*cl*cl
        # Gazebo adds its zero-lift offset before testing the stall angle.
        angle = math.remainder(alpha+cl0/self.cl_alpha_per_rad, math.tau)
        if angle > math.pi/2:
            angle -= math.pi
        elif angle < -math.pi/2:
            angle += math.pi
        stall = self.stall_alpha_rad if stall_angle is None else stall_angle
        if angle > stall:
            cl = max(0., self.cl_alpha_per_rad*stall+self.post_stall_lift_slope_per_rad*(angle-stall))
            cd = self.drag_slope_per_rad*stall+self.post_stall_drag_slope_per_rad*(angle-stall)
        elif angle < -stall:
            cl = min(0., -self.cl_alpha_per_rad*stall+self.post_stall_lift_slope_per_rad*(angle+stall))
            cd = -self.drag_slope_per_rad*stall+self.post_stall_drag_slope_per_rad*(angle+stall)
        else:
            cl = self.cl_alpha_per_rad*angle
            cd = self.drag_slope_per_rad*angle
        return cl, abs(cd)

    def aerodynamic_forces(self, airspeed, alpha, rho=None, cl0=None, cd0=None):
        """Longitudinal lift/drag in newtons, using one law for control and rollout."""
        rho = .5*(self.rho_min+self.rho_max) if rho is None else rho
        cl0 = .5*(self.cl0_min+self.cl0_max) if cl0 is None else cl0
        cd0 = .5*(self.cd0_min+self.cd0_max) if cd0 is None else cd0
        if self.aerodynamic_model == 'gazebo_advanced_lift_drag':
            from .dtc_advanced_aero import prepared_longitudinal_forces
            return prepared_longitudinal_forces(self.advanced_surfaces, airspeed, alpha, rho)
        # Gazebo does not apply surface forces to reversed forward airflow.
        if self.aerodynamic_model == 'gazebo_lift_drag' and math.cos(alpha) <= 0:
            return 0., 0.
        cl, cd = self.aerodynamic_coefficients(alpha, cl0, cd0)
        lift_area, drag_area = self.wing_area_m2*cl, self.wing_area_m2*cd
        if self.aerodynamic_model == 'gazebo_lift_drag' and self.tail_area_m2 > 0:
            tail_cl, tail_cd = self.aerodynamic_coefficients(alpha, 0., 0., self.tail_stall_alpha_rad)
            lift_area += self.tail_area_m2*tail_cl
            drag_area += self.tail_area_m2*tail_cd
        pressure = .5*rho*airspeed*airspeed
        return pressure*lift_area, pressure*drag_area

    def within_stall_limit(self, alpha):
        if self.aerodynamic_model == 'gazebo_lift_drag':
            offset = max(abs(self.cl0_min), abs(self.cl0_max))/self.cl_alpha_per_rad
            return abs(alpha)+offset <= self.stall_alpha_rad
        return abs(alpha) <= self.stall_alpha_rad

    def vertical_force_correction(self, airspeed, slope_offset=0.0):
        """Empirical SITL vertical force, capped at the measured speed range."""
        speed = clamp(airspeed, 0.0, self.vertical_force_calibration_speed_mps)
        return speed * (self.vertical_force_slope_n_per_mps + slope_offset)

    def rotor_drag(self, airspeed, rotor, alpha, coefficient):
        """Drag along body X from the four lift rotors in the longitudinal plane."""
        return coefficient * math.sqrt(rotor) * airspeed * math.cos(alpha)

    def vertical_acceleration_target(self, height_error, climb_rate):
        climb_target = clamp(self.height_feedback_gain*height_error, -.6, .6)
        return clamp(self.vertical_speed_feedback_gain*(climb_target-climb_rate), -1.5, 1.5)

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
                    'height_feedback_gain','vertical_speed_feedback_gain')
        if isinstance(self.back_deceleration_limit_mps2, (int, float)) and self.back_deceleration_limit_mps2 < 0:
            errors.append('back_deceleration_limit_mps2 must be nonnegative')
        if type(self.rotor_supported_terminal) is not bool:
            errors.append('rotor_supported_terminal must be boolean')
        for f in fields(self):
            if f.name in ('rotor_supported_terminal','validated','airframe_id','aerodynamic_model','force_geometry'):
                continue
            value = getattr(self, f.name)
            if isinstance(value,bool) or not isinstance(value, (float,int)) or not math.isfinite(value):
                errors.append(f.name+' invalid')
        for name in positive:
            if isinstance(getattr(self,name),(int,float)) and getattr(self,name) <= 0:
                errors.append(name+' must be positive/measured')
        if not (0 < self.front_pitch_limit_rad <= self.max_pitch_rad
                and 0 < self.cruise_pitch_limit_rad <= self.max_pitch_rad
                and (self.cruise_target_mps == 0 or
                     0 < self.cruise_target_mps <= self.fw_max_true_airspeed_mps)):
            errors.append('invalid transition/cruise pitch or speed limit')
        if errors:
            return errors
        if not (0 <= self.vertical_force_slope_uncertainty_n_per_mps <= self.vertical_force_slope_n_per_mps
                and 0 <= self.vertical_force_calibration_speed_mps <= self.fw_max_true_airspeed_mps):
            errors.append('invalid vertical force calibration range')
        if self.vertical_force_slope_n_per_mps > 0 and (self.validated or self.vertical_force_calibration_speed_mps == 0):
            errors.append('vertical force calibration requires an unvalidated SITL model with a positive speed cap')
        if self.force_geometry is not None:
            from .dtc_force_estimator import validate_force_geometry
            errors.extend(validate_force_geometry(self.force_geometry))
            if self.aerodynamic_model not in ('gazebo_lift_drag', 'gazebo_advanced_lift_drag'):
                errors.append('force_geometry requires the Gazebo surface model')
        if self.aerodynamic_model not in ('polar', 'gazebo_lift_drag', 'gazebo_advanced_lift_drag'):
            errors.append('invalid aerodynamic model')
        if self.tail_area_m2 < 0 or self.tail_stall_alpha_rad <= 0:
            errors.append('invalid tail geometry')
        if self.aerodynamic_model == 'gazebo_lift_drag':
            if self.post_stall_lift_slope_per_rad >= 0 or self.drag_slope_per_rad <= 0:
                errors.append('invalid Gazebo aerodynamic slopes')
            if max(abs(self.cl0_min), abs(self.cl0_max))/self.cl_alpha_per_rad >= self.stall_alpha_rad:
                errors.append('zero-lift offset exceeds stall angle')
        if (self.vertical_force_bias_limit_n < 0 or self.vertical_force_bias_uncertainty_n < 0
                or self.vertical_force_bias_time_constant_s <= 0):
            errors.append('invalid vertical force observer limits')
        if not 0 <= self.rotor_drag_min_n_per_mps <= self.rotor_drag_max_n_per_mps:
            errors.append('invalid rotor drag interval')
        if not 0 < self.fw_min_acceleration_mps2 <= min(3.0, self.max_extra_g*G):
            errors.append('invalid FW acceleration policy')
        if not 0 < self.fw_min_lift_fraction <= 1:
            errors.append('invalid FW wing-lift fraction')
        if self.rho_min > self.rho_max or self.cl0_min > self.cl0_max or self.cd0_min > self.cd0_max:
            errors.append('invalid aerodynamic uncertainty interval')
        if not 0 <= self.thrust_uncertainty_fraction < .5 or self.wind_acceleration_bound_mps2 < 0:
            errors.append('invalid uncertainty bounds')
        if not 0 < self.rotor_attitude_floor < 1 or not 0 < self.max_extra_g <= .6:
            errors.append('invalid authority/G bound')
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

    height_error_m: float = 0.0
    vertical_force_bias_n: float = 0.0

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
            (-model.wind_acceleration_bound_mps2,model.wind_acceleration_bound_mps2),
            (-model.vertical_force_slope_uncertainty_n_per_mps,
             model.vertical_force_slope_uncertainty_n_per_mps),
            (model.rotor_drag_min_n_per_mps, model.rotor_drag_max_n_per_mps),
            (-model.vertical_force_bias_uncertainty_n, model.vertical_force_bias_uncertainty_n)))
        self.vertices = tuple(dict.fromkeys(self.vertices))

    def evaluate(self, state, destination, require_validated=True):
        m = self.model
        if require_validated and not m.validated:
            return ReachabilityResult(False,'DTC_MODEL_NOT_VALIDATED')
        if destination not in ('MC','FW'):
            raise ValueError('destination must be MC/FW')
        if not all(math.isfinite(getattr(state,f.name)) for f in fields(state)):
            return ReachabilityResult(False,'DTC_STATE_INVALID')
        if (state.true_airspeed_mps < 0 or state.ground_speed_mps < -m.mc_entry_speed_mps
                or state.remaining_m <= 0 or not 0 <= state.rotor_collective <= 1
                or not 0 <= state.pusher_collective <= 1):
            return ReachabilityResult(False,'DTC_STATE_OUT_OF_DOMAIN')
        # Common feedback policy must succeed at ALL model vertices. These
        # witnesses form an inner approximation, not a complete reachable set.
        accelerations = self.acceleration_candidates(destination)
        best = None
        if destination == 'MC' and m.back_deceleration_limit_mps2 > 0:
            # Use the same braking demand envelope as the MC mission controller.
            accelerations = tuple(dict.fromkeys(max(a, -m.back_deceleration_limit_mps2) for a in accelerations))
        for acceleration in accelerations:
            results = []
            for vertex in self.vertices:
                result = self._rollout(state,destination,acceleration,vertex)
                results.append(result)
                if not result.reachable:
                    break  # A common policy must succeed at every vertex.
            if not all(r.reachable for r in results):
                continue
            result = ReachabilityResult(True,'DTC_POLICY_WITNESS',max(r.seconds for r in results),
                        max(r.distance_m for r in results),results[0].rotor_target,
                        results[0].pusher_target,results[0].pitch_target_rad,
                        min(r.minimum_margin for r in results))
            if best is None or (-result.minimum_margin,result.seconds) < (-best.minimum_margin,best.seconds):
                best = result
        return best or ReachabilityResult(False,'DTC_NO_ROBUST_POLICY_WITNESS')

    def acceleration_candidates(self, destination):
        m = self.model
        accelerations = (0.6,1.2,2.0,3.0) if destination == 'FW' else (-0.6,-1.2,-2.0)
        if destination == 'MC' and m.rotor_drag_max_n_per_mps > 0:
            accelerations = (-0.6, -1.2, -1.4, -1.6, -1.8, -2.0)
        if destination == 'FW':
            accelerations = tuple(a for a in accelerations if a >= m.fw_min_acceleration_mps2)
        return accelerations

    def _rollout(self, initial, destination, target_ax, vertex):
        m = self.model
        rho, cl0, cd0, thrust_factor, wind_acceleration, vertical_force_offset, rotor_drag_coefficient, force_bias_offset = vertex
        va, vg, h, vz, pitch = (initial.true_airspeed_mps,initial.ground_speed_mps,initial.height_m,
                               initial.vertical_speed_up_mps,initial.pitch_rad)
        rotor, pusher = initial.rotor_collective, initial.pusher_collective
        rotor_command, pusher_command = rotor, pusher
        rr, pr = initial.rotor_collective_rate, initial.pusher_collective_rate
        distance = 0.0
        first_control = None
        nominal_aero_vertex = (rho == .5*(m.rho_min+m.rho_max)
                               and cl0 == .5*(m.cl0_min+m.cl0_max)
                               and cd0 == .5*(m.cd0_min+m.cd0_max))
        rotor_step = 1-math.exp(-m.step_s/m.rotor_time_constant_s)
        pusher_step = 1-math.exp(-m.step_s/m.pusher_time_constant_s)
        margin = math.inf
        stable = 0.0
        for index in range(int(m.horizon_s/m.step_s)):
            gamma = math.atan2(vz,max(.1,va))
            az_target = m.vertical_acceleration_target(initial.height_m+initial.height_error_m-h, vz)
            # Forward keeps wing AoA below stall; back uses a bounded pitch-up
            # braking policy, with vertical thrust recomputed independently.
            q_nominal = .25*(m.rho_min+m.rho_max)*va*va*m.wing_area_m2
            desired_cl = clamp((m.mass_kg*(G+az_target)-m.rotor_attitude_floor*m.rotor_max_thrust_n
                                -m.vertical_force_correction(va))
                               / max(1.,q_nominal),-.8*m.cl_max,.8*m.cl_max)
            # The SITL hybrid profile allocates the requested wing share,
            # leaving the remaining vertical force to the lift rotors.
            if m.vertical_force_slope_n_per_mps or m.aerodynamic_model in ('gazebo_lift_drag', 'gazebo_advanced_lift_drag'):
                required_cl = m.fw_min_lift_fraction*m.mass_kg*G/max(1., q_nominal)
                desired_cl = min(desired_cl, required_cl)
                if va >= m.fw_min_true_airspeed_mps + 1.0:
                    desired_cl = required_cl
            fw_pitch = gamma+(desired_cl-.5*(m.cl0_min+m.cl0_max))/m.cl_alpha_per_rad
            if m.aerodynamic_model == 'gazebo_advanced_lift_drag':
                # Invert the actual nonlinear surface law. A linear CL inverse
                # can asymptote below the required terminal wing support.
                fw_pitch = gamma+m.advanced_pitch_for_lift(desired_cl*m.wing_area_m2*1.03)
            # At low dynamic pressure the lift rotors carry the aircraft.
            # Avoid chasing a noisy flight-path angle with nose-up pitch
            # before sufficient airspeed exists to use the wing.
            fw_pitch_limit = min(m.max_pitch_rad, m.front_pitch_limit_rad) * clamp(
                (va - 0.5*m.fw_min_true_airspeed_mps) / (0.5*m.fw_min_true_airspeed_mps), 0., 1.)
            desired_pitch = (clamp(fw_pitch, -fw_pitch_limit, fw_pitch_limit) if destination == 'FW' else
                             math.atan2(-target_ax,G)*clamp(vg/m.mc_entry_speed_mps,0.,1.))
            if destination == 'MC':
                desired_pitch = min(desired_pitch, gamma + 0.8*m.stall_alpha_rad)
            if m.aerodynamic_model == 'gazebo_lift_drag':
                offset = max(abs(m.cl0_min),abs(m.cl0_max))/m.cl_alpha_per_rad
                alpha_limit = .8*(m.stall_alpha_rad-offset)
                desired_pitch = clamp(desired_pitch, gamma-alpha_limit, gamma+alpha_limit)
            desired_pitch = clamp(desired_pitch,-m.max_pitch_rad,m.max_pitch_rad)
            pitch += clamp(desired_pitch-pitch,-m.pitch_rate_rad_s*m.step_s,m.pitch_rate_rad_s*m.step_s)
            alpha = pitch-gamma
            lift, drag = m.aerodynamic_forces(va, alpha, rho, cl0, cd0)
            # Both MC and FW witnesses use the SAME health/model/control law at
            # every uncertainty vertex (nominal coefficients below for control).
            l_nominal, d_nominal = (lift, drag) if nominal_aero_vertex else m.aerodynamic_forces(va, alpha)
            rotor_drag_nominal = m.rotor_drag(va, rotor, alpha, .5*(m.rotor_drag_min_n_per_mps+m.rotor_drag_max_n_per_mps))
            rotor_target = clamp((m.mass_kg*(G+az_target)-l_nominal*math.cos(gamma)
                -m.vertical_force_correction(va)-initial.vertical_force_bias_n
                +d_nominal*math.sin(gamma)
                +(rotor_drag_nominal-pusher*m.pusher_max_thrust_n)*math.sin(pitch)) /
                (m.rotor_max_thrust_n*max(.2,math.cos(pitch))),m.rotor_attitude_floor,1.)
            desired_ax = target_ax
            if destination == 'FW' and m.rotor_supported_terminal and m.aerodynamic_model == 'gazebo_advanced_lift_drag':
                desired_ax = clamp((m.fw_min_true_airspeed_mps + .5 - va)/1.35, -1., target_ax)
            elif destination == 'FW' and va >= m.fw_min_true_airspeed_mps:
                desired_ax = clamp(.5*(m.fw_min_true_airspeed_mps+.5-va),-1.,1.)
            pusher_target = (0.0 if destination == 'MC' else clamp(
                (m.mass_kg*desired_ax+d_nominal+rotor_drag_nominal*math.cos(pitch)+rotor*m.rotor_max_thrust_n*math.sin(pitch)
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
            rotor += (rotor_command-rotor)*rotor_step
            pusher += (pusher_command-pusher)*pusher_step
            tr = rotor*m.rotor_max_thrust_n*thrust_factor
            tp = pusher*m.pusher_max_thrust_n*thrust_factor
            rotor_drag = m.rotor_drag(va, rotor, alpha, rotor_drag_coefficient)
            ax = ((tp-rotor_drag)*math.cos(pitch)-tr*math.sin(pitch)-drag-lift*math.sin(gamma))/m.mass_kg
            vertical_force = (tr*math.cos(pitch) + (tp-rotor_drag)*math.sin(pitch) + lift*math.cos(gamma)
                              - drag*math.sin(gamma) + initial.vertical_force_bias_n + force_bias_offset
                              + m.vertical_force_correction(va, vertical_force_offset))
            az = vertical_force/m.mass_kg-G
            g_margin = m.max_extra_g*G-math.hypot(ax,az)
            if g_margin < -1e-6:
                return ReachabilityResult(False,'DTC_G_CONSTRAINT')
            if va > m.mc_entry_speed_mps and not m.within_stall_limit(alpha):
                return ReachabilityResult(False,'DTC_STALL_CONSTRAINT')
            va = max(0.,va+(ax-wind_acceleration)*m.step_s)
            vg += ax*m.step_s
            vz += az*m.step_s
            h += vz*m.step_s
            distance += max(0.,vg)*m.step_s
            height_margin = min(h-(initial.height_m-m.max_altitude_loss_m),initial.height_m+m.max_altitude_gain_m-h)
            distance_margin = initial.remaining_m-distance
            margin = min(margin,g_margin/(m.max_extra_g*G),
                         height_margin/min(m.max_altitude_loss_m,m.max_altitude_gain_m),
                         distance_margin/max(1.,initial.remaining_m))
            if height_margin < 0 or h <= 0 or abs(vz) > m.max_vertical_speed_mps or distance_margin < 0:
                return ReachabilityResult(False,'DTC_HEIGHT_SPEED_DISTANCE_CONSTRAINT')
            if va > m.fw_max_true_airspeed_mps:
                return ReachabilityResult(False,'DTC_OVERSPEED')
            terminal = (abs(vg) <= m.mc_entry_speed_mps and pusher < .02 if destination == 'MC' else
                        va >= m.fw_min_true_airspeed_mps and lift >= m.fw_min_lift_fraction*m.mass_kg*G)
            if destination == 'FW' and m.rotor_supported_terminal:
                # Reserve upward collective for the configured acceleration envelope.
                vertical_capacity = m.rotor_max_thrust_n * thrust_factor * math.cos(pitch)
                remaining_thrust = (1.0 - rotor) * vertical_capacity
                reserve_needed = m.mass_kg * m.max_extra_g * G
                terminal = (va >= m.fw_min_true_airspeed_mps
                            and lift > 0 and remaining_thrust >= reserve_needed
                            and abs(az) * 1.0 <= m.terminal_vertical_speed_mps)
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
