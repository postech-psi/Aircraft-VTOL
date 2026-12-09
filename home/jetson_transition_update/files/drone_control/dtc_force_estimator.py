"""Time-aligned specific-force and actuator feedback for hybrid VTOL control."""
from bisect import bisect_left
from collections import deque
import math

import numpy as np

from .dtc_reachability import G, clamp


def validate_force_geometry(geometry):
    if not isinstance(geometry,dict):
        return ['force_geometry must be a mapping']
    try:
        surfaces,motors = geometry['surfaces'],geometry['motors']
        if len(surfaces) < 1 or len(motors) < 1 or geometry['esc_speed_to_rad_s'] <= 0:
            raise ValueError
        functions = []
        for surface in surfaces:
            for key in ('position','forward','upward'):
                vector = np.asarray(surface[key],dtype=float)
                if vector.shape != (3,) or not np.isfinite(vector).all():
                    raise ValueError
            forward,upward = np.asarray(surface['forward']),np.asarray(surface['upward'])
            if not np.isclose(np.linalg.norm(forward),1.) or not np.isclose(np.linalg.norm(upward),1.):
                raise ValueError
            if abs(forward @ upward) > 1e-6:
                raise ValueError
            if not all(math.isfinite(surface[k]) for k in ('area','rho','cl0','stall_angle')):
                raise ValueError
            if min(surface['area'],surface['rho'],surface['stall_angle']) <= 0:
                raise ValueError
        for motor in motors:
            for key in ('position','axis'):
                vector = np.asarray(motor[key],dtype=float)
                if vector.shape != (3,) or not np.isfinite(vector).all():
                    raise ValueError
            if not np.isclose(np.linalg.norm(motor['axis']),1.):
                raise ValueError
            if motor['role'] not in ('lift','pusher') or not isinstance(motor['function'],int):
                raise ValueError
            if (not math.isfinite(motor['thrust_coefficient']) or motor['thrust_coefficient'] <= 0
                    or not math.isfinite(motor['drag_coefficient']) or motor['drag_coefficient'] < 0):
                raise ValueError
            functions.append(motor['function'])
        if len(set(functions)) != len(functions) or not math.isfinite(geometry['esc_speed_to_rad_s']):
            raise ValueError
    except (ValueError,TypeError,KeyError):
        return ['invalid force_geometry surface, motor or unit mapping']
    return []


class DtcForceEstimator:
    def __init__(self, model):
        self.model = model
        self.geometry = model.force_geometry
        self.history = {}
        self.reset()

    def reset(self):
        self.history.clear()
        self.last_sample = 0.0
        self.updated_at = -math.inf
        self.bias_n = 0.0
        self.measured_n = None
        self.predicted_n = None
        self.nominal_n = None
        self.rotor_n = self.pusher_n = 0.0
        self.rotor_vertical_factor = 1.0
        self.nonrotor_n = 0.0
        self.instantaneous_n = 0.0
        self.variance_n2 = 0.0
        self.wind_valid = False
        self.was_airborne = False

    def add(self, key, stamp, values):
        values = np.asarray(values, dtype=float)
        if not math.isfinite(stamp) or stamp <= 0 or not np.isfinite(values).all():
            return False
        history = self.history.setdefault(key, deque(maxlen=500))
        if history and stamp < history[-1][0]:
            self.reset()
            history = self.history.setdefault(key, deque(maxlen=500))
        if history and stamp == history[-1][0]:
            return False
        if key == 'attitude':
            norm = np.linalg.norm(values)
            if not .9 <= norm <= 1.1:
                return False
            values = values/norm
            if history and values @ history[-1][1] < 0:
                values = -values
        history.append((stamp, values))
        while len(history) > 2 and stamp-history[0][0] > 1.0:
            history.popleft()
        return True

    def sample(self, key, stamp):
        history = self.history.get(key)
        if not history:
            return None
        i = bisect_left([entry[0] for entry in history], stamp)
        if i < len(history) and abs(history[i][0]-stamp) < 1e-9:
            return history[i][1].copy()
        if i == 0 or i == len(history):
            return None
        before, after = history[i-1], history[i]
        if after[0]-before[0] > .2:
            return None
        fraction = (stamp-before[0])/(after[0]-before[0])
        value = before[1]+fraction*(after[1]-before[1])
        if key == 'attitude':
            value /= np.linalg.norm(value)
        return value

    @staticmethod
    def rotation(q):
        w,x,y,z = q
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
            [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
            [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])

    def physical_forces(self, q, velocity, rates, speeds, wind):
        """Return NED force using each surface's and motor's local air velocity."""
        m = self.model
        rotation = self.rotation(q)
        air_velocity = rotation.T @ (velocity-wind)
        force = np.zeros(3)
        for surface in self.geometry['surfaces']:
            if m.aerodynamic_model == 'gazebo_advanced_lift_drag':
                from .dtc_advanced_aero import surface_force
                force += surface_force(surface, air_velocity, rates)
                continue
            local_velocity = air_velocity+np.cross(rates, surface['position'])
            forward = np.asarray(surface['forward'])
            upward = np.asarray(surface['upward'])
            span = np.cross(forward, upward)
            span /= np.linalg.norm(span)
            plane = local_velocity-span*(span @ local_velocity)
            speed = np.linalg.norm(plane)
            if speed < .01 or forward @ local_velocity <= 0:
                continue
            alpha = math.atan2(-upward @ plane, forward @ plane)
            cl,cd = m.aerodynamic_coefficients(
                alpha, surface['cl0'], 0., surface['stall_angle'])
            sweep = speed*speed/max(1e-9, local_velocity @ local_velocity)
            pressure_area = .5*surface['rho']*speed*speed*surface['area']*sweep
            lift_direction = np.cross(span, plane)/speed
            force += pressure_area*(cl*lift_direction-cd*plane/speed)
        rotor_force = np.zeros(3)
        rotor_thrust = pusher_thrust = 0.0
        for motor,speed in zip(self.geometry['motors'], speeds):
            omega = max(0., speed)*self.geometry['esc_speed_to_rad_s']
            axis = np.asarray(motor['axis'])
            thrust = motor['thrust_coefficient']*omega*omega
            thrust_force = thrust*axis
            local_velocity = air_velocity+np.cross(rates, motor['position'])
            perpendicular = local_velocity-axis*(axis @ local_velocity)
            force += thrust_force-omega*motor['drag_coefficient']*perpendicular
            if motor['role'] == 'lift':
                rotor_force += thrust_force
                rotor_thrust += thrust
            else:
                pusher_thrust += thrust
        return rotation @ force, -(rotation @ rotor_force)[2], rotor_thrust, pusher_thrust

    def update(self, now, armed, landed):
        required = ('acceleration','attitude','velocity','rates','esc','feedback')
        if any(not self.history.get(key) for key in required):
            return False
        stamp = min(self.history[key][-1][0] for key in required)
        wind_history = self.history.get('wind')
        if wind_history and 0 <= now-wind_history[-1][0] <= .2:
            stamp = min(stamp,wind_history[-1][0])
        if stamp <= self.last_sample or not 0 <= now-stamp <= .35:
            return False
        samples = {key:self.sample(key,stamp) for key in required}
        if any(value is None for value in samples.values()):
            return False
        q = samples['attitude']
        velocity = samples['velocity']
        rotation = self.rotation(q)
        wind = self.sample('wind',stamp)
        self.wind_valid = wind is not None
        wind = np.zeros(3) if wind is None else wind
        force,rotor_up,rotor,pusher = self.physical_forces(
            q,velocity,samples['rates'],samples['esc'],wind)
        measured = -self.model.mass_kg*(rotation @ samples['acceleration'])[2]
        predicted = -force[2]
        pitch = math.asin(clamp(-rotation[2,0],-1.,1.))
        speed = np.linalg.norm(velocity-wind)
        airspeed = self.sample('airspeed',stamp)
        if airspeed is not None:
            speed = max(0.,float(airspeed[0]))
        gamma = math.atan2(-velocity[2],max(.1,speed))
        lift,drag = self.model.aerodynamic_forces(speed,pitch-gamma)
        push_command,rotor_command = samples['feedback']
        rotor_drag = self.model.rotor_drag(
            speed,clamp(rotor_command,0.,1.),pitch-gamma,
            .5*(self.model.rotor_drag_min_n_per_mps+self.model.rotor_drag_max_n_per_mps))
        nominal = (rotor_command*self.model.rotor_max_thrust_n*math.cos(pitch)
                   +(push_command*self.model.pusher_max_thrust_n-rotor_drag)*math.sin(pitch)
                   +lift*math.cos(gamma)-drag*math.sin(gamma))
        elapsed = stamp-self.last_sample if self.last_sample else 0.
        airborne = armed and not landed
        restart = self.measured_n is None or elapsed > .35 or airborne and not self.was_airborne
        self.was_airborne = airborne
        self.last_sample = stamp
        self.updated_at = now
        self.rotor_n, self.pusher_n = rotor,pusher
        self.rotor_vertical_factor = rotation[2,2]
        self.nonrotor_n = predicted-rotor_up
        if restart:
            self.measured_n,self.predicted_n,self.nominal_n = measured,predicted,nominal
        else:
            gain = -math.expm1(-elapsed/self.model.vertical_force_bias_time_constant_s)
            self.measured_n += gain*(measured-self.measured_n)
            self.predicted_n += gain*(predicted-self.predicted_n)
            self.nominal_n += gain*(nominal-self.nominal_n)
            innovation = (measured-predicted)-self.bias_n
            self.variance_n2 += gain*(innovation*innovation-self.variance_n2)
        residual = self.measured_n-self.predicted_n
        self.bias_n = clamp(residual,-self.model.vertical_force_bias_limit_n,
                            self.model.vertical_force_bias_limit_n) if airborne else 0.
        if not airborne:
            self.variance_n2 = 0.0
        self.instantaneous_n = predicted+self.bias_n
        return True

    def fresh(self, now):
        return self.measured_n is not None and 0 <= now-self.updated_at < .35 and now-self.last_sample < .35

    @property
    def equivalent_bias_n(self):
        """Express the physical-force estimate in the longitudinal rollout model."""
        if self.predicted_n is None:
            return 0.
        return self.bias_n+self.predicted_n-self.nominal_n

    def collective_target(self, acceleration_up):
        force = self.model.mass_kg*(G+acceleration_up)
        target = (force-self.nonrotor_n-self.bias_n) / (
            self.model.rotor_max_thrust_n*max(.2,self.rotor_vertical_factor))
        return clamp(target,self.model.rotor_attitude_floor,1.)
