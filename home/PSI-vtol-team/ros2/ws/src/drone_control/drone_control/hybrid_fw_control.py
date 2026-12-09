"""Rotor-supported FW longitudinal control; airframe model must be validated before flight.

NPFG owns bank/yaw, this loop owns longitudinal force allocation. PX4 owns
attitude/rate control, actuator slew limits and final failsafe authority.
"""
import math
from .dtc_reachability import G, clamp

class HybridFwControl:
    def __init__(self):
        self.integral = 0.
        self.last_time = None
        self.previous_speed = None
        self.filtered_acceleration = 0.

    def update(self, model, now, airspeed, target_speed, pitch, roll, climb_rate,
               rotor, measured_pusher):
        dt = 0. if self.last_time is None else clamp(now-self.last_time, 0., .1)
        self.last_time = now
        error = target_speed-airspeed
        gamma = math.atan2(climb_rate, max(.5,airspeed))
        q = .25*(model.rho_min+model.rho_max)*airspeed**2
        # Retain requested wing support while lift rotors supply the remainder.
        wing_force = model.fw_min_lift_fraction*model.mass_kg*G/max(.7,math.cos(roll))
        alpha_target = model.advanced_pitch_for_lift(wing_force/max(.1,q))
        pitch_target = clamp(gamma+alpha_target, -.12, model.cruise_pitch_limit_rad)
        lift,drag = model.aerodynamic_forces(airspeed,pitch-gamma)
        rotor_drag = model.rotor_drag(airspeed,rotor,pitch-gamma,
                            .5*(model.rotor_drag_min_n_per_mps+model.rotor_drag_max_n_per_mps))
        feedforward = (drag+rotor_drag*math.cos(pitch)
                       +rotor*model.rotor_max_thrust_n*math.sin(pitch)
                       +lift*math.sin(gamma))
        if model.cruise_target_mps and dt > .001 and self.previous_speed is not None:
            observed = clamp((airspeed - self.previous_speed) / dt, -4., 4.)
            self.filtered_acceleration += dt / (.45 + dt) * (observed - self.filtered_acceleration)
        self.previous_speed = airspeed
        if model.cruise_target_mps:
            # Use the target attitude for feedforward as the pitch loop catches up.
            feedforward += rotor*model.rotor_max_thrust_n*(math.sin(pitch_target)-math.sin(pitch))
            acceleration = clamp(2.2*error - 1.2*self.filtered_acceleration + self.integral, -.8, 2.)
        else:
            acceleration = clamp(.8*error+self.integral,-1.5,1.5)
        desired = (feedforward+model.mass_kg*acceleration)/(model.pusher_max_thrust_n*max(.7,math.cos(pitch)))
        output_limit = 1.0 if model.rotor_supported_terminal else 0.3
        output = clamp(desired,0.,output_limit)
        # Conditional integration avoids windup when a nonreversing pusher
        # cannot brake or when positive thrust reaches the command ceiling.
        if (not model.cruise_target_mps or abs(error) < .6) and (0.<desired<output_limit or desired<=0. and error>0. or desired>=output_limit and error<0.):
            self.integral=clamp(self.integral+.15*error*dt,-.5,.5)
        return output,pitch_target
