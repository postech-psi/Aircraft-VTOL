"""Zero-control-surface AdvancedLiftDrag force law (Gazebo Sim 8).

The current SDF has zero force rate and sideslip derivatives. Moments remain
the responsibility of PX4 attitude control; this is a force predictor only.
"""
import math
import numpy as np

def coefficients(alpha, s, flat_drag=None):
    a=math.exp(max(-700.,min(700.,-15.*(alpha-s['stall_angle']))))
    b=math.exp(max(-700.,min(700.,15.*(alpha+s['stall_angle']))))
    sigma=1.-(a/(1.+a))*(b/(1.+b))
    cl=(1.-sigma)*(s['cl0']+s['cla']*alpha)+sigma*2.*math.copysign(1.,alpha)*math.sin(alpha)**2*math.cos(alpha)
    flat = flat_plate_drag(s) if flat_drag is None else flat_drag
    cd=(1.-sigma)*(s['cd0']+cl*cl/(math.pi*s['ar']*s['eff']))+sigma*flat*math.sin(alpha)**2
    return cl,cd

def flat_plate_drag(surface):
    aspect = surface['ar']
    return 2. / (1. + math.exp(-.224 - .115 * max(aspect, 1. / aspect)))


def surface_force(surface, velocity, rates):
    v=np.asarray(velocity)+np.cross(rates,surface['position'])
    forward=np.asarray(surface['forward']);up=np.asarray(surface['upward'])
    span=np.cross(forward,up);span/=np.linalg.norm(span)
    plane=v-span*np.dot(v,span);speed=np.linalg.norm(plane)
    if speed<1e-9:return np.zeros(3)
    alpha=math.atan2(-np.dot(up,plane),np.dot(forward,plane))
    cl,cd=coefficients(alpha,surface)
    return .5*surface['rho']*surface['area']*speed**2*(cl*np.cross(span,plane)/speed-cd*plane/speed)

def prepare_longitudinal_surfaces(surfaces):
    """Precompute the fixed span axis and flat-plate drag of each surface."""
    prepared = []
    for surface in surfaces:
        fx, fy, fz = surface['forward']
        ux, uy, uz = surface['upward']
        span = (fy*uz-fz*uy, fz*ux-fx*uz, fx*uy-fy*ux)
        norm = math.sqrt(sum(component**2 for component in span))
        prepared.append((surface, tuple(component/norm for component in span), flat_plate_drag(surface)))
    return tuple(prepared)


def longitudinal_forces(surfaces, airspeed, alpha, rho):
    return prepared_longitudinal_forces(prepare_longitudinal_surfaces(surfaces), airspeed, alpha, rho)


def prepared_longitudinal_forces(surfaces, airspeed, alpha, rho):
    """Evaluate the exact zero-rate slice with cached surface geometry."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    vx, vz = airspeed*ca, airspeed*sa
    force_x = force_z = 0.
    for surface, (sx, sy, sz), flat_drag in surfaces:
        flow = vx*sx + vz*sz
        x, y, z = vx-flow*sx, -flow*sy, vz-flow*sz
        speed2 = x*x + y*y + z*z
        if speed2 < 1e-18:
            continue
        fx, fy, fz = surface['forward']
        ux, uy, uz = surface['upward']
        angle = math.atan2(-(ux*x+uy*y+uz*z), fx*x+fy*y+fz*z)
        cl, cd = coefficients(angle, surface, flat_drag)
        scale = .5*rho*surface['area']*math.sqrt(speed2)
        force_x += scale*(cl*(sy*z-sz*y)-cd*x)
        force_z += scale*(cl*(sx*y-sy*x)-cd*z)
    return force_x*sa-force_z*ca, -force_x*ca-force_z*sa
