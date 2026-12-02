"""Fine timeline around yaw departure: torque setpoints, motor commands, rates, outputs, thrust."""
import sys
import numpy as np
from pyulog import ULog

u = ULog(sys.argv[1])
t0 = int(u.start_timestamp)
t_from, t_to, dt = (float(x) for x in (sys.argv[2:5] if len(sys.argv) > 4 else (2, 9, 0.25)))


def get(name, inst=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    return None


def tt(d):
    return (d["timestamp"].astype(np.int64) - t0) / 1e6


att = get("vehicle_attitude")
ta = tt(att)
q = [att[f"q[{k}]"] for k in range(4)]
yaw = np.degrees(np.unwrap(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))))
roll = np.degrees(np.arctan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)))
pitch = np.degrees(np.arcsin(np.clip(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1)))
av = get("vehicle_angular_velocity"); tav = tt(av)
tq = get("vehicle_torque_setpoint"); ttq = tt(tq)
th = get("vehicle_thrust_setpoint"); tth = tt(th)
mot = get("actuator_motors"); tm = tt(mot)
out = get("actuator_outputs"); to = tt(out)
lp = get("vehicle_local_position"); tl = tt(lp)
cas = get("control_allocator_status"); tc = tt(cas)

print(" t    z     roll  pitch  yaw    p     q     r(dps)  Tx     Ty     Tz    thr   m0   m1   m2   m3   m4   out1..5      unTz  sat")
for t in np.arange(t_from, t_to, dt):
    f = lambda tsrc, v: np.interp(t, tsrc, v)
    line = f"{t:4.1f} {f(tl, lp['z']):5.2f} {f(ta, roll):6.1f} {f(ta, pitch):6.1f} {f(ta, yaw):6.1f}"
    line += f" {np.degrees(f(tav, av['xyz[0]'])):5.0f} {np.degrees(f(tav, av['xyz[1]'])):5.0f} {np.degrees(f(tav, av['xyz[2]'])):6.0f}"
    line += f"  {f(ttq, tq['xyz[0]']):6.3f} {f(ttq, tq['xyz[1]']):6.3f} {f(ttq, tq['xyz[2]']):6.3f} {-f(tth, th['xyz[2]']):5.2f}"
    line += " " + " ".join(f"{f(tm, mot[f'control[{k}]']):4.2f}" for k in range(5))
    line += "  " + " ".join(f"{f(to, out[f'output[{k}]']):4.0f}" for k in range(5))
    line += f"  {f(tc, cas['unallocated_torque[2]']):5.2f} {int(f(tc, cas['actuator_saturation[0]'])) if 'actuator_saturation[0]' in cas else ''}"
    print(line)
