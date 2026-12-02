import sys, numpy as np
from pyulog import ULog
u = ULog(sys.argv[1]); t0 = u.start_timestamp
def g(name, i=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == i: return d.data
def T(d): return (d['timestamp'].astype(np.int64) - np.int64(t0))/1e6
def at(d, t):
    return int(np.clip(np.searchsorted(T(d), t), 0, len(d['timestamp'])-1))
lp=g('vehicle_local_position'); sp=g('vehicle_local_position_setpoint'); ts=g('trajectory_setpoint')
att=g('vehicle_attitude'); asp=g('vehicle_attitude_setpoint'); mot=g('actuator_motors'); out=g('actuator_outputs')
ocm=g('offboard_control_mode'); bat=g('battery_status'); hte=g('hover_thrust_estimate'); mca=g('vtol_mc_assist_status')
def eul(q):
    w,x,y,z=q
    return np.degrees([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)), np.arcsin(np.clip(2*(w*y-z*x),-1,1)), np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))])
print("   t |  x     y     z  |  vx   vy   vz | spx   spy   spz  spvx spvy | tsp x,y,z / vx,vy | roll pitch yaw | rsp psp ysp | thrSPz | m0  m1  m2  m3  m4 | out0..5 | V   A")
for t in np.arange(0, T(lp)[-1], 1.0):
    i=at(lp,t); j=at(sp,t); k=at(ts,t); a=at(att,t); b=at(asp,t); m=at(mot,t); o=at(out,t); bb=at(bat,t)
    e=eul([att[f'q[{n}]'][a] for n in range(4)])
    qd=[asp[f'q_d[{n}]'][b] for n in range(4)]; ed=eul(qd)
    tx=[ts[f'position[{n}]'][k] for n in range(3)]; tv=[ts[f'velocity[{n}]'][k] for n in range(2)]
    ms=[mot[f'control[{n}]'][m] for n in range(5)]
    os_=[out[f'output[{n}]'][o] for n in range(6)]
    print(f"{t:4.0f} |{lp['x'][i]:6.2f}{lp['y'][i]:6.2f}{lp['z'][i]:6.2f} |{lp['vx'][i]:5.2f}{lp['vy'][i]:5.2f}{lp['vz'][i]:5.2f} |{sp['x'][j]:6.2f}{sp['y'][j]:6.2f}{sp['z'][j]:6.2f}{sp['vx'][j]:5.2f}{sp['vy'][j]:5.2f} | {tx[0]:5.1f}{tx[1]:5.1f}{tx[2]:5.1f}/{tv[0]:4.1f}{tv[1]:4.1f} |{e[0]:5.1f}{e[1]:5.1f}{e[2]:6.0f} |{ed[0]:5.1f}{ed[1]:5.1f}{ed[2]:5.0f} | {asp['thrust_body[2]'][b]:5.2f} | " + " ".join(f"{v:4.2f}" for v in ms) + " | " + " ".join(f"{v:4.0f}" for v in os_) + f" | {bat['voltage_v'][bb]:4.1f} {bat['current_a'][bb]:4.0f}")
print("xy_valid", np.unique(lp['xy_valid']), "z_valid", np.unique(lp['z_valid']), "eph max", lp['eph'].max(), "xy_global", np.unique(lp['xy_global']))
print("ocm flags pos/vel/acc/att", [np.unique(ocm[f]) for f in ('position','velocity','acceleration','attitude','body_rate')])
if mca is not None:
    print("mc_assist fields:", [k for k in mca])
    for t in np.arange(0, T(mca)[-1], 3.0):
        i=at(mca,t); print(f"{t:4.0f} " + " ".join(f"{k}={mca[k][i]:.3g}" for k in mca if k!='timestamp'))
