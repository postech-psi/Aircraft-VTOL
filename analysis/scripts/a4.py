import sys, numpy as np
from pyulog import ULog
u=ULog(sys.argv[1]); t0=u.start_timestamp
def g(n,i=0):
    for d in u.data_list:
        if d.name==n and d.multi_id==i: return d.data
T=lambda d:(d['timestamp'].astype(np.int64)-np.int64(t0))/1e6
lp=g('vehicle_local_position'); a=g('vehicle_attitude'); asp=g('airspeed'); m=g('vtol_mc_assist_status')
yaw=np.interp(T(lp),T(a),np.unwrap(np.arctan2(2*(a['q[0]']*a['q[3]']+a['q[1]']*a['q[2]']),1-2*(a['q[2]']**2+a['q[3]']**2))))
fwd=lp['vx']*np.cos(yaw)+lp['vy']*np.sin(yaw); side=-lp['vx']*np.sin(yaw)+lp['vy']*np.cos(yaw)
for lo,hi in [(2,6),(6,14),(14,22),(22,35)]:
    s=(T(lp)>=lo)&(T(lp)<hi)
    sm=(T(m)>=lo)&(T(m)<hi)
    print(f"{lo:2d}-{hi:2d}s body vel fwd={fwd[s].mean():5.2f} right={side[s].mean():5.2f} m/s | requested pitch {np.degrees(np.nanmean(m['requested_pitch'][sm])):6.1f} deg, commanded {np.degrees(np.nanmean(m['commanded_pitch'][sm])):5.1f} deg, pusher {np.nanmax(m['pusher_throttle'][sm]):.2f}, phase {np.unique(m['phase'][sm])}")
sa=asp['true_airspeed_m_s'] if 'true_airspeed_m_s' in asp else asp['indicated_airspeed_m_s']
print("pitot airspeed while airborne: median %.1f max %.1f m/s" % (np.median(sa[(T(asp)>3)&(T(asp)<35)]), sa[(T(asp)>3)&(T(asp)<35)].max()))
f=m['flags'].astype(int); print("share of samples with AIRSPEED_MISSING:", round(float(np.mean(f&512>0)),2), "PUSHER_DISABLED:", round(float(np.mean(f&1024>0)),2))
