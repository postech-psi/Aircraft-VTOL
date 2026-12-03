import sys, math, numpy as np
from pyulog import ULog
u=ULog(sys.argv[1]); t0=u.start_timestamp
def ds(n,i=0):
    for d in u.data_list:
        if d.name==n and d.multi_id==i: return d.data
def at(d,k,t):
    tt=(d['timestamp']-t0)/1e6; return np.interp(t,tt,d[k])
lp=ds('vehicle_local_position'); am=ds('actuator_motors'); ao=ds('actuator_outputs'); ma=ds('vtol_mc_assist_status')
att=ds('vehicle_attitude'); bat=ds('battery_status'); asp=ds('airspeed'); dp=ds('differential_pressure')
tl=(lp['timestamp']-t0)/1e6
print('mc_assist fields:', [k for k in (ma.keys() if ma is not None else [])][:30])
print(' t    vxy   pitch  m0    m1    m2    m3   push  pwm5  asst_thr asst_tgt  V      I    dp_pa  aspd')
for t in np.arange(math.ceil(tl[0]), tl[-1], float(sys.argv[2]) if len(sys.argv)>2 else 2.0):
    vxy=math.hypot(at(lp,'vx',t),at(lp,'vy',t))
    q=[at(att,'q[%d]'%i,t) for i in range(4)]; w,x,y,z=q; pitch=math.degrees(math.asin(max(-1,min(1,2*(w*y-z*x)))))
    m=[at(am,'control[%d]'%i,t) for i in range(5)]
    pwm=at(ao,'output[4]',t)
    a1=at(ma,'pusher_throttle',t) if ma is not None else float('nan'); a2=at(ma,'pusher_target',t) if ma is not None else float('nan')
    print('%5.1f %5.2f %6.1f '%(t,vxy,pitch)+' '.join('%5.2f'%v for v in m)+' %5.0f %8.2f %8.2f %6.2f %5.1f %6.1f %5.1f'%(pwm,a1,a2,at(bat,'voltage_v',t),at(bat,'current_a',t),at(dp,'differential_pressure_pa',t),at(asp,'indicated_airspeed_m_s',t)))
