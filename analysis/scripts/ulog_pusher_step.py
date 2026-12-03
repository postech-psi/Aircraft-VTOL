import sys, math, numpy as np
from pyulog import ULog
u=ULog(sys.argv[1]); t0=u.start_timestamp
def ds(n):
    for d in u.data_list:
        if d.name==n and d.multi_id==0: return d.data
sc=ds('sensor_combined'); am=ds('actuator_motors'); lp=ds('vehicle_local_position'); att=ds('vehicle_attitude')
ts=(sc['timestamp']-t0)/1e6; fx=sc['accelerometer_m_s2[0]']; fz=sc['accelerometer_m_s2[2]']
def smooth(x,n): return np.convolve(x,np.ones(n)/n,'same')
fxs=smooth(fx,40); fzs=smooth(fz,40)   # ~0.2 s at 200 Hz
ta=(am['timestamp']-t0)/1e6; up=np.nan_to_num(am['control[4]'])
tl=(lp['timestamp']-t0)/1e6; v=np.hypot(lp['vx'],lp['vy'])
tt=(att['timestamp']-t0)/1e6
w,x,y,z=[att['q[%d]'%i] for i in range(4)]; pit=np.degrees(np.arcsin(np.clip(2*(w*y-z*x),-1,1)))
I=lambda tq,tx,xx: np.interp(tq,tx,xx)
# find pusher on/off edges
on=up>0.3
edges=np.where(np.diff(on.astype(int))!=0)[0]
print(sys.argv[1], 'sample rate %.0f Hz'%(1/np.median(np.diff(ts))))
for e in edges:
    te=ta[e]; kind='ON ' if on[e+1] else 'OFF'
    print(f'--- pusher {kind} at {te:.2f} s')
    for dt in np.arange(-1.0,1.6,0.25):
        q=te+dt
        print(f'  {dt:+5.2f}s push {I(q,ta,up):4.2f} fx {I(q,ts,fxs):+6.2f} fz {I(q,ts,fzs):+6.2f} v {I(q,tl,v):4.1f} pitch {I(q,tt,pit):+5.1f}')
