import sys, numpy as np
from pyulog import ULog
u=ULog(sys.argv[1]); t0=u.start_timestamp
def g(n,i=0):
    for d in u.data_list:
        if d.name==n and d.multi_id==i: return d.data
T=lambda d:(d['timestamp'].astype(np.int64)-np.int64(t0))/1e6
c=g('vehicle_command'); t=T(c)
for cmd in np.unique(c['command']):
    s=c['command']==cmd; tt=t[s&(t>-5)]
    if len(tt): print(f"cmd {cmd}: n={len(tt)} first={tt.min():.1f} last={tt.max():.1f} comps={np.unique(c['source_component'][s])} ext={np.unique(c['from_external'][s])}")
a=g('vehicle_command_ack')
for cmd in np.unique(a['command']):
    s=a['command']==cmd; print(f"ack {cmd}: results={np.unique(a['result'][s], return_counts=True)}")
ts=g('trajectory_setpoint'); print("traj z range", np.nanmin(ts['position[2]']), np.nanmax(ts['position[2]']), "rate Hz", len(ts['timestamp'])/(T(ts)[-1]-T(ts)[0]))
ocm=g('offboard_control_mode'); print("ocm rate Hz (logged)", len(ocm['timestamp'])/(T(ocm)[-1]-T(ocm)[0]))
