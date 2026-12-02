import sys, numpy as np
from pyulog import ULog
u = ULog(sys.argv[1]); t0 = u.start_timestamp
def g(name, i=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == i: return d.data
def T(d): return (d['timestamp'].astype(np.int64) - np.int64(t0))/1e6
NAV = {0:'MANUAL',1:'ALTCTL',2:'POSCTL',3:'MISSION',4:'LOITER',5:'RTL',10:'ACRO',12:'DESCEND',13:'TERM',14:'OFFBOARD',15:'STAB',17:'TAKEOFF',18:'LAND',19:'FOLLOW',20:'PRECLAND',21:'ORBIT',22:'VTOL_TAKEOFF'}
vs = g('vehicle_status'); last=None
print("== nav_state / arming")
for t,n,a,vt,fw in zip(T(vs), vs['nav_state'], vs['arming_state'], vs['vehicle_type'], vs['in_transition_mode']):
    k=(n,a,vt,fw)
    if k!=last: print(f"{t:7.2f}s nav={NAV.get(int(n),n)} arm={a} vtype={vt} intrans={fw}"); last=k
print("== vtol_vehicle_status"); d=g('vtol_vehicle_status')
for k in d:
    if k!='timestamp': print(k, np.unique(d[k]))
print("== commands")
c=g('vehicle_command')
for t,cmd,p1,p2,p3,ss in zip(T(c),c['command'],c['param1'],c['param2'],c['param3'],c['source_system']):
    if t<0: t=-1
    print(f"{t:7.2f} cmd={cmd} p={p1:.0f},{p2:.0f},{p3:.0f} src={ss}")
