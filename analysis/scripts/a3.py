import sys, re, numpy as np
from pyulog import ULog
u = ULog(sys.argv[1]); t0=u.start_timestamp
p=u.initial_parameters
pat=re.compile(r'^(VT_|CA_|MPC_|MC_|PWM_MAIN_FUNC|PWM_AUX_FUNC|PWM_MAIN_DIS|PWM_MAIN_MIN|PWM_MAIN_MAX|DSHOT|BAT|COM_LOW|COM_OF|COM_OBL|NAV_|SYS_AUTOSTART|SYS_CTRL|EKF2_(GPS_CTRL|HGT_REF|MAG_TYPE|BARO|EV_CTRL|AID)|THR_MDL|LNDMC|SYS_VEHICLE|MIS_TAKEOFF|RTL_TYPE|WV_|FW_ARSP_MODE|ASPD_|CBRK|SENS_BOARD_ROT|CAL_MAG.*ROT|UXRCE|COM_RC_IN|COM_RCL|GF_)')
for k in sorted(p):
    if pat.match(k): print(f"{k}={p[k]:g}")
print("changed during log:", [(m[1],m[2]) for m in u.changed_parameters if m[0]>t0][:30])
def g(name,i=0):
    for d in u.data_list:
        if d.name==name and d.multi_id==i: return d.data
ld=g('vehicle_land_detected'); T=lambda d:(d['timestamp'].astype(np.int64)-np.int64(t0))/1e6
last=None
for t,l,m,gc in zip(T(ld),ld['landed'],ld['maybe_landed'],ld['ground_contact']):
    if (l,m,gc)!=last: print(f"land {t:6.2f} landed={l} maybe={m} ground={gc}"); last=(l,m,gc)
c=g('vehicle_command')
for t,cmd,sc,ss,fe in zip(T(c),c['command'],c['source_component'],c['source_system'],c['from_external']):
    if cmd in (21,1000,1001,185): print(f"cmd {cmd} t={t:.1f} src={ss}/{sc} ext={fe}")
ca=g('control_allocator_status')
print("ca unallocated torque max", [float(np.nanmax(np.abs(ca[f'unallocated_torque[{i}]']))) for i in range(3)], "thrust", [float(np.nanmax(np.abs(ca[f'unallocated_thrust[{i}]']))) for i in range(3)])
print("ca saturation ", np.unique(ca['actuator_saturation[4]']), np.unique(ca['actuator_saturation[1]']))
ca1=g('control_allocator_status',1); print("ca1 unalloc thrust x max", float(np.nanmax(np.abs(ca1['unallocated_thrust[0]']))))
ts1=g('vehicle_thrust_setpoint',1); ts0=g('vehicle_thrust_setpoint',0)
print("thrust_sp inst0 x range", float(np.nanmin(ts0['xyz[0]'])), float(np.nanmax(ts0['xyz[0]'])), "inst1 x", float(np.nanmin(ts1['xyz[0]'])), float(np.nanmax(ts1['xyz[0]'])))
ld2=g('vtol_mc_assist_status'); print("phase set", np.unique(ld2['phase']), "flags set", np.unique(ld2['flags']))
im=g('vehicle_imu_status'); print("accel vib max", float(im['accel_vibration_metric'].max()), "gyro vib", float(im['gyro_vibration_metric'].max()))
r=g('estimator_innovation_test_ratios'); print("mag test ratio max", float(np.nanmax(r['mag_field[0]'])), "heading", float(np.nanmax(r['heading'])))
w=g('wind') or g('estimator_wind') if g('wind') is not None else None
if g('wind') is not None:
    w=g('wind'); print("wind N,E mean", float(np.mean(w['windspeed_north'])), float(np.mean(w['windspeed_east'])))
gps=g('sensor_gps'); print("gps fix", np.unique(gps['fix_type']), "sats", gps['satellites_used'].min(), "eph max", float(gps['eph'].max()))
mc=g('manual_control_setpoint'); print("RC sticks max |roll,pitch|", float(np.nanmax(np.abs(mc['roll']))), float(np.nanmax(np.abs(mc['pitch']))), "valid", np.unique(mc['valid']))
