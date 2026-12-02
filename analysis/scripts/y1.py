"""Yaw tracking check for a PX4 ULog: setpoint vs actual, rate tracking, torque saturation, heading health."""
import sys
import numpy as np
from pyulog import ULog

NAV = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "MISSION", 4: "LOITER", 5: "RTL", 14: "OFFBOARD", 15: "STAB", 18: "LAND", 17: "TAKEOFF"}


def get(u, name, inst=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    return None


def yaw_from_q(q0, q1, q2, q3):
    return np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 ** 2 + q3 ** 2))


def interp(t, tsrc, v):
    return np.interp(t, tsrc, v)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


u = ULog(sys.argv[1])
t0 = u.start_timestamp
att = get(u, "vehicle_attitude")
ta = (att["timestamp"].astype(np.int64) - int(t0)) / 1e6
yaw = yaw_from_q(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])

sp = get(u, "vehicle_attitude_setpoint")
ts = (sp["timestamp"].astype(np.int64) - int(t0)) / 1e6
yaw_sp = yaw_from_q(sp["q_d[0]"], sp["q_d[1]"], sp["q_d[2]"], sp["q_d[3]"])

st = get(u, "vehicle_status")
tst = (st["timestamp"].astype(np.int64) - int(t0)) / 1e6
arm = st["arming_state"]
nav = st["nav_state"]

land = get(u, "vehicle_land_detected")
tl = (land["timestamp"].astype(np.int64) - int(t0)) / 1e6

# flight window: armed and not landed
tt = ts
armed = np.interp(tt, tst, (arm == 2).astype(float)) > 0.5
landed = np.interp(tt, tl, land["landed"].astype(float)) > 0.5
air = armed & ~landed
print(f"log {sys.argv[1].split('/')[-1]}: {air.sum()} airborne attitude-sp samples, {tt[air].min() if air.any() else 0:.1f}-{tt[air].max() if air.any() else 0:.1f} s")

err = np.degrees(wrap(yaw_sp - np.interp(ts, ta, np.unwrap(yaw))))
err = np.degrees(wrap(np.radians(err)))
navs = nav[np.clip(np.searchsorted(tst, ts, side="right") - 1, 0, len(nav) - 1)].astype(int)
for n in np.unique(navs[air]):
    m = air & (navs == n)
    e = err[m]
    print(f"  {NAV.get(n, str(n)):9s} n={m.sum():5d} yaw err mean {e.mean():6.1f}  |err| p50 {np.percentile(abs(e),50):5.1f} p95 {np.percentile(abs(e),95):5.1f} max {abs(e).max():5.1f} deg;"
          f" yaw sp range {np.degrees(yaw_sp[m]).min():6.1f}..{np.degrees(yaw_sp[m]).max():6.1f}, actual {np.degrees(np.interp(ts[m], ta, yaw)).min():6.1f}..{np.degrees(np.interp(ts[m], ta, yaw)).max():6.1f}")

# 2 s timeline
print("  t     nav       yaw_sp  yaw   err  yawrate_sp rate  torque_z unalloc_z  m0..m3")
rsp = get(u, "vehicle_rates_setpoint")
tr = (rsp["timestamp"].astype(np.int64) - int(t0)) / 1e6
av = get(u, "vehicle_angular_velocity")
tav = (av["timestamp"].astype(np.int64) - int(t0)) / 1e6
tq = get(u, "vehicle_torque_setpoint")
ttq = (tq["timestamp"].astype(np.int64) - int(t0)) / 1e6
cas = get(u, "control_allocator_status")
tca = (cas["timestamp"].astype(np.int64) - int(t0)) / 1e6 if cas is not None else None
mot = get(u, "actuator_motors")
tm = (mot["timestamp"].astype(np.int64) - int(t0)) / 1e6
if air.any():
    for t in np.arange(tt[air].min(), tt[air].max(), 2.0):
        i = np.searchsorted(ts, t)
        ys = np.degrees(yaw_sp[min(i, len(ts) - 1)])
        ya = np.degrees(np.interp(t, ta, yaw))
        line = f"  {t:5.1f} {NAV.get(int(np.interp(t, tst, nav)), '?'):9s} {ys:6.1f} {ya:6.1f} {np.degrees(wrap(np.radians(ys-ya))):5.1f}"
        line += f"  {np.degrees(np.interp(t, tr, rsp['yaw'])):7.1f} {np.degrees(np.interp(t, tav, av['xyz[2]'])):6.1f}"
        line += f"  {np.interp(t, ttq, tq['xyz[2]']):7.3f}"
        line += f"  {np.interp(t, tca, cas['unallocated_torque[2]']):7.3f}" if cas is not None else "     -  "
        line += "  " + " ".join(f"{np.interp(t, tm, mot[f'control[{k}]']):.2f}" for k in range(4))
        print(line)

# torque saturation stats in air
if cas is not None and air.any():
    a2 = np.interp(tca, ts, air.astype(float)) > 0.5
    un = np.abs(cas["unallocated_torque[2]"][a2])
    tzz = np.abs(np.interp(tca[a2], ttq, tq["xyz[2]"]))
    print(f"  yaw torque cmd |p50| {np.percentile(tzz,50):.3f} p95 {np.percentile(tzz,95):.3f}; unallocated yaw >0.01 in {100*(un>0.01).mean():.0f}% of air samples, p95 {np.percentile(un,95):.3f}")
    m4 = np.vstack([np.interp(tca[a2], tm, mot[f"control[{k}]"]) for k in range(4)])
    print(f"  motors: any >=0.98 in {100*(m4.max(0)>=0.98).mean():.0f}%, any <=0.05 in {100*(m4.min(0)<=0.05).mean():.0f}%; mean per motor " + " ".join(f"{x:.2f}" for x in m4.mean(1)))

# heading estimate health
itr = get(u, "estimator_innovation_test_ratios")
if itr is not None:
    ti = (itr["timestamp"].astype(np.int64) - int(t0)) / 1e6
    for k in ("heading", "mag_field[0]", "mag_field[1]", "mag_field[2]"):
        if k in itr:
            print(f"  innov test ratio {k}: p95 {np.percentile(itr[k],95):.2f} max {itr[k].max():.2f}")
sf = get(u, "estimator_status_flags")
if sf is not None:
    for k in ("cs_yaw_align", "cs_mag_hdg", "cs_mag_3d", "cs_gps_yaw", "cs_mag_fault", "cs_mag_field_disturbed", "cs_ev_yaw", "cs_yaw_manual"):
        if k in sf:
            v = sf[k]
            print(f"  {k}: fraction true {v.mean():.2f}, changes {int((np.diff(v.astype(int))!=0).sum())}")
mag = get(u, "vehicle_magnetometer")
if mag is not None:
    tmg = (mag["timestamp"].astype(np.int64) - int(t0)) / 1e6
    norm = np.sqrt(mag["magnetometer_ga[0]"] ** 2 + mag["magnetometer_ga[1]"] ** 2 + mag["magnetometer_ga[2]"] ** 2)
    a3 = np.interp(tmg, ts, air.astype(float)) > 0.5
    g = ~a3 & (np.interp(tmg, tst, (arm == 2).astype(float)) < 0.5)
    print(f"  mag |B| disarmed {norm[g].mean() if g.any() else float('nan'):.3f} G, airborne {norm[a3].mean() if a3.any() else float('nan'):.3f} G (min {norm[a3].min() if a3.any() else float('nan'):.3f}, max {norm[a3].max() if a3.any() else float('nan'):.3f})")

# heading from GPS track vs yaw is meaningless in hover; compare mag-only heading to EKF yaw
if mag is not None:
    hx = mag["magnetometer_ga[0]"]; hy = mag["magnetometer_ga[1]"]
    # tilt-compensate using attitude
    q = [np.interp(tmg, ta, att[f"q[{k}]"]) for k in range(4)]
    roll = np.arctan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
    pitch = np.arcsin(np.clip(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1))
    hz = mag["magnetometer_ga[2]"]
    xh = hx * np.cos(pitch) + hy * np.sin(roll) * np.sin(pitch) + hz * np.cos(roll) * np.sin(pitch)
    yh = hy * np.cos(roll) - hz * np.sin(roll)
    mhead = np.arctan2(-yh, xh) + np.radians(-8.68)
    d = np.degrees(wrap(mhead - np.interp(tmg, ta, np.unwrap(yaw))))
    for lbl, m in (("disarmed", ~a3), ("airborne", a3)):
        if m.any():
            print(f"  mag heading - EKF yaw ({lbl}): mean {d[m].mean():6.1f}, sd {d[m].std():5.1f} deg")
