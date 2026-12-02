"""Estimate yaw control effectiveness sign: regress yaw angular acceleration on yaw torque setpoint.

Correct sign: positive torque_z -> positive yaw acceleration (slope > 0).
Also regress against the motor-level yaw moment sum(KM_i * u_i) using the logged KM signs.
"""
import sys
import numpy as np
from pyulog import ULog

for path in sys.argv[1:]:
    u = ULog(path)
    t0 = int(u.start_timestamp)

    def get(name):
        for d in u.data_list:
            if d.name == name and d.multi_id == 0:
                return d.data

    def tt(d):
        return (d["timestamp"].astype(np.int64) - t0) / 1e6

    av = get("vehicle_angular_velocity"); tav = tt(av)
    tq = get("vehicle_torque_setpoint"); ttq = tt(tq)
    mot = get("actuator_motors"); tm = tt(mot)
    land = get("vehicle_land_detected"); tl = tt(land)
    st = get("vehicle_status"); ts = tt(st)
    p = u.initial_parameters
    km = np.array([p.get(f"CA_ROTOR{i}_KM", 0) for i in range(4)])

    g = np.arange(max(tav[0], tm[0]), min(tav[-1], tm[-1]), 0.02)
    r = np.interp(g, tav, av["xyz[2]"])
    # smooth then differentiate
    k = np.ones(5) / 5
    rs = np.convolve(r, k, "same")
    rdot = np.gradient(rs, g)
    tz = np.interp(g, ttq, tq["xyz[2]"])
    m = np.vstack([np.interp(g, tm, np.nan_to_num(mot[f"control[{i}]"])) for i in range(4)])
    ymom = km @ m  # sign convention of the configured geometry

    landed = np.interp(g, tl, land["landed"].astype(float)) > 0.5
    armed = np.interp(g, ts, (st["arming_state"] == 2).astype(float)) > 0.5
    thr = m.mean(0)
    air = armed & ~landed & (thr > 0.3)
    # use the first airborne seconds before any runaway, and also all airborne
    for label, sel in (("all airborne", air), ("|r|<30dps", air & (np.abs(np.degrees(r)) < 30))):
        if sel.sum() < 30:
            print(f"{path.split('/')[-1]} {label}: too few samples")
            continue
        # delay: response lags command ~40 ms; shift by 2 samples
        lag = 2
        x = tz[sel.nonzero()[0][:-lag]] if False else None
        idx = sel.nonzero()[0]
        idx = idx[idx + lag < len(g)]
        a1 = np.polyfit(tz[idx], rdot[idx + lag], 1)[0]
        c1 = np.corrcoef(tz[idx], rdot[idx + lag])[0, 1]
        a2 = np.polyfit(ymom[idx], rdot[idx + lag], 1)[0]
        print(f"{path.split('/')[-1]:14s} {label:13s} n={len(idx):4d}  d(yawrate)/dt vs Tz: slope {np.degrees(a1):8.0f} dps2/unit corr {c1:5.2f}"
              f" | vs sum(KM*u): slope {np.degrees(a2):8.0f}")
