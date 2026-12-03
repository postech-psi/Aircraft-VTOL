"""Vehicle identification from the flight ULogs + lift-motor bench curve.

  ulogenv/bin/python vehicle_id.py <ulog> [<ulog> ...]

Bench curve: home/thrust_map_update/.../thrust_anchors.csv (single lift motor, static, load cell).
Output mapping (all logs): MAIN1=Motor3 FL, MAIN2=Motor1 FR, MAIN3=Motor4 RR, MAIN4=Motor2 RL, MAIN5=pusher.
Rotor geometry signs from CA_ROTOR*: Motor1 (+x,+y,KM+), Motor2 (-x,-y,KM+), Motor3 (+x,-y,KM-), Motor4 (-x,+y,KM-).
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

ROOT = Path(__file__).resolve().parents[2]
ANCH = ROOT / 'home/thrust_map_update/Pixhawk6C_PSI_1.17_ThrustMap_MC_20261203/thrust_anchors.csv'
rows = list(csv.DictReader(ANCH.open()))
PWM = np.array([float(r['pwm_us']) for r in rows])
TMC = np.array([float(r['mc_n']) for r in rows])
TPSH = np.array([float(r['pusher_n']) for r in rows])
G = 9.80665

# per MAIN channel 1..4: name, x sign, y sign, yaw (KM) sign
CH = [('FL', +1, -1, -1), ('FR', +1, +1, +1), ('RR', -1, +1, -1), ('RL', -1, -1, +1)]


def T(pwm):
    return np.interp(pwm, PWM, TMC, left=0.0)


def topic(u, name, mid=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == mid:
            return d.data
    return None


def load(path):
    u = ULog(str(path), ['actuator_outputs', 'battery_status', 'sensor_combined', 'vehicle_local_position',
                         'vehicle_attitude', 'vehicle_land_detected', 'vehicle_angular_velocity',
                         'hover_thrust_estimate'])
    t0 = u.start_timestamp
    ao = topic(u, 'actuator_outputs')
    ta = (ao['timestamp'] - t0) / 1e6
    pwm = np.stack([ao['output[%d]' % i] for i in range(5)], 1)
    sc = topic(u, 'sensor_combined')
    ts = (sc['timestamp'] - t0) / 1e6
    acc = np.stack([sc['accelerometer_m_s2[%d]' % i] for i in range(3)], 1)
    # 0.1 s centred box average of specific force at the 10 Hz output stamps
    cs = np.vstack([np.zeros(3), np.cumsum(acc, 0)])
    lo = np.searchsorted(ts, ta - 0.05)
    hi = np.searchsorted(ts, ta + 0.05)
    f = (cs[hi] - cs[lo]) / np.maximum(hi - lo, 1)[:, None]
    bs = topic(u, 'battery_status')
    tb = (bs['timestamp'] - t0) / 1e6
    V = np.interp(ta, tb, bs['voltage_v'])
    lp = topic(u, 'vehicle_local_position')
    tl = (lp['timestamp'] - t0) / 1e6
    z = np.interp(ta, tl, lp['z'])
    vx = np.interp(ta, tl, lp['vx'])
    vy = np.interp(ta, tl, lp['vy'])
    vz = np.interp(ta, tl, lp['vz'])
    at = topic(u, 'vehicle_attitude')
    tq = (at['timestamp'] - t0) / 1e6
    q = np.stack([np.interp(ta, tq, at['q[%d]' % i]) for i in range(4)], 1)
    q /= np.linalg.norm(q, axis=1)[:, None]
    w, x, y, zz = q.T
    yaw = np.arctan2(2 * (w * zz + x * y), 1 - 2 * (y * y + zz * zz))
    pitch = np.arcsin(np.clip(2 * (w * y - zz * x), -1, 1))
    roll = np.arctan2(2 * (w * x + y * zz), 1 - 2 * (x * x + y * y))
    # body-x velocity (horizontal, along heading)
    ub = vx * np.cos(yaw) + vy * np.sin(yaw)
    ld = topic(u, 'vehicle_land_detected')
    tld = (ld['timestamp'] - t0) / 1e6
    # land detector is logged at 1 Hz and lags; use lift PWM + height instead
    z0 = np.median(z[ta < ta[0] + 1.0])
    h = -(z - z0)
    landed = (pwm[:, :4].mean(1) < 1350) | (h < 1.0)
    av = topic(u, 'vehicle_angular_velocity')
    tw = (av['timestamp'] - t0) / 1e6
    om = np.stack([av['xyz[%d]' % i] for i in range(3)], 1)
    hte = topic(u, 'hover_thrust_estimate')
    hov = None
    if hte is not None:
        th = (hte['timestamp'] - t0) / 1e6
        hov = np.interp(ta, th, hte['hover_thrust'])
    return dict(name=Path(path).stem, ta=ta, pwm=pwm, f=f, V=V, h=h, vx=vx, vy=vy, vz=vz, ub=ub,
                pitch=pitch, roll=roll, landed=landed, tw=tw, om=om, hov=hov)


def main(paths):
    logs = [load(p) for p in paths]
    print('Bench: single lift motor, T(1590 us) = %.1f N, T(1800) = %.1f N' % (T(1590), T(1800)))

    # ---------------- 1. Hover thrust balance -> mass x (V/Vb)^k ----------------
    allX, allY, allL = [], [], []
    print('\n[1] Hover: rotor thrust from bench / measured specific force (pusher off, h>1.5 m, |v|<1.0, |vz|<0.3)')
    for L in logs:
        Ti = T(L['pwm'][:, :4])
        Tsum = Ti.sum(1)
        fz = -L['f'][:, 2]
        spd = np.hypot(L['vx'], L['vy'])
        m = (~L['landed']) & (L['h'] > 1.5) & (L['pwm'][:, 4] < 1150) & (spd < 1.0) & (np.abs(L['vz']) < 0.3) & (fz > 5)
        L['hover'] = m
        if m.sum() < 10:
            print('  %s: too few hover samples (%d)' % (L['name'], m.sum()))
            continue
        ratio = Tsum[m] / fz[m]
        print('  %-9s n=%4d  V %.2f-%.2f  sumT %.1f N  fz %.2f  sumT/fz = %.2f kg (bench-voltage mass)  hover_thrust_est %.3f'
              % (L['name'], m.sum(), L['V'][m].min(), L['V'][m].max(), np.median(Tsum[m]), np.median(fz[m]),
                 np.median(ratio), np.nanmedian(L['hov'][m]) if L['hov'] is not None else float('nan')))
        allX.append(np.log(L['V'][m]))
        allY.append(np.log(ratio))
        allL.append(np.full(m.sum(), L['name']))
    X = np.concatenate(allX)
    Y = np.concatenate(allY)
    A = np.vstack([np.ones_like(X), X]).T
    c, *_ = np.linalg.lstsq(A, Y, rcond=None)
    res = Y - A @ c
    cov = np.linalg.inv(A.T @ A) * res.var()
    k = -c[1]
    print('  fit ln(sumT_bench/fz) = a - k ln V :  k = %.2f +/- %.2f   (V range %.1f-%.1f V, n=%d)'
          % (k, math.sqrt(cov[1, 1]), np.exp(X.min()), np.exp(X.max()), len(X)))
    for Vb in (25.2, 24.0, 22.8, 22.2):
        for kk, lab in ((k, 'fit k'), (2.0, 'k=2'), (1.5, 'k=1.5')):
            mm = np.exp(c[0]) * Vb ** (-kk) if lab == 'fit k' else np.exp(np.median(Y + kk * X)) * Vb ** (-kk)
            print('    bench at %.1f V, %-6s -> mass %.2f kg' % (Vb, lab, mm), end='')
        print()
    m_bench_equiv = np.exp(np.median(Y))
    print('  If bench voltage == flight voltage: mass = %.2f kg (median over all hover samples)' % m_bench_equiv)

    # ---------------- 2. CG and yaw trim ----------------
    print('\n[2] Hover thrust split (bench curve, same voltage for all motors so the split is voltage-free)')
    for L in logs:
        m = L['hover']
        if m.sum() < 10:
            continue
        Ti = T(L['pwm'][m, :4])
        S = Ti.sum(1)
        sx = np.array([c[1] for c in CH])
        sy = np.array([c[2] for c in CH])
        sk = np.array([c[3] for c in CH])
        front = (Ti[:, sx > 0].sum(1) / S)
        right = (Ti[:, sy > 0].sum(1) / S)
        yawm = (Ti * sk).sum(1) / S
        print('  %-9s per-motor N  ' % L['name'] + '  '.join('%s %.1f' % (CH[i][0], np.median(Ti[:, i])) for i in range(4))
              + '   front %.1f%%  right %.1f%%  (KM+ minus KM-)/sum %.1f%%'
              % (100 * np.median(front), 100 * np.median(right), 100 * np.median(yawm)))

    # ---------------- 3. Horizontal: drag + pusher (specific force) ----------------
    print('\n[3] Body-x specific force fx vs body-x speed u (airborne, h>1.5)')
    U, FX, P, PP = [], [], [], []
    for L in logs:
        m = (~L['landed']) & (L['h'] > 1.5)
        U.append(L['ub'][m])
        FX.append(L['f'][m, 0])
        P.append(L['pwm'][m, 4])
    U = np.concatenate(U)
    FX = np.concatenate(FX)
    P = np.concatenate(P)
    off = P < 1150
    A = np.vstack([np.ones(off.sum()), U[off], U[off] * np.abs(U[off])]).T
    cx, *_ = np.linalg.lstsq(A, FX[off], rcond=None)
    r2 = 1 - ((FX[off] - A @ cx) ** 2).sum() / ((FX[off] - FX[off].mean()) ** 2).sum()
    print('  pusher off: fx = %.3f %+.4f u %+.5f u|u|   R2 %.2f  n=%d  (10 Hz)' % (*cx, r2, off.sum()))
    on = P > 1700
    pred = cx[0] + cx[1] * U + cx[2] * U * np.abs(U)
    resid = FX - pred
    if on.any():
        print('  pusher PWM>1700: n=%d PWM median %.0f, residual fx %.2f m/s2 (IQR %.2f-%.2f)'
              % (on.sum(), np.median(P[on]), np.median(resid[on]), *np.percentile(resid[on], [25, 75])))
        for lo_, hi_ in ((0, 3), (3, 5), (5, 8)):
            s = on & (U >= lo_) & (U < hi_)
            if s.sum() > 3:
                print('     u %d-%d m/s: residual %.2f m/s2 (n=%d)' % (lo_, hi_, np.median(resid[s]), s.sum()))
    return logs, dict(c=c, k=k, cx=cx, resid_on=np.median(resid[on]) if on.any() else float('nan'),
                      pusher_pwm=np.median(P[on]) if on.any() else float('nan'))




OLD_MC = np.array([0.0, 0.22310799, 0.81300098, 1.72072601, 2.91488695, 4.32545805, 6.07645798, 8.09323692,
                   10.14568233, 12.94337940, 15.03588011, 17.82512283, 20.59813881, 22.80442047, 25.26102257,
                   27.98900414, 30.23816109])  # previous firmware lift table, 1100..1900 us


def extra(logs, fit):
    print('\n[4] Bench curve shape and old-vs-new bench')
    pw = PWM[1:15]
    tt = TMC[1:15]
    n, lnk = np.polyfit(np.log(pw - 1100), np.log(tt), 1)
    print('  new bench: T = %.3g * (PWM-1100)^%.2f   (1150-1800 us)' % (np.exp(lnk), n))
    print('  old/new thrust ratio at 1500/1600/1700 us: %.2f %.2f %.2f'
          % tuple(np.interp(p, PWM, OLD_MC) / np.interp(p, PWM, TMC) for p in (1500, 1600, 1700)))
    ms = []
    for L in logs:
        m = L['hover']
        To = np.interp(L['pwm'][m, :4], PWM, OLD_MC).sum(1)
        ms.append(np.median(To / -L['f'][m, 2]))
    print('  mass with OLD bench curve (flight voltage): %s kg' % ' '.join('%.2f' % x for x in ms))
    Tmax = 4 * T(1800)
    print('  4 x T(1800 measured) = %.0f N, 4 x T(1900 extrap) = %.0f N' % (Tmax, 4 * T(1900)))

    print('\n[5] Collective vs speed (sum T_bench / fz, normalised to the same flight\'s hover; <1 = free lift)')
    print('    also front-thrust share and per-motor N, pusher off vs on')
    for L in logs:
        m0 = L['hover']
        if m0.sum() < 10:
            continue
        Ti = T(L['pwm'][:, :4])
        r = Ti.sum(1) / -L['f'][:, 2] * (L['V'] / np.median(L['V'][m0])) ** fit['k']
        r0 = np.median(r[m0])
        spd = np.hypot(L['vx'], L['vy'])
        air = (~L['landed']) & (L['h'] > 1.5)
        for lab, pm in (('off', L['pwm'][:, 4] < 1150), ('ON ', L['pwm'][:, 4] > 1500)):
            for lo_, hi_ in ((0, 1), (1, 3), (3, 5), (5, 6.5), (6.5, 8)):
                s = air & pm & (spd >= lo_) & (spd < hi_) & (np.abs(L['vz']) < 0.4)
                if s.sum() < 5:
                    continue
                Ts = Ti[s]
                fr = Ts[:, :2].sum(1) / Ts.sum(1)
                print('  %-9s pusher %s %3.1f-%3.1f m/s n=%3d  collective %.3f  front %.1f%%  pitch %+5.1f deg  '
                      'FL %.1f FR %.1f RR %.1f RL %.1f  pusherPWM %.0f'
                      % (L['name'], lab, lo_, hi_, s.sum(), np.median(r[s]) / r0, 100 * np.median(fr),
                         np.degrees(np.median(L['pitch'][s])), *np.median(Ts, 0), np.median(L['pwm'][s, 4])))

    print('\n[6] Rotational dynamics: omega_dot = (arm/I) * torque_index + bias  (10 Hz actuator log)')
    sx = np.array([c[1] for c in CH])
    sy = np.array([c[2] for c in CH])
    sk = np.array([c[3] for c in CH])
    for lag in (0.0, 0.05, 0.1, 0.15):
        out = []
        for ax, sgn in ((0, -sy), (1, sx), (2, sk)):
            X, Y = [], []
            for L in logs:
                air = (~L['landed']) & (L['h'] > 1.0)
                Ti = T(L['pwm'][:, :4])
                u = (Ti * sgn).sum(1)
                # gyro derivative, smoothed 0.1 s, evaluated at ta + lag
                tw, om = L['tw'], L['om'][:, ax]
                k_ = 5
                oms = np.convolve(om, np.ones(k_) / k_, 'same')
                dom = np.gradient(oms, tw)
                y = np.interp(L['ta'] + lag, tw, dom)
                X.append(u[air])
                Y.append(y[air])
            X = np.concatenate(X)
            Y = np.concatenate(Y)
            A = np.vstack([X, np.ones_like(X)]).T
            c, *_ = np.linalg.lstsq(A, Y, rcond=None)
            r2 = 1 - ((Y - A @ c) ** 2).sum() / ((Y - Y.mean()) ** 2).sum()
            out.append('%s gain %.3f bias %+.2f R2 %.2f' % ('rpy'[ax], c[0], c[1], r2))
        print('  lag %.2f s: ' % lag + ' | '.join(out))

    print('\n[7] Battery: rest voltage before take-off vs hover, and recovery after landing')
    for L in logs:
        V = L['V']
        pre = V[L['ta'] < L['ta'][0] + 1.0].mean()
        post = V[-5:].mean()
        hv = np.median(V[L['hover']]) if L['hover'].any() else float('nan')
        # last airborne sample voltage
        air = np.where(~L['landed'])[0]
        vl = V[air[-1]] if len(air) else float('nan')
        print('  %-9s rest %.2f V -> hover %.2f V (sag %.2f), last airborne %.2f -> after landing %.2f (recovery %.2f)'
              % (L['name'], pre, hv, pre - hv, vl, post, post - vl))


if __name__ == '__main__':
    logs, fit = main(sys.argv[1:])
    extra(logs, fit)
