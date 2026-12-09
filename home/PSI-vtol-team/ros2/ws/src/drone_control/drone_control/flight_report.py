"""On-site flight summary from a mission bag (recorded by transition_hardware_profile.launch.py).

  ros2 run drone_control flight_report            # newest bag in /workspace/ros2/flight_bags
  ros2 run drone_control flight_report <bag dir>  # a specific bag
  ros2 run drone_control flight_report --csv      # also write <bag>/summary.csv (time series)

Pusher thrust = DTC status debug_array data[4] (firmware pusher command, 10 Hz). In MC_ONLY
mode the firmware may still cut it to 0 after that point (nose-up / braking), so while braking
it can read higher than what the motor actually got.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG_ROOT = Path('/workspace/ros2/flight_bags')


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = {}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        try:
            data.setdefault(topic, []).append((stamp * 1e-9, deserialize_message(raw, types[topic])))
        except Exception:  # a type the install cannot decode: skip that topic
            continue
    return data


def euler(q):
    w, x, y, z = (float(v) for v in q)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y))))
    return roll, pitch, tilt


def series(samples, fn):
    if not samples:
        return np.zeros(0), np.zeros(0)
    t = np.array([s[0] for s in samples])
    v = np.array([fn(s[1]) for s in samples], dtype=float)
    return t, v


def at(t_src, v_src, t):
    """Sample-and-hold lookup of v_src at times t."""
    if len(t_src) == 0:
        return np.full(len(t), np.nan)
    i = np.clip(np.searchsorted(t_src, t, side='right') - 1, 0, len(t_src) - 1)
    out = v_src[i].astype(float)
    out[t < t_src[0]] = np.nan
    return out


def fmt(v, digits=1):
    return '-' if v is None or not np.isfinite(v) else f'{v:.{digits}f}'


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    want_csv = '--csv' in sys.argv
    if args:
        bag = Path(args[0])
    else:
        bags = sorted((p for p in BAG_ROOT.glob('*') if p.is_dir()), key=lambda p: p.stat().st_mtime)
        if not bags:
            print('No bags in', BAG_ROOT)
            return 1
        bag = bags[-1]
    print('Bag:', bag)
    if not (bag / 'metadata.yaml').exists():
        print('metadata.yaml 없음: 기록 중이거나(미션 종료 전) 기록이 강제 종료됨.\n'
              '미션이 끝났는데도 없으면:  ros2 bag reindex ' + str(bag) + ' -s sqlite3')
        return 1
    d = read_bag(bag)

    # Mission phases (20 Hz status string)
    status = [(t, m.data) for t, m in d.get('/mission4/status', [])]
    phases = []
    for t, s in status:
        name = s.split('|')[0]
        if not phases or phases[-1][0] != name:
            phases.append([name, t, t])
        phases[-1][2] = t
    events = sorted({s for _, s in status if s.startswith(('ABORT', 'START_REJECTED'))})
    events += sorted({m.data for _, m in d.get('/safety_monitor/status', []) if 'EMERGENCY' in m.data})[:5]
    events += [f'manual emergency: {m.data}' for _, m in d.get('/mission/emergency', [])]
    events += [f'manual abort: {m.data}' for _, m in d.get('/mission/abort', [])]

    # Vehicle state
    lp = d.get('/fmu/out/vehicle_local_position_v1', [])
    tl, x = series(lp, lambda m: m.x)
    _, y = series(lp, lambda m: m.y)
    _, z = series(lp, lambda m: m.z)
    _, vx = series(lp, lambda m: m.vx)
    _, vy = series(lp, lambda m: m.vy)
    att = d.get('/fmu/out/vehicle_attitude', [])
    ta, pitch = series(att, lambda m: math.degrees(euler(m.q)[1]))
    _, tilt = series(att, lambda m: math.degrees(euler(m.q)[2]))
    air = d.get('/fmu/out/airspeed_validated_v1', [])
    tas, aspd = series(air, lambda m: m.true_airspeed_m_s)
    dbg = [(t, m) for t, m in d.get('/fmu/out/debug_array', []) if m.id == 38101]
    tdb, pusher = series(dbg, lambda m: m.data[4])
    _, lift = series(dbg, lambda m: m.data[5])
    _, pitch_sp = series(dbg, lambda m: math.degrees(m.data[18]))
    wind = d.get('/fmu/out/wind', [])
    _, wn = series(wind, lambda m: m.windspeed_north)
    _, we = series(wind, lambda m: m.windspeed_east)
    gen = d.get('/generator_tracking/trajectory_setpoint', [])
    tg, cmd_vx = series(gen, lambda m: m.velocity[0])
    _, cmd_vy = series(gen, lambda m: m.velocity[1])
    cmd_v = np.hypot(np.nan_to_num(cmd_vx), np.nan_to_num(cmd_vy))

    if len(tl) == 0:
        print('No vehicle_local_position_v1 in bag: PX4 topics missing (check microxrce-agent).')
        return 1

    # Forward direction = commanded velocity direction (falls back to the largest displacement)
    moving = cmd_v > 0.3
    if moving.any():
        hdg = math.atan2(np.nanmean(cmd_vy[moving]), np.nanmean(cmd_vx[moving]))
    else:
        hdg = math.atan2(y[-1] - y[0], x[-1] - x[0])
    fwd = np.array([math.cos(hdg), math.sin(hdg)])
    x0, y0 = x[0], y[0]
    along = (x - x0) * fwd[0] + (y - y0) * fwd[1]
    v_along = vx * fwd[0] + vy * fwd[1]

    t0 = phases[0][1] if phases else tl[0]
    print(f'Duration {tl[-1] - tl[0]:.0f} s, forward heading {math.degrees(hdg):.0f} deg, '
          f'max along-track {np.nanmax(along):.1f} m, max ground speed '
          f'{np.nanmax(np.hypot(vx, vy)):.2f} m/s, max tilt {np.nanmax(tilt) if len(tilt) else float("nan"):.1f} deg')
    if len(wn):
        print(f'Wind (PX4 estimate) mean {np.nanmean(np.hypot(wn, we)):.1f} m/s')

    print('\nPhases')
    for name, a, b in phases:
        print(f'  {a - t0:6.1f} s  {name:<14} {b - a:5.1f} s')

    # Speed plateaus of the commanded reference (the steps)
    print('\nSpeed steps (last 2 s of each plateau; pitch: negative = nose down)')
    print('  cmd m/s | actual along m/s (mean / max) | pitch deg | pitch sp deg | pusher | lift | airspeed m/s')
    plateaus = []
    i = 0
    while i < len(tg):
        if cmd_v[i] < 0.3:
            i += 1
            continue
        j = i
        while j + 1 < len(tg) and abs(cmd_v[j + 1] - cmd_v[i]) < 0.02:
            j += 1
        if tg[j] - tg[i] >= 1.0:
            plateaus.append((cmd_v[i], tg[i], tg[j]))
        i = j + 1
    for v, a, b in plateaus:
        w = max(a, b - 2.0)
        sel = (tl >= w) & (tl <= b)
        sa = (ta >= w) & (ta <= b)
        sd = (tdb >= w) & (tdb <= b)
        ss = (tas >= w) & (tas <= b)
        mean = lambda arr, m: float(np.nanmean(arr[m])) if m.any() else float('nan')
        vmax = float(np.nanmax(v_along[(tl >= a) & (tl <= b)])) if ((tl >= a) & (tl <= b)).any() else float('nan')
        print(f'  {v:7.1f} | {fmt(mean(v_along, sel), 2):>6} / {fmt(vmax, 2):<6}            '
              f'| {fmt(mean(pitch, sa)):>8} | {fmt(mean(pitch_sp, sd)):>11} | {fmt(mean(pusher, sd), 2):>6} '
              f'| {fmt(mean(lift, sd), 2):>4} | {fmt(mean(aspd, ss)):>5}')
    if not plateaus:
        print('  (no forward speed plateaus found)')
    if len(tdb) == 0:
        print('  pusher/lift/pitch sp: no DTC status (debug_array id 38101) in bag')

    if events:
        print('\nEvents')
        for e in events:
            print('  ' + e)

    if want_csv:
        out = bag / 'summary.csv'
        with out.open('w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t_s', 'along_m', 'v_along_mps', 'alt_m', 'cmd_speed_mps', 'pitch_deg', 'tilt_deg',
                         'pusher', 'lift', 'pitch_sp_deg', 'airspeed_mps'])
            for k in range(len(tl)):
                t = tl[k]
                wr.writerow([f'{t - t0:.2f}', f'{along[k]:.2f}', f'{v_along[k]:.2f}', f'{-(z[k] - z[0]):.2f}',
                             f'{at(tg, cmd_v, np.array([t]))[0]:.2f}', f'{at(ta, pitch, np.array([t]))[0]:.1f}',
                             f'{at(ta, tilt, np.array([t]))[0]:.1f}', f'{at(tdb, pusher, np.array([t]))[0]:.3f}',
                             f'{at(tdb, lift, np.array([t]))[0]:.3f}', f'{at(tdb, pitch_sp, np.array([t]))[0]:.1f}',
                             f'{at(tas, aspd, np.array([t]))[0]:.2f}'])
        print('\nCSV:', out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
