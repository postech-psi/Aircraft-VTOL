# Why the 2026-11-30 hover flights could not hold position

Logs: `19_12_48.ulg` (flight 1) and `19_36_49.ulg` (flight 2). Pixhawk 6C, PX4 v1.17.0 + team patch
(`d6f12ad1`), `VT_PSI_MC_ONLY=1`. Scripts in `analysis/scripts/` (pyulog).

## Short answer

The team's custom PX4 code removed all nose-down pitch while the pusher was switched off by a
parameter. The vehicle had no way to push forward, faced into a strong wind, and was blown backwards.

"The pusher was not connected" does not explain it: the firmware never commanded the pusher, so it
would not have spun even if connected.

## Flight 2 (19:36) — the real hover attempt

| Time | What happened |
|---|---|
| 0–9 s | Offboard climb from z −2.7 to −4.7 m (2 m), as `q_wp1_test` intends |
| 5 s on | Drifts backwards along its own body axis: −0.8 m/s, then −2 m/s |
| 9–14 s | Controller asks for −37° pitch (nose down); firmware sends **0°**; pusher **0** |
| 14.2 s | Planned NAV_LAND after the 5 s hover (from the Jetson) |
| 14–35 s | LAND mode does not descend: the patched land task pauses descent while >2 m off target. Keeps drifting (~40 m total), asks for −45° pitch, gets 0° |
| 22–40 s | NAV_LAND re-sent every 0.5 s (matches `q_safety`'s emergency loop) |
| 35.3 s | Kill switch at about 1.2 m height; vehicle drops |

Evidence:

- `vtol_mc_assist_status`: phase INHIBITED and flag PUSHER_DISABLED in **100 %** of samples.
  `pusher_throttle` 0 all flight. `requested_pitch` down to −45°, `commanded_pitch` ≈ 0°.
- `actuator_motors[4]` (pusher) = NaN (stopped); output 5 stays at 1000 µs.
- Pitot read up to 12.5 m/s while ground speed was below 2.5 m/s, so there was a strong wind on
  the nose. PX4's wind estimate is ~12 m/s from the NW (rough in hover). The vehicle drifted SE.
- Roll still worked (followed its setpoint up to 8°), so only the forward axis was lost.
- GPS (RTK fix, eph < 0.25 m), compass and EKF were healthy. This is not an estimation problem.

## Flight 1 (19:12) — never really took off

- The setpoint stayed 7 cm above the ground for 40 s; thrust only 0.13–0.30. The vehicle sat on
  or skimmed the ground. Rear motors then dropped to idle, because the pitch integrator wound up
  while it was on the ground.
- Arm and offboard were re-sent **every second for 41 s** by two senders, though PX4 accepted
  every one. The mission node never saw "armed and offboard", so it never started the climb.
  Most likely cause: it listened to `/fmu/out/vehicle_status`, but PX4 1.17 publishes
  `vehicle_status_v1`. Flight 2 armed once, so it was fixed in between. The code that flew is
  not available to confirm this.

## The bug in the custom PX4 code

`src/modules/vtol_att_control/vtol_type.cpp`, `pusher_assist()` (lines 425–579 of the patched file):

1. With `VT_PSI_MC_ONLY=1`, a disabled pusher no longer returns early. It only sets
   `pusher_allowed = false`.
2. The function then clamps the pitch: `pitch_setpoint_min = 0` and rewrites the attitude
   setpoint with no nose-down pitch.
3. It returns `pusher_allowed ? forward_thrust : 0` → **0**.

Stock PX4 with `VT_FWD_THRUST_EN=0` returns before the clamp, so it would have flown like a quad
and leaned into the wind. The patch makes "pusher off" worse than stock.

The same thing happens whenever `update_psi_mc_assist()` (standard.cpp) inhibits the pusher after
the clamp. That includes airspeed missing (36–49 % of samples in these logs), airspeed ≥
`VT_PSI_ARSP_MAX` (12 m/s, reached in gusts), LAND mode, and setpoint or attitude stale. So
**only turning `VT_FWD_THRUST_EN` on is not enough**. Note that modes 2–6 also turn the pusher off
below 5 or 10 m, which covers this whole 2 m hover.

## Other problems found

- **Land descent pause** (patched `FlightTaskAuto.cpp`): no descent while more than 2 m from the
  landing point, and no timeout. With no forward authority it hovered and drifted until the kill.
- **Topic names:** `q_safety.py` and `q_setpoint_mux.py` subscribe to unversioned
  `/fmu/out/vehicle_status` and `vehicle_local_position`. They only work through the remaps in
  `px4_v117_missions.launch.py`, which was added on 2026-12-02. Without it, `q_safety` never sees
  the vehicle armed, so its tilt monitor is off.
- **Battery:** no current sensor (`current_a` = 0) and `BAT1_R_INTERNAL=-1`. Voltage sag under
  load (24.3 → 21.5 V) gave low, critical and emergency warnings within 17 s. `COM_LOW_BAT_ACT=0`
  only warns; any real battery failsafe would act far too early.
- Hover throttle about 0.65–0.75 against `MPC_THR_HOVER=0.5`: small margin, especially as the
  battery sags.
- The motor geometry is placeholders (`CA_ROTORn_PX/PY = ±1`), not the measured 0.3325/0.2525 m.

## The flown parameters against the plan in Aircraft-VTOL (`px4/params.yaml`)

| Parameter | Plan | Flown | Note |
|---|---|---|---|
| VT_FWD_THRUST_EN | 6 | **0** | pusher off |
| VT_PITCH_MIN | 0 | −5 (forced to 0 by the patch) | |
| RTL_TYPE | 0 | 1 | plan warns mission RTL can start a fixed-wing transition |
| COM_OBL_RC_ACT | 5 (Hold) | 4 | |
| MPC_ACC_HOR | 1.5 | 3 | |
| MPC_LAND_SPEED | 0.5 | 0.7 | |
| CA_R4_SLEW | 1.0 | 0 | |
| WV_YRATE_MAX | 15 | 90 | |
| CA_ROTORn_PX/PY | from vehicle YAML | ±1 | |

## Code comparison

- **Jetson `~/PSI-vtol-team`** is on `orange-fix` at commit 0de3365 (Jul 7; on GitHub). It adds
  14 modified tracked files (+3190/−2849) and **32 Python files that exist only on the Jetson**:
  all `q_*` mission nodes, `safety.py` and `emergency_descent.py`. Against every GitHub branch,
  7 files are identical and 10 differ. The flight code is not on GitHub at all.
- **The custom PX4** (`~/PX4-Autopilot-1.17`, uncommitted) is in neither GitHub nor the backup.
- **The OneDrive backup of PSI-vtol-team** matches GitHub `year-end-flight` (Oct 8), so it doesn't
  have the flight code either.
- **The backup's Aircraft-VTOL** (Nov 24) is a separate code line (`vtol_mission`) and was not
  used in these flights. Its files are cloud-only and could not be opened.
- The Jetson code changed on 2026-12-02 (`q_safety`, `q_setpoint_mux`, `safety`,
  `emergency_descent`, the v1.17 launch file). That is after these flights, so the current copy
  is not exactly what flew. `home/safety-backup.*` holds the earlier versions.

## Fix applied 2026-12-02 (built, not flashed)

`psi_apply_pusher_pitch()` (vtol_type.cpp), called from `update_psi_mc_assist()` (standard.cpp):
the pitch now gives up only the nose-down tilt that the pusher's *actual* throttle replaces. With
the pusher off or inhibited, the vehicle tilts like a normal quad. Stock (non-PSI) behaviour is
unchanged.

- Built on the Jetson: `~/px4_firmware_backup/PSI_PX4_1.17_V6C_pitchfix_20261202.px4` (flash 99.31 %)
- Originals: `~/px4_patch_backup_20261202/` (sources and the previous `.px4`)
- Not tested in SITL or on the vehicle

## Regression in the 2026-12-02 Jetson update

Before today, `q_setpoint_mux.py` and `q_safety.py` used `/fmu/out/vehicle_status_v1` and
`vehicle_local_position_v1`. Today's update changed them back to the unversioned names. They now
work **only** when started through `px4_v117_missions.launch.py`, which remaps the names. If the
old `q_mission_system.launch.py` is started directly:

- the mux never sees a fresh position, so it stops streaming setpoints and PX4 leaves offboard;
- `q_safety` never sees the vehicle armed, so its tilt and rate monitor is off.

**Fixed 2026-12-03:** both nodes now use the `_v1` names directly. Uploaded to the Jetson and
`install_v117` rebuilt in `ros2-vision`. Originals in `~/topic_v1_backup_20261203/`. The old
`install` build already used `_v1` and was not touched. Not yet tested with the Pixhawk connected.
`setpoint_mux.py` and `safety.py` (non-q, general mission) still use the unversioned names.

## Before the next flight

1. **Firmware:** never clamp pitch unless the pusher is actually allowed and not inhibited. For a
   plain hover test until that is fixed, set `VT_PSI_MC_ONLY=0` (stock behaviour, flies as a quad).
2. **Pusher:** bench-test it with the actuator test and confirm output 5 spins (`PWM_MAIN_FUNC5=105`).
3. **Land task:** add a timeout to the descent pause, or remove it.
4. **Topics:** put the v1.17 topic names in the nodes themselves, not only in the launch remaps.
5. **Battery:** wire or calibrate current sensing; until then set `BAT1_R_INTERNAL`.
6. **Process:** commit the Jetson code and the PX4 patch to git before the next flight.
