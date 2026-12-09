# System identification safety and logging changes

`q_system_identification` requires `q_setpoint_mux`. The mux must report a fresh
`SYSTEM_SELECTED` before this node requests ARM/OFFBOARD or begins TAKEOFF.
The launch parameter is `auto_versioned_topics` (plural).

## Control and telemetry

- Validate fresh VehicleStatus, local position and attitude before starting or
  arming. Reject invalid position/velocity flags, NaN/Infinity, invalid quaternion
  norm, excessive speed and excessive total tilt.
- During flight, loss of ARM/OFFBOARD, PX4 failsafe, stale VehicleStatus or lost
  mux selection enters `ABORTED`. Stop excitation without issuing ARM/LAND.
  Release the SYSTEM mux source so its fallback heartbeat cannot mask control
  loss. A known different selected source is preserved.
- Telemetry or displacement violations while the experiment still has control
  enter `EMERGENCY_LAND`. Explicit operator LAND/abort commands retain the native
  PX4 landing path.
- Supervision handles `START_REJECTED` and `->ABORTED`, then stops reselecting
  SYSTEM. Terminal experiments require restarting the node before another run,
  as was already required after DONE.
- Confirm landing completion only using fresh disarmed VehicleStatus.

## Stabilization parameters

TAKEOFF, SETTLE and RECENTER require both position tolerance and low velocity to
remain satisfied continuously for their configured dwell time. TAKEOFF also
applies horizontal hold during climb. All limits below are ROS parameters.

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `ready_timeout_s` | 30.0 | Maximum WAIT_READY time; abort without arming/landing on timeout |
| `takeoff_timeout_s` | 30.0 | Maximum TAKEOFF time; native emergency landing on timeout |
| `settle_timeout_s` | 30.0 | Maximum SETTLE time; native emergency landing on timeout |
| `recenter_timeout_s` | 30.0 | Maximum RECENTER time; native emergency landing on timeout |
| `settled_horizontal_speed_mps` | 0.15 | Maximum speed for stabilization dwell |
| `settled_vertical_speed_mps` | 0.10 | Maximum speed for stabilization dwell |
| `mux_timeout_s` | 0.5 | Maximum age of SYSTEM_SELECTED status |
| `topic_experiment_setpoint` | `/system_identification/trajectory_setpoint` | Request topic sent to mux |

Parameter validation rejects invalid axes, repeats, durations, rates, amplitudes,
gains and limits before creating publishers. The hover workflow never requests
re-arming after a disarm.

## CSV interpretation

- `phase`, `axis`, `repeat`, `exp_v*`, `hold_v*`, `final_v*` come from the same
  immutable command-publication record. `state_phase` is the current sequencer
  state and can differ immediately after a transition.
- `final_v*` remain the requested velocities sent to the mux. `px4_v*`,
  `px4_pos_*` and `px4_yaw_rad` are observed mux outputs on the configured
  `topic_trajectory_setpoint`. Observing the ROS topic does not prove PX4 receipt.
- `command_timestamp_us`, `request_published` and `request_age_s` describe the
  request. Non-publishing terminal/landing records have `request_published=0`.
- Each telemetry stream has a PX4 `timestamp`, `timestamp_sample` and ROS receive
  age. Missing sample timestamps are zero; missing receive ages are NaN.
  Output setpoint timestamps use `px4_output_sp_timestamp_us` and
  `px4_output_sp_timestamp_sample_us`.
- `mux_status` and `mux_rx_age_s` expose source selection and fallback behavior.
  Rows are snapshots of asynchronous messages, not synchronized samples; use
  stream timestamps/ages when aligning signals. ROS request times and PX4 sample
  times may use different clock domains.

## Validation

Run from the `drone_control` package directory:

```sh
python3 -m unittest discover -s test -p test_q_system_identification.py -v
```

These regressions use transport doubles and never publish to a ROS graph or
vehicle. They cover non-finite telemetry, state/control loss, pre-arm guards,
stability dwell, phase timeouts, CSV transition boundaries, supervisor handoff,
and a complete simulated single-axis sequence. SITL flight validation remains
required, including actual topic names, telemetry rates and PX4 LAND acceptance.
