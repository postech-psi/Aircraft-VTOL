# System identification test report — 2026-10-06

Tested the current files in `/home/seojin/drone_stack/ros2/ws/src/drone_control`
using Python 3.10 in Ubuntu 22.04 WSL.

## Results

- **187 functional tests passed**, with zero failures or errors (4.896 seconds).
- System identification: **27 tests passed** — 21 regression tests and 6 newly
  added integration tests using the actual `q_system_identification`,
  `q_setpoint_mux` and `q_supervision` classes.
- Other functional suites: DTC, emergency landing, generator mission, generator
  ROS adapter and safety — **160 tests passed**.
- The initial unrestricted discovery encountered three import errors:
  `ament_copyright`, `ament_flake8` and `ament_pep257` are not installed.
  These three lint/check modules were excluded from the subsequent functional
  test run. They have not passed or been verified.

## Integration scenarios

1. SYSTEM velocity requests pass through the actual mux with position fields
   NaN and a velocity-mode Offboard heartbeat.
2. Native landing handoff stops mux setpoints/heartbeats and sends NAV_LAND.
3. Offboard takeover aborts excitation and releases mux output without LAND/ARM.
4. Stale requests cause mux fallback, which terminates the experiment.
5. A different mux source survives supervision's abort handling.
6. All N/E/D axes complete two repetitions, recentering and landing with a 50 Hz
   sequencer, 20 Hz mux and 10 Hz supervisor. The deterministic mock plant uses
   first-order velocity response with a 0.25-second time constant. CSV command
   signs match their recorded phases and mux outputs are observed in the CSV.

ROS transport is mocked; the callbacks, state machines and mux selection logic
are the actual source code. The plant does not model PX4 controllers, attitude
dynamics, aerodynamics, radio/estimator behavior or DDS transport.

## Environment limitations

- No `/opt/ros` installation or `ros2`/`colcon` command was found in this WSL
  distro.
- The Windows Docker CLI could not connect to the Docker Desktop Linux engine.
  The WSL Docker shim also reported that integration is unavailable.
- Consequently no ROS graph, colcon build, PX4/Gazebo SITL flight or actual DDS
  interoperability test was run. No commands were sent to a vehicle.

## Re-run system identification tests

From the package directory:

```sh
python3 -m unittest discover -s test -p test_q_system_identification.py -v
```

Only regression/integration tests were expanded for this test request;
flight-control source files were not modified.
