# Drone dashboard

ROS 2/PX4 monitoring dashboard included in the 2026-11-08 VTOL SITL source snapshot.

Build the ROS 2 workspace with `colcon build` and source `install/setup.bash`.
The shared installation guide at the bundle root describes the simulation launch.

This README was added to the sharing bundle because setup.py installs README.md,
but the source PC's package folder did not contain that file. No dashboard control
logic was changed for this packaging fix.
