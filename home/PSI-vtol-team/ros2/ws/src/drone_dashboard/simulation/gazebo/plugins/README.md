# Gazebo plugin library

This folder is the project-owned location for custom Gazebo system plugins.
The default world currently uses Gazebo's built-in Physics, UserCommands,
SceneBroadcaster, Sensors, IMU, AirPressure, Magnetometer, NavSat, and Wind
systems. Put future compiled plugin libraries in `lib/` and add their settings
to `plugin_paths.yaml` instead of editing mission launch files.
