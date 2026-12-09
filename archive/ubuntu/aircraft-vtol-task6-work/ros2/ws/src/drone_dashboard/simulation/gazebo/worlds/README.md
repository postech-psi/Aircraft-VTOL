# Gazebo worlds

Each selectable world is stored as `<world-name>.sdf` in this folder. Run it
with `world:=<world-name>` through `simulation_mission.launch.py`. The launch
helper copies the selected file to the repository `px4_assets/worlds` folder
before the PX4/Gazebo containers start.
