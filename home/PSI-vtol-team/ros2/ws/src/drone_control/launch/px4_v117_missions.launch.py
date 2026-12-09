"""Start one existing real-vehicle mission stack with PX4 v1.17 topic names."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare


VERSIONED_TOPICS = {
    '/fmu/out/battery_status': '/fmu/out/battery_status_v1',
    '/fmu/out/vehicle_local_position': '/fmu/out/vehicle_local_position_v1',
    '/fmu/out/vehicle_status': '/fmu/out/vehicle_status_v1',
    '/fmu/out/airspeed_validated': '/fmu/out/airspeed_validated_v1',
    '/fmu/out/home_position': '/fmu/out/home_position_v1',
    '/fmu/in/vehicle_attitude_setpoint': '/fmu/in/vehicle_attitude_setpoint_v1',
}


def generate_launch_description():
    use_q = LaunchConfiguration('q_missions')
    use_versioned_topics = LaunchConfiguration('versioned_topics')
    launch_folder = [FindPackageShare('drone_control'), 'launch']
    return LaunchDescription([
        DeclareLaunchArgument('q_missions', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('versioned_topics', default_value='true', choices=['true', 'false']),
        GroupAction([
            *(SetRemap(src=source, dst=target, condition=IfCondition(use_versioned_topics))
              for source, target in VERSIONED_TOPICS.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [*launch_folder, 'q_mission_system.launch.py'])),
                launch_arguments={'sysid_simulation_clock': 'false'}.items(),
                condition=IfCondition(use_q)),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [*launch_folder, 'mission_system.launch.py'])),
                launch_arguments={'simulation': 'false'}.items(),
                condition=UnlessCondition(use_q)),
        ]),
    ])
