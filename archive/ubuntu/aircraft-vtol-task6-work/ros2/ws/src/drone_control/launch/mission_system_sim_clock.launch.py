"""SITL only: pair with UXRCE_DDS_SYNCT=0 in the running PX4 client."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('drone_control'),
                'launch',
                'mission_system.launch.py',
            ])),
            launch_arguments={'simulation': 'true'}.items(),
        ),
    ])
