"""Hardware entry point using the existing Jetson/PX4 DDS connection."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='false', choices=['false']),
        ExecuteProcess(cmd=['flock', '-F', '-n', '/tmp/drone-stack-selector.lock',
                            'python3', '-u', '-m', 'drone_control.hardware_mission_router'],
                       name='mission_selector', output='screen'),
    ])
