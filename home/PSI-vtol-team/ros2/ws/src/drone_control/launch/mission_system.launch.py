"""Hardware entry point using the existing Jetson/PX4 DDS connection."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='false', choices=['false']),
        ExecuteProcess(cmd=['flock', '-F', '-n', '/tmp/drone-stack-selector.lock',
                            'python3', '-u', '-m', 'drone_control.hardware_mission_router',
                            '--ros-args', '-r', '/fmu/out/arming_check_request:=/fmu/out/arming_check_request_v1', '-r', '/fmu/out/battery_status:=/fmu/out/battery_status_v1', '-r', '/fmu/out/vehicle_local_position:=/fmu/out/vehicle_local_position_v1', '-r', '/fmu/out/vehicle_status:=/fmu/out/vehicle_status_v1', '-r', '/fmu/out/airspeed_validated:=/fmu/out/airspeed_validated_v1', '-r', '/fmu/out/home_position:=/fmu/out/home_position_v1', '-r', '/fmu/in/arming_check_reply:=/fmu/in/arming_check_reply_v1', '-r', '/fmu/in/vehicle_attitude_setpoint:=/fmu/in/vehicle_attitude_setpoint_v1'],
                       name='mission_selector', output='screen'),
    ])
