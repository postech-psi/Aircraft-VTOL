"""SITL entry point for the single MC–FW–MC task 6 sortie."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('drone_control')

    def config_file(name):
        return PathJoinSubstitution([share, 'config', name])

    return LaunchDescription([
        DeclareLaunchArgument('bridge_clock', default_value='true'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sitl_clock_bridge',
             arguments=['/world/psi_vtol_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             remappings=[('/world/psi_vtol_world/clock', '/clock')],
             condition=IfCondition(LaunchConfiguration('bridge_clock'))),
        SetParameter(name='use_sim_time', value=True),
        Node(package='drone_control', executable='task6_safety', name='safety', output='screen',
             parameters=[config_file('safety.yaml'),
                         {'simulation_mode': True, 'emergency_return_radius_m': 1000.0,
                          'fw_turn_max_roll_deg': 50.0,
                          'dtc_model_file': config_file('dtc_airframe_task6_200.json')}]),
        Node(package='drone_control', executable='setpoint_mux', name='setpoint_mux', output='screen'),
        Node(package='drone_control', executable='task6_generator', name='generator_tracking', output='screen',
             parameters=[config_file('generator_tracking_sim.yaml'), config_file('task6_200_sim.yaml')]),
        Node(package='drone_control', executable='task6_supervisor', name='mission_manager', output='screen'),
    ])
