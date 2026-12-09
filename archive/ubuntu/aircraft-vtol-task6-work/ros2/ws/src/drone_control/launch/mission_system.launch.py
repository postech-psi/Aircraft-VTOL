from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    common_env = {
        "PYTHONOPTIMIZE": "1",
    }
    simulation = LaunchConfiguration('simulation')
    in_simulation = IfCondition(simulation)
    generator_config = PythonExpression([
        "'generator_tracking_sim.yaml' if '", simulation,
        "' == 'true' else 'generator_tracking.yaml'"
    ])
    airframe_config = PythonExpression([
        "'dtc_airframe_1119.json' if '", simulation,
        "' == 'true' else 'dtc_airframe.json'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'simulation', default_value='true', choices=['true', 'false'],
            description='This mission launch defaults to the 11/19 SITL airframe; '
                        'use simulation:=false for flight-validated hardware configuration.'),
        # SITL uses Gazebo time. Pair it with UXRCE_DDS_SYNCT=0 in PX4.
        SetEnvironmentVariable('OMP_NUM_THREADS', '2', condition=in_simulation),
        SetEnvironmentVariable('OMP_THREAD_LIMIT', '2', condition=in_simulation),
        SetEnvironmentVariable('MKL_NUM_THREADS', '2', condition=in_simulation),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1', condition=in_simulation),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='sitl_clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            parameters=[{'use_sim_time': False}],
            output='screen',
            condition=in_simulation,
        ),
        SetParameter(name='use_sim_time', value=True, condition=in_simulation),
        Node(
            package="drone_control",
            executable="safety",
            name="safety",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
            parameters=[PathJoinSubstitution([
                FindPackageShare('drone_control'), 'config', 'safety.yaml'
            ]), {
                'simulation_mode': ParameterValue(simulation, value_type=bool),
                'dtc_model_file': PathJoinSubstitution([
                    FindPackageShare('drone_control'), 'config', airframe_config
                ]),
                'emergency_return_radius_m': ParameterValue(PythonExpression([
                    "1000.0 if '", simulation, "' == 'true' else 400.0"
                ]), value_type=float),
            }],
        ),
        Node(
            package="drone_control",
            executable="setpoint_mux",
            name="setpoint_mux",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
        ),

        Node(
            package="drone_control",
            executable="mission_manager",
            name="mission_manager",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
        ),

        Node(
            package="drone_control",
            executable="generator_tracking",
            name="generator_tracking",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
            parameters=[PathJoinSubstitution([
                FindPackageShare('drone_control'), 'config', generator_config
            ])],
        ),

        Node(
            package="drone_control",
            executable="vertiport_tracking",
            name="vertiport_tracking",
            output="screen",
            emulate_tty=True,
            additional_env=common_env,
        ),

        Node(
            package="drone_vision",
            executable="yolo_detector",
            name="yolo_detector",
            output="screen",
            emulate_tty=True,
        ),

        Node(
            package="drone_vision",
            executable="target_depth_estimator",
            name="target_depth_estimator",
            output="screen",
            emulate_tty=True,
        ),

        Node(
            package="drone_vision",
            executable="target_camera_to_ned",
            name="target_camera_to_ned",
            output="screen",
            emulate_tty=True,

        ),

        Node(
            package="drone_dashboard",
            executable="drone_dashboard",
            name="drone_dashboard_sim",
            arguments=["--mode", "sim"],
            output="screen",
            emulate_tty=True,
        ),


    ])

