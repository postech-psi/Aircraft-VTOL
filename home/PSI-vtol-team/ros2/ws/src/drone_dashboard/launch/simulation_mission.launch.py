"""Run the PSI simulation directly in WSL, without Docker."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _both_enabled(first: LaunchConfiguration, second: LaunchConfiguration) -> IfCondition:
    return IfCondition(
        PythonExpression(
            ["'", first, "'.lower() == 'true' and '", second, "'.lower() == 'true'"]
        )
    )


def generate_launch_description():
    package_share = FindPackageShare("drone_dashboard")
    simulation_script = PathJoinSubstitution(
        [package_share, "scripts", "start_native_simulation.sh"]
    )
    agent_script = PathJoinSubstitution([package_share, "scripts", "start_native_agent.sh"])
    mission_start_script = PathJoinSubstitution(
        [package_share, "scripts", "wait_and_start_mission.sh"]
    )
    world_library = PathJoinSubstitution([package_share, "simulation", "gazebo", "worlds"])

    project_root = LaunchConfiguration("project_root")
    world = LaunchConfiguration("world")
    partition = LaunchConfiguration("gazebo_partition")
    startup_delay = LaunchConfiguration("startup_delay_s")
    mission_package = LaunchConfiguration("mission_package")
    mission_launch = LaunchConfiguration("mission_launch")
    start_mission = LaunchConfiguration("start_mission")
    auto_start_mission = LaunchConfiguration("auto_start_mission")

    start_agent = ExecuteProcess(
        cmd=[
            "bash",
            agent_script,
            LaunchConfiguration("agent_transport"),
            LaunchConfiguration("agent_port"),
            LaunchConfiguration("agent_verbose"),
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_agent")),
    )

    start_simulation = ExecuteProcess(
        cmd=[
            "bash",
            simulation_script,
            project_root,
            world,
            world_library,
            partition,
            LaunchConfiguration("open_gazebo_gui"),
        ],
        output="screen",
    )

    bridge_camera = TimerAction(
        period=LaunchConfiguration("bridge_delay_s"),
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2",
                    "run",
                    "ros_gz_bridge",
                    "parameter_bridge",
                    "/vtol/camera@sensor_msgs/msg/Image@gz.msgs.Image",
                    "/vtol/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo",
                    "/vtol/depth@sensor_msgs/msg/Image@gz.msgs.Image",
                ],
                additional_env={"GZ_PARTITION": partition},
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_camera_bridge")),
            )
        ],
    )

    launch_mission = TimerAction(
        period=startup_delay,
        actions=[
            ExecuteProcess(
                cmd=["ros2", "launch", mission_package, mission_launch],
                output="screen",
                condition=IfCondition(start_mission),
            )
        ],
    )

    trigger_mission = TimerAction(
        period=startup_delay,
        actions=[
            ExecuteProcess(
                cmd=[
                    "bash",
                    mission_start_script,
                    LaunchConfiguration("mission_start_topic"),
                    LaunchConfiguration("mission_start_command"),
                    LaunchConfiguration("mission_start_timeout_s"),
                    LaunchConfiguration("vehicle_ready_topic"),
                ],
                output="screen",
                condition=_both_enabled(start_mission, auto_start_mission),
            )
        ],
    )

    dashboard = TimerAction(
        period=LaunchConfiguration("dashboard_delay_s"),
        actions=[
            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard_sim",
                arguments=["--mode", "sim"],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_dashboard")),
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("project_root", default_value="/home/seojin/drone_stack"),
            DeclareLaunchArgument("world", default_value="psi_vtol_world"),
            DeclareLaunchArgument(
                "gazebo_partition",
                default_value="psi-dashboard-native",
                description="Isolates this Gazebo instance from other running worlds.",
            ),
            DeclareLaunchArgument("open_gazebo_gui", default_value="true"),
            DeclareLaunchArgument("start_agent", default_value="true"),
            DeclareLaunchArgument("agent_transport", default_value="udp4"),
            DeclareLaunchArgument("agent_port", default_value="8888"),
            DeclareLaunchArgument("agent_verbose", default_value="2"),
            DeclareLaunchArgument("start_camera_bridge", default_value="true"),
            DeclareLaunchArgument("bridge_delay_s", default_value="4.0"),
            DeclareLaunchArgument("startup_delay_s", default_value="12.0"),
            DeclareLaunchArgument("dashboard_delay_s", default_value="6.0"),
            DeclareLaunchArgument("mission_package", default_value="drone_control"),
            DeclareLaunchArgument("mission_launch", default_value="mission_system.launch.py"),
            DeclareLaunchArgument("start_mission", default_value="true"),
            DeclareLaunchArgument("auto_start_mission", default_value="false"),
            DeclareLaunchArgument("mission_start_topic", default_value="/mission/start"),
            DeclareLaunchArgument("mission_start_command", default_value="START"),
            DeclareLaunchArgument("mission_start_timeout_s", default_value="180"),
            DeclareLaunchArgument("vehicle_ready_topic", default_value="/fmu/out/vehicle_status_v1"),
            DeclareLaunchArgument("start_dashboard", default_value="true"),
            start_agent,
            start_simulation,
            bridge_camera,
            launch_mission,
            trigger_mission,
            dashboard,
        ]
    )
