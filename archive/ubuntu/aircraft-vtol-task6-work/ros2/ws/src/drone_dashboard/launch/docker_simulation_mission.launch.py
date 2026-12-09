from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("drone_dashboard")
    start_script = PathJoinSubstitution([package_share, "scripts", "start_simulation_stack.sh"])
    container_script = PathJoinSubstitution([package_share, "scripts", "run_container_ros2.sh"])
    stop_script = PathJoinSubstitution([package_share, "scripts", "stop_simulation_stack.sh"])
    world_library = PathJoinSubstitution([package_share, "simulation", "gazebo", "worlds"])

    project_root = LaunchConfiguration("project_root")
    compute_mode = LaunchConfiguration("compute_mode")
    world = LaunchConfiguration("world")
    delay = LaunchConfiguration("startup_delay_s")
    mission_package = LaunchConfiguration("mission_package")
    mission_launch = LaunchConfiguration("mission_launch")
    dashboard_location = LaunchConfiguration("dashboard_location")

    in_container = IfCondition(PythonExpression(["'", dashboard_location, "' == 'container'"]))
    on_host = IfCondition(PythonExpression(["'", dashboard_location, "' == 'host'"]))

    start_stack = ExecuteProcess(
        cmd=["bash", start_script, project_root, compute_mode, world, world_library],
        output="screen",
    )
    open_gazebo = TimerAction(
        period=delay,
        actions=[
            ExecuteProcess(
                cmd=["docker", "exec", "-i", "px4-gazebo", "bash", "-lc", "exec gz sim -g -v 3"],
                output="screen",
                condition=IfCondition(LaunchConfiguration("open_gazebo_gui")),
            )
        ],
    )
    bridge_camera = TimerAction(
        period=delay,
        actions=[
            ExecuteProcess(
                cmd=[
                    "bash",
                    container_script,
                    "ros2-vision",
                    "ros2",
                    "run",
                    "ros_gz_bridge",
                    "parameter_bridge",
                    "/vtol/camera@sensor_msgs/msg/Image@gz.msgs.Image",
                    "/vtol/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo",
                    "/vtol/depth@sensor_msgs/msg/Image@gz.msgs.Image",
                ],
                output="screen",
            )
        ],
    )
    start_mission = TimerAction(
        period=delay,
        actions=[
            ExecuteProcess(
                cmd=[
                    "bash",
                    container_script,
                    "ros2-vision",
                    "ros2",
                    "launch",
                    mission_package,
                    mission_launch,
                ],
                output="screen",
            )
        ],
    )
    trigger_mission = TimerAction(
        period=delay,
        actions=[
            ExecuteProcess(
                cmd=[
                    "bash",
                    container_script,
                    "ros2-vision",
                    "bash",
                    "/workspace/ros2/ws/src/drone_dashboard/scripts/wait_and_start_mission.sh",
                    LaunchConfiguration("mission_start_topic"),
                    LaunchConfiguration("mission_start_command"),
                    LaunchConfiguration("mission_start_timeout_s"),
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration("auto_start_mission")),
            )
        ],
    )
    container_dashboard = TimerAction(
        period=delay,
        actions=[
            ExecuteProcess(
                cmd=[
                    "bash",
                    container_script,
                    "ros2-vision",
                    "ros2",
                    "launch",
                    "drone_dashboard",
                    "dashboard.launch.py",
                    "mode:=sim",
                ],
                output="screen",
                condition=in_container,
            )
        ],
        condition=IfCondition(LaunchConfiguration("start_dashboard")),
    )
    host_dashboard = TimerAction(
        period=delay,
        actions=[
            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard_sim",
                arguments=["--mode", "sim"],
                output="screen",
                condition=on_host,
            )
        ],
        condition=IfCondition(LaunchConfiguration("start_dashboard")),
    )
    stop_on_shutdown = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                ExecuteProcess(
                    cmd=["bash", stop_script, project_root],
                    output="screen",
                    condition=IfCondition(LaunchConfiguration("stop_stack_on_exit")),
                )
            ]
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("project_root", default_value="/home/seojin/drone_stack"),
            DeclareLaunchArgument("compute_mode", default_value="auto", description="auto, cpu, or gpu"),
            DeclareLaunchArgument("world", default_value="psi_vtol_world"),
            DeclareLaunchArgument("startup_delay_s", default_value="12.0"),
            DeclareLaunchArgument("mission_package", default_value="drone_control"),
            DeclareLaunchArgument("mission_launch", default_value="mission_system.launch.py"),
            DeclareLaunchArgument("auto_start_mission", default_value="false"),
            DeclareLaunchArgument("mission_start_topic", default_value="/mission/start"),
            DeclareLaunchArgument("mission_start_command", default_value="START"),
            DeclareLaunchArgument("mission_start_timeout_s", default_value="120"),
            DeclareLaunchArgument("open_gazebo_gui", default_value="true"),
            DeclareLaunchArgument("start_dashboard", default_value="true"),
            DeclareLaunchArgument(
                "dashboard_location",
                default_value="container",
                description="container keeps DDS discovery on the PX4 Docker network; host is useful for debugging",
            ),
            DeclareLaunchArgument("stop_stack_on_exit", default_value="false"),
            start_stack,
            open_gazebo,
            bridge_camera,
            start_mission,
            trigger_mission,
            container_dashboard,
            host_dashboard,
            stop_on_shutdown,
        ]
    )
