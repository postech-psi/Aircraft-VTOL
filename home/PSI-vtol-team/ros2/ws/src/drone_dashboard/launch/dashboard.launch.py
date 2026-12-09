from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("drone_dashboard")
    vehicle_config = PathJoinSubstitution([pkg_share, "config", "vehicle.yaml"])
    dashboard_config = PathJoinSubstitution([pkg_share, "config", "dashboard.yaml"])
    warnings_config = PathJoinSubstitution([pkg_share, "config", "warnings.yaml"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="sim",
                description="sim uses Gazebo/PX4 DDS; demo generates sample data; real, mavlink, and replay are also available",
            ),
            DeclareLaunchArgument("real_adapter", default_value="ros2_px4", description="ros2_px4 or mavlink"),
            DeclareLaunchArgument("replay_file", default_value="", description="JSONL recording for replay mode"),
            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard",
                output="screen",
                arguments=[
                    "--mode",
                    LaunchConfiguration("mode"),
                    "--real-adapter",
                    LaunchConfiguration("real_adapter"),
                    "--vehicle-config",
                    vehicle_config,
                    "--dashboard-config",
                    dashboard_config,
                    "--warnings-config",
                    warnings_config,
                    "--replay-file",
                    LaunchConfiguration("replay_file"),
                ],
            ),
        ]
    )
