from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("drone_dashboard")
    return LaunchDescription(
        [
            DeclareLaunchArgument("replay_file", description="Path to a JSONL file created by the dashboard recorder"),
            Node(
                package="drone_dashboard",
                executable="drone_dashboard",
                name="drone_dashboard_replay",
                output="screen",
                arguments=[
                    "--mode",
                    "replay",
                    "--vehicle-config",
                    PathJoinSubstitution([pkg_share, "config", "vehicle.yaml"]),
                    "--dashboard-config",
                    PathJoinSubstitution([pkg_share, "config", "dashboard.yaml"]),
                    "--warnings-config",
                    PathJoinSubstitution([pkg_share, "config", "warnings.yaml"]),
                    "--replay-file",
                    LaunchConfiguration("replay_file"),
                ],
            ),
        ]
    )
