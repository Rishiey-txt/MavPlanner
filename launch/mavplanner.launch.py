from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mavros_namespace", default_value=""),
        Node(
            package="mavplanner",
            executable="mavplanner",
            arguments=["--attach", LaunchConfiguration("mavros_namespace")],
            output="screen",
        ),
    ])
