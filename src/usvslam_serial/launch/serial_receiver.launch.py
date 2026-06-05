from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device = LaunchConfiguration("device")
    baud_rate = LaunchConfiguration("baud_rate")

    return LaunchDescription(
        [
            DeclareLaunchArgument("device", default_value="/dev/ttyTHS1"),
            DeclareLaunchArgument("baud_rate", default_value="115200"),
            Node(
                package="usvslam_serial",
                executable="serial_receiver",
                name="serial_receiver",
                output="screen",
                parameters=[
                    {
                        "device": device,
                        "baud_rate": baud_rate,
                    }
                ],
            ),
        ]
    )
