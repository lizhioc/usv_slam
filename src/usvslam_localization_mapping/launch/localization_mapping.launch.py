#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("usvslam_localization_mapping")

    launch_serial = LaunchConfiguration("launch_serial")
    launch_lidar = LaunchConfiguration("launch_lidar")
    launch_slam = LaunchConfiguration("launch_slam")
    rviz = LaunchConfiguration("rviz")
    display = LaunchConfiguration("display")
    serial_device = LaunchConfiguration("serial_device")
    lidar_serial_port = LaunchConfiguration("lidar_serial_port")
    lidar_frame = LaunchConfiguration("lidar_frame")
    slam_params_file = LaunchConfiguration("slam_params_file")
    ekf_params_file = LaunchConfiguration("ekf_params_file")
    rviz_config = LaunchConfiguration("rviz_config")

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_serial", default_value="true"),
            DeclareLaunchArgument("launch_lidar", default_value="true"),
            DeclareLaunchArgument("launch_slam", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("display", default_value=":0"),
            DeclareLaunchArgument("serial_device", default_value="/dev/ttyTHS1"),
            DeclareLaunchArgument("lidar_serial_port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("lidar_frame", default_value="laser"),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=PathJoinSubstitution(
                    [package_share, "config", "slam_toolbox_mapping.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "ekf_params_file",
                default_value=PathJoinSubstitution([package_share, "config", "ekf.yaml"]),
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [package_share, "rviz", "usvslam_mapping.rviz"]
                ),
            ),
            SetEnvironmentVariable("DISPLAY", display),
            Node(
                package="usvslam_serial",
                executable="serial_receiver",
                name="serial_receiver",
                condition=IfCondition(launch_serial),
                output="screen",
                parameters=[
                    {
                        "device": serial_device,
                        "baud_rate": 115200,
                        "log_parsed_data": False,
                        "gps_topic": "/usv/gps/fix",
                        "imu_topic": "/usv/imu/data",
                        "twist_topic": "/usv/twist",
                        "compass_heading_to_ros_yaw": True,
                    }
                ],
            ),
            Node(
                package="rplidar_ros",
                executable="rplidar_node",
                name="rplidar_node",
                condition=IfCondition(launch_lidar),
                output="screen",
                parameters=[
                    {
                        "channel_type": "serial",
                        "serial_port": lidar_serial_port,
                        "serial_baudrate": 1000000,
                        "frame_id": lidar_frame,
                        "inverted": False,
                        "angle_compensate": True,
                        "scan_mode": "DenseBoost",
                    }
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_to_laser_tf",
                arguments=[
                    "--x",
                    "0.0",
                    "--y",
                    "0.0",
                    "--z",
                    "0.0",
                    "--roll",
                    "0.0",
                    "--pitch",
                    "0.0",
                    "--yaw",
                    "0.0",
                    "--frame-id",
                    "base_link",
                    "--child-frame-id",
                    lidar_frame,
                ],
            ),
            Node(
                package="usvslam_localization_mapping",
                executable="gps_odometry_node",
                name="gps_odometry_node",
                output="screen",
                parameters=[
                    {
                        "gps_topic": "/usv/gps/fix",
                        "odom_topic": "/usv/odom/gps",
                        "odom_frame": "odom",
                        "base_frame": "base_link",
                    }
                ],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_node",
                output="screen",
                parameters=[ekf_params_file, {"use_sim_time": False}],
            ),
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                condition=IfCondition(launch_slam),
                output="screen",
                parameters=[slam_params_file, {"use_sim_time": False}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_usvslam",
                condition=IfCondition(rviz),
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": False}],
            ),
        ]
    )
