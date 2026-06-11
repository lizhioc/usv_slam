#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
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
    lidar_x = LaunchConfiguration("lidar_x")
    lidar_y = LaunchConfiguration("lidar_y")
    lidar_z = LaunchConfiguration("lidar_z")
    lidar_roll = LaunchConfiguration("lidar_roll")
    lidar_pitch = LaunchConfiguration("lidar_pitch")
    lidar_yaw = LaunchConfiguration("lidar_yaw")
    lidar_inverted = LaunchConfiguration("lidar_inverted")
    lidar_flip_x_axis = LaunchConfiguration("lidar_flip_x_axis")
    slam_params_file = LaunchConfiguration("slam_params_file")
    ekf_params_file = LaunchConfiguration("ekf_params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    xacro_path = PathJoinSubstitution(
        [package_share, "description", "roboboat", "roboboat.xacro"]
    )
    robot_description = ParameterValue(Command(["xacro ", xacro_path]), value_type=str)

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
            DeclareLaunchArgument("lidar_x", default_value="0.2"),
            DeclareLaunchArgument("lidar_y", default_value="0.0"),
            DeclareLaunchArgument("lidar_z", default_value="0.45"),
            DeclareLaunchArgument("lidar_roll", default_value="0.0"),
            DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
            DeclareLaunchArgument("lidar_yaw", default_value="3.14159"),
            DeclareLaunchArgument("lidar_inverted", default_value="false"),
            DeclareLaunchArgument("lidar_flip_x_axis", default_value="false"),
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
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {"use_sim_time": False},
                    {"robot_description": robot_description},
                ],
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="joint_state_publisher",
                output="screen",
                parameters=[
                    {"use_sim_time": False},
                    {"robot_description": robot_description},
                ],
            ),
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
                        "gps_position_variance": 25.0,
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
                        "inverted": ParameterValue(lidar_inverted, value_type=bool),
                        "flip_x_axis": ParameterValue(lidar_flip_x_axis, value_type=bool),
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
                    lidar_x,
                    "--y",
                    lidar_y,
                    "--z",
                    lidar_z,
                    "--roll",
                    lidar_roll,
                    "--pitch",
                    lidar_pitch,
                    "--yaw",
                    lidar_yaw,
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
                        "position_variance": 25.0,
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
