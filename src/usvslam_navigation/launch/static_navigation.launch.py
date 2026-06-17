#!/usr/bin/env python3

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


DEFAULT_MAP_FILENAME = "nanshan_lake.yaml"


def resolve_default_map():
    env_map = os.environ.get("USVSLAM_MAP_FILE")
    if env_map:
        return str(Path(env_map).expanduser().resolve())

    source_map = Path.home() / "usvslam_ws" / "maps" / DEFAULT_MAP_FILENAME
    return str(source_map)


def generate_launch_description():
    localization_share = FindPackageShare("usvslam_localization_mapping")
    navigation_share = FindPackageShare("usvslam_navigation")

    launch_serial = LaunchConfiguration("launch_serial")
    launch_lidar = LaunchConfiguration("launch_lidar")
    rviz = LaunchConfiguration("rviz")
    display = LaunchConfiguration("display")
    serial_device = LaunchConfiguration("serial_device")
    lidar_serial_port = LaunchConfiguration("lidar_serial_port")
    map_file = LaunchConfiguration("map")
    use_amcl = LaunchConfiguration("use_amcl")
    params_file = LaunchConfiguration("params_file")

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    localization_share,
                    "launch",
                    "localization_mapping.launch.py",
                ]
            )
        ),
        launch_arguments={
            "launch_serial": launch_serial,
            "launch_lidar": launch_lidar,
            "launch_slam": "false",
            "rviz": "false",
            "display": display,
            "serial_device": serial_device,
            "lidar_serial_port": lidar_serial_port,
            "rviz_config": PathJoinSubstitution(
                [
                    localization_share,
                    "rviz",
                    "usvslam_mapping.rviz",
                ]
            ),
        }.items(),
    )

    planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    navigation_share,
                    "launch",
                    "static_planner.launch.py",
                ]
            )
        ),
        launch_arguments={
            "map": map_file,
            "params_file": params_file,
            "use_sim_time": "false",
            "use_amcl": use_amcl,
            "rviz": rviz,
            "display": display,
            "rviz_goal_planner": "true",
            "rviz_config": PathJoinSubstitution(
                [
                    navigation_share,
                    "rviz",
                    "static_planner.rviz",
                ]
            ),
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_serial", default_value="true"),
            DeclareLaunchArgument("launch_lidar", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("display", default_value=":0"),
            DeclareLaunchArgument("serial_device", default_value="/dev/ttyTHS1"),
            DeclareLaunchArgument("lidar_serial_port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("map", default_value=resolve_default_map()),
            DeclareLaunchArgument("use_amcl", default_value="true"),
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution(
                    [navigation_share, "config", "static_planner.yaml"]
                ),
            ),
            localization_launch,
            planner_launch,
        ]
    )
