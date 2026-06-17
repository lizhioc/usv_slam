#!/usr/bin/env python3

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


DEFAULT_MAP_FILENAME = "nanshan_lake.yaml"


def resolve_default_map():
    env_map = os.environ.get("USVSLAM_MAP_FILE")
    if env_map:
        return str(Path(env_map).expanduser().resolve())

    source_map = Path.home() / "usvslam_ws" / "maps" / DEFAULT_MAP_FILENAME
    if source_map.exists():
        return str(source_map)

    return str(source_map)


def generate_launch_description():
    package_share = FindPackageShare("usvslam_navigation")

    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_amcl = LaunchConfiguration("use_amcl")
    rviz_goal_planner = LaunchConfiguration("rviz_goal_planner")
    rviz = LaunchConfiguration("rviz")
    display = LaunchConfiguration("display")
    rviz_config = LaunchConfiguration("rviz_config")

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            params_file,
            {
                "yaml_filename": map_file,
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            },
        ],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        condition=IfCondition(use_amcl),
        parameters=[params_file, {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[params_file, {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    lifecycle_without_amcl = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_static_planner",
        output="screen",
        condition=UnlessCondition(use_amcl),
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "autostart": ParameterValue(autostart, value_type=bool),
                "node_names": ["map_server", "planner_server"],
            }
        ],
    )

    lifecycle_with_amcl = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_static_planner",
        output="screen",
        condition=IfCondition(use_amcl),
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "autostart": ParameterValue(autostart, value_type=bool),
                "node_names": ["map_server", "amcl", "planner_server"],
            }
        ],
    )

    rviz_goal_planner_node = Node(
        package="usvslam_navigation",
        executable="rviz_goal_planner",
        name="rviz_goal_planner",
        output="screen",
        condition=IfCondition(rviz_goal_planner),
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "goal_topic": "/goal_pose",
                "path_topic": "/planned_global_path",
                "action_name": "compute_path_to_pose",
                "planner_id": "GridBased",
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_static_planner",
        output="screen",
        condition=IfCondition(rviz),
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("map", default_value=resolve_default_map()),
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution([package_share, "config", "static_planner.yaml"]),
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument(
                "use_amcl",
                default_value="true",
                description="Use AMCL to publish map->odom from the static map and /scan.",
            ),
            DeclareLaunchArgument(
                "rviz_goal_planner",
                default_value="true",
                description="Convert RViz /goal_pose messages into planned paths.",
            ),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("display", default_value=":0"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([package_share, "rviz", "static_planner.rviz"]),
            ),
            SetEnvironmentVariable("DISPLAY", display),
            map_server,
            amcl,
            planner_server,
            lifecycle_without_amcl,
            lifecycle_with_amcl,
            rviz_goal_planner_node,
            rviz_node,
        ]
    )
