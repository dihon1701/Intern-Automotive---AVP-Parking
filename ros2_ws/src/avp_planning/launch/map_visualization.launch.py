"""Launch the repository-backed map visualizer and RViz2."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("avp_planning")

    defaults = {
        "vehicle_params_path": PathJoinSubstitution([
            share, "config", "vehicle_params.yaml",
        ]),
        "map_id": "avp_parking_v1",
        "map_version": "1.0.0",
        "frame_id": "map",
        "origin_latitude": "0.0",
        "origin_longitude": "0.0",
        "origin_altitude": "0.0",
        "use_rviz": "true",
        "rviz_config": PathJoinSubstitution([
            share, "rviz", "map_visualization.rviz",
        ]),
    }

    arguments = [
        DeclareLaunchArgument(
            "map_path",
            description="Path to the official Lanelet2 OSM map",
        ),
        DeclareLaunchArgument(
            "scenario_path",
            description="Path to the scenario YAML",
        ),
    ]

    arguments.extend(
        DeclareLaunchArgument(name, default_value=value)
        for name, value in defaults.items()
    )

    string_parameters = (
        "map_path",
        "scenario_path",
        "vehicle_params_path",
        "map_id",
        "map_version",
        "frame_id",
    )

    float_parameters = (
        "origin_latitude",
        "origin_longitude",
        "origin_altitude",
    )

    parameters = {
        name: ParameterValue(
            LaunchConfiguration(name),
            value_type=str,
        )
        for name in string_parameters
    }

    parameters.update({
        name: ParameterValue(
            LaunchConfiguration(name),
            value_type=float,
        )
        for name in float_parameters
    })

    visualizer = Node(
        package="avp_planning",
        executable="map_visualization_node",
        name="avp_planning_map_visualizer",
        output="screen",
        parameters=[parameters],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="avp_planning_rviz",
        output="screen",
        arguments=[
            "-d", LaunchConfiguration("rviz_config"),
            "-f", LaunchConfiguration("frame_id"),
        ],
        condition=IfCondition(
            LaunchConfiguration("use_rviz")
        ),
    )

    return LaunchDescription([
        *arguments,
        visualizer,
        rviz,
    ])
