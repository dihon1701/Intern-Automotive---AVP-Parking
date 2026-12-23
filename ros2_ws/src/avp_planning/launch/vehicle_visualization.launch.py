"""Launch the preserved map stack and the vehicle visualization node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('avp_planning')
    args = [DeclareLaunchArgument('map_path'), DeclareLaunchArgument('scenario_path'),
            DeclareLaunchArgument('vehicle_params_path', default_value=PathJoinSubstitution([share,'config','vehicle_params.yaml'])),
            DeclareLaunchArgument('use_rviz', default_value='true'),
            DeclareLaunchArgument('initialize_on_start', default_value='true'),
            DeclareLaunchArgument('initial_x', default_value='4.0'),
            DeclareLaunchArgument('initial_y', default_value='8.0'),
            DeclareLaunchArgument('initial_yaw', default_value='0.0')]
    map_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share,'launch','map_visualization.launch.py'])),
        launch_arguments={**{k: LaunchConfiguration(k) for k in ('map_path','scenario_path','vehicle_params_path')}, 'use_rviz':'false'}.items())
    # Scope the included launch so its use_rviz=false does not affect our RViz.
    from launch.actions import GroupAction, SetLaunchConfiguration
    map_stack = GroupAction(scoped=True, actions=[SetLaunchConfiguration('use_rviz','false'), map_stack])
    vehicle = Node(package='avp_planning', executable='vehicle_visualization_node', output='screen', parameters=[{
        'vehicle_params_path': LaunchConfiguration('vehicle_params_path'),
        'initialize_on_start': ParameterValue(LaunchConfiguration('initialize_on_start'), value_type=bool),
        **{k: ParameterValue(LaunchConfiguration(k), value_type=float) for k in ('initial_x','initial_y','initial_yaw')}
    }])
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([share,'rviz','vehicle_visualization.rviz'])], condition=IfCondition(LaunchConfiguration('use_rviz')), output='screen')
    return LaunchDescription(args+[map_stack,vehicle,rviz])
