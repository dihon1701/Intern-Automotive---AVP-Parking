"""Run map visualization and the integrated mission node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('avp_planning')
    defaults = {'config_directory': PathJoinSubstitution([share, 'config']),
                'use_rviz': 'true', 'initialize_on_start': 'true',
                'initial_x': '4.0', 'initial_y': '8.0', 'initial_yaw': '0.0',
                'request_id': 'mission_001', 'mission_type': 'PARKING',
                'target_parking_id': 'P03', 'parking_mode': 'FORWARD'}
    args = [DeclareLaunchArgument(k) for k in ('map_path', 'scenario_path')]
    args += [DeclareLaunchArgument(k, default_value=v) for k,v in defaults.items()]
    vehicle_params = PathJoinSubstitution([LaunchConfiguration('config_directory'), 'vehicle_params.yaml'])
    map_stack = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share,'launch','map_visualization.launch.py'])),
        launch_arguments={'map_path': LaunchConfiguration('map_path'),
                          'scenario_path': LaunchConfiguration('scenario_path'),
                          'vehicle_params_path': vehicle_params, 'use_rviz': 'false'}.items())])
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=str) for k in
              ('map_path','scenario_path','config_directory','request_id','mission_type','target_parking_id','parking_mode')}
    params['vehicle_params_path'] = ParameterValue(vehicle_params, value_type=str)
    params['initialize_on_start'] = ParameterValue(LaunchConfiguration('initialize_on_start'), value_type=bool)
    params.update({k: ParameterValue(LaunchConfiguration(k), value_type=float) for k in ('initial_x','initial_y','initial_yaw')})
    mission = Node(package='avp_planning', executable='planning_visualization_node', output='screen', parameters=[params])
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', PathJoinSubstitution([share,'rviz','planning_visualization.rviz'])],
                condition=IfCondition(LaunchConfiguration('use_rviz')))
    return LaunchDescription(args+[map_stack,mission,rviz])
