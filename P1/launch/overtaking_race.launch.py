"""Launch the Zandvoort obstacle map, both vehicles and the overtaking controllers."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('f1tenth_gym_ros'))
    assets = share / 'launch'
    config = Path(__file__).resolve().parents[1] / 'config' / 'simulator.yaml'
    params = yaml.safe_load(config.read_text())['bridge']['ros__parameters']
    track = (config.parent / params['map_path']).resolve()
    params['map_path'] = str(track)
    show = IfCondition(LaunchConfiguration('rviz'))
    actions = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('opponent_speed', default_value='4.0',
                              description='Opponent speed limit in m/s'),
        Node(package='f1tenth_gym_ros', executable='gym_bridge', name='bridge',
             parameters=[params], output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': str(track)+'.yaml', 'frame_id':'map'}], condition=show),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[{'autostart':True, 'node_names':['map_server']}], condition=show),
        Node(package='rviz2', executable='rviz2', name='rviz',
             arguments=['-d', str(Path(__file__).with_name('overtaking.rviz'))], condition=show),
    ]
    for ns in ('ego', 'opp'):
        description = Command(['xacro ', str(assets/(ns+'_racecar.xacro'))])
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            name=ns+'_robot_state_publisher', condition=show,
                            parameters=[{'robot_description':ParameterValue(description, value_type=str)}],
                            remappings=[('/robot_description', '/'+ns+'_robot_description')]))
    driver_launch = Path(__file__).with_name('overtaking_controllers.launch.py')
    drivers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(driver_launch)),
        launch_arguments={'opponent_speed': LaunchConfiguration('opponent_speed')}.items())
    actions.append(TimerAction(period=3.0, actions=[drivers]))
    return LaunchDescription(actions)
