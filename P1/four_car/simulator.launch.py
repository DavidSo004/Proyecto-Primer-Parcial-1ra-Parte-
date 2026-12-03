"""Start the four-car bridge, map, vehicle models and optional RViz view."""
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

folder = Path(__file__).resolve().parent
sys.path.insert(0, str(folder))
from grid import GRID, PROJECT


def generate_launch_description():
    show = IfCondition(LaunchConfiguration('rviz'))
    actions = [
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(cmd=[shutil.which('python3'), str(folder/'bridge.py')], output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': str(PROJECT/'maps/zandvoort_obstacles.yaml')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='map_lifecycle_manager', parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(folder/'race.rviz')],
             parameters=[{'use_sim_time': True}], condition=show),
    ]
    assets = Path(get_package_share_directory('f1tenth_gym_ros'))/'launch'
    template = xacro.process_file(str(assets/'opp_racecar.xacro')).toxml()
    for car in GRID:
        model = ET.fromstring(template.replace('opp_racecar/', car.namespace+'/'))
        model.find("material[@name='red']/color").set('rgba', car.color)
        description = ParameterValue(ET.tostring(model, encoding='unicode'), value_type=str)
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            name=car.name+'_model', parameters=[{'robot_description': description, 'use_sim_time': True}],
                            remappings=[('robot_description', '/'+car.name+'_robot_description')]))
    return LaunchDescription(actions)
