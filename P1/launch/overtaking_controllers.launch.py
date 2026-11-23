"""Start both controllers in an existing two-car simulation."""
import shutil
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    script = Path(__file__).resolve().parents[1] / 'controllers' / 'overtaking.py'
    drivers = []
    for role in ('ego', 'opponent'):
        cmd = [shutil.which('python3'), str(script), role, '--ros-args', '-r', '__node:='+role]
        if role == 'opponent':
            cmd += ['-r', '/scan:=/opp_scan', '-r', '/drive:=/opp_drive',
                    '-r', '/ego_racecar/odom:=/opp_racecar/odom',
                    '-r', '/ego_racecar/opp_odom:=/opp_racecar/opp_odom',
                    '-p', ['opponent_speed:=', LaunchConfiguration('opponent_speed')]]
        drivers.append(ExecuteProcess(cmd=cmd, output='screen'))
    return LaunchDescription([
        DeclareLaunchArgument('opponent_speed', default_value='4.0',
                              description='Opponent speed limit in m/s'),
        *drivers,
    ])
