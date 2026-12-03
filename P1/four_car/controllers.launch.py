"""Run four independent ROS 2 controllers in the four-car simulator."""
import shutil
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess

folder = Path(__file__).resolve().parent
sys.path.insert(0, str(folder))
from grid import GRID


def generate_launch_description():
    actions = []
    for car in GRID:
        cmd = [shutil.which('python3'), str(folder/'driver.py'), car.name, '--ros-args',
               '--log-level', car.name + ':=warn', '-r', '__node:='+car.name, '-r', '/scan:='+car.scan, '-r', '/drive:='+car.drive]
        actions.append(ExecuteProcess(cmd=cmd, output='screen'))
    cmd = [shutil.which('python3'), '-u', str(folder/'scoreboard.py')]
    if sys.stdout.isatty():
        cmd.append('--live')
    actions.append(ExecuteProcess(cmd=cmd, output='screen', output_format='{line}'))
    return LaunchDescription(actions)
