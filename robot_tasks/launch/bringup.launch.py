"""
The whole station with one command.

ros2 launch robot_tasks bringup.launch.py hardware:=sim|mock|real rviz:=true tasks:=true api:=false gui:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_manipulation.moveit_config import pose_parameters


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def include(package, name, **arguments):
        path = Path(get_package_share_directory(package)) / 'launch' / name
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())
    hardware, tasks = value('hardware'), value('tasks').lower() == 'true'
    config = str(Path(get_package_share_directory('robot_tasks')) / 'config/tasks.yaml')
    pick = str(Path(get_package_share_directory('robot_manipulation')) / 'config/pick.yaml')
    mode = {'use_sim_time': hardware == 'sim', 'hardware': hardware}
    actions = [
        include('robot_simulation', 'station.launch.py', hardware=hardware, gui=value('gui'),
                can_interface=value('can_interface')),
        # the mock station has no camera, so there is nothing to detect
        include('robot_manipulation', 'manipulation.launch.py', hardware=hardware, rviz=value('rviz'),
                detector=str(tasks and hardware != 'mock').lower())]
    if tasks:
        safety = [config, mode] + ([{'use_curtains': False}] if hardware == 'mock' else [])
        actions += [
            # without the safety monitor nothing may move, so everything stops with it
            Node(package='robot_tasks', executable='safety_monitor', output='screen', parameters=safety,
                 on_exit=Shutdown(reason='the safety monitor stopped')),
            Node(package='robot_tasks', executable='station_picker', output='screen',
                 parameters=[config, pick, pose_parameters(), mode])]
    if value('api').lower() == 'true':
        actions.append(Node(package='robot_tasks', executable='mission_api', output='screen',
                            parameters=[config, {'use_sim_time': hardware == 'sim'}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('tasks', default_value='true', description='station_picker, safety_monitor'),
        DeclareLaunchArgument('api', default_value='false', description='HTTP API'),
        DeclareLaunchArgument('gui', default_value='false', description='Gazebo window (sim only)'),
        DeclareLaunchArgument('can_interface', default_value='', description='real only'),
        OpaqueFunction(function=setup)])
