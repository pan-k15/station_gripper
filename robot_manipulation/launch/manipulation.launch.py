"""
MoveIt and the item detector. The arm itself comes from robot_simulation station.launch.py.

ros2 launch robot_manipulation manipulation.launch.py hardware:=sim|mock|real rviz:=false detector:=true
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_manipulation.moveit_config import move_group_parameters, robot_parameters


def setup(context):
    share = Path(get_package_share_directory('robot_manipulation'))
    hardware = LaunchConfiguration('hardware').perform(context)
    clock = {'use_sim_time': hardware == 'sim'}

    def wanted(name):
        return LaunchConfiguration(name).perform(context).lower() == 'true'
    nodes = [Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                  parameters=[move_group_parameters(hardware), clock])]
    if wanted('detector'):
        nodes.append(Node(package='robot_manipulation', executable='item_detector.py', output='screen',
                          parameters=[str(share / 'config/item_detector.yaml'), clock]))
    if wanted('rviz'):
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=[
            '-d', str(share / 'config/station.rviz')], parameters=[robot_parameters(hardware), clock]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('detector', default_value='true'),
        OpaqueFunction(function=setup)])
