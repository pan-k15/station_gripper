"""
Hand-eye calibration: the board tracker and easy_handeye2 (eye in hand).

ros2 launch robot_manipulation hand_eye.launch.py hardware:=real gui:=true
The arm and MoveIt have to run already. The camera sits on link5, so that is the "effector".
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
import yaml

NAME = 'station_arm_wrist_camera'


def setup(context):
    share = Path(get_package_share_directory('robot_manipulation'))
    board = share / 'config/charuco.yaml'
    p = yaml.safe_load(board.read_text())['/**']['ros__parameters']
    frames = {'name': NAME, 'calibration_type': 'eye_in_hand', 'robot_base_frame': 'base_link',
              'robot_effector_frame': 'link5', 'tracking_base_frame': p['camera_frame'],
              'tracking_marker_frame': p['board_frame']}
    actions = [
        SetParameter('use_sim_time', LaunchConfiguration('hardware').perform(context) == 'sim'),
        Node(package='robot_manipulation', executable='charuco_tracker.py', parameters=[str(board)])]
    if LaunchConfiguration('gui').perform(context).lower() == 'true':
        launch = Path(get_package_share_directory('easy_handeye2')) / 'launch/calibrate.launch.py'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch)), launch_arguments=frames.items()))
    else:
        actions += [
            Node(package='easy_handeye2', executable='handeye_server', name='handeye_server',
                 parameters=[frames]),
            # joins the two halves of the TF tree, like calibrate.launch.py does; the value is not used
            Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
                '--z', '0.1', '--frame-id', 'link5', '--child-frame-id', p['camera_frame']])]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('gui', default_value='true', description='window of easy_handeye2'),
        OpaqueFunction(function=setup)])
