"""
The arm and its controllers, in Gazebo with the station around it, on the mock bus or on the real one.

ros2 launch robot_simulation station.launch.py hardware:=sim|mock|real gui:=false
"""
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def physics_model(urdf):
    """
    The robot for Gazebo, with speed limits far above the real ones.

    When a joint gets to its speed limit, the physics engine swaps the drive for a speed constraint and
    does not give the drive back: the joint then falls at that speed. The real limits are kept by the
    trajectories (robot_manipulation/moveit_config/joint_limits.yaml).
    """
    root = ET.fromstring(urdf)
    for limit in root.iterfind('joint/limit'):
        limit.set('velocity', str(10 * float(limit.get('velocity'))))
    return ET.tostring(root, encoding='unicode')


def setup(context):
    share = Path(get_package_share_directory('robot_simulation'))
    config = share / 'config'
    hardware = LaunchConfiguration('hardware').perform(context)
    sim = hardware == 'sim'
    clock = {'use_sim_time': sim}
    urdf = xacro.process_file(str(share / 'urdf/station_sim.urdf.xacro'), mappings={
        'hardware': hardware,
        'can_interface': LaunchConfiguration('can_interface').perform(context)}).toxml()

    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                    parameters=[{'robot_description': urdf}, clock])]
    spawner = Node(
        package='controller_manager', executable='spawner', parameters=[clock],
        arguments=['joint_state_broadcaster', 'arm_controller', '--controller-manager-timeout', '60',
                   # Gazebo stands still for about 10 s while it starts to render
                   '--service-call-timeout', '60',
                   '--controller-ros-args', '-r ~/speed_scaling_input:=/speed_scaling'])
    if not sim:
        control = Node(package='controller_manager', executable='ros2_control_node', output='both',
                       parameters=[str(config / 'controllers.yaml')], on_exit=Shutdown())
        return [*actions, control, spawner]

    world = xacro.process_file(str(share / 'worlds/pick_station.sdf.xacro'),
                               mappings={'station': str(config / 'station.yaml')}).toxml()
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', prefix='pick_station_', delete=False) as f:
        f.write(world)
    # meshes are package://arm_station_description/..., so Gazebo needs the folder above the package
    meshes = str(Path(get_package_share_directory('arm_station_description')).parent)
    plugins = str(share.parent.parent / 'lib')
    env = {'GZ_SIM_RESOURCE_PATH': os.pathsep.join(
               filter(None, [meshes, os.environ.get('GZ_SIM_RESOURCE_PATH')])),
           'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(
               filter(None, [plugins, os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH'),
                             os.environ.get('LD_LIBRARY_PATH')]))}
    parameters = [str(config / 'simulation.yaml')]
    spawn = Node(package='ros_gz_sim', executable='create', arguments=[
        '-world', 'pick_station', '-string', physics_model(urdf), '-name', 'station_arm'])
    actions += [
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda *_: Path(f.name).unlink(missing_ok=True))),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', f.name], output='both',
                       additional_env=env, on_exit=Shutdown()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(config / 'bridge.yaml')}, clock]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner])),
        Node(package='robot_simulation', executable='vacuum_sim.py', parameters=parameters),
        Node(package='robot_simulation', executable='tote_feeder.py', parameters=parameters),
        Node(package='robot_simulation', executable='light_curtain_sim.py', parameters=parameters)]
    if LaunchConfiguration('gui').perform(context).lower() == 'true':
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], additional_env=env))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='sim', choices=['sim', 'mock', 'real']),
        DeclareLaunchArgument('gui', default_value='false', description='Gazebo window (sim only)'),
        DeclareLaunchArgument('can_interface', default_value='',
                              description='real only; empty: the one in actuators.yaml'),
        OpaqueFunction(function=setup)])
